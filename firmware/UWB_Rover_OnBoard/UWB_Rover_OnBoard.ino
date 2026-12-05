/*
  UWB ROVER - EVERYTHING ON BOARD (no PC server any more).
  In plain words: this board is the TAG, the ROVER'S BRAIN and the WEB SERVER.
    1. As a tag it measures its distance to the four anchors (UWB radio) and works out its own position (rover_core.cpp).
    2. It reads the gyro (MPU-6050) to know which way the rover faces.
    3. It runs the navigation itself (rover_nav.cpp) and drives the four motors
       (4WD: one L298N for the two front wheels, one for the two rear wheels - wiring under ROVER MOTOR CONTROL below).
    4. It checks its own motor wiring while driving: a rover that turns the wrong way, drives straight when told to
       turn, or spins when told to drive straight, stops at once and reports it (check with RoverWiringTest).
  5. It serves the web page itself: open  http://uwb-rover.local  on any laptop or phone on the same Wi-Fi - no IP address,
     no Node.js, no firewall settings. Wi-Fi name / password and the rover's name are in rover_config.h.
  Arduino IDE: board "ESP32 Wrover Module" (PSRAM on), Partition Scheme "Huge APP (3MB No OTA/1MB SPIFFS)".
  Libraries: Makerfabs DW3000, "ESP Async WebServer" and "Async TCP" (both by ESP32Async). Full steps: ONBOARD_SETUP.md

  POWER: the ESP32 board gets 5 V from the buck converter on its 5V/VIN pin (NOT on 3V3). See WIRING.md.

  Makerfabs DW3000 multi-anchor/multi-tag tag example.
  Compatible with ESP32 + DW3000 and nRF52840 + DW3000 through dw3000_board_config.h.

For ESP32+DW3000:
Board: esp32 3.x.x (Updated for Core v3 LEDC API)
*/
#include "dw3000.h"
#include "esp_system.h"   // esp_reset_reason(): why the ESP32 restarted (e.g. brownout = battery voltage dip)

// ===================================================================================
// WI-FI ADDITION
// ===================================================================================
#ifndef ARDUINO_ARCH_ESP32
#error "The on-board web server needs an ESP32 board."
#endif
#include <WiFi.h>
#include "rover_config.h"     // Wi-Fi name / password, the rover's name (uwb-rover.local), antenna heights
#include "rover_server.h"     // the web server, navigation and positioning that used to run on the PC

// ===================================================================================
// ROVER MOTOR CONTROL - 4WD, TWO MOTOR DRIVERS (L298N)
//   FRONT driver: motor A (OUT1/OUT2) = FRONT-LEFT wheel,   motor B (OUT3/OUT4) = FRONT-RIGHT wheel
//   REAR  driver: motor A (OUT1/OUT2) = REAR-LEFT wheel,    motor B (OUT3/OUT4) = REAR-RIGHT wheel
// Skid steering: the two LEFT wheels always turn the same way, and so do the two RIGHT wheels. So the DIRECTION pins are
// shared by both drivers (one ESP32 pin goes to IN1 of the front AND of the rear driver, etc.), while every driver has its
// OWN speed (PWM) pins - front and rear can be balanced with FRONT_SCALE / REAR_SCALE, and each wheel can be tested alone.
//
// WIRING (ESP32 -> drivers) - the SAME wiring as the original 6WD sketch: both drivers share all six control pins.
//   GPIO 32 -> IN1 of FRONT driver  and  IN1 of REAR driver    \
//   GPIO 33 -> IN2 of FRONT driver  and  IN2 of REAR driver     |  LEFT side
//   GPIO 25 -> ENA of FRONT driver  and  ENA of REAR driver    /   (speed, PWM)
//   GPIO 14 -> IN3 of FRONT driver  and  IN3 of REAR driver    \
//   GPIO 13 -> IN4 of FRONT driver  and  IN4 of REAR driver     |  RIGHT side
//   GPIO 26 -> ENB of FRONT driver  and  ENB of REAR driver    /   (speed, PWM)
//   ENA / ENB jumper caps OFF on both drivers. 10 kOhm from GPIO 25 to GND and from GPIO 26 to GND (motors off at boot).
//   ESP32 GND -> GND of both drivers (one common ground with the battery and the buck converter).
// The LEFT direction signals are ALSO sent on GPIO 2 (= IN1) and GPIO 15 (= IN2): an alternative pin pair suggested
// during the 4WD conversion. So the left side works whichever of the two pairs the IN1/IN2 wires are on; the pair that is
// not connected receives the signal harmlessly. (In versions 1.0 - 1.4 of this sketch the left direction was ONLY on
// GPIO 2/15 - with the wires on GPIO 32/33 the left wheels' direction was never controlled: the rover moved randomly.)
// Not usable here: GPIO 4, 18, 19, 23, 27, 34 (UWB chip), 21, 22 (MPU-6050), 16, 17 (PSRAM on WROVER modules),
// 6-11 (flash), 1, 3 (USB serial).
//
// CHECK THE WIRING with the Serial Monitor command "w" (WHEELS LIFTED OFF THE GROUND): every wheel is driven FORWARD on its
// own for 1.5 s - front-left, front-right, rear-left, rear-right. A single wheel turning backwards: swap ITS two motor wires
// on the driver's output terminals (the direction pins are shared, so one wheel cannot be reversed in software). Both wheels
// of one side backwards: set LEFT_DIR / RIGHT_DIR to -1. Wheels right but the rover turns the wrong way: SWAP_SIDES 1.
// ===================================================================================
#define LEFT_IN1     32    // left direction (original wiring)
#define LEFT_IN2     33
#define LEFT_IN1_ALT 2     // the same left direction signal ALSO on these pins (see above). -1 = not used
#define LEFT_IN2_ALT 15
#define RIGHT_IN1    14
#define RIGHT_IN2    13
#define FRONT_L_EN   25    // PWM, left side speed (front AND rear ENA)
#define FRONT_R_EN   26    // PWM, right side speed (front AND rear ENB)
#define REAR_L_EN    -1    // -1 = rear ENA wired to the SAME pin as front ENA (GPIO 25) - your wiring
#define REAR_R_EN    -1    // -1 = rear ENB wired to the SAME pin as front ENB (GPIO 26) - your wiring
// Wiring corrections in software (so the motors never need re-wiring):
#define LEFT_DIR   1     // -1 if BOTH left wheels turn backwards when the rover is told to drive forward
#define RIGHT_DIR  1     // -1 if BOTH right wheels turn backwards when the rover is told to drive forward
#define SWAP_SIDES 0     // 1 if the rover turns the WRONG WAY (left and right are wired the other way round)
// Balance the two drivers (0.0 - 1.0). Keep the weaker one at 1.0 and lower the other if the front or the rear pushes
// harder (the wheels of one axle scrub or skid on a straight run). Do not go below ~0.7: the motors need MOTOR_MIN_PWM to start.
#define FRONT_SCALE  1.0f
#define REAR_SCALE   1.0f
// Motor driver type:
//   0 = L298N or TB6612FNG: IN1 + IN2 set the direction, EN gets the PWM (the wiring above). TB6612: tie STBY to 3V3.
//   1 = PWM + DIR drivers (e.g. Cytron MDD10A): left DIR -> GPIO 32, right DIR -> GPIO 14, PWM pins as the EN pins
//       above (GPIO 33 / 13 are then not used).
#define DRIVER_TYPE  0
// One SIDE of the rover (defined up here, before any function, because the Arduino IDE inserts its own function
// declarations near the top of the sketch and they use this type): its two direction pins, shared by both drivers,
// and its two speed pins (front driver, rear driver).
struct MotorSide { int8_t in1, in2, en_front, en_rear; int8_t dir; int8_t in1b, in2b; };   // in1b/in2b: same signal, -1 = none
// State of the turn controller (see TURN CONTROL further down) - defined up here for the same reason.
struct TurnCtl
{
    bool     done;          // the power was cut: waiting / finished
    uint32_t settle_until;  // after a cut: check the result (and nudge if needed) only after this time (ms)
    float    target;        // wanted gyro yaw (deg)
    float    coast_s;       // LEARNED: how long the rover keeps turning after the power is cut (s)
    bool     learn_pending; // a cut happened: learn from where the rover came to rest
    float    cut_rate;      // turn rate at the moment of the cut (deg/s)
    int8_t   cut_dir;       // direction it was turning then (+1 counter-clockwise)
    float    pwm;           // current pivot power (adjusted to keep the wanted turn rate)
    uint32_t last_ms;       // time of the previous step (ms)
    uint8_t  nudges;        // corrective nudges made for the current target
    bool     moving;        // the rover has broken loose in the current turn
    float    start_pwm;     // LEARNED: power a turn starts with (just below what breaking loose needed last time)
};
static volatile uint8_t g_turn_breakaway_pwm = 0;    // power the last turn needed to break loose (high = low battery)
// State of the wiring self-check (see WIRING SELF-CHECK further down) - defined up here for the same reason.
struct WiringCheck
{
    uint8_t  mode;          // what was checked last tick: 0 nothing, 1 pivot, 2 straight drive
    int8_t   dir;           // pivot direction last tick (+1 counter-clockwise, -1 clockwise)
    uint32_t since;         // when the current pivot / drive got its full power (ms), 0 = not yet
    uint32_t bad_since;     // when the current "wrong way" / "heading lost" observation started (ms), 0 = none
    uint32_t still_since;   // when the current "no rotation" observation started (ms), 0 = none
    float    wrong_deg;     // pivot: degrees turned AGAINST the commanded direction (kept across direction changes)
    float    right_deg;     // pivot: degrees turned the commanded way since the last reset
    uint32_t last_ms;       // time of the previous check (ms)
};


#define MOTOR_PWM_FREQ_HZ  1000    // 1 kHz: L298N drivers give clearly more torque here than at 20 kHz (tested)
#define MOTOR_PWM_RES_BITS 8       
// ---- how the motors are speeded up and slowed down (PWM = motor power, 0 to 255)
#define MOTOR_SLEW_PER_S       300    // wheel PWM may change by at most this per second while speeding up (gentle:
                                      // no jerk, no wheel spin, no current spike that could brown out the ESP32)
#define MOTOR_STOP_SLEW_PER_S  700    // ... and this per second when slowing to a stop (quick, but not a slam)
#define MOTOR_MAX_PWM          170    // cap on every wheel command (the server asks for 115 straight, 100 near the target).
                                      // This rover is fast; more power only makes it harder to stop and turn accurately
#define MOTOR_MIN_PWM          90     // below this the motors only hum: a start from standstill jumps straight to this
#define MOTOR_TASK_PERIOD_MS   10     // the ramp is updated 100 times per second on its own task (core 0)
// SAFETY: if no command from the server arrives for this long, the rover stops by itself.
#define DRIVE_CMD_TIMEOUT_MS  600
// A gyro dropout (I2C hiccup from motor noise) shorter than this keeps a STRAIGHT drive going instead of stopping dead.
#define GYRO_GRACE_MS         300

// ---- HEADING CONTROL ON THE ROVER (100 Hz, from the local gyro) -------------------------------------------------
// The server only decides WHAT to do: stop / "turn on the spot to yaw Y" / "drive straight holding yaw Y at speed V".
// The ESP32 does the precise part itself, because its gyro is read 200x per second here, while it reaches the server
// only ~5x per second over Wi-Fi (too slow to stop a turn accurately).
// Tune these with the Serial Monitor test commands (see SERIAL TEST COMMANDS below): "t90", "t-90", "t180", "g3".
// TURNING SPEED is controlled in DEGREES PER SECOND (measured by the gyro), not as a fixed PWM: the power is raised until
// the rover breaks loose and then adjusted to keep the wanted turn rate - slow and steady on any floor and battery.
#define TURN_RATE_MAX_DPS 75.0f // turning speed far from the wanted heading (deg/s). Lower = slower, more accurate turns.
                                //   This is the start value: the server sends the "Turning speed" set on the web page
                                //   with every command ("r"), and that is used instead.
#define TURN_RATE_MIN_DPS 20.0f // turning speed close to it (deg/s)
#define TURN_RATE_K       2.0f  // in between: deg/s per degree still to turn
#define TURN_START_PWM    100   // power a turn starts with (raised by itself until the rover breaks loose) ...
#define TURN_MAX_PWM      170   // ... raised up to this if the rover does not turn fast enough (sticky floor, low battery)
#define TURN_MIN_PWM      75    // ... and lowered down to this if it turns too fast (once moving, the motors keep
                                //     turning below the start-up PWM)
#define TURN_PWM_UP_PER_S 450   // how fast the power is raised to reach the wanted turn rate ...
#define TURN_PWM_DOWN_PER_S 900   // ... and lowered when it turns too fast (twice as fast: no spinning up)
#define TURN_PWM_FASTDOWN_PER_S 1800  // ... and when it turns more than 1.5 x too fast (it just broke loose)
// Breaking loose takes more power than keeping a turn going (most with a weak battery). The moment the gyro shows the
// rover turning (half the wanted rate), the power is cut back halfway towards TURN_MIN_PWM, and the next turn starts
// just below the power that was needed (learned) - instead of building up from TURN_START_PWM and jerking every time.
#define TURN_BREAKAWAY_FRAC   0.5f
#define TURN_BREAKAWAY_CUT    0.5f
#define TURN_START_MARGIN     10.0f
#define TURN_START_MAX_PWM    140.0f
                                //   (a 4WD skid-steer scrubs all four tyres sideways when it pivots, so it needs more power
                                //    than driving straight. If a turn stops short and the rover just hums, raise this;
                                //    if small turns overshoot, lower it. Test with the serial command t15 and t90.)

#define TURN_TOL_DEG      1.5f  // the pivot is finished within this
#define TURN_REARM_DEG    2.0f  // after stopping, nudge again only if the error is bigger than TURN_TOL_DEG + this ...
#define TURN_MAX_NUDGES   5     // ... but at most this many nudges per turn: a sticky floor makes a strong rover lurch
#define TURN_GIVEUP_DEG   4.0f  //     past the target again and again; after that, within this counts as done (the server
                                //     drives on and the heading-hold removes the rest smoothly while rolling)
#define TURN_COAST_S      0.10f // STARTING value: the rover keeps turning about this long after the power is cut, so the
                                //   power is cut that early. The rover LEARNS the real value from every turn (it checks
                                //   whether it stopped short or overshot) - after a few turns it fits your floor, motors
                                //   and battery. The learned value is printed after each "t" test.
#define TURN_SETTLE_MS    250   // after a pivot, wait this long before checking whether a nudge is needed
#define BRAKE_MS          250   // active brake at the end of a move (L298N: enable HIGH, both inputs HIGH): 250 ms holds the
                                //   wheels until the rover has really stopped (100 ms let it roll on afterwards) ...
#define BRAKE_BELOW_PWM   120   // ... applied only once the wheels have slowed below this (braking from full speed
                                //     jerks the rover).
                                //   Set to 0 to disable (e.g. a driver type that does not brake this way).
#define HOLD_KP           2.8f  // straight driving: PWM difference per degree of heading error (0.7 x the earlier 4.0:
                                //     this rover turns fast, so smaller corrections are enough and do not jerk it)
#define HOLD_KD           0.42f // ... minus this per deg/s of turn rate (damping: no weaving)
#define HOLD_KI           4.2f  // ... plus this per degree-second (builds up whatever difference keeps the heading
                                //     exact: a weaker motor side, wheel scrub, a sloping floor)
#define HOLD_I_MAX        56    // limit of the integral part
#define HOLD_MAX_CORR     63    // limit of the total left/right difference
#define TEST_DRIVE_PWM    135   // speed of the "g" serial test
#define WIRETEST_PWM      126   // speed of the "w" serial test (one wheel at a time)
#define WIRETEST_STEP_MS  1500  // ... for this long each
// ===================================================================================

// ===================================================================================
// MPU-6050 ADDITION: rover heading (yaw) from the gyroscope
// Wiring (GY-521 module):  VCC -> 3V3,  GND -> GND,  SDA -> MPU_SDA_PIN,  SCL -> MPU_SCL_PIN,
//                          AD0 -> GND (address 0x68) or 3V3 (address 0x69)
// Mount the chip FLAT on the rover with its Z axis pointing UP, fixed firmly, away from the motors.
// POWER-ON POSE: place the rover at the origin (A0) FACING A1 (the +X axis), then power the tag. Heading 0 is then
// the direction of A1, which is exactly the map's +X axis, so the server knows the heading from the first moment.
// Keep the rover STILL for ~2 s after power-on: the gyro offset (bias) is measured then.
// There is no magnetometer, so yaw is relative to the direction the rover faced at power-on
// and it drifts slowly; it is re-corrected whenever the rover stands still.
// ===================================================================================
#include <Wire.h>
#include <math.h>

// ---- gyro settings (I2C pins, speed, scale factors and the "standing still" test)
#define MPU_SDA_PIN            21     // EDIT if your board uses other I2C pins
#define MPU_SCL_PIN            22
#define MPU_ADDR               0x68   // 0x69 if AD0 is tied to 3V3
#define MPU_SAMPLE_PERIOD_MS   5      // reads at ~200 Hz on its own task (second CPU core)
#define MPU_I2C_HZ             100000 // 100 kHz: slower than 400 kHz but far more robust against motor noise on long wires
#define IMU_FAIL_LIMIT         10     // this many bad reads in a row -> gyro marked lost, I2C bus recovered, MPU set up again
#define IMU_FROZEN_LIMIT       40     // identical raw data this many times (~0.2 s) = the MPU-6050 has reset (power dip)
#define GYRO_LSB_PER_DPS       32.8f  // +-1000 deg/s range (turning the rover quickly by hand must not overflow it)
#define ACCEL_LSB_PER_G        16384.0f // +-2 g range
#define YAW_SIGN               1.0f   // normally leave at 1: the heading is measured around the real vertical (from
                                      // gravity), so it is correct however the MPU-6050 is mounted - flat, tilted,
                                      // upside down or on its side. Only if a left turn still makes the yaw go DOWN: -1.0f
#define YAW_SCALE              0.9998f // gyro scale correction. Calibrate it with the serial commands "c" and "p":
                                      // the MPU-6050 can read up to ~3% wrong, i.e. ~5 deg on a 180 deg turn
#define GYRO_DEADBAND_DPS      0.15f  // rates smaller than this are treated as zero (stops creeping)
#define BATT_ADC_PIN           -1     // battery voltage: -1 = not fitted. Else an ADC1 pin with a divider: GPIO 35, 36 or 39
#define BATT_DIVIDER           4.0f   // (R_top + R_bottom) / R_bottom, e.g. 30k top + 10k bottom = 4.0 (max 13 V)
#define STILL_GYRO_DPS         1.5f   // "standing still" test: gyro within this of the bias ...
#define STILL_ACCEL_TOL_G      0.06f  // ... and total acceleration within this of 1 g ...
#define STILL_SAMPLES          200    // ... for this many samples in a row (about 1 s)
#define BIAS_CAL_SAMPLES       300    // samples averaged at start-up (about 1.5 s)
#define IMU_DEBUG_PRINT        0      // set to 1 to print yaw once per second on the serial monitor
#define IMU_BAD_READ_DPS       40.0f  // JUMP GATE: one gyro reading may differ from the previous accepted one by at most this
                                      // (the rover cannot change its turn rate by 40 deg/s within 5 ms: that would be
                                      // 8000 deg/s^2, this rover manages ~3000). A bigger jump is a corrupted I2C read (motor
                                      // noise), it is replaced by the last good value - however many come in a row (up to
                                      // IMU_JUMP_HOLD). Two readings in a row that agree with each other are a REAL change.
#define IMU_JUMP_HOLD          3      // at most this many readings in a row are replaced; the next one is believed
#define TILT_FIX_MAX_G         0.04f  // the tilt is corrected from gravity only while the measured acceleration is within
#define TILT_FIX_MAX_DPS       15.0f  // this of 1 g and the rover turns slower than this - i.e. nearly still. While it
                                      // accelerates, brakes or pivots, the accelerometer does not show gravity alone.

// MPU-6050 state (declared here, before send_to_server() uses it; written by the IMU task at the end of the file)
static volatile bool  imu_ready      = false;
static volatile float imu_yaw_deg    = 0.0f;    // heading, -180..+180, 0 = direction at power-on, + = counter-clockwise
static volatile float imu_rate_dps   = 0.0f;    // turn rate after bias removal
static volatile float imu_yaw_total_deg = 0.0f;  // NOT wrapped to +-180: total turned since the last "c" command
static volatile float gyro_bias_dps  = 0.0f;    // gyro offset around the vertical (for printing)
static float imu_bias_v[3] = {0.0f, 0.0f, 0.0f}; // gyro offset of all three axes, deg/s
static float imu_up[3]     = {0.0f, 0.0f, 1.0f}; // which way was UP in the sensor's own axes at start-up (gravity)
static float batt_v = 0.0f;                       // battery voltage (if BATT_ADC_PIN is fitted)
static volatile uint16_t still_count = 0;
static volatile bool     motors_running = false; // set by the motor task: the wheels get power (or the brake is on). The rover
                                                 // is then NOT "standing still", whatever the gyro says (see imu_process)
static volatile uint16_t imu_recoveries = 0;   // how often the gyro connection had to be recovered (sent to the server)
static volatile uint16_t imu_spikes = 0;       // corrupted gyro readings replaced by the jump gate (serial command y)
static volatile float    g_turn_rate_max = TURN_RATE_MAX_DPS; // turning speed in use (deg/s): set from the web page
static volatile bool     imu_needs_cal = false; // MPU-6050 not found at power-on: the IMU task keeps looking for it
static uint8_t           reset_reason = 0;      // why the ESP32 last restarted (sent to the server; 9 = brownout)
static uint16_t boot_id = 0;     // different on every restart; lets the server notice that the gyro zero has moved
// wiring self-check results (declared here, before send_to_server() uses them; set by the motor task)
static volatile bool     steer_swap = false;         // set by the wiring self-check: left/right found swapped
static volatile uint8_t  diag_code = 0;              // last wiring self-check finding (WC_ codes), sent to the server
static volatile uint8_t  diag_count = 0;             // goes up with every finding (the server reacts once per finding)
static volatile bool     diag_print = false;         // the main loop prints the finding (Serial is not used from core 0 here)
static volatile float    turn_coast_learned = TURN_COAST_S;   // the turn controller's learned coasting time (printed by "t")


// ---- UWB network settings (must match the anchors)
#define TAG_ID              0           // number of this tag (the server shows tag 0 by default)
#define NET_PAN_ID          0xDECA      // network id: all our radios use the same one, other radios are ignored
#define MAX_ANCHORS         4
#define NUM_ANCHORS         4
#define MASTER_ANCHOR_ID    0xA0

// message types: what kind of message a radio frame is
#define FUNC_POLL           0xE0   // tag -> anchors: "please answer, I want to measure my distance"
#define FUNC_RESPONSE       0xE1   // anchor -> tag: the answer
#define FUNC_REPORT         0xE2   // a list of distances
#define FUNC_BEACON         0xE3   // A0 -> tag: the regular "tick" that keeps everybody's timing in step

// ===================================================================================
// TIMING FOR ~6Hz (6 readings per second)
// ===================================================================================
// The tag may only talk during its own time slot (TDMA), so several tags never talk at the same moment.
// While the tag receives the four anchor replies (5 ms apart) it must not be interrupted: the web server's network task
// ("async_tcp", priority 10, may run on either core) used to interrupt it now and then, and a reply was lost - an anchor
// "disconnected" for a moment on the page. During the ~25 ms ranging window this task's priority is raised above it
// (the network task then simply runs on the other core); afterwards it goes back to normal.
#define RANGING_TASK_PRIORITY  20
#define TDMA_FRAME_MS       167   
#define SLOT_DURATION_MS    50    
#define BEACON_GUARD_MS     10    
#define BEACON_TIMEOUT_MS   (TDMA_FRAME_MS * 3)
// No beacon from A0 for a while (A0 busy, a second server talking to it, a supply dip): the anchors still answer polls,
// so with one tag the rover KEEPS ranging on its own clock for up to BEACON_LOST_MS (it keeps listening for the beacon
// between its slots and steps back in time with A0 as soon as one is heard). Only after that - or while the anchors are
// calibrating - does it stop polling and wait for A0.
#define BEACON_LOST_MS      10000
// A0 sends its beacon a few ms later than every 167 ms (it checks the time between its other work): the tag MEASURES
// A0's real period and uses it, so its slot stays 10 ms after each beacon even when a beacon is missed. It listens for
// the beacon only in a short window (from 8 ms before it is due until just before its own slot) - the receiver no longer
// runs for ~130 ms every frame (that load sits on the same 3.3 V supply as the gyro).
#define BEACON_WINDOW_EARLY_MS  8
static float a0_frame_ms = TDMA_FRAME_MS;     // A0's measured beacon period (ms)
static bool beacon_window_pending = false;    // listen for the next beacon when it is due

// How long each anchor waits before it answers the tag (microseconds). Different for every anchor, so the answers
// come one after the other instead of all at once. These must match RESP_DLY in the anchor sketch.
const uint32_t anchor_delays[NUM_ANCHORS] = {
    2000, 7000, 12000, 17000
};

const uint8_t PIN_RST = DW3000_PIN_RST;
const uint8_t PIN_IRQ = DW3000_PIN_IRQ;
const uint8_t PIN_SS = DW3000_PIN_CS;

// Radio settings (channel, speed, preamble ...). The anchors use exactly the same settings.
static dwt_config_t config = {
    5, DWT_PLEN_128, DWT_PAC8, 9, 9,
    1, DWT_BR_6M8, DWT_PHRMODE_STD, DWT_PHRRATE_STD,
    (129 + 8 - 8), DWT_STS_MODE_OFF, DWT_STS_LEN_64, DWT_PDOA_M0
};

// Antenna delay: the tiny time the signal spends inside the board. It is subtracted so distances are not too long.
#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385

// The two messages this tag sends: the "poll" (asks the anchors to answer) and the "report" (shares the result).
static uint8_t tx_poll_msg[] = {
    0x41, 0x88, 0,
    0, 0, 0xFF, 0xFF, 0, 0,
    FUNC_POLL, 0, 0
};

static uint8_t tx_report_msg[] = {
    0x41, 0x88, 0,
    0, 0, 0xFF, 0xFF, 0, 0,
    FUNC_REPORT,
    0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
};

#define REPORT_MASK_IDX     10
#define REPORT_RANGE_IDX    11
#define BEACON_SEQ_IDX      10
#define BEACON_FRAME_IDX    11
#define BEACON_SLOT_IDX     13
#define RX_BUF_LEN          32

// ---- working memory for the ranging
static uint8_t  rx_buffer[RX_BUF_LEN];     // the radio message that was just received
static int16_t  ranges_cm[MAX_ANCHORS];    // latest distance to each anchor, in centimetres (0 = no answer)
static uint8_t  response_mask;             // which anchors answered this time: bit 0 = A0, bit 1 = A1, ...
static uint8_t  responded_anchor_ids[MAX_ANCHORS];
static uint8_t  sequence_number = 0;
static uint32_t status_reg = 0;
static uint32_t synced_epoch_ms = 0;       // the moment of the last beacon from A0: the timing of our time slot starts from here
static uint32_t last_beacon_ms = 0;
static uint8_t  last_beacon_sequence = 0;
static bool     is_time_synced = false;
static bool     is_slot_completed = false;

extern dwt_txconfig_t txconfig_options;

// WI-FI
static_assert(MAX_ANCHORS == 4, "the server packet format carries exactly 4 distances");
static volatile uint32_t last_drive_cmd_ms = 0;   

static void listen_for_beacon(uint16_t timeout_ms);
void perform_ranging(void);
static void handle_response_frame(uint32_t poll_tx_ts_32);
static void print_ranging_result(void);
static void send_report(void) __attribute__((unused));
static void wifi_init(void);          
static void wifi_keepalive(void);     
static void send_to_server(void);     
static void motors_init(void);         
static void poll_drive_commands(void); 

static void motors_watchdog(void);     
static void imu_start(void);          // MPU-6050
static void imu_debug_print(void);    // MPU-6050
static void serial_commands(void);    // test commands typed in the Serial Monitor

// anchor id (0xA0..0xA3) -> number 0..3, or -1 if it is not one of our anchors
static inline int get_anchor_index(uint16_t anchor_id)
{
    if (anchor_id >= 0xA0 && anchor_id < 0xA0 + NUM_ANCHORS)
    {
        return anchor_id - 0xA0;
    }
    return -1;
}

// read / write a 16-bit number inside a message (least-significant byte first)
static inline uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static inline void write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

// Runs once at power-on. Order matters: motors are switched to a safe "off" first, then the radio, Wi-Fi and gyro.
void setup()
{
    UART_init();
    motors_init();  // FIRST: drive all motor pins low before anything slow (Wi-Fi connect, IMU) runs

    // Remember (and print) why the board restarted. A brownout means the battery voltage dipped.
    reset_reason = (uint8_t)esp_reset_reason();
    Serial.print("Restart reason: ");
    switch (reset_reason)
    {
        case ESP_RST_POWERON:  Serial.println("power on"); break;
        case ESP_RST_SW:       Serial.println("software (upload / restart)"); break;
        case ESP_RST_PANIC:    Serial.println("CRASH (see the error printed before the restart)"); break;
        case ESP_RST_BROWNOUT: Serial.println("BROWNOUT - the supply voltage dropped (motors starting/braking on weak batteries)"); break;
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:      Serial.println("watchdog (the program hung)"); break;
        default:               Serial.println((int)reset_reason); break;
    }

    // write the network id and this tag's id into the headers of the messages we send
    tx_poll_msg[3] = (uint8_t)(NET_PAN_ID);
    tx_poll_msg[4] = (uint8_t)(NET_PAN_ID >> 8);
    tx_poll_msg[7] = (uint8_t)(TAG_ID);
    tx_poll_msg[8] = (uint8_t)(TAG_ID >> 8);

    tx_report_msg[3] = (uint8_t)(NET_PAN_ID);
    tx_report_msg[4] = (uint8_t)(NET_PAN_ID >> 8);
    tx_report_msg[7] = (uint8_t)(TAG_ID);
    tx_report_msg[8] = (uint8_t)(TAG_ID >> 8);

    // wake up and set up the UWB chip; if any step fails the board stops here (nothing works without the radio)
    spiBegin(PIN_IRQ, PIN_RST);
    spiSelect(PIN_SS);
    delay(2);

    dwt_softreset();
    delay(2);

    while (!dwt_checkidlerc())
    {
        test_run_info((unsigned char *)"IDLE FAILED\r\n");
        while (1);
    }

    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR)
    {
        test_run_info((unsigned char *)"INIT FAILED\r\n");
        while (1);
    }

    dwt_setleds(DWT_LEDS_ENABLE | DWT_LEDS_INIT_BLINK);

    if (dwt_configure(&config))
    {
        test_run_info((unsigned char *)"CONFIG FAILED\r\n");
        while (1);
    }

    dwt_configuretxrf(&txconfig_options);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);

    for (int i = 0; i < MAX_ANCHORS; i++)
    {
        ranges_cm[i] = 0;
        responded_anchor_ids[i] = 0xFF;
    }

    wifi_init();    
    last_drive_cmd_ms = millis();   // start the "no command" safety timer from now
    imu_start();    // MPU-6050 (rover must be still for ~2 s here)
    boot_id = (uint16_t)(micros() ^ (micros() >> 16) ^ millis());   // set after the slow start-up steps, so it differs from boot to boot
}

// Wait up to timeout_ms for the beacon from A0. A good beacon (right network, right timing numbers) "syncs" the tag:
// from then on the tag knows when its own time slot starts.
// Waits until the UWB chip reports "frame received", "timeout" or "error" - but never for ever. The chip's own receive
// timeout normally ends the wait; if a status read is disturbed (e.g. motor noise on the SPI wires) and that report never
// arrives, the receiver is switched off after limit_us and it counts as a timeout. Without this limit one bad read could
// freeze the whole tag (no positions, no drive commands) until it is reset.
static uint32_t uwb_wait_status(uint32_t limit_us)
{
    uint32_t t0 = micros();
    for (;;)
    {
        status_reg = dwt_read32bitreg(SYS_STATUS_ID);
        if (status_reg & (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)) return status_reg;
        if (micros() - t0 > limit_us)
        {
            dwt_forcetrxoff();
            status_reg = 0;                               // no frame: handled like a timeout by the callers
            return status_reg;
        }
    }
}

static void listen_for_beacon(uint16_t timeout_ms)
{
    dwt_setrxtimeout(timeout_ms * 1000UL);
    dwt_rxenable(DWT_START_RX_IMMEDIATE);

    uwb_wait_status(timeout_ms * 1000UL + 20000UL);

    if (status_reg & SYS_STATUS_RXFCG_BIT_MASK)
    {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);

        uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
        uint16_t data_len = frame_len - FCS_LEN;

        if (data_len <= sizeof(rx_buffer) && data_len >= BEACON_SLOT_IDX + 2)
        {
            dwt_readrxdata(rx_buffer, data_len, 0);

            uint16_t rx_pan_id = read_u16_le(&rx_buffer[3]);
            uint16_t rx_src = read_u16_le(&rx_buffer[7]);
            uint8_t function_code = rx_buffer[9];

            if (rx_pan_id == NET_PAN_ID && rx_src == MASTER_ANCHOR_ID && function_code == FUNC_BEACON)
            {
                uint16_t beacon_frame_ms = read_u16_le(&rx_buffer[BEACON_FRAME_IDX]);
                uint16_t beacon_slot_ms = read_u16_le(&rx_buffer[BEACON_SLOT_IDX]);

                if (beacon_frame_ms == TDMA_FRAME_MS && beacon_slot_ms == SLOT_DURATION_MS)
                {
                    uint32_t now_b = millis();
                    if (last_beacon_ms != 0)                       // measure A0's real beacon period
                    {
                        uint32_t iv = now_b - last_beacon_ms;
                        for (int k = 1; k <= 3; k++)               // (the interval may span missed beacons)
                        {
                            float per = iv / (float)k;
                            if (per > TDMA_FRAME_MS - 5 && per < TDMA_FRAME_MS + 15) { a0_frame_ms = 0.8f * a0_frame_ms + 0.2f * per; break; }
                        }
                    }
                    synced_epoch_ms = now_b;
                    last_beacon_ms = synced_epoch_ms;
                    last_beacon_sequence = rx_buffer[BEACON_SEQ_IDX];
                    is_time_synced = true;
                    is_slot_completed = false;
                }
            }
        }
    }
    else
    {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
    }
}

// Runs again and again. Housekeeping first (commands, Wi-Fi, safety timer), then the ranging in our time slot.
void loop()
{
    serial_commands();      // turn / straight-drive / gyro-calibration tests from the Serial Monitor
    motors_watchdog();      
    imu_debug_print();      // MPU-6050 (only prints when IMU_DEBUG_PRINT is 1)

    // not in step with A0 yet: keep listening for its beacon
    if (!is_time_synced)
    {
        listen_for_beacon(100); 
        return;
    }

    uint32_t now_ms = millis();

    // the anchors are calibrating (the server knows): do not disturb them with polls
    if (rover_ranging_paused())
    {
        is_time_synced = false;
        is_slot_completed = false;
        return;
    }
    // no beacon for a long time: fall out of sync and only listen until A0 is back (a short gap is bridged, see above)
    if (now_ms - last_beacon_ms > BEACON_LOST_MS)
    {
        is_time_synced = false;
        is_slot_completed = false;
        return;
    }

    // where are we inside the current time frame? Our slot starts a bit after the beacon.
    const uint32_t frame_len = (uint32_t)(a0_frame_ms + 0.5f);     // A0's real frame length
    uint32_t elapsed_ms = millis() - synced_epoch_ms;
    uint32_t frame_offset_ms = elapsed_ms % frame_len;
    uint32_t slot_start_ms = BEACON_GUARD_MS + TAG_ID * SLOT_DURATION_MS;
    uint32_t slot_end_ms = slot_start_ms + SLOT_DURATION_MS;

    // the beacon is due: listen for it until just before our slot (resynchronises the frame to it)
    if (beacon_window_pending && frame_offset_ms >= frame_len - BEACON_WINDOW_EARLY_MS)
    {
        beacon_window_pending = false;
        uint32_t until_next_slot = (frame_len - frame_offset_ms) + slot_start_ms;
        if (until_next_slot > 6) listen_for_beacon((uint16_t)(until_next_slot - 3));
        return;
    }

    // inside our slot and not measured yet in this frame: measure now (once per frame)
    if (frame_offset_ms >= slot_start_ms && frame_offset_ms < slot_end_ms && !is_slot_completed)
    {
        perform_ranging();
        is_slot_completed = true;
        beacon_window_pending = true;      // stay in step with A0: listen for its next beacon when it is due (above)
    }

    if (frame_offset_ms < slot_start_ms || frame_offset_ms >= slot_end_ms)
    {
        is_slot_completed = false;
    }
}

// ===================================================================================
// RELIABLE RANGING LOOP (Hardware Auto-RX + Anti-Drift Math)
// ===================================================================================
// One full measurement: send a poll, collect the answers of all four anchors, then print and send the result.
void perform_ranging()
{
    // forget the old distances
    for (int i = 0; i < MAX_ANCHORS; i++)
    {
        ranges_cm[i] = 0;
        responded_anchor_ids[i] = 0xFF;
    }

    response_mask = 0;

    const UBaseType_t normal_priority = uxTaskPriorityGet(NULL);
    vTaskPrioritySet(NULL, RANGING_TASK_PRIORITY);      // nothing on this core may interrupt the reply sequence

    // send the poll and switch to receiving straight afterwards, waiting for A0's answer
    dwt_setrxaftertxdelay(100);
    dwt_setrxtimeout(anchor_delays[0] + 2000);
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);

    tx_poll_msg[2] = sequence_number;
    dwt_writetxdata(sizeof(tx_poll_msg), tx_poll_msg, 0);
    dwt_writetxfctrl(sizeof(tx_poll_msg), 0, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED);
    sequence_number++;

    uwb_wait_status(30000UL);                         // the chip's own timeout is ~4 ms

    uint32_t poll_tx_ts_32 = dwt_readtxtimestamplo32();

    if (status_reg & SYS_STATUS_RXFCG_BIT_MASK)
    {
        handle_response_frame(poll_tx_ts_32);
    }

    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);

    // now listen for A1, A2 and A3 in turn (each answers a bit later than the one before)
    uint32_t previous_delay = anchor_delays[0];

    for (int i = 1; i < NUM_ANCHORS; i++)
    {
        uint32_t timeout = (anchor_delays[i] - previous_delay) + 2000;

        dwt_setrxtimeout(timeout);
        dwt_rxenable(DWT_START_RX_IMMEDIATE);

        uwb_wait_status(30000UL);                     // the chip's own timeout is ~7 ms

        if (status_reg & SYS_STATUS_RXFCG_BIT_MASK)
        {
            handle_response_frame(poll_tx_ts_32);
        }
        else
        {
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
        }

        previous_delay = anchor_delays[i];
    }
    vTaskPrioritySet(NULL, normal_priority);           // replies done: back to normal priority

    print_ranging_result();   // show the result in the Serial Monitor
    // (the UWB report broadcast is no longer sent: nobody needs it since the server runs on this board, and it only
    //  used air time right before the beacon listening below)
    send_to_server();    // WI-FI: send it to the server
}

// An answer from an anchor arrived: check it is really for us, then turn the timing into a distance.
// Distance = speed of light x time of flight. The time of flight is half of (the whole round trip minus the time the
// anchor spent thinking), corrected for the small clock difference between the two boards.
static void handle_response_frame(uint32_t poll_tx_ts_32)
{
    uint32_t resp_rx_ts_32 = dwt_readrxtimestamplo32();
    int32_t raw_clock_offset = dwt_readclockoffset();

    if (raw_clock_offset & 0x00000400)
    {
        raw_clock_offset |= 0xFFFFF800;
    }

    float clock_offset = ((float)raw_clock_offset) / (uint32_t)(1 << 26);

    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);

    uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
    uint16_t data_len = frame_len - FCS_LEN;

    if (data_len > sizeof(rx_buffer) || data_len == 0)
    {
        return;
    }

    dwt_readrxdata(rx_buffer, data_len, 0);

    // ignore anything that is not an answer meant for this tag
    if (rx_buffer[9] != FUNC_RESPONSE)
    {
        return;
    }

    if (read_u16_le(&rx_buffer[3]) != NET_PAN_ID || read_u16_le(&rx_buffer[5]) != TAG_ID)
    {
        return;
    }

    int anchor_idx = get_anchor_index(read_u16_le(&rx_buffer[7]));

    if (anchor_idx < 0)
    {
        return;
    }

    uint32_t anchor_rx_ts;
    uint32_t anchor_tx_ts;
    resp_msg_get_ts(&rx_buffer[10], &anchor_rx_ts);
    resp_msg_get_ts(&rx_buffer[14], &anchor_tx_ts);

    uint32_t round_trip_time_32 = resp_rx_ts_32 - poll_tx_ts_32;
    uint32_t reply_delay_time_32 = anchor_tx_ts - anchor_rx_ts;
    double round_trip_time = (double)round_trip_time_32;
    double reply_delay_time = (double)reply_delay_time_32;

    if ((anchor_delays[anchor_idx] * 63898ULL) > 4294967295ULL)
    {
        round_trip_time += 4294967296.0;
        reply_delay_time += 4294967296.0;
    }

    double time_of_flight = ((round_trip_time - reply_delay_time * (1.0 - clock_offset)) / 2.0) * DWT_TIME_UNITS;
    int16_t distance_cm = (int16_t)(time_of_flight * SPEED_OF_LIGHT * 100 + 0.5);

    if (distance_cm < 0)
    {
        distance_cm = 0;
    }

    // store the distance and note that this anchor answered
    ranges_cm[anchor_idx] = distance_cm;
    responded_anchor_ids[anchor_idx] = (uint8_t)anchor_idx;
    response_mask |= (1 << anchor_idx);
}

// Prints one line in the Serial Monitor, e.g.  T0,mask:F,seq:12,beacon:5,range:(120,250,310,180),...
static void print_ranging_result()
{
    Serial.print("T");
    Serial.print(TAG_ID);
    Serial.print(",mask:");
    Serial.print(response_mask, HEX);
    Serial.print(",seq:");
    Serial.print(sequence_number - 1);
    Serial.print(",beacon:");
    Serial.print(last_beacon_sequence);
    Serial.print(",range:(");

    for (int i = 0; i < MAX_ANCHORS; i++)
    {
        if (i > 0)
        {
            Serial.print(",");
        }
        Serial.print(ranges_cm[i]);
    }

    Serial.print("),ancid:(");

    for (int i = 0; i < MAX_ANCHORS; i++)
    {
        if (i > 0)
        {
            Serial.print(",");
        }
        Serial.print(responded_anchor_ids[i] != 0xFF ? i : -1);
    }
    Serial.println(")");
}

// Broadcast the distances over the UWB radio (other devices may listen; the server does not need this one).
static void send_report()
{
    tx_report_msg[REPORT_MASK_IDX] = response_mask;

    for (int i = 0; i < MAX_ANCHORS; i++)
    {
        write_u16_le(&tx_report_msg[REPORT_RANGE_IDX + i * 2], (uint16_t)ranges_cm[i]);
    }

    tx_report_msg[2] = tx_poll_msg[2];

    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    dwt_writetxdata(sizeof(tx_report_msg), tx_report_msg, 0);
    dwt_writetxfctrl(sizeof(tx_report_msg), 0, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);

    uint32_t report_tx_start_time = millis();

    while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK))
    {
        if (millis() - report_tx_start_time > 50)
        {
            break;
        }
    }

    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
}

// Connects to Wi-Fi (waits up to WIFI_CONNECT_TIMEOUT_MS) and opens UDP port 4211, where the server's drive commands arrive.
static void wifi_init()
{
    rover_server_begin((int)reset_reason);   // Wi-Fi, http://uwb-rover.local, web page, anchor A0 (rover_server.cpp)
}

// Called all the time: if Wi-Fi was lost, try to reconnect every WIFI_RETRY_MS.
static void wifi_keepalive()
{
    // the on-board server task keeps the Wi-Fi connected (rover_server.cpp)
}

// Sends one packet with the latest distances (and the gyro heading) to the server over Wi-Fi (UDP).
// UDP is used on purpose: if one packet is lost, the next one simply replaces it.
static void send_to_server()
{
    // hand the result of this ranging cycle to the on-board server (it never waits)
    rover_server_report((uint8_t)(sequence_number - 1), response_mask, ranges_cm);
}

// ===================================================================================
// MOTOR CONTROL FOR ESP32 CORE V3.x API
// ===================================================================================
// The two sides of the rover and their pins (from the settings at the top).
static const MotorSide SIDE_L = { LEFT_IN1,  LEFT_IN2,  FRONT_L_EN, REAR_L_EN, LEFT_DIR,  LEFT_IN1_ALT, LEFT_IN2_ALT };
static const MotorSide SIDE_R = { RIGHT_IN1, RIGHT_IN2, FRONT_R_EN, REAR_R_EN, RIGHT_DIR, -1, -1 };

// set the two direction pins of a side (and their copies on the alternative pins, if any)
static inline void dir_pins(const MotorSide &s, uint8_t v1, uint8_t v2)
{
    digitalWrite(s.in1, v1);
    if (s.in1b >= 0) digitalWrite(s.in1b, v1);
#if DRIVER_TYPE != 1
    digitalWrite(s.in2, v2);
    if (s.in2b >= 0) digitalWrite(s.in2b, v2);
#endif
}

// The server sends a wheel command about 10 times per second. Applying each one directly makes the rover jerk.
// Instead the commands only set a TARGET, and this task moves the real PWM towards it 100 times per second.
static volatile int motor_target_l = 0;
static volatile int motor_target_r = 0;

// What the rover is told to do (set by poll_drive_commands / serial tests, carried out by motor_task)
#define CMD_WHEELS   0        // old format {"l":..,"r":..}: raw wheel values
#define CMD_STOP     1        // {"m":0,...}
#define CMD_TURN     2        // {"m":1,"y":Y,...}   pivot on the spot to gyro yaw Y (degrees)
#define CMD_DRIVE    3        // {"m":2,"y":Y,"v":V} drive at PWM V (negative = backwards) holding gyro yaw Y
#define CMD_WIRETEST 4        // serial test "w": each wheel forward on its own, one after the other
static volatile uint8_t  cmd_mode = CMD_STOP;
static volatile float    cmd_yaw_deg = 0.0f;
static volatile int      cmd_speed = 0;
static volatile uint32_t serial_test_until_ms = 0;   // a serial test is running: network commands are ignored
static volatile uint32_t wiretest_start_ms = 0;
static volatile int8_t   wiretest_step = -1;         // which wheel the "w" test is driving right now (0..3), -1 = none

// a wiring self-check finding: remember it for the server and the Serial Monitor
static void diag_report(uint8_t code)
{
    diag_code = code;
    diag_count = diag_count + 1;
    diag_print = true;
}

// keep an angle between -180 and +180 degrees (350 becomes -10)
static float wrap180(float a)
{
    while (a >= 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

// write a PWM duty to a speed pin (a pin of -1 = not driven by the ESP32: skipped)
static inline void pwm_write(int8_t pin, int duty)
{
    if (pin >= 0) ledcWrite(pin, duty);
}

/** Active brake of one side (both wheels): L298N with ENABLE high and both inputs equal shorts the motors, so they stop
 *  at once instead of coasting. Both inputs HIGH brakes on the L298N AND on the TB6612FNG (both LOW only coasts there). */
static void brake_side(const MotorSide &s)
{
#if DRIVER_TYPE == 1
    pwm_write(s.en_front, 0);                    // PWM + DIR drivers (Cytron) brake by themselves at PWM 0
    pwm_write(s.en_rear, 0);
#else
    dir_pins(s, HIGH, HIGH);
    pwm_write(s.en_front, 255);
    pwm_write(s.en_rear, 255);
#endif
}

/** One step of the wheel ramp. Reversing goes through stop first; starting from standstill skips the dead zone. */
static float motor_ramp(float cur, float target, float dt)
{
    float want = target;
    if (cur * target < 0.0f) want = 0.0f;                            // reversing: come to a stop first
    if (cur == 0.0f && want != 0.0f && fabsf(want) < MOTOR_MIN_PWM)
        want = (want > 0.0f ? 1.0f : -1.0f) * MOTOR_MIN_PWM;         // never wait in the dead zone where the motor only hums

    float step = ((want == 0.0f) ? MOTOR_STOP_SLEW_PER_S : MOTOR_SLEW_PER_S) * dt;
    float d = want - cur;
    if (d > step) d = step;
    else if (d < -step) d = -step;
    float next = cur + d;

    if (cur == 0.0f && next != 0.0f && fabsf(next) < MOTOR_MIN_PWM)  // leaving standstill: jump over the dead zone
        next = (next > 0.0f ? 1.0f : -1.0f) * MOTOR_MIN_PWM;
    return next;
}

/**
 * Drive one SIDE (its front and rear wheel together). value: -255..255, sign = direction (forward > 0).
 * wheels: bit 0 = the front wheel may run, bit 1 = the rear wheel may run (3 = both; the wiring test uses 1 or 2).
 * The direction pins only change while the wheel is at 0 (the ramp always passes through 0 when reversing).
 */
static void drive_side(const MotorSide &s, int value, uint8_t wheels)
{
    if (value > 255) value = 255;
    if (value < -255) value = -255;
    int mag = abs(value);
    int duty_f = (wheels & 1) ? (int)lroundf((float)mag * FRONT_SCALE) : 0;
    int duty_r = (wheels & 2) ? (int)lroundf((float)mag * REAR_SCALE) : 0;
    duty_f = constrain(duty_f, 0, 255);
    duty_r = constrain(duty_r, 0, 255);

    if (mag == 0 || (duty_f == 0 && duty_r == 0))
    {
        // Stop: PWM 0 AND both direction pins LOW. With only PWM 0 a motor is off ONLY if its enable pin really is
        // driven by the ESP32; if a jumper cap was left on ENA/ENB it would run flat out - LOW/LOW stops it anyway.
        pwm_write(s.en_front, 0);
        pwm_write(s.en_rear, 0);
#if DRIVER_TYPE != 1
        dir_pins(s, LOW, LOW);
#endif
        return;
    }

    bool forward = (value * s.dir) > 0;
    dir_pins(s, forward ? HIGH : LOW, forward ? LOW : HIGH);   // (PWM + DIR drivers: only IN1 = DIR is used)
    pwm_write(s.en_front, duty_f);
    pwm_write(s.en_rear, duty_r);
}

// ===================================================================================
// WIRING SELF-CHECK (pure logic, no hardware access - the same code is also tested on a PC)
// Watches what the gyro says while the motors are told to pivot or to drive straight:
//   WC_WRONG_WAY   told to PIVOT, the rover turns the WRONG WAY (left and right swapped, or both sides run backwards).
//                  The motors are stopped (WIRING_AUTOSWAP 1 would instead swap left/right and carry on - only useful
//                  while the wiring is still unknown; with checked wiring a swap can only do harm).
//   WC_NO_PIVOT    told to PIVOT with turning power, the rover does NOT rotate: one side runs backwards (the rover then
//                  drives straight instead of turning), a wheel is blocked, or TURN_MIN_PWM is too low for the floor.
//                  The motors are stopped - otherwise the rover would drive off in a straight line.
//   WC_DRIVE_LOST  told to DRIVE STRAIGHT, the heading drifts more than 60 deg away (impossible with working steering:
//                  one side runs backwards, or left/right swapped). The motors are stopped.
// ===================================================================================
#define WC_OK          0
#define WC_WRONG_WAY   1
#define WC_NO_PIVOT    2
#define WC_DRIVE_LOST  3
#define WC_SETTLE_MS     300    // after the power is applied, give the rover this long to start moving
#define WC_WRONG_DEG     45.0f  // pivot: this many degrees turned AGAINST the commanded direction (while the motors push
                                //   the commanded way) = wrong way. Counted across direction changes: a fast rover that
                                //   turns the wrong way soon has the target behind it, the command flips, and it turns the
                                //   wrong way again. A correctly wired rover only coasts a few degrees against it.
#define WC_RIGHT_DEG     20.0f  // ... this many degrees turned the commanded way clears that count
#define WIRING_AUTOSWAP  0      // 0 = a wrong-way turn STOPS the rover (wiring checked with RoverWiringTest: keep 0)
#define WC_STILL_DPS     6.0f   // pivot: turning slower than this ...
#define WC_STILL_MS      1000   // ... for this long with turning power = no pivot
#define WC_LOST_DEG      60.0f  // straight drive: heading error bigger than this ...
#define WC_LOST_MS       300    // ... for this long = heading cannot be held

// (struct WiringCheck is defined at the top, next to MotorSide)

/**
 * One check, every motor tick.
 *   mode     0 = nothing to check, 1 = pivoting, 2 = driving straight (holding a heading)
 *   want_dir pivot: +1 = told to turn counter-clockwise (left), -1 = clockwise
 *   powered  the motors really get their commanded power (ramp finished, at least the start-up PWM)
 *   pushing  pivot: both sides are being driven in the commanded directions (at least the start-up PWM)
 *   err_deg  straight drive: wanted heading - heading now
 *   rate_dps gyro turn rate (+ = counter-clockwise)
 * Returns one of the WC_ codes; after a non-OK answer it starts watching afresh.
 */
static uint8_t wiring_check(WiringCheck &w, uint8_t mode, int8_t want_dir, bool powered, bool pushing, float err_deg,
                            float rate_dps, uint32_t now)
{
    float dt = w.last_ms ? (float)(now - w.last_ms) * 0.001f : 0.0f;
    if (dt > 0.1f) dt = 0.1f;
    w.last_ms = now;

    // ---- pivot turning the wrong way: degrees against the command, added up across direction changes
    if (mode == 1)
    {
        if (pushing)
        {
            float along = rate_dps * (float)want_dir * dt;           // + = the commanded way
            if (along < 0.0f) w.wrong_deg += -along; else w.right_deg += along;
            if (w.right_deg >= WC_RIGHT_DEG) { w.wrong_deg = 0.0f; w.right_deg = 0.0f; }
            if (w.wrong_deg >= WC_WRONG_DEG)
            {
                w.mode = 0; w.since = 0; w.bad_since = 0; w.still_since = 0; w.wrong_deg = 0.0f; w.right_deg = 0.0f;
                return WC_WRONG_WAY;
            }
        }
    }
    else { w.wrong_deg = 0.0f; w.right_deg = 0.0f; }

    // ---- no rotation while pivoting / heading lost while driving straight
    if (!powered || mode == 0 || mode != w.mode || (mode == 1 && want_dir != w.dir))
    {
        w.mode = powered ? mode : 0;
        w.dir = want_dir;
        w.since = (powered && mode != 0) ? now : 0;
        w.bad_since = 0; w.still_since = 0;
        return WC_OK;
    }
    uint8_t res = WC_OK;
    if (mode == 1)
    {
        if (now - w.since < WC_SETTLE_MS) return WC_OK;
        if (fabsf(rate_dps) < WC_STILL_DPS) { if (!w.still_since) w.still_since = now; if (now - w.still_since >= WC_STILL_MS) res = WC_NO_PIVOT; }
        else w.still_since = 0;
    }
    else
    {
        if (fabsf(err_deg) > WC_LOST_DEG) { if (!w.bad_since) w.bad_since = now; if (now - w.bad_since >= WC_LOST_MS) res = WC_DRIVE_LOST; }
        else w.bad_since = 0;
    }
    if (res != WC_OK) { w.mode = 0; w.since = 0; w.bad_since = 0; w.still_since = 0; w.wrong_deg = 0.0f; w.right_deg = 0.0f; }
    return res;
}
// WIRING_CHECK_END

// ===================================================================================
// TURN CONTROL (pure logic, no hardware access - the same code is also tested on a PC)
// Pivot on the spot to the wanted gyro yaw at a CONTROLLED TURN RATE (TURN_RATE_MAX_DPS far away, slowing to
// TURN_RATE_MIN_DPS near the end): the power starts at TURN_START_PWM and is raised / lowered so the gyro shows the
// wanted rate - so the rover always breaks loose, but never spins fast. The power is cut early by
// (turn rate x coasting time), because the rover keeps turning a little after the cut; the coasting time is LEARNED
// from every turn (stopped short -> shorter, overshot -> longer).
// ===================================================================================
#define TURN_LEARN_GAIN   0.25f // how much of each measured coasting error is corrected per turn (gently: one odd turn
                                //   on a slippery spot must not upset it)
#define TURN_COAST_MIN_S  0.04f
#define TURN_COAST_MAX_S  0.25f
#define TURN_LEARN_MIN_DPS 12.0f // learn only from cuts at a real turn rate (not from tiny nudges)

/**
 * One step of the turn controller, every motor tick.
 *   want      wanted gyro yaw (deg); a change of more than 0.5 deg starts a new turn
 *   new_turn  true on the first tick of a turn command
 *   yaw, rate gyro yaw (deg) and turn rate (deg/s, + = counter-clockwise)
 *   cut       set to true when the power is cut this tick (the caller then brakes)
 * Returns the pivot power: + = turn LEFT (counter-clockwise: left wheels back, right wheels forward), 0 = no power.
 */
static int turn_step(TurnCtl &t, float want, bool new_turn, float yaw, float rate, uint32_t now, bool &cut)
{
    cut = false;
    float dt = t.last_ms ? (float)(now - t.last_ms) * 0.001f : 0.0f;
    if (dt > 0.1f) dt = 0.1f;
    t.last_ms = now;
    if (new_turn || fabsf(wrap180(want - t.target)) > 0.5f) { t.target = want; t.done = false; t.learn_pending = false; t.pwm = t.start_pwm; t.nudges = 0; t.moving = false; }
    float e = wrap180(t.target - yaw);                       // + = the wanted heading is to the LEFT
    if (t.done && (int32_t)(now - t.settle_until) >= 0)
    {
        if (t.learn_pending)                                 // at rest after a cut: learn the real coasting time
        {
            t.learn_pending = false;
            float r = e * (float)t.cut_dir;                  // + = stopped SHORT, - = OVERSHOT (deg)
            if (t.cut_rate >= TURN_LEARN_MIN_DPS && fabsf(r) < 20.0f)
            {
                t.coast_s -= TURN_LEARN_GAIN * r / t.cut_rate;
                if (t.coast_s < TURN_COAST_MIN_S) t.coast_s = TURN_COAST_MIN_S;
                if (t.coast_s > TURN_COAST_MAX_S) t.coast_s = TURN_COAST_MAX_S;
            }
        }
        if (fabsf(e) > TURN_TOL_DEG + TURN_REARM_DEG &&                // stopped short or was pushed: nudge again ...
            (t.nudges < TURN_MAX_NUDGES || fabsf(e) > TURN_GIVEUP_DEG))  // ... unless it has nudged enough and is close
        {
            t.done = false; t.pwm = TURN_START_PWM; t.moving = false;
            if (t.nudges < 255) t.nudges++;
        }
    }
    if (t.done) return 0;
    bool toward = (e > 0.0f && rate > 0.0f) || (e < 0.0f && rate < 0.0f);
    float remaining = fabsf(e) - (toward ? fabsf(rate) * t.coast_s : 0.0f);   // where it ends if the power is cut now
    if (fabsf(e) <= TURN_TOL_DEG || remaining <= 0.0f)
    {
        t.done = true;
        t.settle_until = now + BRAKE_MS + TURN_SETTLE_MS;
        t.learn_pending = true;
        t.cut_rate = fabsf(rate);
        t.cut_dir = e > 0.0f ? 1 : -1;
        cut = true;
        return 0;
    }
    // wanted turn rate: slow near the end, never faster than TURN_RATE_MAX_DPS
    float want_rate = fabsf(e) * TURN_RATE_K;
    float rate_max = g_turn_rate_max;
    float rate_min = TURN_RATE_MIN_DPS < rate_max ? TURN_RATE_MIN_DPS : rate_max;
    if (want_rate > rate_max) want_rate = rate_max;
    if (want_rate < rate_min) want_rate = rate_min;
    float r_toward = toward ? fabsf(rate) : -fabsf(rate);   // turn rate in the wanted direction
    if (!t.moving && r_toward >= TURN_BREAKAWAY_FRAC * want_rate)   // it has just broken loose
    {
        t.moving = true;
        g_turn_breakaway_pwm = (uint8_t)(t.pwm > 255.0f ? 255.0f : t.pwm);
        if (t.nudges == 0)                                           // learn from full turns only (not from nudges)
        {
            float s = t.pwm - TURN_START_MARGIN;
            if (s < TURN_MIN_PWM) s = TURN_MIN_PWM;
            if (s > TURN_START_MAX_PWM) s = TURN_START_MAX_PWM;
            t.start_pwm = 0.7f * t.start_pwm + 0.3f * s;
        }
        t.pwm = TURN_MIN_PWM + TURN_BREAKAWAY_CUT * (t.pwm - TURN_MIN_PWM);   // keeping it turning needs less
    }
    if (r_toward < want_rate) t.pwm += TURN_PWM_UP_PER_S * dt;      // too slow (or not moving yet): more power
    else t.pwm -= (r_toward > 1.5f * want_rate ? TURN_PWM_FASTDOWN_PER_S : TURN_PWM_DOWN_PER_S) * dt;   // too fast: less
    if (t.pwm > TURN_MAX_PWM) t.pwm = TURN_MAX_PWM;
    if (t.pwm < TURN_MIN_PWM) t.pwm = TURN_MIN_PWM;
    int mag = (int)t.pwm;
    return e > 0.0f ? mag : -mag;
}
// TURN_CONTROL_END

// The motor task: runs on its own CPU core, 100 times a second, for ever. Each round it looks at the latest command
// (stop / turn / drive), works out the wanted left and right wheel power, and moves the real power smoothly towards it.
//   STOP  -> power to zero, then a short brake so the rover stops where it was told to.
//   TURN  -> pivot on the spot until the gyro heading matches the wanted heading.
//   DRIVE -> go straight at the wanted speed, steering with the gyro so the heading stays exactly as wanted.
// If no command arrived for DRIVE_CMD_TIMEOUT_MS, it behaves as STOP (safety). The wiring self-check (above) watches
// every pivot and straight run.
static void motor_task(void *)
{
    float cur_l = 0.0f, cur_r = 0.0f;
    uint32_t last_us = micros();
    uint8_t  prev_mode = CMD_STOP;
    TurnCtl  turn = { true, 0, 1000.0f, TURN_COAST_S, false, 0.0f, 1, (float)TURN_START_PWM, 0, 0, false, (float)TURN_START_PWM };   // 1000: first command starts a turn
    uint32_t brake_until = 0;
    bool     brake_pending = false;  // brake as soon as the wheels have slowed below BRAKE_BELOW_PWM
    float    hold_i = 0.0f;
    WiringCheck wc = { 0, 0, 0, 0, 0, 0.0f, 0.0f, 0 };
    bool     fault = false;          // wiring self-check stopped the motors: until the next STOP command
    uint32_t gyro_ok_at = 0;         // last time the gyro was answering
    int      last_tl = 0, last_tr = 0;
    for (;;)
    {
        uint32_t now_us = micros();
        float dt = (now_us - last_us) * 1e-6f;
        last_us = now_us;
        if (dt > 0.1f) dt = 0.1f;
        uint32_t now_ms = millis();

        uint8_t mode = cmd_mode;
        if (now_ms - last_drive_cmd_ms > DRIVE_CMD_TIMEOUT_MS) mode = CMD_STOP;   // safety: no commands -> stop
        float yaw = imu_yaw_deg, rate = imu_rate_dps;
        bool gyro_ok = imu_ready;
        if (gyro_ok) gyro_ok_at = now_ms;
        int tl = 0, tr = 0;

        // ---- the wiring test drives the wheels directly, one at a time (no ramp, no gyro)
        if (mode == CMD_WIRETEST)
        {
            int step = (int)((now_ms - wiretest_start_ms) / WIRETEST_STEP_MS);
            cur_l = 0.0f; cur_r = 0.0f;
            motors_running = step >= 0 && step < 4;
            if (step >= 0 && step < 4)
            {
                wiretest_step = (int8_t)step;
                const MotorSide &on  = (step == 0 || step == 2) ? SIDE_L : SIDE_R;   // 0 FL, 1 FR, 2 RL, 3 RR
                const MotorSide &off = (step == 0 || step == 2) ? SIDE_R : SIDE_L;
                drive_side(off, 0, 3);
                drive_side(on, WIRETEST_PWM, step < 2 ? 1 : 2);
            }
            else
            {
                wiretest_step = -1;
                drive_side(SIDE_L, 0, 3);
                drive_side(SIDE_R, 0, 3);
            }
            prev_mode = mode;
            vTaskDelay(pdMS_TO_TICKS(MOTOR_TASK_PERIOD_MS));
            continue;
        }
        wiretest_step = -1;

        if (mode == CMD_STOP) fault = false;                 // a stop command lifts a wiring-check stop
        // a move ends (told to stop): brake briefly, so the rover stops where it was told to and does not coast on
        if (mode == CMD_STOP && prev_mode != CMD_STOP && (cur_l != 0.0f || cur_r != 0.0f)) brake_pending = BRAKE_MS > 0;

        uint8_t check_mode = 0;      // for the wiring self-check: 1 = pivoting, 2 = driving straight
        int8_t  pivot_dir = 0;
        float   drive_err = 0.0f;
        if (fault)
        {
            // tl = tr = 0: stay stopped until the server (or the Serial Monitor) sends STOP
        }
        else if (mode == CMD_WHEELS)
        {
            tl = motor_target_l; tr = motor_target_r;
        }
        else if (mode == CMD_TURN && gyro_ok)
        {
            bool cut = false;
            int p = turn_step(turn, cmd_yaw_deg, prev_mode != CMD_TURN, yaw, rate, now_ms, cut);
            if (cut && (cur_l != 0.0f || cur_r != 0.0f)) brake_pending = BRAKE_MS > 0;
            if (p != 0)
            {
                tl = -p;                                             // left turn: left wheels back, right wheels forward
                tr =  p;
                check_mode = 1; pivot_dir = p > 0 ? 1 : -1;
            }
            turn_coast_learned = turn.coast_s;
        }
        else if (mode == CMD_DRIVE && gyro_ok)
        {
            if (prev_mode != CMD_DRIVE) hold_i = 0.0f;
            float e = wrap180(cmd_yaw_deg - yaw);
            hold_i += HOLD_KI * e * dt;
            if (hold_i >  HOLD_I_MAX) hold_i =  HOLD_I_MAX;
            if (hold_i < -HOLD_I_MAX) hold_i = -HOLD_I_MAX;
            float corr = HOLD_KP * e - HOLD_KD * rate + hold_i;      // + = turn left: right side faster
            if (corr >  HOLD_MAX_CORR) corr =  HOLD_MAX_CORR;
            if (corr < -HOLD_MAX_CORR) corr = -HOLD_MAX_CORR;
            // keep steering authority at full speed: if speed + correction would exceed the maximum, lower the speed
            // (otherwise only one side could change and the rover would steer at half strength)
            int vv = cmd_speed;
            int room = MOTOR_MAX_PWM - (int)fabsf(corr);
            if (vv >  room) vv =  room;
            if (vv < -room) vv = -room;
            tl = (int)(vv - corr);
            tr = (int)(vv + corr);
            if (cmd_speed >= 0) { tl = constrain(tl, 0, 255);  tr = constrain(tr, 0, 255); }   // forward: no side reverses
            else                { tl = constrain(tl, -255, 0); tr = constrain(tr, -255, 0); }  // backward: no side goes forward
            if (cmd_speed != 0) { check_mode = 2; drive_err = e; }
        }
        else if (mode == CMD_DRIVE && !gyro_ok && (now_ms - gyro_ok_at) < GYRO_GRACE_MS)
        {
            // the gyro dropped out for a moment (I2C hiccup): keep going straight with the last wheel powers instead of
            // stopping dead - it reconnects within ~0.1 s. A longer dropout stops the rover (no steering without a gyro).
            tl = last_tl; tr = last_tr;
        }
        prev_mode = mode;
        tl = constrain(tl, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
        tr = constrain(tr, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
        last_tl = tl; last_tr = tr;

        // ---- wiring self-check (only once the wheels really get the commanded power: ramp finished)
        bool powered = check_mode != 0 && fabsf(cur_l - (float)tl) < 15.0f && fabsf(cur_r - (float)tr) < 15.0f &&
                       (fabsf(cur_l) + fabsf(cur_r)) * 0.5f >= MOTOR_MIN_PWM;
        bool pushing = check_mode == 1 && cur_l * (float)(-pivot_dir) >= MOTOR_MIN_PWM && cur_r * (float)pivot_dir >= MOTOR_MIN_PWM;
        uint8_t wres = wiring_check(wc, check_mode, pivot_dir, powered, pushing, drive_err, rate, now_ms);
        if (wres == WC_WRONG_WAY && WIRING_AUTOSWAP)
        {
            steer_swap = !steer_swap;                            // swap left/right: the rover now turns the right way
            hold_i = 0.0f;
            diag_report(WC_WRONG_WAY);
        }
        else if (wres != WC_OK)
        {
            fault = true;
            tl = 0; tr = 0;
            if (cur_l != 0.0f || cur_r != 0.0f) brake_until = now_ms + BRAKE_MS;
            diag_report(wres);
        }

        if (tl != 0 || tr != 0) brake_pending = false;                      // a new move cancels a pending brake
        if (brake_pending && fabsf(cur_l) <= BRAKE_BELOW_PWM && fabsf(cur_r) <= BRAKE_BELOW_PWM)
        {
            brake_until = now_ms + BRAKE_MS;                                // slowed down enough: now brake briefly
            brake_pending = false;
        }

        // tell the gyro code whether the wheels are powered: the heading is only frozen while they are NOT (see imu_process)
        motors_running = tl != 0 || tr != 0 || cur_l != 0.0f || cur_r != 0.0f || (int32_t)(brake_until - now_ms) > 0;

        if ((int32_t)(brake_until - now_ms) > 0)
        {
            cur_l = 0.0f; cur_r = 0.0f;
            brake_side(SIDE_L); brake_side(SIDE_R);
            vTaskDelay(pdMS_TO_TICKS(MOTOR_TASK_PERIOD_MS));
            continue;
        }

        cur_l = motor_ramp(cur_l, (float)tl, dt);
        cur_r = motor_ramp(cur_r, (float)tr, dt);
        bool swap = (SWAP_SIDES != 0) != steer_swap;
        int out_l = (int)lroundf(swap ? cur_r : cur_l);
        int out_r = (int)lroundf(swap ? cur_l : cur_r);
        drive_side(SIDE_L, out_l, 3);
        drive_side(SIDE_R, out_r, 3);
        vTaskDelay(pdMS_TO_TICKS(MOTOR_TASK_PERIOD_MS));
    }
}

// Sets all motor pins to a safe "off" state and starts the motor task. The SPEED pins first (they decide whether a
// motor can run at all), then the direction pins.
static void motors_init()
{
    const int8_t en_pins[4] = { FRONT_L_EN, FRONT_R_EN, REAR_L_EN, REAR_R_EN };
    for (int i = 0; i < 4; i++)
    {
        if (en_pins[i] < 0) continue;
        pinMode(en_pins[i], OUTPUT);
        digitalWrite(en_pins[i], LOW);
        if (!ledcAttach(en_pins[i], MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS))
            Serial.printf("MOTORS: could not set up PWM on GPIO %d\n", en_pins[i]);
        ledcWrite(en_pins[i], 0);
    }
    const int8_t dirs[6] = { LEFT_IN1, LEFT_IN2, RIGHT_IN1, RIGHT_IN2, LEFT_IN1_ALT, LEFT_IN2_ALT };
    for (int i = 0; i < 6; i++)
    {
        if (dirs[i] < 0) continue;
        pinMode(dirs[i], OUTPUT);
        digitalWrite(dirs[i], LOW);
    }
    Serial.printf("MOTORS: left IN1/IN2 = GPIO %d/%d (also %d/%d), left speed GPIO %d | right IN3/IN4 = GPIO %d/%d, "
                  "right speed GPIO %d\n", LEFT_IN1, LEFT_IN2, LEFT_IN1_ALT, LEFT_IN2_ALT, FRONT_L_EN,
                  RIGHT_IN1, RIGHT_IN2, FRONT_R_EN);

    xTaskCreatePinnedToCore(motor_task, "motor", 3072, NULL, 2, NULL, 0);   // smooth wheel ramp, independent of the ranging loop
}

// (Formerly: received drive commands from the PC over Wi-Fi. The navigation now runs on this board.)
static void poll_drive_commands()
{
    // drive commands now come straight from the on-board navigation (rover_apply_command below)
}

// One drive command from the server.
// The on-board navigation (rover_core.cpp, 10 times a second) sets what the motor loop does:
//   mode 0 = stop, 1 = turn on the spot to the gyro yaw, 2 = drive holding the gyro yaw at 'speed' (negative = backwards);
//   turnRate = turning speed in deg/s (a rover setting). Same as the {"m","y","v","r"} message from the PC before.
void rover_apply_command(int m, float y, int v, int r)
{
    if (serial_test_until_ms != 0) return;          // a Serial Monitor test is running: it has the motors meanwhile
    if (v < -255) v = -255;
    if (v > 255) v = 255;
    if (r >= 15 && r <= 120) g_turn_rate_max = (float)r;
    cmd_yaw_deg = wrap180(y);
    cmd_speed = v;
    cmd_mode = (m == 1) ? CMD_TURN : (m == 2) ? CMD_DRIVE : CMD_STOP;
    last_drive_cmd_ms = millis();
}

// the gyro heading for the navigation (false while the MPU-6050 is not giving a heading)
bool rover_gyro(float *yawDeg, float *rateDps)
{
    if (!imu_ready) return false;
    *yawDeg = imu_yaw_deg;
    *rateDps = imu_rate_dps;
    return true;
}

// health counters for the page: gyro reconnections, replaced readings, wiring self-check findings
// how long ago A0's timing beacon was last heard (ms; very large = never)
uint32_t rover_beacon_age_ms()
{
    return last_beacon_ms ? millis() - last_beacon_ms : 0xFFFFFFFFUL;
}

// power the last turn needed to break loose (0 = no turn yet): high values mean a low battery or a sticky floor
int rover_turn_power()
{
    return g_turn_breakaway_pwm;
}

void rover_health(unsigned *recoveries, unsigned *spikes, unsigned *diagCode, unsigned *diagCount)
{
    *recoveries = imu_recoveries;
    *spikes = imu_spikes;
    *diagCode = diag_code;
    *diagCount = diag_count;
}

// Safety timer: if the server has not sent a command for DRIVE_CMD_TIMEOUT_MS, stop the rover.
static void motors_watchdog()
{
    if (millis() - last_drive_cmd_ms > DRIVE_CMD_TIMEOUT_MS)
    {
        motor_target_l = 0;     // the motor task cuts the motors itself; this just keeps the targets in step
        motor_target_r = 0;
        cmd_mode = CMD_STOP;
    }
}

// ===================================================================================
// SERIAL TEST COMMANDS (Serial Monitor, 115200 baud, line ending "Newline"). Work with or without the server.
//   t90    turn 90 deg LEFT on the spot (t-90 = right, t180, t45 ...) - prints the final heading error
//   g3     drive straight for 3 seconds holding the current heading (check it does not curve)
//   c      start gyro scale calibration (sets the turn counter to 0)
//   p      print the turn counter and the YAW_SCALE value to use
//   y      print the current yaw
//   q      SQUARE TEST (on the floor): 4 turns of 90 deg LEFT back to the start heading, then 4 to the RIGHT. Every turn
//          goes to an ABSOLUTE heading (start + 90, +180, ...), so small errors do not add up as they do with repeated
//          "t90". Prints the error at every corner and at the end. Put a tape mark along the rover's side first.
//   w      WHEEL TEST (lift the rover so no wheel touches the ground!): each wheel turns FORWARD on its own for 1.5 s,
//          in this order: front-left, front-right, rear-left, rear-right. See "CHECK THE WIRING" at the top.
//   s      stop
// GYRO SCALE CALIBRATION: put a tape mark on the floor along the rover's side. Type c. Turn the rover BY HAND exactly
// 5 full turns counter-clockwise (left) back onto the mark. Type p and copy the YAW_SCALE it suggests into the sketch.
// ===================================================================================
static char     ser_buf[24];
static uint8_t  ser_len = 0;

// ---- "q" square test: state
static int8_t   sq_step = -1;                 // -1 = not running, 0..7 = which corner
static float    sq_start = 0.0f;              // gyro yaw at the start of the test
static uint32_t sq_step_at = 0, sq_good_since = 0;
static float    sq_worst = 0.0f;
static const int16_t SQ_ANGLES[8] = { 90, 180, 270, 360, -90, -180, -270, -360 };

static void square_corner()                   // start turning to the next corner
{
    cmd_yaw_deg = wrap180(sq_start + (float)SQ_ANGLES[sq_step]);
    cmd_mode = CMD_TURN;
    last_drive_cmd_ms = millis();
    serial_test_until_ms = millis() + 60000;  // the server is ignored while the test runs
    sq_step_at = millis();
    sq_good_since = 0;
}

// Runs one typed test command (see the list above), e.g. "t90" turns the rover 90 degrees left.
static void serial_handle_line(const char *line)
{
    char c = line[0];
    if (c == 't' || c == 'T')
    {
        if (!imu_ready) { Serial.println("TEST: gyro not ready"); return; }
        float d = atof(line + 1);
        if (d == 0.0f) d = 90.0f;
        cmd_yaw_deg = wrap180(imu_yaw_deg + d);
        cmd_mode = CMD_TURN;
        last_drive_cmd_ms = millis();
        serial_test_until_ms = millis() + 3000 + (uint32_t)(fabsf(d) * 25.0f);
        Serial.printf("TEST turn %+.1f deg: from yaw %.1f to %.1f\n", d, imu_yaw_deg, cmd_yaw_deg);
    }
    else if (c == 'g' || c == 'G')
    {
        if (!imu_ready) { Serial.println("TEST: gyro not ready"); return; }
        float sec = atof(line + 1);
        if (sec <= 0.0f) sec = 2.0f;
        if (sec > 10.0f) sec = 10.0f;
        cmd_yaw_deg = imu_yaw_deg;
        cmd_speed = TEST_DRIVE_PWM;
        cmd_mode = CMD_DRIVE;
        last_drive_cmd_ms = millis();
        serial_test_until_ms = millis() + (uint32_t)(sec * 1000.0f);
        Serial.printf("TEST straight %.1f s holding yaw %.1f\n", sec, cmd_yaw_deg);
    }
    else if (c == 'c' || c == 'C')
    {
        imu_yaw_total_deg = 0.0f;
        Serial.println("CAL: counter = 0. Turn the rover BY HAND exactly 5 full turns LEFT (counter-clockwise), back onto your mark, then type p");
    }
    else if (c == 'p' || c == 'P')
    {
        float tot = imu_yaw_total_deg;
        long n = lroundf(tot / 360.0f);
        Serial.printf("CAL: turned %.1f deg according to the gyro", tot);
        if (n != 0 && fabsf(tot) > 300.0f)
            Serial.printf(" = %ld full turns. Set  #define YAW_SCALE %.4ff  (current %.4f)\n", n, YAW_SCALE * (360.0f * n) / tot, YAW_SCALE);
        else
            Serial.println(" (turn at least one full turn before typing p)");
    }
    else if (c == 'y' || c == 'Y')
    {
        Serial.printf("yaw %.2f deg  rate %.2f deg/s  total %.1f deg  bias %.3f deg/s  corrupted readings removed %u  "
                      "reconnects %u\n", imu_yaw_deg, imu_rate_dps, imu_yaw_total_deg, gyro_bias_dps,
                      (unsigned)imu_spikes, (unsigned)imu_recoveries);
    }
    else if (c == 'q' || c == 'Q')
    {
        if (!imu_ready) { Serial.println("TEST: gyro not ready"); return; }
        sq_start = imu_yaw_deg;
        sq_worst = 0.0f;
        sq_step = 0;
        Serial.println("SQUARE TEST: 4 x 90 deg LEFT back to the start, then 4 x 90 deg RIGHT. (s = stop)");
        square_corner();
    }
    else if (c == 'w' || c == 'W')
    {
        wiretest_start_ms = millis();
        cmd_mode = CMD_WIRETEST;
        last_drive_cmd_ms = millis();
        serial_test_until_ms = millis() + 4 * WIRETEST_STEP_MS + 300;
        Serial.println("WHEEL TEST (wheels must be OFF the ground): each wheel should turn FORWARD, one after the other.");
    }
    else if (c == 's' || c == 'S' || c == 'x' || c == 'X')
    {
        sq_step = -1;
        serial_test_until_ms = 0;
        cmd_mode = CMD_STOP;
        Serial.println("stop");
    }
}

// Reads what you type in the Serial Monitor, and ends a running test when its time is up.
static void serial_commands()
{
    if (diag_print)
    {
        diag_print = false;
        uint8_t d = diag_code;
        if (d == 1 && WIRING_AUTOSWAP)
            Serial.printf("WIRING CHECK: the rover turned the WRONG WAY -> left/right swapped automatically (now %s). "
                          "To make it permanent: SWAP_SIDES %d in the sketch.\n", steer_swap ? "swapped" : "normal",
                          (SWAP_SIDES != 0) != steer_swap ? 1 : 0);
        else if (d == 1)
            Serial.println("WIRING CHECK: told to turn on the spot, the rover turned the WRONG WAY -> motors stopped. "
                           "Check with RoverWiringTest (f, then l): left/right swapped -> SWAP_SIDES 1.");
        else if (d == 2)
            Serial.println("WIRING CHECK: told to turn on the spot, the rover did NOT rotate -> motors stopped. One side runs "
                           "backwards (it drives straight instead of turning: test with \"w\"), a wheel is blocked, or TURN_MIN_PWM is too low.");
        else if (d == 3)
            Serial.println("WIRING CHECK: driving straight, the heading ran off by more than 60 deg -> motors stopped. "
                           "One side runs backwards: test with \"w\".");
    }
    static int8_t wt_shown = -1;
    if (cmd_mode == CMD_WIRETEST && wiretest_step != wt_shown)
    {
        wt_shown = wiretest_step;
        static const char *const names[4] = {
            "LEFT side   (front + rear driver OUT1/OUT2, speed pin GPIO 25)",
            "RIGHT side  (front + rear driver OUT3/OUT4, speed pin GPIO 26)",
            "rear-LEFT   (only with separate rear speed pins)",
            "rear-RIGHT  (only with separate rear speed pins)" };
        if (wt_shown >= 0 && wt_shown < 4)
        {
            Serial.print("  now: ");
            Serial.println(names[wt_shown]);
            if ((wt_shown >= 2) && ((wt_shown == 2 ? REAR_L_EN : REAR_R_EN) < 0))
                Serial.println("       (speed pins shared by both drivers: nothing moves in this step - both wheels of each side ran together above)");
        }
    }
    if (sq_step >= 0)
    {
        // a corner is reached when the heading is within the turn tolerance and the rover has stopped for 0.6 s
        float e = wrap180(cmd_yaw_deg - imu_yaw_deg);
        if (fabsf(imu_rate_dps) < 3.0f && fabsf(e) <= TURN_TOL_DEG + TURN_REARM_DEG) { if (!sq_good_since) sq_good_since = millis(); }
        else sq_good_since = 0;
        bool timeout = millis() - sq_step_at > 6000;
        if ((sq_good_since && millis() - sq_good_since > 600) || timeout)
        {
            if (fabsf(e) > sq_worst) sq_worst = fabsf(e);
            Serial.printf("  corner %d: %+4d deg from the start -> error %+.1f deg%s\n", sq_step + 1, SQ_ANGLES[sq_step], -e,
                          timeout ? "  (TIMEOUT: did not settle - raise TURN_MIN_PWM?)" : "");
            sq_step++;
            if (sq_step < 8) square_corner();
            else
            {
                sq_step = -1;
                serial_test_until_ms = 0;
                cmd_mode = CMD_STOP;
                Serial.printf("SQUARE TEST done: back at the start heading, gyro error %+.1f deg, worst corner %.1f deg. "
                              "Learned coasting time %.3f s.\n", wrap180(imu_yaw_deg - sq_start), sq_worst, turn_coast_learned);
                Serial.println("  Now LOOK at the rover against your tape mark. Gyro error small but the rover visibly points "
                               "elsewhere -> the gyro scale is off: calibrate YAW_SCALE (commands c and p). Shifted sideways "
                               "a few cm -> normal for a 4WD pivot (the UWB position takes care of it).");
            }
        }
    }
    if (serial_test_until_ms != 0)
    {
        if ((int32_t)(millis() - serial_test_until_ms) >= 0)
        {
            serial_test_until_ms = 0;
            uint8_t was = cmd_mode;
            cmd_mode = CMD_STOP;
            wt_shown = -1;
            if (was == CMD_WIRETEST)
                Serial.println("WHEEL TEST done. Any wheel that turned backwards: swap its two motor wires at its driver.");
            else if (was == CMD_TURN)
                Serial.printf("TEST done: yaw %.1f, wanted %.1f -> error %+.1f deg (learned coasting time %.3f s)\n",
                              imu_yaw_deg, cmd_yaw_deg, wrap180(imu_yaw_deg - cmd_yaw_deg), turn_coast_learned);
            else
                Serial.printf("TEST done: yaw %.1f (held %.1f) -> error %+.1f deg\n", imu_yaw_deg, cmd_yaw_deg, wrap180(cmd_yaw_deg - imu_yaw_deg));
        }
        else
        {
            last_drive_cmd_ms = millis();            // keep the safety watchdog happy while the test runs
        }
    }
    while (Serial.available())
    {
        char ch = (char)Serial.read();
        if (ch == '\r') continue;
        if (ch != '\n')
        {
            if (ser_len < sizeof(ser_buf) - 1) ser_buf[ser_len++] = ch;
            continue;
        }
        ser_buf[ser_len] = '\0';
        ser_len = 0;
        if (ser_buf[0] != '\0') serial_handle_line(ser_buf);
    }
}


// ===================================================================================
// MPU-6050: yaw from the gyro (IMU_CORE_BEGIN)
// Runs on its own task on CPU core 0 so the time-critical UWB ranging on core 1 is never delayed
// by I2C reads, and the gyro is sampled at a steady ~200 Hz even while ranging blocks the main loop.
// ===================================================================================

#define MPU_REG_SMPLRT_DIV   0x19
#define MPU_REG_CONFIG       0x1A
#define MPU_REG_GYRO_CONFIG  0x1B
#define MPU_REG_ACCEL_CONFIG 0x1C
#define MPU_REG_ACCEL_XOUT_H 0x3B
#define MPU_REG_PWR_MGMT_1   0x6B
#define MPU_REG_WHO_AM_I     0x75

// Small helpers to talk to the gyro chip over I2C: write one register / read several registers.
static bool mpu_write(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

static bool mpu_read(uint8_t reg, uint8_t *buf, uint8_t len)
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)MPU_ADDR, (int)len) != len) return false;
    for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
    return true;
}

// ---- ATTITUDE FILTER (Mahony): the rover's full 3D orientation from the gyro, kept level by gravity. The heading is
// then measured about the TRUE vertical even while the rover is tilted, lifted, carried or pitching on its bogies.
static float aq0 = 1.0f, aq1 = 0.0f, aq2 = 0.0f, aq3 = 0.0f;   // orientation, sensor -> world (world Z = up)
static float ahrs_h[3] = {1.0f, 0.0f, 0.0f};                   // a sensor direction that was horizontal at start-up
static float ahrs_heading0 = 0.0f;                             // its world heading at start-up (yaw starts at 0)
#define AHRS_KP 1.0f                                           // how strongly gravity corrects the tilt (1/s)

static void ahrs_to_world(const float v[3], float w[3])
{
    float q0 = aq0, q1 = aq1, q2 = aq2, q3 = aq3;
    w[0] = (1 - 2 * (q2 * q2 + q3 * q3)) * v[0] + 2 * (q1 * q2 - q0 * q3) * v[1] + 2 * (q1 * q3 + q0 * q2) * v[2];
    w[1] = 2 * (q1 * q2 + q0 * q3) * v[0] + (1 - 2 * (q1 * q1 + q3 * q3)) * v[1] + 2 * (q2 * q3 - q0 * q1) * v[2];
    w[2] = 2 * (q1 * q3 - q0 * q2) * v[0] + 2 * (q2 * q3 + q0 * q1) * v[1] + (1 - 2 * (q1 * q1 + q2 * q2)) * v[2];
}

/** Start: rotate so the measured UP (sensor frame, unit vector) becomes world Z; choose the horizontal reference. */
static void ahrs_init(const float up[3])
{
    float c = up[2];
    float ax = up[1], ay = -up[0];                              // rotation axis = up x Z
    float n = sqrtf(ax * ax + ay * ay);
    if (n < 1e-6f) { if (c > 0) { aq0 = 1; aq1 = aq2 = aq3 = 0; } else { aq0 = 0; aq1 = 1; aq2 = aq3 = 0; } }
    else
    {
        float ang = acosf(fmaxf(-1.0f, fminf(1.0f, c)));
        float sn = sinf(ang / 2) / n;
        aq0 = cosf(ang / 2); aq1 = ax * sn; aq2 = ay * sn; aq3 = 0;
    }
    float d = up[0];                                            // sensor X made horizontal (or Y if X is near vertical)
    if (fabsf(d) > 0.9f) { d = up[1]; ahrs_h[0] = -d * up[0]; ahrs_h[1] = 1 - d * up[1]; ahrs_h[2] = -d * up[2]; }
    else                 { ahrs_h[0] = 1 - d * up[0]; ahrs_h[1] = -d * up[1]; ahrs_h[2] = -d * up[2]; }
    n = sqrtf(ahrs_h[0] * ahrs_h[0] + ahrs_h[1] * ahrs_h[1] + ahrs_h[2] * ahrs_h[2]);
    for (int i = 0; i < 3; i++) ahrs_h[i] /= n;
    float w[3];
    ahrs_to_world(ahrs_h, w);
    ahrs_heading0 = atan2f(w[1], w[0]);
}

/** One step. g = gyro in rad/s (offset removed), acc = accelerometer, dt in s; use_accel = acceleration is ~1 g. */
static void ahrs_update(float gx, float gy, float gz, float ax, float ay, float az, float dt, bool use_accel)
{
    float an = sqrtf(ax * ax + ay * ay + az * az);
    if (use_accel && an > 1e-6f)
    {
        ax /= an; ay /= an; az /= an;
        float vx = 2 * (aq1 * aq3 - aq0 * aq2), vy = 2 * (aq0 * aq1 + aq2 * aq3), vz = aq0 * aq0 - aq1 * aq1 - aq2 * aq2 + aq3 * aq3;
        float ex = ay * vz - az * vy, ey = az * vx - ax * vz, ez = ax * vy - ay * vx;
        gx += AHRS_KP * ex; gy += AHRS_KP * ey; gz += AHRS_KP * ez;
    }
    float q0 = aq0, q1 = aq1, q2 = aq2, q3 = aq3, h = 0.5f * dt;
    aq0 += (-q1 * gx - q2 * gy - q3 * gz) * h;
    aq1 += ( q0 * gx + q2 * gz - q3 * gy) * h;
    aq2 += ( q0 * gy - q1 * gz + q3 * gx) * h;
    aq3 += ( q0 * gz + q1 * gy - q2 * gx) * h;
    float n = sqrtf(aq0 * aq0 + aq1 * aq1 + aq2 * aq2 + aq3 * aq3);
    aq0 /= n; aq1 /= n; aq2 /= n; aq3 /= n;
}

static float ahrs_heading_rad()
{
    float w[3];
    ahrs_to_world(ahrs_h, w);
    float a = atan2f(w[1], w[0]) - ahrs_heading0;
    while (a > (float)M_PI) a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
    return a;
}

/**
 * One gyro/accel sample -> heading and turn rate. Uses the attitude filter, so the heading is right
 * however the MPU-6050 is mounted and however the rover is tilted (bogies, slopes, lifted by hand).
 */
// (the heading calculation, step by step: remove the gyro offset -> if the rover stands still, freeze the heading so it
//  does not creep -> update the 3D orientation -> read off the turn rate and heading around the vertical)
static void imu_process(const float g[3], const float acc[3], float dt)
{
    const float D2R_F = 0.0174532925f;
    float w[3] = { (g[0] - imu_bias_v[0]) * YAW_SCALE, (g[1] - imu_bias_v[1]) * YAW_SCALE, (g[2] - imu_bias_v[2]) * YAW_SCALE };
    float amag = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    float wmag = sqrtf(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);

    // standing still: re-learn the gyro offset slowly, and do not let the heading creep.
    // Never while the motors are running: a rover driving straight on a smooth floor also shows ~1 g and a small turn rate,
    // and freezing the heading then would hide a slow curve (up to STILL_GYRO_DPS = 1.5 deg/s, i.e. 15 deg in 10 s) from
    // the heading-hold and from the server.
    bool still = !motors_running && wmag < STILL_GYRO_DPS && fabsf(amag - 1.0f) < STILL_ACCEL_TOL_G;
    if (still) { if (still_count < 65535) still_count = still_count + 1; }
    else still_count = 0;
    bool frozen = still_count >= STILL_SAMPLES;
    if (frozen)
    {
        for (int i = 0; i < 3; i++) imu_bias_v[i] += 0.002f * (g[i] - imu_bias_v[i]);
        gyro_bias_dps = imu_bias_v[0] * imu_up[0] + imu_bias_v[1] * imu_up[1] + imu_bias_v[2] * imu_up[2];
    }

    float wr[3] = { frozen ? 0.0f : w[0] * D2R_F, frozen ? 0.0f : w[1] * D2R_F, frozen ? 0.0f : w[2] * D2R_F };
    bool tilt_fix = fabsf(amag - 1.0f) < TILT_FIX_MAX_G && wmag < TILT_FIX_MAX_DPS;
    ahrs_update(wr[0], wr[1], wr[2], acc[0], acc[1], acc[2], dt, tilt_fix);

    float ww[3];
    ahrs_to_world(wr, ww);                                     // turn rate about the TRUE vertical
    float rate = ww[2] / D2R_F * YAW_SIGN;
    if (fabsf(rate) < GYRO_DEADBAND_DPS) rate = 0.0f;
    imu_yaw_total_deg = imu_yaw_total_deg + rate * dt;
    imu_yaw_deg = ahrs_heading_rad() / D2R_F * YAW_SIGN;
    imu_rate_dps = rate;
}

static uint8_t  imu_last_raw[14];
static uint16_t imu_frozen_count = 0;
static float    imu_hist_g[2][3], imu_hist_a[2][3];   // the two previous readings, for the median filter
static bool     imu_prev_valid = false;
static float    imu_gate_last[3], imu_gate_pend[3];   // jump gate: last accepted gyro reading / last replaced one (deg/s)
static uint8_t  imu_gate_rej[3];                      // jump gate: how many readings in a row were replaced
static bool imu_read_sample(float g[3], float acc[3])
{
    uint8_t b[14];
    if (!mpu_read(MPU_REG_ACCEL_XOUT_H, b, 14)) { imu_prev_valid = false; return false; }
    if (memcmp(b, imu_last_raw, 14) == 0)
    {
        if (++imu_frozen_count >= IMU_FROZEN_LIMIT) return false;    // real sensor data is never this still
    }
    else
    {
        imu_frozen_count = 0;
        memcpy(imu_last_raw, b, 14);
    }
    acc[0] = (int16_t)((b[0] << 8) | b[1]) / ACCEL_LSB_PER_G;
    acc[1] = (int16_t)((b[2] << 8) | b[3]) / ACCEL_LSB_PER_G;
    acc[2] = (int16_t)((b[4] << 8) | b[5]) / ACCEL_LSB_PER_G;
    // b[6], b[7] = temperature (unused)
    g[0] = (int16_t)((b[8]  << 8) | b[9])  / GYRO_LSB_PER_DPS;
    g[1] = (int16_t)((b[10] << 8) | b[11]) / GYRO_LSB_PER_DPS;
    g[2] = (int16_t)((b[12] << 8) | b[13]) / GYRO_LSB_PER_DPS;
    float amag = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    if (amag < 0.5f || amag > 2.0f) return false;   // not ~1 g: sensor asleep after a reset, or garbage

    // MEDIAN OF THE LAST 3 READINGS (each axis separately). Motor noise can corrupt an I2C read without any error being
    // reported; a single corrupted gyro reading would make the heading jump by up to several degrees (and the rover then
    // "corrects" for a turn that never happened). The median of 3 removes any single bad reading completely, whatever
    // its size, and costs only 5 ms of delay. (Tested on a PC with the real code: with 3 % of readings corrupted the
    // heading error stayed ~0.1 deg, against ~6 deg without the filter.)
    for (int i = 0; i < 3; i++)
    {
        int16_t raw_g = (int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]);
        if ((raw_g == 32767 || raw_g == -32768) && imu_prev_valid) g[i] = imu_hist_g[1][i];   // saturated: never real
    }
    if (!imu_prev_valid)                                 // first reading (or first after a lost connection)
    {
        for (int k = 0; k < 2; k++) for (int i = 0; i < 3; i++) { imu_hist_g[k][i] = g[i]; imu_hist_a[k][i] = acc[i]; }
        for (int i = 0; i < 3; i++) { imu_gate_last[i] = g[i]; imu_gate_pend[i] = g[i]; imu_gate_rej[i] = 0; }
        imu_prev_valid = true;
    }
    // JUMP GATE (each gyro axis separately). The median of 3 below only removes ONE bad reading; motor noise often corrupts
    // two or three in a row (a burst), and then the median lets a wrong value through: a 3 % burst rate gave 2 - 10 deg of
    // heading error in the PC test. So first: a reading that jumps by more than IMU_BAD_READ_DPS from the last accepted one
    // is replaced by that one. If the NEXT reading agrees with the jumped one, the change was real (a knock, a hard stop):
    // it is believed from then on, at the cost of one 5 ms sample. At most IMU_JUMP_HOLD readings in a row are replaced.
    for (int i = 0; i < 3; i++)
    {
        if (fabsf(g[i] - imu_gate_last[i]) <= IMU_BAD_READ_DPS)
        {
            if (imu_gate_rej[i] > 0) imu_spikes = imu_spikes + imu_gate_rej[i];   // the replaced readings were corrupted ones
            imu_gate_last[i] = g[i]; imu_gate_rej[i] = 0;
        }
        else if (imu_gate_rej[i] > 0 && fabsf(g[i] - imu_gate_pend[i]) <= IMU_BAD_READ_DPS)
        {
            imu_gate_last[i] = g[i]; imu_gate_rej[i] = 0;                         // two in a row agree: a real fast change
        }
        else if (imu_gate_rej[i] < IMU_JUMP_HOLD)
        {
            imu_gate_pend[i] = g[i]; imu_gate_rej[i]++;
            g[i] = imu_gate_last[i];                                              // corrupted: use the last good value
        }
        else { imu_gate_last[i] = g[i]; imu_gate_rej[i] = 0; }                    // held long enough: believe it
    }
    // MEDIAN OF 3 on the gated values: also removes what the gate lets through (a lone spike smaller than the gate), and
    // the same for the accelerometer. (Alone, the median removes only ONE bad reading in a row - hence the gate above.)
    for (int i = 0; i < 3; i++)
    {
        float g0 = imu_hist_g[0][i], g1 = imu_hist_g[1][i], g2 = g[i];
        float a0 = imu_hist_a[0][i], a1 = imu_hist_a[1][i], a2 = acc[i];
        imu_hist_g[0][i] = g1; imu_hist_g[1][i] = g2;
        imu_hist_a[0][i] = a1; imu_hist_a[1][i] = a2;
        g[i]   = fmaxf(fminf(g0, g1), fminf(fmaxf(g0, g1), g2));
        acc[i] = fmaxf(fminf(a0, a1), fminf(fmaxf(a0, a1), a2));
    }
    return true;
}

/**
 * Free a stuck I2C bus. If the ESP32 or the MPU-6050 is interrupted in the middle of a transfer (power dip, motor
 * noise, a loose wire), the MPU-6050 can keep holding the data line LOW for ever - it is NOT reset when the ESP32
 * restarts. Clocking SCL up to 9 times and sending a STOP releases it. Then the I2C driver is started again.
 */
static void i2c_bus_recover()
{
    Wire.end();
    pinMode(MPU_SDA_PIN, INPUT_PULLUP);
    pinMode(MPU_SCL_PIN, OUTPUT_OPEN_DRAIN);
    digitalWrite(MPU_SCL_PIN, HIGH);
    delayMicroseconds(10);
    for (int i = 0; i < 9 && digitalRead(MPU_SDA_PIN) == LOW; i++)
    {
        digitalWrite(MPU_SCL_PIN, LOW);  delayMicroseconds(10);
        digitalWrite(MPU_SCL_PIN, HIGH); delayMicroseconds(10);
    }
    pinMode(MPU_SDA_PIN, OUTPUT_OPEN_DRAIN);             // STOP: SDA goes LOW -> HIGH while SCL is HIGH
    digitalWrite(MPU_SDA_PIN, LOW);  delayMicroseconds(10);
    digitalWrite(MPU_SCL_PIN, HIGH); delayMicroseconds(10);
    digitalWrite(MPU_SDA_PIN, HIGH); delayMicroseconds(10);
    pinMode(MPU_SDA_PIN, INPUT_PULLUP);
    pinMode(MPU_SCL_PIN, INPUT_PULLUP);

    Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN);
    Wire.setClock(MPU_I2C_HZ);
    Wire.setTimeOut(10);                                 // a dead bus must not block the IMU task for long
}

/** Check that the MPU-6050 answers and set it up (wake, 200 Hz, filter, ranges). Keeps the heading and offset. */
static bool mpu_configure()
{
    uint8_t id = 0;
    if (!mpu_read(MPU_REG_WHO_AM_I, &id, 1) || (id != 0x68 && id != 0x70 && id != 0x72)) return false;
    bool ok = mpu_write(MPU_REG_PWR_MGMT_1, 0x01);       // wake up, use the gyro X oscillator as the clock
    delay(30);
    ok = ok && mpu_write(MPU_REG_SMPLRT_DIV, 4);         // 1 kHz / (1 + 4) = 200 Hz output rate
    ok = ok && mpu_write(MPU_REG_CONFIG, 3);             // low-pass filter about 42 Hz
    ok = ok && mpu_write(MPU_REG_GYRO_CONFIG, 0x10);     // +-1000 deg/s
    ok = ok && mpu_write(MPU_REG_ACCEL_CONFIG, 0x00);    // +-2 g
    delay(20);
    imu_frozen_count = 0;
    return ok;
}

/**
 * Measure, while the rover stands still: the gyro offset of all three axes and which way is UP (gravity).
 * Repeats if the rover was moved. Returns false on read errors.
 */
static bool imu_calibrate_bias()
{
    Serial.println("MPU6050: measuring gyro offset and the vertical - keep the rover still...");
    for (int attempt = 0; attempt < 3; attempt++)
    {
        double gs[3] = {0, 0, 0}, as[3] = {0, 0, 0}, gsq = 0.0;
        int n = 0;
        for (int i = 0; i < BIAS_CAL_SAMPLES; i++)
        {
            float g[3], acc[3];
            if (imu_read_sample(g, acc))
            {
                for (int k = 0; k < 3; k++) { gs[k] += g[k]; as[k] += acc[k]; }
                gsq += (double)g[0] * g[0] + (double)g[1] * g[1] + (double)g[2] * g[2];
                n++;
            }
            delay(MPU_SAMPLE_PERIOD_MS);
        }
        if (n < BIAS_CAL_SAMPLES / 2) { Serial.println("MPU6050: read errors during calibration."); return false; }
        double m2 = 0.0, an = 0.0;
        for (int k = 0; k < 3; k++) { imu_bias_v[k] = (float)(gs[k] / n); m2 += (gs[k] / n) * (gs[k] / n); an += (as[k] / n) * (as[k] / n); }
        an = sqrt(an);
        for (int k = 0; k < 3; k++) imu_up[k] = (float)((as[k] / n) / an);
        double var = gsq / n - m2;                    // total gyro variance (all axes)
        if (var < 3.0) break;                          // steady enough
        Serial.println("MPU6050: rover was moving - measuring again...");
    }
    gyro_bias_dps = imu_bias_v[0] * imu_up[0] + imu_bias_v[1] * imu_up[1] + imu_bias_v[2] * imu_up[2];
    ahrs_init(imu_up);                                   // attitude filter starts level, heading 0 = direction now
    float tilt = acosf(fminf(1.0f, fabsf(imu_up[2]))) * 57.29578f;
    Serial.printf("MPU6050: gyro offset %.3f deg/s. Mounting: chip Z axis is %.0f deg from vertical%s%s\n",
                  gyro_bias_dps, tilt, imu_up[2] < 0.0f ? ", UPSIDE DOWN" : "",
                  tilt > 10.0f || imu_up[2] < 0.0f ? " - compensated automatically (heading still correct)." : " (flat - good).");
    return true;
}

// The gyro task: runs on its own CPU core about 200 times a second, so the heading stays accurate even while the
// UWB ranging is busy. If the gyro stops answering, it is marked "lost" (the rover stops) and the task reconnects it.
static void imu_task(void *)
{
    uint32_t last_us = micros();
    uint8_t failures = 0;
    uint32_t next_search_ms = 0;
    for (;;)
    {
        // MPU-6050 was not found at power-on: keep looking (the rover cannot turn or drive without it anyway)
        if (imu_needs_cal)
        {
            if ((int32_t)(millis() - next_search_ms) >= 0)
            {
                next_search_ms = millis() + 1000;
                i2c_bus_recover();
                if (mpu_configure() && imu_calibrate_bias())
                {
                    imu_yaw_deg = 0.0f;              // the rover has not moved since power-on (it could not without a gyro)
                    imu_needs_cal = false;
                    failures = 0;
                    last_us = micros();
                    Serial.println("MPU6050: found. Heading 0 = the direction the rover faces now.");
                }
            }
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        float g[3], acc[3];
        if (imu_read_sample(g, acc))
        {
            uint32_t now_us = micros();
            float dt = (now_us - last_us) * 1e-6f;
            last_us = now_us;
            if (dt > 0.30f) dt = 0.30f;          // after a short gap (I2C glitch / reconnect) integrate the WHOLE gap with
                                                 // the current rate - a turn going on during it is not lost from the heading
            imu_process(g, acc, dt);
            failures = 0;
            imu_ready = true;
        }
        else if (++failures >= IMU_FAIL_LIMIT)
        {
            // Lost: stop using the heading at once (the motors stop: no turning/driving without a gyro), free the bus,
            // set the sensor up again. The heading and the gyro offset are KEPT - the rover stands still meanwhile.
            if (imu_ready) Serial.println("MPU6050: lost (I2C error or sensor reset) - recovering...");
            imu_ready = false;
            i2c_bus_recover();
            if (mpu_configure())
            {
                failures = 0;
                imu_recoveries = imu_recoveries + 1;
                last_us = micros();
                Serial.print("MPU6050: recovered (recovery #"); Serial.print(imu_recoveries); Serial.println(")");
            }
            else
            {
                failures = IMU_FAIL_LIMIT;           // try again shortly
                vTaskDelay(pdMS_TO_TICKS(100));
            }
        }
        vTaskDelay(pdMS_TO_TICKS(MPU_SAMPLE_PERIOD_MS));
    }
}

// Starts the gyro at power-on: find the chip, measure its offset while the rover stands still, start the gyro task.
static void imu_start()
{
    i2c_bus_recover();                       // also frees a bus left stuck before this restart (the MPU was not reset)

    bool found = false;
    for (int attempt = 0; attempt < 5 && !found; attempt++)
    {
        found = mpu_configure();
        if (!found) { delay(100); i2c_bus_recover(); }
    }
    if (found && imu_calibrate_bias())
    {
        Serial.println("MPU6050: ready. Heading 0 = direction now.");
        imu_yaw_deg = 0.0f;
    }
    else
    {
        Serial.println("MPU6050: NOT found (check VCC->3V3, GND, SDA->21, SCL->22). Will keep trying in the background.");
        imu_needs_cal = true;
    }
    xTaskCreatePinnedToCore(imu_task, "imu", 4096, NULL, 3, NULL, 0);   // core 0, ranging stays on core 1. Priority 3
                                                                        // (above the motor task): readings stay regular
}

static void imu_debug_print()
{
#if IMU_DEBUG_PRINT
    static uint32_t last_ms = 0;
    if (millis() - last_ms < 1000) return;
    last_ms = millis();
    if (!imu_ready) { Serial.println("IMU: not ready"); return; }
    Serial.print("IMU yaw="); Serial.print(imu_yaw_deg, 1);
    Serial.print(" deg  rate="); Serial.print(imu_rate_dps, 2);
    Serial.print(" deg/s  total="); Serial.print(imu_yaw_total_deg, 1);
    Serial.print(" deg  bias="); Serial.print(gyro_bias_dps, 3);
    Serial.print("  still="); Serial.println(still_count);
#endif
}
// IMU_CORE_END
