/*
  RoverWiringTest - simple motor + gyro wiring test for the 4WD rover (two L298N drivers).
  No Wi-Fi, no UWB, no server. Upload, open the Serial Monitor (115200 baud, line ending "Newline") and type a letter:

    f  all wheels FORWARD  (2 s)      -> the rover must move FORWARD
    b  all wheels BACKWARD (2 s)      -> the rover must move BACKWARD
    L  LEFT  side only, forward (2 s) -> both LEFT wheels turn forward, right wheels still
    R  RIGHT side only, forward (2 s) -> both RIGHT wheels turn forward, left wheels still
    l  pivot LEFT  (2 s, on the floor) -> the rover turns LEFT (counter-clockwise, seen from above)
    r  pivot RIGHT (2 s, on the floor) -> the rover turns RIGHT (clockwise)
    a  turn exactly 90 deg LEFT  using the gyro (on the floor; needs the MPU-6050)
    d  turn exactly 90 deg RIGHT using the gyro (on the floor; needs the MPU-6050)
    s  stop

  Do f, b, L, R with the wheels LIFTED off the ground first, then l and r on the floor.
  If an MPU-6050 is connected (SDA 21, SCL 22), every test also prints how far the rover really turned.
*/
#include <Wire.h>

// ---- pins: the same as in the main tag sketch (your original 6WD wiring) ----
#define LEFT_IN1    32    // IN1 of both drivers
#define LEFT_IN2    33    // IN2 of both drivers
#define LEFT_IN1_ALT 2    // the left direction is ALSO sent here (alternative pins): works whichever pair is wired
#define LEFT_IN2_ALT 15
#define RIGHT_IN1   14    // IN3 of both drivers
#define RIGHT_IN2   13    // IN4 of both drivers
#define FRONT_L_EN  25    // ENA of both drivers (left speed)
#define FRONT_R_EN  26    // ENB of both drivers (right speed)
#define REAR_L_EN   -1    // -1 = rear ENA shares GPIO 25
#define REAR_R_EN   -1    // -1 = rear ENB shares GPIO 26

#define TEST_PWM    126   // speed for the tests (0-255): 0.7 x the earlier 180
#define TEST_MS     2000  // how long each test runs
#define TURN90_PWM  126   // pivot speed for the 90 deg turns. If the rover only hums and does not turn, raise it (140, 150 ...)
#define COAST_S     0.10f // the rover keeps turning a little after the power is cut: cut it this many seconds early
#define TOL_DEG     1.5f  // a 90 deg turn is finished within this

// ---- MPU-6050 (optional) ----
#define MPU_ADDR    0x68
bool  mpu_ok = false;
float gz_bias = 0.0f;     // gyro offset, deg/s
float lsb_per_dps = 65.5f; // gyro scale (65.5 at +-500 deg/s; 131 if the range setting did not take)
float up_sign = 1.0f;     // -1 if the MPU-6050 is mounted upside down

void pwm(int pin, int duty) { if (pin >= 0) ledcWrite(pin, duty); }

void dw(int pin, int v) { if (pin >= 0) digitalWrite(pin, v); }

// one side: value -255..255 (+ = forward as wired: IN1 HIGH, IN2 LOW). in1b/in2b = copies of the same signal (-1 = none)
void side(int in1, int in2, int in1b, int in2b, int enF, int enR, int value)
{
  if (value == 0) { dw(in1, LOW); dw(in2, LOW); dw(in1b, LOW); dw(in2b, LOW); pwm(enF, 0); pwm(enR, 0); return; }
  dw(in1, value > 0 ? HIGH : LOW);  dw(in1b, value > 0 ? HIGH : LOW);
  dw(in2, value > 0 ? LOW : HIGH);  dw(in2b, value > 0 ? LOW : HIGH);
  pwm(enF, abs(value)); pwm(enR, abs(value));
}
void drive(int l, int r)
{
  side(LEFT_IN1, LEFT_IN2, LEFT_IN1_ALT, LEFT_IN2_ALT, FRONT_L_EN, REAR_L_EN, l);
  side(RIGHT_IN1, RIGHT_IN2, -1, -1, FRONT_R_EN, REAR_R_EN, r);
}

bool mpu_write(uint8_t reg, uint8_t val)
{
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool mpu_read16(uint8_t reg, int16_t &out)
{
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 2) != 2) return false;
  out = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}
float gyro_z_dps()                                   // + = counter-clockwise (left), seen from above
{
  int16_t raw;
  if (!mpu_read16(0x47, raw)) return 0.0f;
  return (raw / lsb_per_dps - gz_bias) * up_sign;
}

void setup()
{
  // speed pins first, at 0, so no motor can start
  int en[4] = { FRONT_L_EN, FRONT_R_EN, REAR_L_EN, REAR_R_EN };
  for (int i = 0; i < 4; i++) if (en[i] >= 0) { ledcAttach(en[i], 1000, 8); ledcWrite(en[i], 0); }
  int dir[6] = { LEFT_IN1, LEFT_IN2, RIGHT_IN1, RIGHT_IN2, LEFT_IN1_ALT, LEFT_IN2_ALT };
  for (int i = 0; i < 6; i++) if (dir[i] >= 0) { pinMode(dir[i], OUTPUT); digitalWrite(dir[i], LOW); }

  Serial.begin(115200);
  delay(500);
  Serial.println("\nRoverWiringTest");
  Serial.printf("Pins: left IN1/IN2 GPIO %d/%d (also %d/%d), left speed GPIO %d | right IN3/IN4 GPIO %d/%d, right speed GPIO %d\n",
                LEFT_IN1, LEFT_IN2, LEFT_IN1_ALT, LEFT_IN2_ALT, FRONT_L_EN, RIGHT_IN1, RIGHT_IN2, FRONT_R_EN);

  Wire.begin(21, 22);
  Wire.setClock(100000);
  mpu_ok = mpu_write(0x6B, 0x00) && mpu_write(0x1B, 0x08);   // wake up, gyro +-500 deg/s
  delay(100);
  if (mpu_ok)
  {
    // read the range setting back: if it did not take, the gyro is still at +-250 deg/s (131 per deg/s), and using
    // the wrong scale would show every angle doubled (e.g. 520 instead of 260)
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B);
    uint8_t cfg = 0xFF;
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom((int)MPU_ADDR, 1) == 1) cfg = Wire.read();
    lsb_per_dps = ((cfg >> 3) & 3) == 1 ? 65.5f : ((cfg >> 3) & 3) == 0 ? 131.0f : ((cfg >> 3) & 3) == 2 ? 32.8f : 16.4f;
    Serial.printf("Gyro range register 0x%02X -> %.1f per deg/s\n", cfg, lsb_per_dps);
    int16_t az;
    if (mpu_read16(0x3F, az) && az < 0) up_sign = -1.0f;    // chip upside down: turn directions flip
    Serial.println("MPU-6050 found - keep the rover still for 2 s (measuring gyro offset)...");
    float sum = 0; int n = 0;
    for (int i = 0; i < 400; i++) { int16_t g; if (mpu_read16(0x47, g)) { sum += g / lsb_per_dps; n++; } delay(5); }
    gz_bias = n ? sum / n : 0.0f;
    Serial.printf("Gyro ready%s.\n", up_sign < 0 ? " (chip is upside down - compensated)" : "");
  }
  else Serial.println("No MPU-6050 found - motor tests still work, turn angles will not be printed.");
  Serial.println("Commands: f b L R l r a d s   (f, b, L, R with wheels LIFTED; l, r, a, d on the floor)");
}

void run_test(const char *name, int l, int r, const char *expect)
{
  Serial.printf("\n%s for %d s ... %s\n", name, TEST_MS / 1000, expect);
  float yaw = 0;
  uint32_t t0 = millis(), last = micros();
  drive(l, r);
  while (millis() - t0 < TEST_MS)
  {
    if (Serial.available() && Serial.peek() == 's') break;
    uint32_t now = micros();
    if (mpu_ok) yaw += gyro_z_dps() * (now - last) * 1e-6f;
    last = now;
    delay(5);
  }
  drive(0, 0);
  if (mpu_ok)
  {
    Serial.printf("  gyro: rover turned %+.0f deg", yaw);
    if (yaw > 15) Serial.println("  = LEFT (counter-clockwise)");
    else if (yaw < -15) Serial.println("  = RIGHT (clockwise)");
    else Serial.println("  = hardly turned");
  }
}

// brake: both inputs HIGH with the speed pins on full stops the motors at once instead of letting them coast
void brake(int ms)
{
  dw(LEFT_IN1, HIGH); dw(LEFT_IN2, HIGH); dw(LEFT_IN1_ALT, HIGH); dw(LEFT_IN2_ALT, HIGH);
  dw(RIGHT_IN1, HIGH); dw(RIGHT_IN2, HIGH);
  pwm(FRONT_L_EN, 255); pwm(FRONT_R_EN, 255); pwm(REAR_L_EN, 255); pwm(REAR_R_EN, 255);
  delay(ms);
  drive(0, 0);
}

// turn 90 deg on the spot using the gyro. dir = +1 left (counter-clockwise), -1 right (clockwise)
void turn90(int dir)
{
  if (!mpu_ok) { Serial.println("\n90 deg turn needs the MPU-6050 (not found)."); return; }
  float want = 90.0f * dir;
  Serial.printf("\nTURN 90 deg %s at PWM %d ... the rover must turn %s\n", dir > 0 ? "LEFT" : "RIGHT", TURN90_PWM,
                dir > 0 ? "LEFT (counter-clockwise)" : "RIGHT (clockwise)");
  float yaw = 0, rate = 0;
  uint32_t t0 = millis(), last = micros(), moving_at = millis();
  bool stopped_early = false;
  drive(-dir * TURN90_PWM, dir * TURN90_PWM);
  for (;;)
  {
    if (Serial.available() && Serial.peek() == 's') { stopped_early = true; break; }
    uint32_t now = micros();
    rate = gyro_z_dps();
    yaw += rate * (now - last) * 1e-6f;
    last = now;
    if (fabsf(rate) > 10.0f) moving_at = millis();
    float remaining = (want - yaw) * dir;                       // degrees still to go
    if (remaining - fabsf(rate) * COAST_S <= TOL_DEG) break;    // cut the power: it coasts the rest of the way
    if (yaw * dir < -20.0f) { drive(0, 0); Serial.println("  STOPPED: the rover turned the WRONG WAY (left/right swapped: SWAP_SIDES)."); return; }
    if (millis() - moving_at > 1500) { drive(0, 0); Serial.printf("  STOPPED: the rover is not turning - raise TURN90_PWM (now %d).\n", TURN90_PWM); return; }
    if (millis() - t0 > 8000) { stopped_early = true; break; }
    delay(2);
  }
  brake(100);
  // keep measuring while it settles, so the printed angle is where it really ended
  uint32_t t1 = millis();
  last = micros();
  while (millis() - t1 < 600) { uint32_t now = micros(); yaw += gyro_z_dps() * (now - last) * 1e-6f; last = now; delay(2); }
  if (stopped_early) Serial.println("  (stopped before the end)");
  Serial.printf("  turned %+.1f deg (wanted %+.0f): error %+.1f deg\n", yaw, want, yaw - want);
  if (fabsf(yaw - want) > 5.0f)
    Serial.println(fabsf(yaw) > 90.0f ? "  overshoot: raise COAST_S a little (e.g. 0.15) or lower TURN90_PWM"
                                      : "  stopped short: lower COAST_S a little (e.g. 0.06)");
}

void loop()
{
  if (!Serial.available()) return;
  char c = Serial.read();
  switch (c)
  {
    case 'f': run_test("ALL FORWARD", TEST_PWM, TEST_PWM, "every wheel must turn FORWARD"); break;
    case 'b': run_test("ALL BACKWARD", -TEST_PWM, -TEST_PWM, "every wheel must turn BACKWARD"); break;
    case 'L': run_test("LEFT SIDE ONLY", TEST_PWM, 0, "both LEFT wheels forward, right wheels still"); break;
    case 'R': run_test("RIGHT SIDE ONLY", 0, TEST_PWM, "both RIGHT wheels forward, left wheels still"); break;
    case 'l': run_test("PIVOT LEFT", -TEST_PWM, TEST_PWM, "rover must turn LEFT (counter-clockwise)"); break;
    case 'r': run_test("PIVOT RIGHT", TEST_PWM, -TEST_PWM, "rover must turn RIGHT (clockwise)"); break;
    case 'a': turn90(+1); break;
    case 'd': turn90(-1); break;
    case 's': drive(0, 0); Serial.println("stop"); break;
    default: break;
  }
}
