/*
  Makerfabs DW3000 - 4-anchor peer-to-peer auto-calibration
  Layout: A0 = origin (0,0), A1 = on the +X axis, A2 and A3 both on the +Y side of the A0-A1 line (either order left /
  right - e.g. A0 -> A1 -> A2 -> A3 going round the room counter-clockwise). All 6 distances are fitted together.

  How it works
  1. Every anchor measures distance (SS-TWR) to every HIGHER-numbered anchor:
       A0->A1,A2,A3   A1->A2,A3   A2->A3
     Each pair is measured SAMPLES_PER_PAIR times and averaged.
  2. Every anchor broadcasts its measured row (FUNC_REPORT, distances in mm).
     Everybody listens, so each anchor learns the distances it did not measure itself.
  3. Once an anchor has the distances it needs, it computes its own X,Y.
  4. It keeps helping the others for CALIB_LINGER_MS, then switches to NORMAL (tag) mode.

  CALIBRATE AGAIN ON REQUEST (new)
  The server's "Auto-calibrate anchors" button (and every server start) sends A0 a small Wi-Fi message.
  A0 then forgets its old distances, gives the new run a new number and announces it to A1..A3 in the "start"
  message. An anchor that sees a new run number forgets its old results too, so ALL four anchors measure again.
  A0 keeps telling the server "I am calibrating" until it has the new positions, then sends them as before.
  Upload this sketch to ALL FOUR anchors (A1..A3 need it to understand the new run number).

  CHANGE ANCHOR_ID FOR EACH BOARD (0xA0, 0xA1, 0xA2, 0xA3)
*/
#include "dw3000.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

// ===================================================================================
// WI-FI ADDITION: anchor A0 sends the calibrated anchor positions to the server,
// so the web page shows the anchors automatically (no typing coordinates).
// Only A0 uses Wi-Fi; A1..A3 do not need it. Needs an ESP32 board.
// ===================================================================================
#ifndef ARDUINO_ARCH_ESP32
#error "Sending anchor positions over Wi-Fi needs an ESP32 board."
#endif
#include <WiFi.h>
#include <WiFiUdp.h>

// ---- EDIT THESE THREE (same as in the tag sketch) ----
// SERVER_IP was different from the tag's (192.168.0.107 here, 192.168.0.134 in the tag): A0 then reported to a computer
// that is not running the server, so the server never heard A0 and the page stayed on "Auto-calibration in Process".
// It is now the same as in the tag, AND A0 takes the server's address from the server's own announcement (broadcast
// every 2 s; the Serial Monitor prints "Server found at ..."), so a wrong value here can no longer break the calibration.
#define WIFI_SSID          "your-wifi"    
#define WIFI_PASS          "your-password"
#define SERVER_IP          "192.168.0.114"
// ------------------------------------------------------
#define SERVER_UDP_PORT    4210
#define ANCHOR_REPORT_MS   5000UL   // A0 repeats the layout this often (UDP can lose a packet)
#define ANCHOR_CMD_PORT    4212     // A0 listens here for the server's "calibrate again" order (same number as A0_CMD_PORT in the server)
#define CALIB_STATUS_MS    1500UL   // while A0 is calibrating it tells the server "I am calibrating" this often

#define ANCHOR_ID           0xA0

#define NET_PAN_ID          0xDECA
#define FUNC_POLL           0xE0
#define FUNC_RESPONSE       0xE1
#define FUNC_REPORT         0xE2
#define FUNC_CALIB_POLL     0xE4
#define FUNC_CALIB_RESP     0xE5
#define FUNC_BEACON         0xE3   // A0 -> tag: TDMA sync beacon
#define FUNC_START          0xE6   // A0 -> all: "calibration starts now" (byte [10] = the number of this calibration run)

#define AIDX                ((ANCHOR_ID) & 0x0F)
#define RESP_DLY            (2000 + AIDX * 5000)   // tag ranging reply delay (unchanged)
#define CALIB_RESP_DLY      1500   // uus: anchor reply delay. Shorter = less clock-drift error.
                                   // If the log shows "late replies" > 0, raise it to 2000.
#define CALIB_RX_TIMEOUT_UUS (CALIB_RESP_DLY + 2500)
#define MAX_ANCHORS         4
#define TDMA_FRAME_MS       167    // must equal the tag's TDMA_FRAME_MS
#define SLOT_DURATION_MS    50     // must equal the tag's SLOT_DURATION_MS

#define SAMPLES_PER_PAIR    200  // more samples + trimmed mean = less noise (was 16). Calibration now takes about 1-2 minutes.
static_assert(SAMPLES_PER_PAIR >= 4 && SAMPLES_PER_PAIR <= 255, "range_cnt is a uint8_t: keep SAMPLES_PER_PAIR between 4 and 255");
#define CALIB_LINGER_MS     30000UL
#define A0_START_DELAY_MS   5000UL    // A0 starts calibration this long after IT is powered on
#define REPORT_PERIOD_MS    300UL
#define MIN_VALID_M         0.05f
#define MAX_VALID_M         60.0f                  // report uses uint16 mm -> max 65 m

#define DISTANCE_MULT       (299792458.0 * 15.65e-12)

// The three stages of an anchor's life: waiting for A0's start signal, measuring distances, answering the tag.
enum Mode { WAITING, CALIBRATING, NORMAL };
Mode current_mode = WAITING;

float dist_matrix[MAX_ANCHORS][MAX_ANCHORS] = {0};
float samples[MAX_ANCHORS][SAMPLES_PER_PAIR];
float pair_spread[MAX_ANCHORS] = {0};
uint16_t st_sent[MAX_ANCHORS] = {0}, st_ok[MAX_ANCHORS] = {0};
uint16_t st_timeout[MAX_ANCHORS] = {0}, st_bad[MAX_ANCHORS] = {0};
uint16_t replies_sent[MAX_ANCHORS] = {0};   // as responder: replies sent to each initiator
uint16_t replies_late = 0;                  // as responder: reply could not be sent in time
uint8_t range_cnt[MAX_ANCHORS] = {0};
float my_x = 0.0, my_y = 0.0;
float ax[MAX_ANCHORS] = {0}, ay[MAX_ANCHORS] = {0};   // coordinates of ALL anchors
uint32_t boot_ms = 0;
uint32_t last_beacon_tx_ms = 0;
uint8_t beacon_seq = 0;
bool coords_done = false;      // true once this anchor has worked out all four positions
uint32_t done_ms = 0;
// Every calibration run has a number (1..255) chosen by A0. A new number means "forget the old results and measure again".
// A1..A3 start with 0 ("no run heard yet") and copy the number they hear from A0.
static uint8_t  run_id = 0;
static uint32_t last_cmd_nonce = 0;   // A0 only: number of the last "calibrate again" order from the server (a repeat is ignored)

const uint8_t PIN_RST = DW3000_PIN_RST;
const uint8_t PIN_IRQ = DW3000_PIN_IRQ;
const uint8_t PIN_SS  = DW3000_PIN_CS;

static dwt_config_t config = {
    5, DWT_PLEN_128, DWT_PAC8, 9, 9,
    1, DWT_BR_6M8, DWT_PHRMODE_STD, DWT_PHRRATE_STD,
    (129 + 8 - 8), DWT_STS_MODE_OFF, DWT_STS_LEN_64, DWT_PDOA_M0
};

// Per-board antenna-delay trim (in DW time ticks), index = anchor number A0..A3.
// Each tick changes that board's measured ranges by ~0.0047 m.
// Board whose ranges are too LONG by e meters  ->  trim = +e / 0.0047
// Board whose ranges are too SHORT by e meters ->  trim = -e / 0.0047
static const int16_t ANT_DLY_TRIM[MAX_ANCHORS] = { 0, 0, 0, 0 };

#define TX_ANT_DLY (16385 + ANT_DLY_TRIM[AIDX])
#define RX_ANT_DLY (16385 + ANT_DLY_TRIM[AIDX])

// ---- OPTIONAL one-time antenna-delay calibration helper ----
// 1) Place anchors, measure the 6 real distances with a tape (LOS, antenna to antenna), type them below.
// 2) Set REF_CALIB_ENABLE 1, upload, read the "Suggested ANT_DLY_TRIM" from the serial monitor.
// 3) Paste it into ANT_DLY_TRIM, set REF_CALIB_ENABLE back to 0, upload again.
#define REF_CALIB_ENABLE 0
#define TRUE_D01 0.000f
#define TRUE_D02 0.000f
#define TRUE_D03 0.000f
#define TRUE_D12 0.000f
#define TRUE_D13 0.000f
#define TRUE_D23 0.000f

// ---- Frames: [0-1]=FC [2]=seq [3-4]=PAN [5-6]=dest [7-8]=src [9]=func ----
static uint8_t tx_resp_msg[] = {
    0x41, 0x88, 0, 0, 0, 0, 0, 0, 0, FUNC_RESPONSE, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
};
static uint8_t tx_calib_poll_msg[] = {
    0x41, 0x88, 0, 0, 0, 0, 0, 0, 0, FUNC_CALIB_POLL, 0, 0, 0, 0, 0, 0, 0, 0
};
static uint8_t tx_calib_resp_msg[] = {
    0x41, 0x88, 0, 0, 0, 0, 0, 0, 0, FUNC_CALIB_RESP, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
};
// payload [10..17] = my distance row, 4 x uint16 mm (little endian), 0 = unknown
// [18] = calibration run number (new), then the 2 frame-check bytes
static uint8_t tx_report_msg[] = {
    0x41, 0x88, 0, 0, 0, 0xFF, 0xFF, 0, 0, FUNC_REPORT, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
};

// [10] = calibration run number (new), then the 2 frame-check bytes
static uint8_t tx_start_msg[] = {
    0x41, 0x88, 0, 0, 0, 0xFF, 0xFF, 0, 0, FUNC_START, 0, 0, 0
};

// beacon: [9]=func [10]=seq [11-12]=frame ms [13-14]=slot ms  (+2 FCS)
static uint8_t tx_beacon_msg[] = {
    0x41, 0x88, 0, 0, 0, 0xFF, 0xFF, 0, 0, FUNC_BEACON,
    0, (uint8_t)(TDMA_FRAME_MS & 0xFF), (uint8_t)(TDMA_FRAME_MS >> 8),
       (uint8_t)(SLOT_DURATION_MS & 0xFF), (uint8_t)(SLOT_DURATION_MS >> 8),
    0, 0
};

#define RESP_POLL_RX_TS_IDX 10
#define RESP_TX_TS_IDX      14
#define REPORT_DATA_IDX     10
#define RX_BUF_LEN          32
#define REPORT_RUN_IDX      18     // a report carries the calibration run number here (right after the 4 distances)
#define START_RUN_IDX       10     // a start message carries the calibration run number here

static uint8_t rx_buffer[RX_BUF_LEN];
static uint16_t rx_len = 0;          // how many bytes of rx_buffer hold the frame that was just received
static uint32_t status_reg = 0;
static uint64_t poll_rx_ts, resp_tx_ts, last_rx_ts;

extern dwt_txconfig_t txconfig_options;

// read a 16-bit / 32-bit number that was sent least-significant byte first
static inline uint16_t read_u16_le(const uint8_t *d) { return (uint16_t)d[0] | ((uint16_t)d[1] << 8); }
static inline uint32_t read_u32_le(const uint8_t *d) {
    return (uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
}
// fills in the PAN id and this anchor's own id in a message header
static void set_header(uint8_t *m) {
    m[3] = (uint8_t)(NET_PAN_ID);
    m[4] = (uint8_t)(NET_PAN_ID >> 8);
    m[7] = (uint8_t)(ANCHOR_ID);
    m[8] = (uint8_t)(ANCHOR_ID >> 8);
}

static bool wait_for_frame(uint32_t timeout_uus);
static void handle_frame(void);
static void handle_tag_poll(void);
static void handle_calib_poll(void);
static void handle_report(void);
static bool ping_anchor(uint8_t target);
static void broadcast_report(void);
static void broadcast_start(void);
static void send_beacon(void);
static void wifi_start(void);
static void wifi_tick_and_report(void);
static bool wifi_poll_commands(void);
static bool wifi_take_order(const char *buf);
static void restart_calibration(void);
static void compute_all_coords(void);
static void print_coordinates(void);
static void print_trim_suggestion(void);
static void check_layout(void);
static void calibration_step(void);

// Runs once at power-on: prepares the UWB radio, then (A0 only) starts Wi-Fi.
void setup() {
    UART_init();
    Serial.begin(115200);
    randomSeed(ANCHOR_ID * 1013UL + micros());
    // A0 picks the number of its first calibration run at random, so a restarted A0 is never mistaken for the old run.
    if (AIDX == 0) run_id = (uint8_t)random(1, 256);

    set_header(tx_resp_msg);
    set_header(tx_calib_poll_msg);
    set_header(tx_calib_resp_msg);
    set_header(tx_report_msg);
    set_header(tx_start_msg);
    set_header(tx_beacon_msg);

    spiBegin(PIN_IRQ, PIN_RST);
    spiSelect(PIN_SS);
    delay(2);
    dwt_softreset();
    delay(2);

    while (!dwt_checkidlerc()) { Serial.println("IDLE FAILED"); while (1); }
    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) { Serial.println("INIT FAILED"); while (1); }

    dwt_setleds(DWT_LEDS_ENABLE | DWT_LEDS_INIT_BLINK);
    if (dwt_configure(&config)) { Serial.println("CONFIG FAILED"); while (1); }

    dwt_configuretxrf(&txconfig_options);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);

    Serial.print("Anchor A");
    Serial.print(AIDX);
    boot_ms = millis();
    Serial.println(" booted.");
    if (AIDX == 0) Serial.println("A0 is the trigger: auto-calibration of all anchors starts shortly.");
    else           Serial.println("Waiting for A0 to be powered on (A0 triggers the calibration)...");
    if (AIDX == 0) wifi_start();    // WI-FI (A0 only)
}

// Runs again and again. What it does depends on the stage (mode): wait, calibrate, or answer the tag.
void loop() {
    if (AIDX == 0) wifi_tick_and_report();   // WI-FI (A0 only): cheap when nothing is due
    if (current_mode == WAITING) {
        if (AIDX == 0) {
            // A0 is powered last: short delay, then it starts the calibration for everybody
            uint32_t up = millis() - boot_ms;
            if (up >= A0_START_DELAY_MS) {
                current_mode = CALIBRATING;
                Serial.println("A0 powered on -> starting auto-calibration of all anchors...");
                return;
            }
        } else {
            // A1..A3: wait until A0 announces the start (handle_frame switches the mode)
            static uint32_t last_print = 0;
            if (millis() - last_print >= 5000) {
                last_print = millis();
                Serial.println("Waiting for A0 to start calibration...");
            }
        }
        if (wait_for_frame(10000)) handle_frame();
    } else if (current_mode == CALIBRATING) {
        calibration_step();
    } else {
        // NORMAL: respond to tag
        // A0 is the TDMA master: beacon every TDMA_FRAME_MS so the tag can sync and start ranging
        if (AIDX == 0 && millis() - last_beacon_tx_ms >= TDMA_FRAME_MS) {
            send_beacon();
            last_beacon_tx_ms = millis();
        }
        if (wait_for_frame(AIDX == 0 ? 5000 : 20000)) handle_frame();
        if (Serial.available()) {              // send any key to reprint coordinates
            while (Serial.available()) Serial.read();
            print_coordinates();
        }
    }
}

// ---------------------------------------------------------------------------
// Listen for one radio message and keep it in rx_buffer. Returns true if a good message arrived
// before the timeout, false if nothing (or a broken message) arrived.
// ---------------------------------------------------------------------------
static bool wait_for_frame(uint32_t timeout_uus) {
    dwt_setrxtimeout(timeout_uus);
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
    while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
             (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR))) {}

    if (status_reg & SYS_STATUS_RXFCG_BIT_MASK) {
        last_rx_ts = get_rx_timestamp_u64();
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
        uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
        if (frame_len <= FCS_LEN) return false;
        uint16_t data_len = frame_len - FCS_LEN;
        if (data_len < 10 || data_len > RX_BUF_LEN) return false;
        dwt_readrxdata(rx_buffer, data_len, 0);
        rx_len = data_len;
        return true;
    }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
    return false;
}

// Decide what to do with the message that was just received (look at its type in byte [9]).
static void handle_frame() {
    // ignore messages from other networks
    if (rx_buffer[3] != (uint8_t)(NET_PAN_ID) || rx_buffer[4] != (uint8_t)(NET_PAN_ID >> 8)) return;
    // A1..A3 start calibrating as soon as they hear anything from the calibration process
    if (current_mode == WAITING && AIDX != 0 && (rx_buffer[7] & 0xF0) == 0xA0 &&
        (rx_buffer[9] == FUNC_START || rx_buffer[9] == FUNC_CALIB_POLL || rx_buffer[9] == FUNC_REPORT)) {
        current_mode = CALIBRATING;
        Serial.println("Calibration started by A0.");
    }
    switch (rx_buffer[9]) {
        case FUNC_START:
            // A0 puts the number of the calibration run into this message. A NEW number means "start measuring
            // again": forget the old results (an anchor that has not heard any number yet just takes it over).
            if (AIDX != 0 && (rx_buffer[7] & 0xF0) == 0xA0 && rx_len > START_RUN_IDX) {
                uint8_t id = rx_buffer[START_RUN_IDX];
                if (id != run_id) {
                    bool had_old_run = (run_id != 0);
                    run_id = id;
                    if (had_old_run) restart_calibration();
                }
            }
            break;
        case FUNC_CALIB_POLL:
            // FIX: only answer if the poll is addressed to ME (otherwise all anchors reply = collision)
            if (rx_buffer[5] == (uint8_t)ANCHOR_ID) handle_calib_poll();
            break;
        case FUNC_REPORT:
            handle_report();
            break;
        case FUNC_POLL:
            handle_tag_poll();
            break;
        default: break;
    }
}

// ---------------------------------------------------------------------------
// Anchor -> anchor ranging (SS-TWR with clock-offset correction)
// ---------------------------------------------------------------------------
// helper for sorting numbers from small to large
static int cmp_float(const void *a, const void *b) {
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

// Measures the distance to one other anchor (one ping and its answer). After SAMPLES_PER_PAIR good answers
// the middle 50 % are averaged and stored. Returns true if this ping got a good answer.
static bool ping_anchor(uint8_t target) {
    st_sent[target]++;
    tx_calib_poll_msg[5] = (uint8_t)((ANCHOR_ID & 0xF0) | target);
    tx_calib_poll_msg[6] = 0;

    dwt_writetxdata(sizeof(tx_calib_poll_msg), tx_calib_poll_msg, 0);
    dwt_writetxfctrl(sizeof(tx_calib_poll_msg), 0, 1);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {}
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    uint32_t poll_tx32 = (uint32_t)get_tx_timestamp_u64();

    if (!wait_for_frame(CALIB_RX_TIMEOUT_UUS)) { st_timeout[target]++; return false; }
    uint32_t resp_rx32 = (uint32_t)last_rx_ts;
    float clk_ratio = (float)dwt_readclockoffset() / (float)(1UL << 26);

    if (rx_buffer[9] != FUNC_CALIB_RESP ||
        rx_buffer[5] != (uint8_t)ANCHOR_ID ||          // reply must be for me
        (rx_buffer[7] & 0x0F) != target) {             // and from who I pinged
        st_bad[target]++;
        return false;
    }

    uint32_t tgt_rx32 = read_u32_le(&rx_buffer[RESP_POLL_RX_TS_IDX]);
    uint32_t tgt_tx32 = read_u32_le(&rx_buffer[RESP_TX_TS_IDX]);

    // 32-bit unsigned subtraction handles counter wrap-around
    double rtd_init = (double)(uint32_t)(resp_rx32 - poll_tx32);
    double rtd_resp = (double)(uint32_t)(tgt_tx32 - tgt_rx32);
    double tof = (rtd_init - rtd_resp * (1.0 - clk_ratio)) / 2.0;
    float d = (float)(tof * DISTANCE_MULT);

    if (d < MIN_VALID_M || d > MAX_VALID_M) { st_bad[target]++; return false; }

    st_ok[target]++;
    samples[target][range_cnt[target]++] = d;
    if (range_cnt[target] >= SAMPLES_PER_PAIR) {
        // Trimmed mean: sort, drop the lowest and highest 25 %, average the middle (rejects multipath outliers)
        float tmp[SAMPLES_PER_PAIR];
        memcpy(tmp, samples[target], sizeof(tmp));
        qsort(tmp, SAMPLES_PER_PAIR, sizeof(float), cmp_float);
        uint8_t lo = SAMPLES_PER_PAIR / 4, hi = SAMPLES_PER_PAIR - SAMPLES_PER_PAIR / 4;
        float sum = 0;
        for (uint8_t i = lo; i < hi; i++) sum += tmp[i];
        float avg = sum / (hi - lo);
        pair_spread[target] = tmp[hi - 1] - tmp[lo];
        dist_matrix[AIDX][target] = avg;
        dist_matrix[target][AIDX] = avg;
        Serial.print("Measured A"); Serial.print(AIDX);
        Serial.print(" <-> A");     Serial.print(target);
        Serial.print(": ");         Serial.print(avg, 3);
        Serial.print(" m   (spread "); Serial.print(pair_spread[target] * 100.0f, 1);
        Serial.println(" cm)");
    }
    return true;
}

// Another anchor pinged me: answer quickly and tell it exactly when I received and when I replied.
static void handle_calib_poll() {
    uint8_t init = rx_buffer[7] & 0x0F;
    poll_rx_ts = last_rx_ts;
    uint32_t resp_tx_time = (poll_rx_ts + ((uint64_t)CALIB_RESP_DLY * UUS_TO_DWT_TIME)) >> 8;
    dwt_setdelayedtrxtime(resp_tx_time);
    resp_tx_ts = (((uint64_t)(resp_tx_time & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY;

    tx_calib_resp_msg[5] = rx_buffer[7];
    tx_calib_resp_msg[6] = 0;
    resp_msg_set_ts(&tx_calib_resp_msg[RESP_POLL_RX_TS_IDX], poll_rx_ts);
    resp_msg_set_ts(&tx_calib_resp_msg[RESP_TX_TS_IDX], resp_tx_ts);

    dwt_writetxdata(sizeof(tx_calib_resp_msg), tx_calib_resp_msg, 0);
    dwt_writetxfctrl(sizeof(tx_calib_resp_msg), 0, 1);

    if (dwt_starttx(DWT_START_TX_DELAYED) == DWT_SUCCESS) {
        while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {}
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
        if (init < MAX_ANCHORS) replies_sent[init]++;
    } else {
        replies_late++;   // delayed TX missed its slot -> CALIB_RESP_DLY too short for this board
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_TXFRS_BIT_MASK);
    }
}

// ---------------------------------------------------------------------------
// Sharing distances between anchors (this was missing in the original code)
// ---------------------------------------------------------------------------
// Tell everybody the distances I measured myself (so the others can fill the gaps in their tables).
static void broadcast_report() {
    for (uint8_t k = 0; k < MAX_ANCHORS; k++) {
        float d = dist_matrix[AIDX][k];
        uint16_t mm = (d > 0) ? (uint16_t)(d * 1000.0f + 0.5f) : 0;
        tx_report_msg[REPORT_DATA_IDX + 2 * k]     = (uint8_t)(mm & 0xFF);
        tx_report_msg[REPORT_DATA_IDX + 2 * k + 1] = (uint8_t)(mm >> 8);
    }
    tx_report_msg[REPORT_RUN_IDX] = run_id;   // so receivers can tell which calibration run these distances belong to
    dwt_writetxdata(sizeof(tx_report_msg), tx_report_msg, 0);
    dwt_writetxfctrl(sizeof(tx_report_msg), 0, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {}
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
}

// A0 only: shout "calibration is running" together with the number of this run.
static void broadcast_start() {
    tx_start_msg[START_RUN_IDX] = run_id;
    dwt_writetxdata(sizeof(tx_start_msg), tx_start_msg, 0);
    dwt_writetxfctrl(sizeof(tx_start_msg), 0, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {}
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
}

// A0 only: the regular "tick" that keeps the tag's timing in step with the anchors.
static void send_beacon() {
    tx_beacon_msg[2]  = beacon_seq;
    tx_beacon_msg[10] = beacon_seq++;
    dwt_writetxdata(sizeof(tx_beacon_msg), tx_beacon_msg, 0);
    dwt_writetxfctrl(sizeof(tx_beacon_msg), 0, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {}
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
}

// Another anchor sent the distances it measured: copy the ones I do not have yet.
static void handle_report() {
    if ((rx_buffer[7] & 0xF0) != 0xA0) return;   // ignore tag reports (src 0x0000)
    // A report from an OLDER calibration run must not be mixed with the new measurements.
    if (rx_len > REPORT_RUN_IDX) {
        uint8_t id = rx_buffer[REPORT_RUN_IDX];
        if (run_id == 0) run_id = id;            // I have not heard a run number yet: take this one
        else if (id != run_id) return;           // another run: ignore
    }
    uint8_t s = rx_buffer[7] & 0x0F;
    if (s >= MAX_ANCHORS || s == AIDX) return;
    for (uint8_t k = 0; k < MAX_ANCHORS; k++) {
        if (k == s) continue;
        uint16_t mm = read_u16_le(&rx_buffer[REPORT_DATA_IDX + 2 * k]);
        if (mm == 0 || dist_matrix[s][k] > 0) continue;
        float d = mm / 1000.0f;
        dist_matrix[s][k] = d;
        dist_matrix[k][s] = d;
    }
}

// ---------------------------------------------------------------------------
// Calibration state machine
// ---------------------------------------------------------------------------
// do I know the distance between anchor a and anchor b?
static bool have(uint8_t a, uint8_t b) { return dist_matrix[a][b] > 0; }

// have I measured all distances that I am responsible for (to every higher-numbered anchor)?
static bool my_row_done() {
    for (uint8_t t = AIDX + 1; t < MAX_ANCHORS; t++) if (!have(AIDX, t)) return false;
    return true;
}

static bool have_needed() {
    // every anchor computes ALL anchor coordinates, so all 6 distances are needed
    return have(0, 1) && have(0, 2) && have(1, 2) &&
           have(0, 3) && have(1, 3) && have(2, 3);
}

// One round of the calibration: listen for a short random time, then do my own job (ping an anchor or share my
// results), then check whether everything is finished. Called again and again while the mode is CALIBRATING.
static void calibration_step() {
    static uint32_t last_report_ms = 0, last_status_ms = 0, last_start_ms = 0;
    static uint8_t rot = 0;

    // 1) Listen for a random time (answers polls, collects reports; random time avoids collisions)
    uint32_t listen_ms = random(30, 100);
    uint32_t t0 = millis();
    while (millis() - t0 < listen_ms) {
        if (wait_for_frame(10000)) handle_frame();
    }

    // A0 keeps announcing "start" until it is finished, so anchors powered later also join
    if (AIDX == 0 && !coords_done && millis() - last_start_ms >= 500) {
        broadcast_start();
        last_start_ms = millis();
    }

    // 2) Do my own action
    if (!my_row_done()) {
        uint8_t n = MAX_ANCHORS - 1 - AIDX;          // > 0 here
        for (uint8_t i = 0; i < n; i++) {
            uint8_t t = AIDX + 1 + ((rot + i) % n);
            if (!have(AIDX, t)) {
                ping_anchor(t);
                rot = (rot + i + 1) % n;
                break;
            }
        }
    } else if (AIDX < MAX_ANCHORS - 1 && millis() - last_report_ms >= REPORT_PERIOD_MS) {
        broadcast_report();
        last_report_ms = millis();
    }

    // 3) Finished? (all six distances known -> work out the positions)
    if (!coords_done && my_row_done() && have_needed()) {
        compute_all_coords();
        coords_done = true;
        done_ms = millis();
        Serial.println("\n--> CALIBRATION COMPLETE <--");
        print_coordinates();
        if (REF_CALIB_ENABLE) print_trim_suggestion();
    }
    // After finishing, keep helping the others for a while, then switch to normal work (answering the tag).
    if (coords_done && millis() - done_ms > CALIB_LINGER_MS) {
        current_mode = NORMAL;
        Serial.println("NORMAL mode: responding to tag. (send any key to reprint coordinates)");
        print_coordinates();
    }
    if (!coords_done && millis() - last_status_ms > 3000) {
        last_status_ms = millis();
        Serial.println("Calibrating...");
        for (uint8_t t = AIDX + 1; t < MAX_ANCHORS; t++) {
            if (have(AIDX, t)) continue;
            Serial.print("  A"); Serial.print(AIDX); Serial.print("->A"); Serial.print(t);
            Serial.print(": replies "); Serial.print(st_ok[t]); Serial.print("/"); Serial.print(st_sent[t]);
            if (st_sent[t] >= 10 && st_ok[t] == 0) Serial.print("   <-- NOT RESPONDING (power? range? ID?)");
            Serial.println();
        }
        if (my_row_done() && !have_needed()) {
            for (uint8_t i = 0; i < MAX_ANCHORS; i++)
                for (uint8_t j = i + 1; j < MAX_ANCHORS; j++)
                    if (!have(i, j)) {
                        Serial.print("  still missing distance A"); Serial.print(i);
                        Serial.print("-A"); Serial.println(j);
                    }
        }
        if (replies_late) { Serial.print("  late replies: "); Serial.println(replies_late); }
    }
}

// ---------------------------------------------------------------------------
// Tag response (unchanged)
// ---------------------------------------------------------------------------
static void handle_tag_poll() {
    // reply to the tag after a fixed delay (different for every anchor) so the replies do not collide
    poll_rx_ts = last_rx_ts;
    uint32_t resp_tx_time = (poll_rx_ts + ((uint64_t)RESP_DLY * UUS_TO_DWT_TIME)) >> 8;
    dwt_setdelayedtrxtime(resp_tx_time);
    resp_tx_ts = (((uint64_t)(resp_tx_time & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY;

    tx_resp_msg[5] = rx_buffer[7];
    resp_msg_set_ts(&tx_resp_msg[RESP_POLL_RX_TS_IDX], poll_rx_ts);
    resp_msg_set_ts(&tx_resp_msg[RESP_TX_TS_IDX], resp_tx_ts);

    dwt_writetxdata(sizeof(tx_resp_msg), tx_resp_msg, 0);
    dwt_writetxfctrl(sizeof(tx_resp_msg), 0, 1);

    if (dwt_starttx(DWT_START_TX_DELAYED) == DWT_SUCCESS) {
        while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {}
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    } else {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_TXFRS_BIT_MASK);
    }
}

// ---------------------------------------------------------------------------
// Distances -> coordinates of ALL anchors, laid out as in the drawing:
//   A0 = (0,0) origin     A1 = (x1,0) on the +X axis     A2 and A3 above the axis (+Y)
// All 6 measured distances are used together in a least-squares fit
// (Levenberg-Marquardt), so one noisy range no longer ruins a coordinate.
// Every anchor runs the same code on the same distances -> same result everywhere.
// ---------------------------------------------------------------------------
static const uint8_t PAIR_I[6] = {0, 0, 0, 1, 1, 2};
static const uint8_t PAIR_J[6] = {1, 2, 3, 2, 3, 3};
float fit_res_cm[6] = {0};
float fit_rms_cm = 0;

static void jac_add(double *row, uint8_t pt, double ux, double uy) {
    switch (pt) {
        case 1: row[0] += ux; break;                   // A1: only x is free
        case 2: row[1] += ux; row[2] += uy; break;     // A2: x, y
        case 3: row[3] += ux; row[4] += uy; break;     // A3: x, y
        default: break;                                // A0 fixed at origin
    }
}

// p = {x1, x2, y2, x3, y3}. Returns sum of squared residuals (metres^2).
static double eval_fit(const double *p, double *r, double J[6][5]) {
    double X[4] = {0, p[0], p[1], p[3]};
    double Y[4] = {0, 0.0,  p[2], p[4]};
    double sumsq = 0;
    for (uint8_t k = 0; k < 6; k++) {
        uint8_t i = PAIR_I[k], j = PAIR_J[k];
        double dx = X[i] - X[j], dy = Y[i] - Y[j];
        double dist = sqrt(dx * dx + dy * dy);
        if (dist < 1e-6) dist = 1e-6;
        r[k] = dist - dist_matrix[i][j];
        sumsq += r[k] * r[k];
        if (J) {
            for (uint8_t c = 0; c < 5; c++) J[k][c] = 0;
            double ux = dx / dist, uy = dy / dist;
            jac_add(J[k], i,  ux,  uy);
            jac_add(J[k], j, -ux, -uy);
        }
    }
    return sumsq;
}

static bool solve5(double A[5][5], double b[5], double x[5]) {
    for (int c = 0; c < 5; c++) {
        int piv = c;
        for (int r = c + 1; r < 5; r++) if (fabs(A[r][c]) > fabs(A[piv][c])) piv = r;
        if (fabs(A[piv][c]) < 1e-12) return false;
        if (piv != c) {
            for (int k = 0; k < 5; k++) { double t = A[c][k]; A[c][k] = A[piv][k]; A[piv][k] = t; }
            double t = b[c]; b[c] = b[piv]; b[piv] = t;
        }
        for (int r = c + 1; r < 5; r++) {
            double f = A[r][c] / A[c][c];
            for (int k = c; k < 5; k++) A[r][k] -= f * A[c][k];
            b[r] -= f * b[c];
        }
    }
    for (int r = 4; r >= 0; r--) {
        double s = b[r];
        for (int k = r + 1; k < 5; k++) s -= A[r][k] * x[k];
        x[r] = s / A[r][r];
    }
    return true;
}

static void compute_all_coords() {
    double d01 = dist_matrix[0][1], d02 = dist_matrix[0][2], d12 = dist_matrix[1][2];
    double d03 = dist_matrix[0][3], d13 = dist_matrix[1][3];

    // 1) Starting point (closed form), A2 and A3 both above the x-axis as in the drawing
    double x2 = (d01 * d01 + d02 * d02 - d12 * d12) / (2.0 * d01);
    double t2 = d02 * d02 - x2 * x2;
    double y2 = (t2 > 0) ? sqrt(t2) : 0.0;
    if (y2 < 0.3) y2 = 0.3;
    double x3 = (d01 * d01 + d03 * d03 - d13 * d13) / (2.0 * d01);
    double t3 = d03 * d03 - x3 * x3;
    double y3 = (t3 > 0) ? sqrt(t3) : 0.0;
    if (y3 < 0.3) y3 = 0.3;
    double p[5] = {d01, x2, y2, x3, y3};

    // 2) Levenberg-Marquardt refinement using all 6 distances
    double r[6], J[6][5];
    double cost = eval_fit(p, r, J);
    double lambda = 1e-3;
    for (int iter = 0; iter < 100; iter++) {
        double A[5][5], g[5], dlt[5];
        for (int a = 0; a < 5; a++) {
            g[a] = 0;
            for (int b = 0; b < 5; b++) {
                double s = 0;
                for (int k = 0; k < 6; k++) s += J[k][a] * J[k][b];
                A[a][b] = s;
            }
            for (int k = 0; k < 6; k++) g[a] -= J[k][a] * r[k];   // right-hand side = -J^T r
        }
        for (int a = 0; a < 5; a++) A[a][a] *= (1.0 + lambda);
        if (!solve5(A, g, dlt)) { lambda *= 10.0; continue; }

        double pn[5], rn[6];
        for (int a = 0; a < 5; a++) pn[a] = p[a] + dlt[a];
        double cn = eval_fit(pn, rn, NULL);
        if (cn < cost) {
            double step = 0;
            for (int a = 0; a < 5; a++) { p[a] = pn[a]; if (fabs(dlt[a]) > step) step = fabs(dlt[a]); }
            cost = eval_fit(p, r, J);
            lambda *= 0.3;
            if (step < 1e-7) break;
        } else {
            lambda *= 5.0;
            if (lambda > 1e8) break;
        }
    }

    // 3) Frame definition: A2 above the x-axis (mirror the whole layout if needed)
    if (p[2] < 0) { p[2] = -p[2]; p[4] = -p[4]; }

    ax[0] = 0.0;           ay[0] = 0.0;
    ax[1] = (float)p[0];   ay[1] = 0.0;
    ax[2] = (float)p[1];   ay[2] = (float)p[2];
    ax[3] = (float)p[3];   ay[3] = (float)p[4];
    my_x = ax[AIDX];
    my_y = ay[AIDX];

    // 4) Fit quality = how far the measured distances are from this layout
    eval_fit(p, r, NULL);
    double ss = 0;
    for (int k = 0; k < 6; k++) { fit_res_cm[k] = (float)(r[k] * 100.0); ss += r[k] * r[k]; }
    fit_rms_cm = (float)(sqrt(ss / 6.0) * 100.0);
}

// Throw away everything from the old calibration and start measuring again. Runs on A0 when the server asks for a
// new calibration, and on A1..A3 when they hear a new run number from A0. (The tag keeps working afterwards.)
static void restart_calibration() {
    memset(dist_matrix, 0, sizeof(dist_matrix));
    memset(pair_spread, 0, sizeof(pair_spread));
    memset(st_sent, 0, sizeof(st_sent));
    memset(st_ok, 0, sizeof(st_ok));
    memset(st_timeout, 0, sizeof(st_timeout));
    memset(st_bad, 0, sizeof(st_bad));
    memset(replies_sent, 0, sizeof(replies_sent));
    memset(range_cnt, 0, sizeof(range_cnt));
    memset(ax, 0, sizeof(ax));
    memset(ay, 0, sizeof(ay));
    memset(fit_res_cm, 0, sizeof(fit_res_cm));
    replies_late = 0;
    fit_rms_cm = 0;
    my_x = 0.0;
    my_y = 0.0;
    coords_done = false;     // the layout is no longer valid: A0 stops sending it to the server until the new one is ready
    done_ms = 0;
    current_mode = CALIBRATING;
    Serial.print("Calibration RESTARTED (run ");
    Serial.print(run_id);
    Serial.println("): old distances forgotten, measuring again...");
}

// Check the result: A2 and A3 must both be on the +Y side of the A0-A1 line (either one may be the left one).
// (The old check demanded A2 left and A3 right; your room has A2 right and A3 left, so it warned every time for nothing.)
static void check_layout() {
    bool ok = true;
    if (ay[3] < 0) {
        Serial.println("LAYOUT WARNING: A3 came out BELOW the A0-A1 line, but A2 and A3 must be on the same side of it.");
        Serial.println("  -> check that each board's ANCHOR_ID matches the position it is placed at.");
        ok = false;
    }
    Serial.print("Layout: A2 is on the "); Serial.print(ax[2] < ax[3] ? "A0" : "A1");
    Serial.print(" side, A3 on the "); Serial.print(ax[2] < ax[3] ? "A1" : "A0"); Serial.println(" side.");
    if (fit_rms_cm > 15.0f) {
        Serial.println("RANGING WARNING: distances disagree with any layout by more than 15 cm (RMS).");
        Serial.println("  -> calibrate antenna delays, check line of sight / nearby metal.");
        ok = false;
    }
    if (ok) Serial.println("Layout check OK: A2 and A3 both above the x-axis, distances consistent.");
}

static void print_coordinates() {
    Serial.println("\n========== ANCHOR COORDINATES (meters) ==========");
    for (uint8_t i = 0; i < MAX_ANCHORS; i++) {
        Serial.print("A"); Serial.print(i);
        Serial.print(":  X = "); Serial.print(ax[i], 3);
        Serial.print("   Y = "); Serial.print(ay[i], 3);
        if (i == AIDX) Serial.print("   <-- this anchor");
        Serial.println();
    }
    Serial.println("Measured distances:");
    for (uint8_t i = 0; i < MAX_ANCHORS; i++)
        for (uint8_t j = i + 1; j < MAX_ANCHORS; j++) {
            Serial.print("  A"); Serial.print(i); Serial.print("-A"); Serial.print(j);
            Serial.print(": "); Serial.print(dist_matrix[i][j], 3); Serial.println(" m");
        }
    Serial.println("Layout fit (measured minus fitted distance):");
    for (uint8_t k = 0; k < 6; k++) {
        Serial.print("  A"); Serial.print(PAIR_I[k]); Serial.print("-A"); Serial.print(PAIR_J[k]);
        Serial.print(": "); Serial.print(fit_res_cm[k], 1); Serial.println(" cm");
    }
    Serial.print("  RMS: "); Serial.print(fit_rms_cm, 1); Serial.println(" cm");
    Serial.println("Ranging quality (this anchor as initiator):");
    for (uint8_t t = AIDX + 1; t < MAX_ANCHORS; t++) {
        Serial.print("  A"); Serial.print(AIDX); Serial.print("->A"); Serial.print(t);
        Serial.print(": replies "); Serial.print(st_ok[t]); Serial.print("/"); Serial.print(st_sent[t]);
        Serial.print("   spread "); Serial.print(pair_spread[t] * 100.0f, 1); Serial.println(" cm");
    }
    Serial.print("Replies sent as responder:");
    for (uint8_t i = 0; i < MAX_ANCHORS; i++)
        if (i != AIDX) { Serial.print("  to A"); Serial.print(i); Serial.print("="); Serial.print(replies_sent[i]); }
    Serial.print("   late="); Serial.println(replies_late);
    check_layout();
    Serial.println("=================================================\n");
}

// Optional: needs REF_CALIB_ENABLE + tape-measured TRUE_Dxx. Every measured range = true + e_i + e_j,
// where e_i is the range error caused by board i. For 4 anchors the least-squares solution is exact:
//   e_i = (R_i - E) / 2,   R_i = sum of residuals touching i,   E = (sum of all residuals) / 3
static void print_trim_suggestion() {
    const float t[MAX_ANCHORS][MAX_ANCHORS] = {
        {0,        TRUE_D01, TRUE_D02, TRUE_D03},
        {TRUE_D01, 0,        TRUE_D12, TRUE_D13},
        {TRUE_D02, TRUE_D12, 0,        TRUE_D23},
        {TRUE_D03, TRUE_D13, TRUE_D23, 0}
    };
    float R[MAX_ANCHORS] = {0}, tot = 0;
    for (uint8_t i = 0; i < MAX_ANCHORS; i++)
        for (uint8_t j = i + 1; j < MAX_ANCHORS; j++) {
            float r = dist_matrix[i][j] - t[i][j];
            R[i] += r; R[j] += r; tot += r;
        }
    float E = tot / 3.0f, e[MAX_ANCHORS];
    Serial.println("\n---- ANTENNA DELAY CALIBRATION RESULT ----");
    for (uint8_t i = 0; i < MAX_ANCHORS; i++) {
        e[i] = (R[i] - E) / 2.0f;
        Serial.print("A"); Serial.print(i); Serial.print(" range error: ");
        Serial.print(e[i] * 100.0f, 1); Serial.println(" cm");
    }
    Serial.println("Remaining error per pair after correction (noise / multipath):");
    for (uint8_t i = 0; i < MAX_ANCHORS; i++)
        for (uint8_t j = i + 1; j < MAX_ANCHORS; j++) {
            Serial.print("  A"); Serial.print(i); Serial.print("-A"); Serial.print(j); Serial.print(": ");
            Serial.print((dist_matrix[i][j] - t[i][j] - e[i] - e[j]) * 100.0f, 1); Serial.println(" cm");
        }
    Serial.print("Suggested ANT_DLY_TRIM = { ");
    for (uint8_t i = 0; i < MAX_ANCHORS; i++) {
        int16_t nt = ANT_DLY_TRIM[i] + (int16_t)roundf(e[i] / 0.004691f);
        Serial.print(nt);
        if (i < MAX_ANCHORS - 1) Serial.print(", ");
    }
    Serial.println(" };\n------------------------------------------\n");
}


// ===================================================================================
// WI-FI (A0 only)
// ===================================================================================
static WiFiUDP   anchor_udp;
static IPAddress server_ip;
static bool      server_ip_valid = false;

// Checks whether the server sent something. Two kinds of message:
//   {"srv":1}                         the server's announcement: its address is taken from it (SERVER_IP is only a guess)
//   {"cmd":"recalibrate","n":<number>} the order to calibrate again
// Returns true when a NEW calibration order was taken (the same number again, which the server repeats, is ignored).
static bool wifi_poll_commands() {
    for (int k = 0; k < 4; k++) {            // the announcement and an order may both be waiting
        if (anchor_udp.parsePacket() <= 0) return false;
        char buf[64];
        int len = anchor_udp.read(buf, sizeof(buf) - 1);
        if (len <= 0) continue;
        buf[len] = '\0';
        if (strncmp(buf, "{\"srv\"", 6) == 0) {
            IPAddress ip = anchor_udp.remoteIP();
            if (!server_ip_valid || ip != server_ip) {
                server_ip = ip;
                server_ip_valid = true;
                Serial.print("Server found at "); Serial.println(ip);
            }
            continue;
        }
        if (wifi_take_order(buf)) return true;
    }
    return false;
}

// One message that may be the "calibrate again" order.
static bool wifi_take_order(const char *buf) {
    if (!strstr(buf, "\"recalibrate\"")) return false;
    unsigned long nonce = 0;
    const char *p = strstr(buf, "\"n\":");
    if (p) nonce = strtoul(p + 4, NULL, 10);
    if (nonce != 0 && nonce == last_cmd_nonce) return false;      // we already took this order
    last_cmd_nonce = (uint32_t)nonce;
    run_id = (uint8_t)((run_id % 255) + 1);                         // a new run number: 1..255, never 0
    Serial.println("Server asked for a new auto-calibration -> starting it now.");
    restart_calibration();
    return true;
}

// Non-blocking on purpose: A0 must not sit in a Wi-Fi connect loop while the other anchors wait for it.
// (The listening port for the server's orders is opened in wifi_tick_and_report() as soon as Wi-Fi is connected.)
static void wifi_start() {
    server_ip_valid = server_ip.fromString(SERVER_IP);
    if (!server_ip_valid) Serial.println("WiFi: SERVER_IP is not a valid IPv4 address - nothing will be sent");
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.print("WiFi: connecting to "); Serial.println(WIFI_SSID);
}

// Does A0's Wi-Fi jobs, called from loop() all the time:
//   - keep Wi-Fi connected
//   - listen for the server's "calibrate again" order
//   - while calibrating: tell the server "I am calibrating" every CALIB_STATUS_MS
//   - when calibration is finished: send the anchor positions every ANCHOR_REPORT_MS
static void wifi_tick_and_report() {
    static uint32_t last_retry_ms = 0, last_report_ms = 0, last_status_ms = 0;
    static bool was_connected = false;

    bool connected = (WiFi.status() == WL_CONNECTED);
    if (connected && !was_connected) {
        Serial.print("WiFi: connected, IP "); Serial.println(WiFi.localIP());
        anchor_udp.begin(ANCHOR_CMD_PORT);   // from now on the server can send A0 orders (begin() is safe to repeat after a reconnect)
    }
    was_connected = connected;

    if (!connected) {
        if (millis() - last_retry_ms >= 5000) { last_retry_ms = millis(); WiFi.reconnect(); }
        return;
    }

    if (wifi_poll_commands()) last_status_ms = 0;                  // a new order arrived: tell the server right away that we are on it
    if (!server_ip_valid) return;

    if (!coords_done) {
        // Not finished yet (waiting for the start delay, or measuring): send a sign of life, with the number of the last
        // order, so the server knows A0 is calibrating, where A0 is, and that it heard the order.
        if (millis() - last_status_ms >= CALIB_STATUS_MS) {
            last_status_ms = millis();
            char status[48];
            int n = snprintf(status, sizeof(status), "{\"calib\":\"running\",\"n\":%lu}", (unsigned long)last_cmd_nonce);
            if (n > 0 && n < (int)sizeof(status) && anchor_udp.beginPacket(server_ip, SERVER_UDP_PORT)) {
                anchor_udp.write((const uint8_t *)status, (size_t)n);
                anchor_udp.endPacket();
            }
        }
        return;                                                    // nothing else to send until calibration is done
    }
    if (millis() - last_report_ms < ANCHOR_REPORT_MS) return;
    last_report_ms = millis();

    // {"anchors":[[x0,y0],[x1,y1],[x2,y2],[x3,y3]],"rms":fit_rms_cm}   metres, A0 = origin
    char packet[192];
    int len = snprintf(packet, sizeof(packet),
        "{\"anchors\":[[%.3f,%.3f],[%.3f,%.3f],[%.3f,%.3f],[%.3f,%.3f]],\"rms\":%.1f}",
        ax[0], ay[0], ax[1], ay[1], ax[2], ay[2], ax[3], ay[3], fit_rms_cm);
    if (len <= 0 || len >= (int)sizeof(packet)) return;

    if (anchor_udp.beginPacket(server_ip, SERVER_UDP_PORT)) {
        anchor_udp.write((const uint8_t *)packet, (size_t)len);
        anchor_udp.endPacket();
    }
}
