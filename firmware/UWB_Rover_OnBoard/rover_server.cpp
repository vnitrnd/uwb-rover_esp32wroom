// ============================================================================================================
// rover_server.cpp - the ESP32 side of the on-board server:
//   * joins the Wi-Fi and announces itself as  http://uwb-rover.local  (mDNS) - no IP address to type or update
//   * serves the web page (stored compressed in the flash, index_html.h) and talks to it over a WebSocket (/ui)
//   * listens for anchor A0 (UDP 4210) and announces itself to A0 every 2 s, exactly as the PC server did,
//     so the anchor sketch does not change
//   * keeps the rover settings and the anchor layout in the flash (NVS), and the session log in PSRAM (/log)
// All the decisions are in rover_core.cpp; this file only connects them to the hardware. Everything here runs in its
// own task on core 0, so the time-critical UWB ranging on core 1 is never held up by the web page.
// ============================================================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include "rover_config.h"
#include "rover_server.h"
#include "rover_core.h"
#include "index_html.h"
#include "esp_attr.h"
#include "esp_system.h"

static const uint16_t UDP_PORT = 4210;          // A0 sends its layout and calibration status here (as to the PC before)
static const uint16_t A0_CMD_PORT = 4212;       // A0 listens here (our announcement and the "calibrate again" order)

static AsyncWebServer http(80);
static AsyncWebSocket ws("/ui");
static WiFiUDP udp;
static Preferences prefs;
static RoverCore core;
static QueueHandle_t reportQ = nullptr, pageQ = nullptr;
static bool mdnsUp = false, wifiWasUp = false;
static volatile bool g_rangingPaused = true;      // set by the server task, read by the ranging loop
bool rover_ranging_paused() { return g_rangingPaused; }

struct Report { uint8_t seq, mask; int16_t cm[4]; };

// ---------------------------------------------------------------- heading kept over a restart
// This memory is NOT cleared by a brownout, crash or watchdog restart (only by switching the power off). The rover's
// heading on the map is stored here 10 times a second; after such a restart the gyro starts from 0 facing the same way,
// so the stored heading is exactly what the navigation needs - no measuring run, no wrong turns.
RTC_NOINIT_ATTR static uint32_t rtcMagic;
RTC_NOINIT_ATTR static float rtcHeading;
RTC_NOINIT_ATTR static uint32_t rtcCheck;
static const uint32_t RTC_MAGIC = 0x52564844;          // "RVHD"
static uint32_t headingCheck(float h) { uint32_t b; memcpy(&b, &h, 4); return b ^ RTC_MAGIC ^ 0xA5A5A5A5u; }
static void rememberHeading() {
  double h;
  if (core.mapHeadingDeg(h)) { rtcHeading = (float)h; rtcCheck = headingCheck(rtcHeading); rtcMagic = RTC_MAGIC; }
  else rtcMagic = 0;
}
struct PageEvt { uint32_t client; bool connect; char text[500]; };

// ---------------------------------------------------------------- session log: a ring buffer in PSRAM
static char *logBuf = nullptr; static size_t logCap = 0, logHead = 0, logLen = 0;
static SemaphoreHandle_t logLock = nullptr;
static void logAppend(const char *s, size_t n) {
  if (!logBuf) return;
  xSemaphoreTake(logLock, portMAX_DELAY);
  for (size_t i = 0; i < n; i++) { logBuf[logHead] = s[i]; logHead = (logHead + 1) % logCap; if (logLen < logCap) logLen++; }
  xSemaphoreGive(logLock);
}
static size_t logStart = 0, logTotal = 0;          // snapshot for a download

// ---------------------------------------------------------------- the hardware side of the core
struct EspIO : CoreIO {
  void wsSend(int client, const std::string &t, bool important) override {
    if (client < 0) {
      if (ws.count() == 0) return;
      if (!important && !ws.availableForWriteAll()) return;      // a slow page: skip a position update rather than queue it
      ws.textAll(t.c_str(), t.size());
    } else ws.text((uint32_t)client, t.c_str(), t.size());
  }
  void sendToA0(const std::string &t, bool known, uint32_t ip) override {
    IPAddress dests[2] = {known ? IPAddress(ip) : WiFi.broadcastIP(), IPAddress(255, 255, 255, 255)};
    for (int i = 0; i < (known ? 1 : 2); i++)
      if (udp.beginPacket(dests[i], A0_CMD_PORT)) { udp.write((const uint8_t *)t.c_str(), t.size()); udp.endPacket(); }
  }
  void motors(int m, double y, int v, int r) override { rover_apply_command(m, (float)y, v, r); }
  bool gyro(double &y, double &r) override { float a, b; if (!rover_gyro(&a, &b)) return false; y = a; r = b; return true; }
  void health(unsigned &rec, unsigned &spk, unsigned &dc, unsigned &dn) override { rover_health(&rec, &spk, &dc, &dn); }
  int turnPower() override { return rover_turn_power(); }
  uint32_t beaconAgeMs() override { return rover_beacon_age_ms(); }
  void saveSettings(const CoreSettings &s) override {
    prefs.begin("rover", false);
    prefs.putUChar("setv", 5); prefs.putInt("drive", s.driveSpeed); prefs.putInt("appr", s.approachSpeed);
    prefs.putInt("turn", s.turnRate); prefs.putInt("arrive", s.arriveCm);
    prefs.end();
  }
  void saveAnchors(const double a[4][2]) override {
    prefs.begin("rover", false); prefs.putBytes("anchors", a, sizeof(double) * 8); prefs.end();
  }
  void log(const std::string &l) override { logAppend(l.c_str(), l.size()); logAppend("\n", 1); }
  void info(const std::string &l) override { Serial.println(l.c_str()); }
};
static EspIO io;

// ---------------------------------------------------------------- web page events (they arrive in the network task:
// handed over through a queue so the core is only ever used from one task)
static void onWsEvent(AsyncWebSocket *, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    PageEvt *e = new PageEvt(); e->client = client->id(); e->connect = true; e->text[0] = 0;
    if (xQueueSend(pageQ, &e, 0) != pdTRUE) delete e;
  } else if (type == WS_EVT_DATA) {
    AwsFrameInfo *info = (AwsFrameInfo *)arg;
    if (!info->final || info->index != 0 || info->len != len || info->opcode != WS_TEXT || len >= sizeof(PageEvt::text)) return;
    PageEvt *e = new PageEvt(); e->client = client->id(); e->connect = false;
    memcpy(e->text, data, len); e->text[len] = 0;
    if (xQueueSend(pageQ, &e, 0) != pdTRUE) delete e;
  }
}

static void startMdns() {
  MDNS.end();
  mdnsUp = MDNS.begin(ROVER_HOSTNAME);
  if (mdnsUp) MDNS.addService("http", "tcp", 80);
  Serial.printf("\n====================================================\n"
                "  Open the page:  http://%s.local\n"
                "  (or http://%s  if .local does not open)\n"
                "====================================================\n\n", ROVER_HOSTNAME, WiFi.localIP().toString().c_str());
}

static void announce() {            // {"srv":1}: anchor A0 takes our address from this (no SERVER_IP needed)
  static const char msg[] = "{\"srv\":1}";
  IPAddress dests[2] = {WiFi.broadcastIP(), IPAddress(255, 255, 255, 255)};
  for (auto &d : dests) if (udp.beginPacket(d, A0_CMD_PORT)) { udp.write((const uint8_t *)msg, sizeof(msg) - 1); udp.endPacket(); }
}

// ---------------------------------------------------------------- the server task (core 0)
static void serverTask(void *) {
  uint32_t lastTick = millis(), lastAnnounce = 0, lastCleanup = 0, lastWifiTry = 0;
  char buf[600];
  for (;;) {
    const uint32_t now = millis();
    Report r;
    while (xQueueReceive(reportQ, &r, 0) == pdTRUE) core.onReport(now, r.seq, r.mask, r.cm);
    PageEvt *e;
    while (xQueueReceive(pageQ, &e, 0) == pdTRUE) {
      if (e->connect) core.onPageConnect(now, (int)e->client); else core.onPageMessage(now, (int)e->client, e->text);
      delete e;
    }
    const bool up = WiFi.status() == WL_CONNECTED;
    if (up) {
      int n;
      while ((n = udp.parsePacket()) > 0) {
        const int len = udp.read(buf, sizeof(buf) - 1);
        if (len > 0) { buf[len] = 0; core.onA0(now, buf, (uint32_t)udp.remoteIP()); }
      }
      if (!wifiWasUp) { Serial.printf("WiFi: connected, IP %s\n", WiFi.localIP().toString().c_str()); startMdns(); }
      if (now - lastAnnounce >= 2000) { lastAnnounce = now; announce(); }
    } else if (now - lastWifiTry >= 5000) { lastWifiTry = now; if (wifiWasUp) Serial.println("WiFi: lost - reconnecting..."); WiFi.reconnect(); }
    wifiWasUp = up;
    if (now - lastTick >= 100) { lastTick = now - ((now - lastTick) % 100 > 50 ? 0 : (now - lastTick) % 100); core.tick(now); rememberHeading(); g_rangingPaused = core.isCalibrating(); }
    if (now - lastCleanup >= 1000) { lastCleanup = now; ws.cleanupClients(); }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ---------------------------------------------------------------- start-up
void rover_server_begin(int resetReason) {
  // log buffer (PSRAM on the WROVER; a small one in normal RAM otherwise)
  logLock = xSemaphoreCreateMutex();
  logCap = psramFound() ? (size_t)LOG_BUFFER_KB * 1024 : 32 * 1024;
  logBuf = (char *)(psramFound() ? ps_malloc(logCap) : malloc(logCap));
  if (!logBuf) logCap = 0;
  const char *head = "# rover log (times in ms since the rover started). Lines: PKT = UWB cycle (gyro + distances), POS = position, CMD = command, EVT = event\n"
                     "# PKT t_ms seq yaw_deg rate_dps boot recov spikes d0 d1 d2 d3 (cm)\n# POS t_ms x y ok fit_mm\n# CMD t_ms mode yawTarget_deg speed navState dist_m\n";
  logAppend(head, strlen(head));
  Serial.printf("Session log: %u kB in %s\n", (unsigned)(logCap / 1024), psramFound() ? "PSRAM" : "RAM (PSRAM not found: select a WROVER board / enable PSRAM)");

  // saved rover settings and anchor layout
  CoreSettings st; bool haveSt = false; double a[4][2]; bool haveA = false;
  prefs.begin("rover", true);
  const uint8_t setv = prefs.getUChar("setv", 0);
  if (setv >= 3 && setv <= 5) {
    st.driveSpeed = prefs.getInt("drive", 115); st.approachSpeed = prefs.getInt("appr", 98);
    st.turnRate = prefs.getInt("turn", 75); st.arriveCm = prefs.getInt("arrive", 20); haveSt = true;
    if (setv < 5) st.arriveCm = 20;      // settings saved by an older version (10 / 17 cm): the stop radius is now 20 cm
  }
  if (prefs.getBytesLength("anchors") == sizeof(a)) { prefs.getBytes("anchors", a, sizeof(a)); haveA = true; }
  prefs.end();
  CoreConfig cfg;
  cfg.anchorHeightM = ANCHOR_HEIGHT_M; cfg.tagHeightM = TAG_HEIGHT_M;
  cfg.hasStartHeading = START_HEADING_KNOWN; cfg.startHeadingDeg = START_HEADING_DEG;
  const bool softRestart = resetReason != ESP_RST_POWERON && resetReason != ESP_RST_UNKNOWN;
  if (KEEP_HEADING_OVER_RESTART && softRestart && rtcMagic == RTC_MAGIC && rtcCheck == headingCheck(rtcHeading) &&
      std::isfinite(rtcHeading) && fabsf(rtcHeading) <= 180.0f) {
    cfg.hasCarriedHeading = true; cfg.carriedHeadingDeg = rtcHeading;
  }
  rtcMagic = 0;                                          // used once
  cfg.tagOffsetX = TAG_OFFSET_X_M; cfg.tagOffsetY = TAG_OFFSET_Y_M;
  cfg.autoAnchors = AUTO_ANCHORS; cfg.calibrateOnStart = CALIBRATE_ON_START; cfg.calibWaitA0S = CALIB_WAIT_A0_S;
  cfg.resetReason = resetReason;
  core.begin(&io, cfg, haveSt ? &st : nullptr, haveA ? a : nullptr, millis());

  // Wi-Fi with the rover's own name
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(ROVER_HOSTNAME);
  WiFi.setSleep(false);                 // no Wi-Fi power saving: replies to the page come at once
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("WiFi: connecting to %s", WIFI_SSID);
  const uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(250); Serial.print("."); }
  Serial.println(WiFi.status() == WL_CONNECTED ? " connected" : " not yet (keeps trying; check WIFI_SSID / WIFI_PASS in rover_config.h)");
  udp.begin(UDP_PORT);

  // the web page, the WebSocket and the log download
  ws.onEvent(onWsEvent);
  http.addHandler(&ws);
  http.on("/", HTTP_GET, [](AsyncWebServerRequest *req) {
    AsyncWebServerResponse *res = req->beginResponse(200, "text/html", INDEX_HTML_GZ, INDEX_HTML_GZ_LEN);
    res->addHeader("Content-Encoding", "gzip");
    res->addHeader("Cache-Control", "no-store");
    req->send(res);
  });
  http.on("/log", HTTP_GET, [](AsyncWebServerRequest *req) {
    xSemaphoreTake(logLock, portMAX_DELAY);
    logStart = (logHead + logCap - logLen) % (logCap ? logCap : 1); logTotal = logLen;
    xSemaphoreGive(logLock);
    AsyncWebServerResponse *res = req->beginChunkedResponse("text/plain", [](uint8_t *out, size_t maxLen, size_t index) -> size_t {
      if (index >= logTotal || !logBuf) return 0;
      const size_t n = std::min(maxLen, logTotal - index);
      xSemaphoreTake(logLock, portMAX_DELAY);
      for (size_t i = 0; i < n; i++) out[i] = logBuf[(logStart + index + i) % logCap];
      xSemaphoreGive(logLock);
      return n;
    });
    res->addHeader("Content-Disposition", "attachment; filename=\"rover-log.txt\"");
    req->send(res);
  });
  http.onNotFound([](AsyncWebServerRequest *req) { req->send(404, "text/plain", "Not found - the page is at /"); });
  http.begin();

  reportQ = xQueueCreate(8, sizeof(Report));
  pageQ = xQueueCreate(16, sizeof(PageEvt *));
  xTaskCreatePinnedToCore(serverTask, "rover_srv", 12288, nullptr, 1, nullptr, 0);
}

void rover_server_report(uint8_t seq, uint8_t mask, const int16_t cm[4]) {
  if (!reportQ) return;
  Report r; r.seq = seq; r.mask = mask; for (int i = 0; i < 4; i++) r.cm[i] = cm[i];
  xQueueSend(reportQ, &r, 0);           // never waits: the ranging loop must stay on time
}
