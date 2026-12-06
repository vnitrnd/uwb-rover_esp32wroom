// rover_core.cpp - see rover_core.h. Port of server/server.js (v1.11); the comments there explain each rule.
#include "rover_core.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>

static const uint32_t ROVER_ONLINE_TIMEOUT_MS = 3000;
static const uint32_t CALIB_ACK_TIMEOUT_MS = 12000, A0_SILENT_MS = 20000, CALIB_SLOW_MS = 300000;
static const double JUMP_GATE_M = 0.5, SMOOTHING = 0.7, MAX_COORD_M = 10000, SAME_FRAME_M = 0.15;
static const uint32_t MANUAL_HOLD_MS = 400;
static const uint32_t RUN_SKIP_MS = 400;     // manual runs: ignore the first 0.4 s (starting up; positions lag about 0.35 s)
static const uint32_t RUN_TAIL_MS = 350;     // positions that arrive this long after the release still belong to the run
static const double PI_C = 3.14159265358979323846, D2R_C = PI_C / 180.0;

// ---------------------------------------------------------------- small helpers: numbers and JSON text
static std::string f3(double v) { char b[32]; snprintf(b, sizeof b, "%.3f", v); return b; }
static std::string f2(double v) { char b[32]; snprintf(b, sizeof b, "%.2f", v); return b; }
static std::string f1(double v) { char b[32]; snprintf(b, sizeof b, "%.1f", v); return b; }
static std::string num(double v) { char b[32]; snprintf(b, sizeof b, "%.10g", v); return b; }
static std::string esc(const std::string &s) {           // text -> JSON string (with the quotes)
  std::string o = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if (c == '\n') o += "\\n";
    else if ((unsigned char)c < 0x20) o += ' ';
    else o += c;
  }
  return o + "\"";
}
static double wrapDeg(double a) { a = std::fmod(a + 180, 360); if (a < 0) a += 360; return a - 180; }
// value of "key" in a flat JSON text: a string (true) ...
static bool jStr(const std::string &s, const char *key, std::string &out) {
  std::string k = std::string("\"") + key + "\"";
  size_t p = s.find(k); if (p == std::string::npos) return false;
  p = s.find(':', p + k.size()); if (p == std::string::npos) return false;
  p++; while (p < s.size() && (s[p] == ' ')) p++;
  if (p >= s.size() || s[p] != '"') return false;
  out.clear();
  for (p++; p < s.size() && s[p] != '"'; p++) { if (s[p] == '\\' && p + 1 < s.size()) p++; out += s[p]; }
  return true;
}
// ... or a number (false if missing, null or not a number)
static bool jNum(const std::string &s, const char *key, double &out) {
  std::string k = std::string("\"") + key + "\"";
  size_t p = s.find(k); if (p == std::string::npos) return false;
  p = s.find(':', p + k.size()); if (p == std::string::npos) return false;
  p++; while (p < s.size() && s[p] == ' ') p++;
  if (p >= s.size()) return false;
  if (s[p] == '"') p++;                                     // the page may send "123" for a number field
  char *e = nullptr; out = strtod(s.c_str() + p, &e);
  return e != s.c_str() + p && std::isfinite(out);
}
// "anchors":[[x,y],[x,y],[x,y],[x,y]] -> true when exactly four numeric pairs were found
static bool jAnchors(const std::string &s, double a[4][2]) {
  size_t p = s.find("\"anchors\""); if (p == std::string::npos) return false;
  p = s.find('[', p); if (p == std::string::npos) return false;
  const char *c = s.c_str() + p + 1;
  for (int i = 0; i < 4; i++) {
    while (*c == ' ' || *c == ',') c++;
    if (*c != '[') return false;
    c++;
    for (int j = 0; j < 2; j++) {
      while (*c == ' ' || *c == ',') c++;
      char *e; a[i][j] = strtod(c, &e); if (e == c || !std::isfinite(a[i][j])) return false; c = e;
    }
    while (*c == ' ') c++;
    if (*c != ']') return false;
    c++;
  }
  while (*c == ' ') c++;
  return *c == ']';
}

// How much the anchors' geometry magnifies the distance noise at position (x, y): sqrt(trace((H'H)^-1)) with H the
// directions to the anchors that were used. About 1.5-2.5 with four anchors around the rover; much larger with three
// anchors almost in a line with it - such a position is given little weight in the filter.
static double geometryFactor(const double rel[4][2], const double *slant, int dropped, double x, double y, double dz) {
  double a = 0, b = 0, c = 0;
  for (int i = 0; i < 4; i++) {
    if (!std::isfinite(slant[i]) || i == dropped) continue;
    const double dx = x - rel[i][0], dy = y - rel[i][1], r = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (r < 1e-6) continue;
    const double hx = dx / r, hy = dy / r;
    a += hx * hx; b += hx * hy; c += hy * hy;
  }
  const double det = a * c - b * b;
  if (!(det > 1e-9)) return 50;
  return std::sqrt((a + c) / det);
}

// ---------------------------------------------------------------- start-up
void RoverCore::newNav() {
  delete nav_;
  const bool has = cfg_.hasCarriedHeading || cfg_.hasStartHeading;
  const double h = cfg_.hasCarriedHeading ? cfg_.carriedHeadingDeg : cfg_.startHeadingDeg;
  nav_ = new NavController(has, h * D2R_C, true, P2{0, 0}, true, P2{cfg_.tagOffsetX, cfg_.tagOffsetY}, false);
  headingWasKnown_ = nav_->headingKnown(); probeNoted_ = false;
}

void RoverCore::begin(CoreIO *io, const CoreConfig &cfg, const CoreSettings *saved, const double (*savedAnchors)[2], uint32_t now) {
  io_ = io; cfg_ = cfg;
  heightDiff_ = cfg_.anchorHeightM - cfg_.tagHeightM;
  if (saved) settings_ = *saved;
  applySettings();
  calib_.state = cfg_.autoAnchors ? "running" : "off";
  calib_.since = now;
  calib_.needRestart = cfg_.autoAnchors && cfg_.calibrateOnStart;
  newNav();
  if (savedAnchors) {
    double a[4][2]; for (int i = 0; i < 4; i++) { a[i][0] = savedAnchors[i][0]; a[i][1] = savedAnchors[i][1]; }
    std::string err = validateAnchors(a);
    if (err.empty()) { setAnchors(a, "saved"); io_->info("Loaded saved anchor positions."); }
    else io_->info("Ignoring saved anchors: " + err);
  }
  if (cfg_.hasCarriedHeading) io_->info("Heading kept from before the restart: " + f1(cfg_.carriedHeadingDeg) + " deg.");
  else if (!cfg_.hasStartHeading) io_->info("Start direction: not needed - the rover measures its heading itself (first trip, or drive it by hand).");
  // a restart for a bad reason is worth telling the page (the rover was running and something went wrong)
  const char *why = cfg_.resetReason == 9 ? "BROWNOUT (battery voltage dropped - usually when the motors start or brake)"
                  : cfg_.resetReason == 4 ? "CRASH" : (cfg_.resetReason >= 5 && cfg_.resetReason <= 7) ? "watchdog" : nullptr;
  if (why) noteRover(now, std::string("the rover's ESP32 RESTARTED (") + why + ")." +
                     (cfg_.resetReason == 9 ? " Fix the power: separate 5 V supply for the ESP32 (buck converter), charged battery." : ""));
}

void RoverCore::applySettings() {
  TUNE.DRIVE_SPEED = settings_.driveSpeed;
  TUNE.APPROACH_SPEED = std::min(settings_.approachSpeed, settings_.driveSpeed);
  TUNE.ARRIVE_RADIUS_M = settings_.arriveCm / 100.0;
}

// ---------------------------------------------------------------- anchors
std::string RoverCore::validateAnchors(const double a[4][2]) const {
  for (int i = 0; i < 4; i++)
    if (!std::isfinite(a[i][0]) || !std::isfinite(a[i][1]) || std::fabs(a[i][0]) > MAX_COORD_M || std::fabs(a[i][1]) > MAX_COORD_M)
      return "A" + std::to_string(i) + ": X and Y must be numbers (metres).";
  for (int i = 0; i < 4; i++) for (int j = i + 1; j < 4; j++)
    if (std::hypot(a[i][0] - a[j][0], a[i][1] - a[j][1]) < 0.01) return "A" + std::to_string(i) + " and A" + std::to_string(j) + " are at the same position.";
  double best = 0;
  for (int i = 0; i < 4; i++) for (int j = i + 1; j < 4; j++) for (int k = j + 1; k < 4; k++) {
    const double cross = (a[j][0] - a[i][0]) * (a[k][1] - a[i][1]) - (a[j][1] - a[i][1]) * (a[k][0] - a[i][0]);
    best = std::max(best, std::fabs(cross));
  }
  if (best < 0.05) return "The anchors are (almost) in a straight line. Spread them out so they form a triangle or square.";
  return "";
}

bool RoverCore::setAnchors(const double a[4][2], const char *source) {
  double nr[4][2];
  for (int i = 0; i < 4; i++) { nr[i][0] = a[i][0] - a[0][0]; nr[i][1] = a[i][1] - a[0][1]; }
  bool sameFrame = hasAnchors_;
  for (int i = 0; i < 4 && sameFrame; i++) if (std::hypot(nr[i][0] - rel_[i][0], nr[i][1] - rel_[i][1]) > SAME_FRAME_M) sameFrame = false;
  source_ = source ? source : "manual";
  for (int i = 0; i < 4; i++) { anchors_[i][0] = a[i][0]; anchors_[i][1] = a[i][1]; rel_[i][0] = nr[i][0]; rel_[i][1] = nr[i][1]; }
  hasAnchors_ = true;
  hasTarget_ = false;
  if (!sameFrame) { newNav(); turnMismatchWarned_ = false; }
  hasSmoothed_ = false; jumpStrikes_ = 0; kf_.reset();
  for (auto &f : filters_) f.reset();
  return sameFrame;
}

// ---------------------------------------------------------------- messages to the web page
std::string RoverCore::configMsg() const {
  std::string s = "{\"type\":\"config\",\"anchors\":";
  if (!hasAnchors_) s += "null,\"rel\":null";
  else {
    s += "["; for (int i = 0; i < 4; i++) s += std::string(i ? "," : "") + "[" + num(anchors_[i][0]) + "," + num(anchors_[i][1]) + "]";
    s += "],\"rel\":["; for (int i = 0; i < 4; i++) s += std::string(i ? "," : "") + "[" + num(rel_[i][0]) + "," + num(rel_[i][1]) + "]";
    s += "]";
  }
  s += ",\"tagId\":0,\"auto\":" + std::string(cfg_.autoAnchors ? "true" : "false") + ",\"source\":" + (hasAnchors_ ? esc(source_) : "null") + "}";
  return s;
}
std::string RoverCore::calibMsg(uint32_t now) const {
  return std::string("{\"type\":\"calib\",\"state\":\"") + calib_.state + "\",\"note\":" + (calib_.hasNote ? esc(calib_.note) : "null") +
         ",\"elapsedMs\":" + std::to_string(now - calib_.since) + ",\"a0Known\":" + (calib_.a0Known ? "true" : "false") + "}";
}
std::string RoverCore::settingsMsg() const {
  return "{\"type\":\"settings\",\"settings\":{\"driveSpeed\":" + std::to_string(settings_.driveSpeed) + ",\"approachSpeed\":" +
         std::to_string(settings_.approachSpeed) + ",\"turnRate\":" + std::to_string(settings_.turnRate) + ",\"arriveCm\":" +
         std::to_string(settings_.arriveCm) + "},\"limits\":{\"driveSpeed\":[85,255],\"approachSpeed\":[85,255],\"turnRate\":[15,120],\"arriveCm\":[5,50]}}";
}
std::string RoverCore::fixMsg(const Fix &f) const {
  std::string s = "{\"type\":\"fix\",\"seq\":" + std::to_string(f.seq) + ",\"mask\":" + std::to_string(f.mask) + ",\"ranges\":[";
  for (int i = 0; i < 4; i++) s += std::string(i ? "," : "") + (f.hasRange[i] ? f3(f.ranges[i]) : "null");
  s += "],\"ts\":" + std::to_string(f.ts) + ",\"ok\":" + (f.ok ? "true" : "false");
  if (f.ok) s += ",\"x\":" + f3(f.x) + ",\"y\":" + f3(f.y) + ",\"rms\":" + f3(f.rms) + ",\"used\":" + std::to_string(f.used) +
                 ",\"dropped\":" + (f.dropped >= 0 ? std::to_string(f.dropped) : "null");
  else s += ",\"reason\":" + esc(f.reason);
  return s + "}";
}
void RoverCore::ack(int client, const char *what, bool ok, const std::string &error) {
  io_->wsSend(client, std::string("{\"type\":\"ack\",\"for\":\"") + what + "\",\"ok\":" + (ok ? "true" : "false") +
                      (ok || error.empty() ? "" : ",\"error\":" + esc(error)) + "}", true);
}
void RoverCore::noteRover(uint32_t now, const std::string &text) {
  hasRoverNote_ = true; roverNote_ = text;
  io_->info("Rover: " + text);
  io_->log("EVT " + std::to_string(now) + " " + text);
}

// ---------------------------------------------------------------- auto-calibration with anchor A0
void RoverCore::setCalib(uint32_t now, const char *state, const char *note) {
  const bool newHas = note != nullptr; const std::string newNote = note ? note : "";
  const bool changed = strcmp(state, calib_.state) || newHas != calib_.hasNote || newNote != calib_.note;
  if (!strcmp(state, "running") && strcmp(calib_.state, "running")) calib_.since = now;
  calib_.state = state; calib_.hasNote = newHas; calib_.note = newNote;
  if (changed) io_->wsSend(-1, calibMsg(now), true);
}
void RoverCore::sendRestartToA0(uint32_t now) {
  calib_.lastSendAt = now;
  io_->sendToA0("{\"cmd\":\"recalibrate\",\"n\":" + std::to_string(calib_.nonce) + "}", calib_.a0Known, calib_.a0Ip);
}
void RoverCore::startRecalibration(uint32_t now, const char *why) {
  calib_.nonce = (now % 1000000000UL) + 1 + (calib_.nonce % 7);      // a different number for every order
  calib_.awaitingAck = true; calib_.cmdAt = now; calib_.needRestart = false; calib_.slowNoted = false;
  hasTarget_ = false;
  io_->info(std::string("Auto-calibration requested (") + why + "): asking A0 to measure all anchor distances again...");
  setCalib(now, "running", nullptr);
  sendRestartToA0(now);
}
void RoverCore::calibWatch(uint32_t now) {
  if (calib_.awaitingAck) {
    if (now - calib_.cmdAt > CALIB_ACK_TIMEOUT_MS) {
      calib_.awaitingAck = false;
      setCalib(now, "done", "A0 did not answer the calibration order. Check that A0 is powered on and connected to the same Wi-Fi as the rover.");
    } else if (now - calib_.lastSendAt >= 1500) sendRestartToA0(now);
    return;
  }
  const bool running = !strcmp(calib_.state, "running");
  if (running && calib_.a0Known && calib_.lastA0At && now - calib_.lastA0At > A0_SILENT_MS)
    setCalib(now, "done", "A0 stopped answering while it was calibrating (power or Wi-Fi?). Press Auto-calibrate to try again.");
  const uint32_t waitMs = (uint32_t)(std::max(5.0, cfg_.calibWaitA0S) * 1000);
  if (running && !calib_.a0Known && now - calib_.since > waitMs) {
    const std::string s = std::to_string((int)(waitMs / 1000));
    const std::string note = hasAnchors_
      ? "A0 was not heard within " + s + " s, so the saved anchor layout is used. Switch A0 on (same Wi-Fi) and press Auto-calibrate to measure again."
      : "A0 was not heard within " + s + " s. Switch A0 on (same Wi-Fi as the rover) and press Auto-calibrate, or enter the anchor positions by hand.";
    calib_.needRestart = false;
    setCalib(now, "done", note.c_str());
  }
  if (!strcmp(calib_.state, "running") && calib_.a0Known && !calib_.slowNoted && now - calib_.since > CALIB_SLOW_MS) {
    calib_.slowNoted = true;
    setCalib(now, "running", "Taking longer than usual: check that A1, A2 and A3 are all switched on and can \"see\" each other. Press the button to start again.");
  }
}
void RoverCore::onA0(uint32_t now, const std::string &text, uint32_t ip) {
  if (!cfg_.autoAnchors) return;
  const bool firstTime = !calib_.a0Known;
  calib_.a0Known = true; calib_.a0Ip = ip; calib_.lastA0At = now;
  if (firstTime) io_->wsSend(-1, calibMsg(now), true);
  std::string st;
  if (text.find("\"anchors\"") == std::string::npos) {        // {"calib":"running","n":...}: A0 is calibrating
    if (!jStr(text, "calib", st) || st != "running") return;
    if (calib_.awaitingAck) {
      double n; if (jNum(text, "n", n) && (unsigned long)n == calib_.nonce) { calib_.awaitingAck = false; io_->info("A0 confirmed: it is calibrating now."); }
      return;
    }
    calib_.needRestart = false;
    if (strcmp(calib_.state, "running")) { io_->info("A0 started a new calibration by itself."); hasTarget_ = false; setCalib(now, "running", nullptr); }
    return;
  }
  if (calib_.needRestart) { startRecalibration(now, "rover start"); return; }   // the layout A0 shows may be old: measure again
  if (calib_.awaitingAck) return;
  double a[4][2];
  std::string err = jAnchors(text, a) ? validateAnchors(a) : "Exactly 4 anchors are required.";
  const bool running = !strcmp(calib_.state, "running");
  if (!err.empty()) {
    if (err != lastAnchorWarn_) { lastAnchorWarn_ = err; io_->info("Ignored anchor report: " + err); }
    if (running) setCalib(now, "done", ("The calibration finished, but the layout is not usable: " + err + " Press Auto-calibrate to try again.").c_str());
    return;
  }
  double rms;
  if (jNum(text, "rms", rms) && rms > cfg_.maxLayoutRmsCm) {
    const std::string w = "Ignored anchor report: distances between the anchors disagree by " + f1(rms) + " cm RMS (limit " + std::to_string(cfg_.maxLayoutRmsCm) + ").";
    if (w != lastAnchorWarn_) { lastAnchorWarn_ = w; io_->info(w); }
    if (running) setCalib(now, "done", ("The calibration finished, but the distances between the anchors disagree by " + f1(rms) + " cm (limit " +
                                        std::to_string(cfg_.maxLayoutRmsCm) + " cm), so this layout was NOT used. Check line of sight, then press Auto-calibrate again.").c_str());
    return;
  }
  lastAnchorWarn_.clear();
  bool same = !running && hasLastAuto_;
  for (int i = 0; i < 4 && same; i++) if (std::hypot(a[i][0] - lastAuto_[i][0], a[i][1] - lastAuto_[i][1]) >= 0.02) same = false;
  if (same) return;
  for (int i = 0; i < 4; i++) { lastAuto_[i][0] = a[i][0]; lastAuto_[i][1] = a[i][1]; }
  hasLastAuto_ = true;
  if (setAnchors(a, "auto")) io_->info("The new layout matches the old one (no anchor was moved): the rover keeps what it has learned.");
  io_->saveAnchors(anchors_);
  lastFix_ = Fix();
  std::string msg = "Anchors received from A0:";
  for (int i = 0; i < 4; i++) msg += "  A" + std::to_string(i) + "=(" + f2(anchors_[i][0]) + ", " + f2(anchors_[i][1]) + ")";
  io_->info(msg);
  if (running) { io_->info("Auto-calibration finished."); setCalib(now, "done", nullptr); }
  io_->wsSend(-1, configMsg(), true);
}

// ---------------------------------------------------------------- one UWB ranging cycle -> position
void RoverCore::onReport(uint32_t now, uint8_t seq, uint8_t mask, const int16_t cm[4]) {
  clock_ = now;
  lastReportAt_ = now; everReport_ = true;
  double slant[4];
  if (!cfg_.useKalman) {                       // old way: median of 3 + smoothing per distance (smooth but ~0.4 s late)
    for (int i = 0; i < 4; i++) {
      const bool valid = ((mask >> i) & 1) && cm[i] > 0;
      double v; slant[i] = filters_[i].update(valid ? cm[i] / 100.0 : -1, v) ? v : NAN;
    }
  } else {                                     // Kalman: the raw distances; the filter does the smoothing on the position
    int nValid = 0;
    for (int i = 0; i < 4; i++) { const bool valid = ((mask >> i) & 1) && cm[i] > 0; slant[i] = valid ? cm[i] / 100.0 : NAN; nValid += valid; }
    // a distance far from where the filter expects the rover (reflection / blocked anchor) is left out, if 3 others remain
    if (kf_.ready() && hasAnchors_ && nValid >= 4) {
      double ex, ey; kf_.estimate(now / 1000.0, ex, ey);
      int worst = -1; double worstErr = 0;
      for (int i = 0; i < 4; i++) {
        const double exp = std::sqrt((ex - rel_[i][0]) * (ex - rel_[i][0]) + (ey - rel_[i][1]) * (ey - rel_[i][1]) + heightDiff_ * heightDiff_);
        const double e = std::fabs(slant[i] - exp);
        if (e > worstErr) { worstErr = e; worst = i; }
      }
      if (worst >= 0 && worstErr > 0.6) slant[worst] = NAN;
    }
  }
  double yaw = 0, rate = 0; const bool g = gyroNow(yaw, rate);
  unsigned rec = 0, spk = 0, dc = 0, dn = 0; io_->health(rec, spk, dc, dn);
  io_->log("PKT " + std::to_string(now) + " " + std::to_string(seq) + " " + (g ? f1(yaw) + " " + f1(rate) : std::string("- -")) + " 0 " +
           std::to_string(rec) + " " + std::to_string(spk) + " " + std::to_string(cm[0]) + " " + std::to_string(cm[1]) + " " +
           std::to_string(cm[2]) + " " + std::to_string(cm[3]));
  Fix f; f.valid = true; f.seq = seq; f.mask = mask; f.ts = now;
  // The page shows each anchor's distance (along the floor). A single missed reply is normal radio life: the last
  // distance stays on the page for up to 0.6 s, so an anchor only turns grey when it is really gone. (The position
  // itself uses only the replies of this cycle.)
  double shown[4];
  for (int i = 0; i < 4; i++) {
    if (std::isfinite(slant[i])) { hasSlant_[i] = true; lastSlant_[i] = slant[i]; lastSlantAt_[i] = now; shown[i] = slant[i]; }
    else shown[i] = hasSlant_[i] && now - lastSlantAt_[i] <= 600 ? lastSlant_[i] : NAN;
  }
  for (int i = 0; i < 4; i++) if (std::isfinite(shown[i])) {
    f.hasRange[i] = true;
    const double h2 = shown[i] * shown[i] - heightDiff_ * heightDiff_;
    f.ranges[i] = heightDiff_ ? (h2 > 0 ? std::sqrt(h2) : 0.02) : shown[i];
  }
  if (!hasAnchors_) f.reason = "Anchor positions have not been entered yet.";
  else {
    PosResult s = posSolve(rel_, slant, heightDiff_);
    if (s.ok && cfg_.useKalman) {
      // the position's uncertainty: distance noise (fit error) x geometry. Four anchors around the rover: ~5 cm;
      // three anchors in a poor geometry: up to 60 cm - the filter then hardly lets that position pull it away
      const double gf = geometryFactor(rel_, slant, s.dropped, s.x, s.y, heightDiff_);
      const double t = now / 1000.0, sigma = std::max(0.05, std::min(0.60, (0.04 + s.rms) * std::max(1.0, gf / 2.0)));
      const PosKF::Motion m = motionNow(now);
      bool accepted = true;
      if (!kf_.ready()) kf_.init(t, s.x, s.y, sigma);
      else { kf_.predict(t, m); accepted = kf_.update(s.x, s.y, sigma); }
      // two positions in a row rejected while driving: the heading assumption below is probably what is wrong (a single
      // rejected reading is just a reflection) - suspend it for 1.5 s
      if (!accepted && m == PosKF::DRIVING && kf_.rejectRun() >= 2) constraintOffUntil_ = now + 1500;
      // what the rover is doing makes the position much steadier:
      if (m == PosKF::STILL) kf_.zeroVelocity(0.01);                    // standing: not moving
      else if (m == PosKF::TURNING) kf_.zeroVelocity(0.05);             // turning on the spot: hardly moving
      else if (now >= constraintOffUntil_) {
        // driving: it moves along its heading (no sideways sliding) - but ONLY when that heading is trusted: known to
        // within 15 deg and from a fresh gyro reading. A wrong heading (e.g. after a gyro hiccup) must not pull the
        // position sideways; if it does, a rejected reading switches this off (above).
        double yaw, rate, psi; const NavStatus ns = nav_->status();
        if (gyroNow(yaw, rate) && gyroFresh_ && ns.offsetKnown && ns.offsetSigmaDeg <= 15.0 && nav_->mapHeading(yaw * D2R_C, psi))
          kf_.alongHeading(psi, 0.08);
      }
      kf_.limitSpeed();
      double x, y; kf_.estimate(t, x, y);
      f.ok = true; f.x = std::round(x * 1000) / 1000; f.y = std::round(y * 1000) / 1000; f.rms = std::round(s.rms * 1000) / 1000;
      f.used = s.used; f.dropped = s.dropped;
    } else if (s.ok) {
      double x = s.x, y = s.y;
      if (hasSmoothed_) {
        const double jump = std::hypot(x - smoothed_[0], y - smoothed_[1]);
        if (jump > JUMP_GATE_M && ++jumpStrikes_ < 3) { x = smoothed_[0]; y = smoothed_[1]; }
        else {
          jumpStrikes_ = 0;
          const double a = jump > JUMP_GATE_M ? 1 : SMOOTHING;
          x = smoothed_[0] + a * (x - smoothed_[0]); y = smoothed_[1] + a * (y - smoothed_[1]);
        }
      }
      hasSmoothed_ = true; smoothed_[0] = x; smoothed_[1] = y;
      f.ok = true; f.x = std::round(x * 1000) / 1000; f.y = std::round(y * 1000) / 1000; f.rms = std::round(s.rms * 1000) / 1000;
      f.used = s.used; f.dropped = s.dropped;
    } else if (!strcmp(s.reason, "few")) {
      f.reason = "Only " + std::to_string(s.used) + " of 4 anchors replied. At least 3 are needed.";
    } else f.reason = "The anchors that replied are in a straight line, so the position is ambiguous.";
  }
  lastFix_ = f;
  if (run_.active && f.ok && now - run_.startAt >= RUN_SKIP_MS && (!run_.closing || now - run_.endAt <= RUN_TAIL_MS) && run_.samples.size() < 600)
    run_.samples.push_back({now / 1000.0, f.x, f.y});
  io_->wsSend(-1, fixMsg(f), false);
  io_->log(f.ok ? "POS " + std::to_string(now) + " " + f3(f.x) + " " + f3(f.y) + " 1 " + std::to_string((int)std::lround(f.rms * 1000))
                : "POS " + std::to_string(now) + " - - 0 " + f.reason);
}

// The gyro heading. A reconnect of the MPU-6050 takes ~0.1 s: the last heading is used for up to 0.7 s (as the PC server
// did), so a short gyro hiccup no longer makes the rover stop, re-measure and turn again.
static const uint32_t GYRO_HOLD_MS = 700;
bool RoverCore::gyroNow(double &yawDeg, double &rateDps) {
  if (io_->gyro(yawDeg, rateDps)) { hasLastGyro_ = true; lastGyroYaw_ = yawDeg; lastGyroAt_ = clock_; gyroFresh_ = true; return true; }
  gyroFresh_ = false;
  if (hasLastGyro_ && clock_ - lastGyroAt_ <= GYRO_HOLD_MS) { yawDeg = lastGyroYaw_; rateDps = 0; return true; }
  return false;
}

// What the rover is doing (from its own motor commands): driving, or up to 0.6 s after a drive (still rolling/braking),
// turning on the spot, or standing still.
PosKF::Motion RoverCore::motionNow(uint32_t now) const {
  if (lastCmdMode_ == 2 || now - lastDriveAt_ < 600) return PosKF::DRIVING;
  return lastCmdMode_ == 1 ? PosKF::TURNING : PosKF::STILL;
}

bool RoverCore::mapHeadingDeg(double &deg) {
  double yaw, rate, h;
  if (!nav_ || !gyroNow(yaw, rate) || !nav_->mapHeading(yaw * D2R_C, h)) return false;
  deg = h / D2R_C; return true;
}

// ---------------------------------------------------------------- heading from a straight run driven by hand
// While arrow up / down is held, the positions (UWB) and the gyro yaw are collected. When the key is released, the
// direction actually driven is compared with the gyro yaw - the same measurement the navigation makes on its own
// straight legs. So an operator who drives the rover out by hand also tells it which way it faces.
void RoverCore::runStart(uint32_t now, char d) {
  run_ = Run(); run_.active = true; run_.d = d; run_.startAt = now;
}
void RoverCore::runEnd(uint32_t now) {
  if (run_.active && !run_.closing) { run_.closing = true; run_.endAt = now; }
}
void RoverCore::runFinish(uint32_t now) {
  const bool wasKnown = nav_->headingKnown();
  const bool used = nav_->learnHeadingFromRun(run_.samples, run_.sinS, run_.cosS, run_.nYaw, run_.d == 'b');
  if (used && !wasKnown) noteRover(now, "heading measured while you drove it by hand - the rover now knows which way it faces.");
  else if (!used && !wasKnown && run_.samples.size() >= 4)
    io_->info("Manual run too short or not straight enough to measure the heading (drive straight for about 2 s).");
  run_ = Run();
}

// ---------------------------------------------------------------- the web page
void RoverCore::onPageConnect(uint32_t now, int client) {
  io_->wsSend(client, configMsg(), true);
  io_->wsSend(client, calibMsg(now), true);
  if (lastFix_.valid) io_->wsSend(client, fixMsg(lastFix_), true);
  io_->wsSend(client, settingsMsg(), true);
  const bool online = everReport_ && now - lastReportAt_ <= ROVER_ONLINE_TIMEOUT_MS;
  io_->wsSend(client, std::string("{\"type\":\"nav\",\"target\":null,\"navState\":\"") + (nav_ ? nav_->navState() : "idle") +
                      "\",\"distance\":null,\"headingDeg\":null,\"bearingDeg\":null,\"left\":0,\"right\":0,\"rover\":{\"online\":" +
                      (online ? "true" : "false") + "}}", true);
}

std::string RoverCore::manualUpdate(uint32_t now, char d) {
  if (!d) { if (manual_.on) io_->info("Manual drive: released"); manual_.on = false; runEnd(now); return ""; }
  if (!strchr("fblr", d)) return "Unknown direction.";
  if (!strcmp(calib_.state, "running")) return "The anchors are calibrating - manual drive is possible when it has finished.";
  double yaw, rate;
  if (!gyroNow(yaw, rate)) return "No gyro heading from the rover.";
  if (hasTarget_) { hasTarget_ = false; io_->info("Target cancelled: manual drive."); io_->log("EVT " + std::to_string(now) + " target cancelled by manual drive"); }
  yaw = wrapDeg(yaw);
  if (!manual_.on || manual_.d != d) {
    runEnd(now);
    if (run_.closing) runFinish(now);                     // a new key: close the old run first
    if (d == 'f' || d == 'b') runStart(now, d);
    manual_.on = true; manual_.d = d; manual_.at = now; manual_.yawDeg = yaw;
    manual_.turnDeg = wrapDeg(yaw + (d == 'l' ? 90 : d == 'r' ? -90 : 0));
    io_->info(std::string("Manual drive: ") + (d == 'f' ? "forward" : d == 'b' ? "back" : d == 'l' ? "turn left" : "turn right"));
  } else manual_.at = now;
  return "";
}

bool RoverCore::manualCommand(uint32_t now, int &m, double &yawDeg, int &v) {
  if (!manual_.on) return false;
  if (now - manual_.at > MANUAL_HOLD_MS) { manual_.on = false; runEnd(now); return false; }   // the page stopped confirming: stop
  if (manual_.d == 'f' || manual_.d == 'b') { m = 2; yawDeg = manual_.yawDeg; v = (manual_.d == 'f' ? 1 : -1) * settings_.driveSpeed; return true; }
  double yaw, rate;
  if (gyroNow(yaw, rate) && std::fabs(wrapDeg(manual_.turnDeg - yaw)) < 45) manual_.turnDeg = wrapDeg(manual_.turnDeg + (manual_.d == 'l' ? 90 : -90));
  m = 1; yawDeg = manual_.turnDeg; v = 0;
  return true;
}

void RoverCore::onPageMessage(uint32_t now, int client, const std::string &text) {
  clock_ = now;
  std::string type;
  if (!jStr(text, "type", type)) return;
  if (type == "setAnchors") {
    double a[4][2];
    std::string err = jAnchors(text, a) ? validateAnchors(a) : "Exactly 4 anchors are required.";
    if (!err.empty()) { ack(client, "anchors", false, err); return; }
    setAnchors(a, "manual");
    io_->saveAnchors(anchors_);
    lastFix_ = Fix();
    io_->info("Anchors set by hand on the page.");
    ack(client, "anchors", true, "");
    io_->wsSend(-1, configMsg(), true);
  } else if (type == "recalibrate") {
    if (!strcmp(calib_.state, "off")) ack(client, "calib", false, "Automatic calibration is switched off (AUTO_ANCHORS 0 in the sketch).");
    else if (calib_.awaitingAck) ack(client, "calib", false, "The calibration order was just sent - waiting for A0 to confirm it.");
    else { startRecalibration(now, "button on the page"); ack(client, "calib", true, ""); }
  } else if (type == "setTarget") {
    if (!strcmp(calib_.state, "running")) { ack(client, "target", false, "Auto-calibration is running. Wait until it has finished, then click the target again."); return; }
    if (!hasAnchors_) { ack(client, "target", false, "Set the anchor positions first."); return; }
    double x, y;
    if (!jNum(text, "x", x) || !jNum(text, "y", y) || std::fabs(x) > MAX_COORD_M || std::fabs(y) > MAX_COORD_M) {
      ack(client, "target", false, "Target X/Y must be numbers (metres)."); return;
    }
    manual_.on = false;
    if (run_.active) { runEnd(now); runFinish(now); }      // use a manual run that just ended before planning
    hasTarget_ = true; target_ = P2{x, y};
    io_->info("Target set: (" + f2(x) + ", " + f2(y) + ")");
    io_->log("EVT " + std::to_string(now) + " target set " + f3(x) + " " + f3(y));
    ack(client, "target", true, "");
  } else if (type == "setSettings") {
    CoreSettings v = settings_;
    struct { const char *key; int lo, hi; int *field; } L[] = {
      {"driveSpeed", 85, 255, &v.driveSpeed}, {"approachSpeed", 85, 255, &v.approachSpeed}, {"turnRate", 15, 120, &v.turnRate}, {"arriveCm", 5, 50, &v.arriveCm}};
    for (auto &l : L) {
      double n;
      if (text.find(std::string("\"") + l.key + "\"") == std::string::npos) continue;
      if (!jNum(text, l.key, n) || n < l.lo || n > l.hi) { ack(client, "settings", false, std::string(l.key) + " must be between " + std::to_string(l.lo) + " and " + std::to_string(l.hi) + "."); return; }
      *l.field = (int)std::lround(n);
    }
    if (v.approachSpeed > v.driveSpeed) v.approachSpeed = v.driveSpeed;
    settings_ = v; applySettings(); io_->saveSettings(settings_);
    io_->info("Rover settings: straight " + std::to_string(settings_.driveSpeed) + ", near target " + std::to_string(settings_.approachSpeed) +
              ", turning " + std::to_string(settings_.turnRate) + " deg/s, arrive within " + std::to_string(settings_.arriveCm) + " cm.");
    io_->wsSend(-1, settingsMsg(), true);
    ack(client, "settings", true, "");
  } else if (type == "manual") {
    std::string d; char dc = 0;
    if (jStr(text, "d", d) && !d.empty()) dc = d[0];
    std::string err = manualUpdate(now, dc);
    if (!err.empty()) ack(client, "manual", false, err);
  } else if (type == "cancelTarget") {
    hasTarget_ = false; manual_.on = false;
    io_->info("Target cancelled");
    ack(client, "target", true, "");
  }
}

// ---------------------------------------------------------------- 10 times per second
static const char *DIAG_TEXT(unsigned code) {
  switch (code) {
    case 1: return "told to turn on the spot, the rover turned the WRONG WAY, so its motors were stopped (target cancelled). Check the wiring with RoverWiringTest: \"f\" must drive all four wheels forward (else LEFT_DIR / RIGHT_DIR or the motor wires), then \"l\" must turn LEFT (else SWAP_SIDES 1).";
    case 2: return "told to turn on the spot, the rover did NOT rotate, so its motors were stopped (target cancelled). Most likely ONE side runs backwards: lift the rover, type \"w\" in the Serial Monitor and swap the wires of any wheel that turns backwards. Otherwise a wheel is blocked or TURN_MIN_PWM is too low.";
    case 3: return "driving straight, the rover could not hold its heading, so its motors were stopped (target cancelled). Most likely ONE side runs backwards: lift the rover, type \"w\" in the Serial Monitor and swap the wires of any wheel that turns backwards.";
    default: return nullptr;
  }
}

void RoverCore::tick(uint32_t now) {
  clock_ = now;
  calibWatch(now);
  // rover health: gyro recoveries, gyro lost, wiring self-check findings
  unsigned rec = 0, spk = 0, dc = 0, dn = 0; io_->health(rec, spk, dc, dn);
  if (rec > lastRecoveries_) noteRover(now, "the gyro (MPU-6050) connection dropped and was recovered automatically (" + std::to_string(rec) +
                                            " time(s) since start-up). If this repeats: solder or shorten the MPU-6050 wires, twist SDA/SCL with GND, keep them away from the motor wires.");
  lastRecoveries_ = rec;
  if (!diagInit_) { diagInit_ = true; lastDiagCount_ = dn; }
  else if (dn != lastDiagCount_) {
    lastDiagCount_ = dn;
    const char *t = DIAG_TEXT(dc);
    if (t) {
      noteRover(now, t);
      if (hasTarget_) { hasTarget_ = false; io_->wsSend(-1, std::string("{\"type\":\"ack\",\"for\":\"target\",\"ok\":false,\"error\":") + esc(std::string("Stopped: ") + t) + "}", true); }
    }
  }
  // a turn that needed a lot of power to start: the battery is probably low (that also makes turns jerky and the
  // heading less accurate) - told once, and again at most every 2 minutes while it stays like that
  const int tp = io_->turnPower();
  if (tp >= 150 && (!battNoted_ || now - lastBattNoteAt_ > 120000)) {
    battNoted_ = true; lastBattNoteAt_ = now;
    noteRover(now, "LOW BATTERY? Turning needed high motor power (PWM " + std::to_string(tp) + ") to start. Charge the battery: a low battery makes turns jerky and the heading less accurate.");
  } else if (tp > 0 && tp < 140) battNoted_ = false;
  // A0's timing beacon: told once when it has been missing for 1.5 s (the rover keeps ranging on its own clock meanwhile)
  // and once when it is back - so a problem with A0 (power, Wi-Fi, a second server talking to it) is visible at once
  const uint32_t ba = io_->beaconAgeMs();
  if (!isCalibrating() && ba > 1500 && ba != 0xFFFFFFFFUL && !beaconNoted_) {
    beaconNoted_ = true;
    noteRover(now, "A0 TIMING BEACON MISSING for " + std::to_string(ba / 1000) + " s: the rover keeps measuring on its own clock. Check A0's power, and that no second server (old PC server) is running.");
  } else if (ba < 500 && beaconNoted_) { beaconNoted_ = false; noteRover(now, "A0's timing beacon is back."); }
  double yawDeg = 0, rateDps = 0;
  const bool gyroOk = gyroNow(yawDeg, rateDps);
  if (lastGyroOk_ == 1 && !gyroOk) noteRover(now, "no gyro heading right now (MPU-6050 lost) - the rover stops and waits; the firmware is reconnecting.");
  lastGyroOk_ = gyroOk ? 1 : 0;

  if (run_.active) {
    if (!run_.closing && gyroOk && manual_.on && now - run_.startAt > 300) {
      run_.sinS += std::sin(yawDeg * D2R_C); run_.cosS += std::cos(yawDeg * D2R_C); run_.nYaw++;
    }
    if (run_.closing && now - run_.endAt > RUN_TAIL_MS + 100) runFinish(now);
  }
  const bool roverOnline = everReport_ && now - lastReportAt_ <= ROVER_ONLINE_TIMEOUT_MS;
  const bool haveFix = lastFix_.valid && lastFix_.ok && now - lastFix_.ts <= TUNE.STALE_FIX_MS;
  P2 pos{lastFix_.x, lastFix_.y};
  if (haveFix && cfg_.useKalman && kf_.ready()) kf_.estimate(now / 1000.0, pos.x, pos.y);   // where it is NOW, not 0.1 s ago
  NavGyroIn gin; gin.yaw = yawDeg * D2R_C; gin.rate = rateDps * D2R_C; gin.hasEpoch = true; gin.epoch = 1; gin.resetReason = cfg_.resetReason;
  NavOut cmd = nav_->tick(haveFix ? &pos : nullptr, hasTarget_ ? &target_ : nullptr, now, gyroOk ? &gin : nullptr);
  int m = !strcmp(cmd.mode, "turn") ? 1 : !strcmp(cmd.mode, "drive") ? 2 : 0;
  double y = m != 0 && cmd.hasYawTarget ? cmd.yawTargetDeg : 0;
  int v = m == 2 ? (int)std::max(-255.0, std::min(255.0, std::round(cmd.speed))) : 0;
  const char *state = cmd.navState;
  int mm; double my; int mv;
  if (manualCommand(now, mm, my, mv)) { m = mm; y = my; v = mv; state = "manual"; }
  if (lastNavState_ != state) {
    io_->log("EVT " + std::to_string(now) + " state " + (lastNavState_.empty() ? "null" : lastNavState_) + " -> " + state + (cmd.hasReason ? " (" + cmd.reason + ")" : ""));
    if (!strcmp(state, "arrived") && hasTarget_) io_->info("Target reached (" + f2(target_.x) + ", " + f2(target_.y) + "): rover stopped.");
    lastNavState_ = state;
  }
  if (!strcmp(cmd.navState, "probing") && !probeNoted_) {
    probeNoted_ = true;
    noteRover(now, "heading not known yet: the rover first drives about 0.5 m STRAIGHT AHEAD to measure it (keep the space in front of it clear).");
  }
  if (nav_->headingKnown() && !headingWasKnown_) {
    double hd; if (mapHeadingDeg(hd)) noteRover(now, "heading measured: the rover faces " + f1(hd) + " deg (0 = towards A1, 90 = towards the +Y side).");
  }
  headingWasKnown_ = nav_->headingKnown();
  const NavStatus g = nav_->status();
  if (g.turnMismatch && !turnMismatchWarned_) { turnMismatchWarned_ = true; io_->info("The rover turned AWAY from the target direction: check SWAP_SIDES / LEFT_DIR / RIGHT_DIR (test with t90)."); }
  if (!g.turnMismatch) turnMismatchWarned_ = false;
  const std::string reason = cmd.hasReason ? cmd.reason : "";
  if (!reason.empty() && reason != lastNavReason_) io_->info("Navigation: " + reason);
  lastNavReason_ = reason;
  if (g.hasLastEvent && g.lastEvent != lastNavEvent_) noteRover(now, g.lastEvent);
  lastNavEvent_ = g.hasLastEvent ? g.lastEvent : "";

  io_->motors(m, y, v, settings_.turnRate);            // straight to the motor loop: no Wi-Fi in between
  lastCmdMode_ = m;
  if (m == 2 && v != 0) lastDriveAt_ = now;
  io_->log("CMD " + std::to_string(now) + " " + (m == 1 ? "turn" : m == 2 ? "drive" : "stop") + " " + f1(y) + " " + std::to_string(v) + " " + state + " " +
           (cmd.hasDistance ? num(cmd.distance) : std::string("-")));
  std::string s = "{\"type\":\"nav\",\"target\":";
  s += hasTarget_ ? "[" + num(target_.x) + "," + num(target_.y) + "]" : "null";
  s += std::string(",\"navState\":\"") + state + "\",\"distance\":" + (cmd.hasDistance ? num(cmd.distance) : "null") +
       ",\"reason\":" + (cmd.hasReason ? esc(cmd.reason) : "null") + ",\"mode\":\"" + (m == 1 ? "turn" : m == 2 ? "drive" : "stop") + "\",\"speed\":" + std::to_string(v) +
       ",\"headingDeg\":" + (cmd.hasHeading ? num(cmd.headingDeg) : "null") + ",\"bearingDeg\":" + (cmd.hasBearing ? num(cmd.bearingDeg) : "null") +
       ",\"left\":0,\"right\":0,\"rover\":{\"online\":" + (roverOnline ? "true" : "false") + ",\"note\":" + (hasRoverNote_ ? esc(roverNote_) : "null") +
       ",\"battV\":null,\"lifted\":false}}";
  if (s != lastNavMsg_ || now - lastNavSentAt_ >= 500) { io_->wsSend(-1, s, false); lastNavMsg_ = s; lastNavSentAt_ = now; }
}
