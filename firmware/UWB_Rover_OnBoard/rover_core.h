// ============================================================================================================
// rover_core.h - THE SERVER, NOW ON THE ROVER: everything server.js did on the PC, in plain C++.
//   * takes the four UWB distances of every ranging cycle -> filters them -> 3-D position -> "fix" for the web page
//   * runs the navigation 10 times per second and drives the motors (directly - no Wi-Fi in between any more)
//   * the auto-calibration with anchor A0 (A0 still sends its layout over Wi-Fi, exactly as it did to the PC)
//   * the web page's messages: target, stop, manual drive (arrow keys), rover settings, anchors, re-calibration
//   * the session log (PKT / POS / CMD / EVT lines, same format as before)
// Everything that touches the hardware (Wi-Fi, web server, motors, flash memory) goes through CoreIO, so this file can
// also be compiled and tested on a PC.
// ============================================================================================================
#pragma once
#include <string>
#include <cstdint>
#include <cstring>
#include "rover_nav.h"
#include "rover_pos.h"
#include "rover_kf.h"

struct CoreSettings { int driveSpeed = 115, approachSpeed = 98, turnRate = 75, arriveCm = 20; };

struct CoreConfig {                   // fixed settings (from the top of the sketch)
  double anchorHeightM = 1.319, tagHeightM = 0.245;
  bool hasStartHeading = false; double startHeadingDeg = 0;    // false = the rover may face ANY way at power-on: it
                                                               // measures its heading itself (short straight run, or
                                                               // while driven by hand); true = it faces startHeadingDeg
  bool hasCarriedHeading = false; double carriedHeadingDeg = 0; // heading kept over an ESP32 restart (brownout, crash)
  double tagOffsetX = 0, tagOffsetY = 0;                       // tag position from the turning centre (forward, left)
  bool autoAnchors = true;                                     // A0 sends the anchor layout
  bool calibrateOnStart = true;                                // ask A0 to measure the anchors again after every start
  double calibWaitA0S = 30;                                    // then use the saved layout if A0 is not heard
  int maxLayoutRmsCm = 15;
  int resetReason = 0;                                         // why the ESP32 started (esp_reset_reason)
  bool useKalman = true;                                       // position filter: Kalman (smooth, no lag) or the old smoothing
};

class CoreIO {                        // the hardware side (rover_server.cpp on the ESP32, a test program on a PC)
 public:
  virtual ~CoreIO() {}
  virtual void wsSend(int client, const std::string &text, bool important) = 0;   // client -1 = every open page
  virtual void sendToA0(const std::string &text, bool a0Known, uint32_t a0Ip) = 0;  // UDP port 4212 (to A0, or broadcast)
  virtual void motors(int mode, double yawDeg, int speed, int turnRate) = 0;       // 0 stop, 1 turn to yaw, 2 drive holding yaw
  virtual bool gyro(double &yawDeg, double &rateDps) = 0;                          // false = no gyro heading right now
  virtual void health(unsigned &recoveries, unsigned &spikes, unsigned &diagCode, unsigned &diagCount) = 0;
  virtual int turnPower() { return 0; }                    // PWM the last turn needed to break loose (0 = unknown)
  virtual uint32_t beaconAgeMs() { return 0; }             // ms since A0's timing beacon was heard (0 = unknown)
  virtual void saveSettings(const CoreSettings &s) = 0;
  virtual void saveAnchors(const double a[4][2]) = 0;
  virtual void log(const std::string &line) = 0;          // one line of the session log
  virtual void info(const std::string &line) = 0;         // a message for the Serial Monitor
};

class RoverCore {
 public:
  void begin(CoreIO *io, const CoreConfig &cfg, const CoreSettings *saved, const double (*savedAnchors)[2], uint32_t now);
  void onReport(uint32_t now, uint8_t seq, uint8_t mask, const int16_t cm[4]);   // one UWB ranging cycle of the tag
  void onA0(uint32_t now, const std::string &text, uint32_t ip);               // UDP from anchor A0
  void onPageConnect(uint32_t now, int client);
  void onPageMessage(uint32_t now, int client, const std::string &text);
  void tick(uint32_t now);                                                     // every 100 ms
  bool hasTarget() const { return hasTarget_; }
  bool isCalibrating() const { return !strcmp(calib_.state, "running"); }
  bool mapHeadingDeg(double &deg);          // which way the rover faces on the map (false while not known yet)

 private:
  struct Calib { const char *state = "running"; bool hasNote = false; std::string note; uint32_t since = 0;
                 bool a0Known = false; uint32_t a0Ip = 0; uint32_t lastA0At = 0; bool needRestart = false;
                 bool awaitingAck = false; unsigned long nonce = 0; uint32_t cmdAt = 0, lastSendAt = 0; bool slowNoted = false; };
  struct Fix { bool valid = false; uint32_t seq = 0, mask = 0; bool hasRange[4] = {false, false, false, false}; double ranges[4] = {0, 0, 0, 0};
               uint32_t ts = 0; bool ok = false; double x = 0, y = 0, rms = 0; int used = 0, dropped = -1; std::string reason; };
  struct Manual { bool on = false; char d = 0; uint32_t at = 0; double yawDeg = 0, turnDeg = 0; };
  struct Run {        // a straight run driven by hand (arrow up / down): used to learn which way the rover faces
    bool active = false, closing = false; char d = 0; uint32_t startAt = 0, endAt = 0;
    std::vector<std::array<double, 3>> samples; double sinS = 0, cosS = 0; int nYaw = 0; };
  void runStart(uint32_t now, char d);
  void runEnd(uint32_t now);
  void runFinish(uint32_t now);

  void newNav();
  std::string validateAnchors(const double a[4][2]) const;
  bool setAnchors(const double a[4][2], const char *source);
  std::string configMsg() const;
  std::string calibMsg(uint32_t now) const;
  std::string settingsMsg() const;
  std::string fixMsg(const Fix &f) const;
  void setCalib(uint32_t now, const char *state, const char *note);
  void sendRestartToA0(uint32_t now);
  void startRecalibration(uint32_t now, const char *why);
  void calibWatch(uint32_t now);
  void applySettings();
  void noteRover(uint32_t now, const std::string &text);
  void ack(int client, const char *what, bool ok, const std::string &error);
  std::string manualUpdate(uint32_t now, char d);
  bool manualCommand(uint32_t now, int &m, double &yawDeg, int &v);
  bool gyroNow(double &yawDeg, double &rateDps);

  CoreIO *io_ = nullptr;
  CoreConfig cfg_;
  CoreSettings settings_;
  double heightDiff_ = 1.074;
  bool hasAnchors_ = false; double anchors_[4][2] = {{0}}, rel_[4][2] = {{0}}; std::string source_;
  bool hasLastAuto_ = false; double lastAuto_[4][2] = {{0}}; std::string lastAnchorWarn_;
  RangeFilter filters_[4];
  NavController *nav_ = nullptr;
  bool hasTarget_ = false; P2 target_;
  bool hasSmoothed_ = false; double smoothed_[2] = {0, 0}; int jumpStrikes_ = 0;
  PosKF kf_; int lastCmdMode_ = 0; uint32_t lastDriveAt_ = 0;
  double lastSlant_[4] = {0, 0, 0, 0}; uint32_t lastSlantAt_[4] = {0, 0, 0, 0}; bool hasSlant_[4] = {false, false, false, false};
  uint32_t lastBattNoteAt_ = 0; bool battNoted_ = false; bool beaconNoted_ = false;
  uint32_t clock_ = 0;                                  // time of the current call (ms)
  bool gyroFresh_ = false;                              // the last gyro value was a real reading (not bridged)
  uint32_t constraintOffUntil_ = 0;                     // heading assumption suspended (a position was rejected)
  bool hasLastGyro_ = false; double lastGyroYaw_ = 0; uint32_t lastGyroAt_ = 0;   // for bridging short gyro gaps
  std::string lastNavMsg_; uint32_t lastNavSentAt_ = 0;
  PosKF::Motion motionNow(uint32_t now) const;
  Fix lastFix_;
  Calib calib_;
  Manual manual_;
  Run run_;
  bool headingWasKnown_ = false, probeNoted_ = false;
  uint32_t lastReportAt_ = 0; bool everReport_ = false;
  bool hasRoverNote_ = false; std::string roverNote_;
  std::string lastNavState_, lastNavReason_, lastNavEvent_;
  bool turnMismatchWarned_ = false;
  unsigned lastRecoveries_ = 0, lastDiagCount_ = 0; bool diagInit_ = false; int lastGyroOk_ = -1;
};
