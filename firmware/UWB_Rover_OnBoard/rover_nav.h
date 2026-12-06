// ============================================================================================================
// rover_nav.h - NAVIGATION of the UWB rover (turn to face the target, drive straight, stop within 10 cm)
//
// This is a line-by-line C++ port of server/navigation.js (v1.11). It runs on the rover's ESP32 now instead of the PC,
// with the same states, the same numbers (TUNE) and the same decisions. It is plain C++ (no Arduino functions), so it
// can also be compiled and tested on a PC.
//
// Called 10 times per second with the rover position (tag, metres, map frame = anchors), the target, the time in ms
// and the gyro (yaw and turn rate, radians). Returns what the motors should do: stop / turn to a yaw / drive holding a yaw.
// ============================================================================================================
#pragma once
#include <string>
#include <vector>
#include <cmath>
#include <array>

struct NavTune {
  double ARRIVE_RADIUS_M = 0.20, ARRIVE_MARGIN_MAX_M = 0.02;
  double ARRIVE_ENTERED_TOL_M = 0.05;   // entered the radius while driving: also 'arrived' if it then coasted up to 5 cm past its edge
  double STOP_AT_TARGET_M = 0.04;       // practically on the target: stop
  double START_SNAP_DEG = 6.0;          // a leg starts holding the EXACT wanted heading if the rover is within this of it
  double STRAIGHT_CORR_FRAC = 0.75;     // short correction and the target within 0.75 x radius of the rover's line: no turn
  double CREEP_SPEED = 94;              // PWM of short corrections (slow; raised by itself if the rover does not move)
  double NEAR_ACCEPT_FACTOR = 1.5;      // after two corrections, within 1.5 x radius counts as arrived (no more back-and-forth)
  double PASSING_M = 0.02;              // inside the radius and already 2 cm further away than its closest point: stop (never drive past)
  int    MAX_LEGS = 6;
  double CORRECTION_ZONE_M = 0.60, NEAR_RADIUS_M = 0.25, MIN_LEG_M = 0.03;
  int    NO_IMPROVE_LEGS = 3;
  double IMPROVE_M = 0.015;
  double SETTLE_WAIT_MS = 400, SETTLE_AVG_FAR_MS = 500, SETTLE_AVG_NEAR_MS = 1500, SETTLE_NEAR_MAX_MS = 2500;
  double SETTLE_TARGET_SIGMA_M = 0.025, SETTLE_NEAR_M = 0.8;
  int    SETTLE_MIN_FIXES = 3;
  double ALIGN_DONE_DEG = 3.0, ALIGN_STILL_DPS = 6, ALIGN_HOLD_MS = 200, ALIGN_TIMEOUT_MS = 8000;
  double ALIGN_ACCEPT_DEG = 4.0, ALIGN_ACCEPT_MS = 1500, ALIGN_MISMATCH_DEG = 30, ALIGN_MISMATCH_MS = 2500;
  double POST_TURN_SETTLE_DEG = 45, REVERSE_MAX_M = 0.50, TURN_COST_M_PER_RAD = 0.25;
  double DRIVE_SPEED = 115, APPROACH_SPEED = 98, APPROACH_M = 1.50, APPROACH_SPEED_GUESS_MS = 0.30;
  double STOP_LAG_S = 0.20, STOP_ADJ_GAIN = 0.5, STOP_ADJ_MAX_M = 0.25, STOP_LEAD_MIN_M = 0.02, STOP_LEAD_MAX_M = 0.35;
  double ALONG_FIT_MS = 1200, OPEN_LOOP_PAST_M = 0.08, OPEN_LOOP_MAX_M = 0;
  int    HOP_MIN_POINTS = 3;
  double HOP_DECAY = 0.85, HOP_START_S = 0.12, HOP_MIN_SPEED_MS = 0.10, HOP_MAX_S = 2.5;
  double XT_GAIN_DEG_PER_M = 12, XT_I_DEG_PER_M_S = 0, XT_I_MAX_DEG = 0, XT_MAX_DEG = 8, YAW_CMD_SLEW_DPS = 10;
  double XT_FREEZE_M = 0.30, XT_FILTER = 0.2, REPLAN_XT_M = 0.40, REPLAN_MIN_INTERVAL_MS = 1500, REPLAN_MAX_TURN_DEG = 25;
  double HARD_XT_M = 0.50, REALIGN_DEG = 25, REALIGN_CONFIRM_MS = 400, REALIGN_MIN_DIST_M = 0.50;
  double DIVERGE_CHECK_M = 0.50, DIVERGE_DEG = 60, HEADING_SURE_DEG = 12, DIVERGE_UNSURE_M = 0.35;
  double CONFIRM_DIR_M = 0.40, CONFIRM_DIR_DEG = 20, WRONG_WAY_MIN_M = 0.35;
  double DRIVE_BLIND_MS = 1500, BLIND_ASSUMED_SPEED_MS = 0.5, BLIND_STOP_MARGIN_M = 0.15;
  double DRIVE_STALL_M = 0.08, DRIVE_STALL_MS = 5000, PROBE_M = 0.50, PROBE_TIMEOUT_MS = 6000;
  double OFFSET_PRESET_SIGMA_DEG = 10, OFFSET_CONTINUITY_SIGMA_DEG = 15, OFFSET_LIFT_SIGMA_DEG = 25;
  double OFFSET_TURN_SIGMA_FRAC = 0.01, OFFSET_MIN_SIGMA_DEG = 1.0, OFFSET_GATE_SIGMA = 3, OFFSET_RELIABLE_DEG = 4;
  double OFFSET_MAX_STEP_DEG = 8, LEARN_MIN_LEG_M = 0.40, LEARN_MAX_YAW_SPREAD_DEG = 8, UWB_SIGMA_FLOOR_M = 0.02;
  double LEG_MODEL_SIGMA_DEG = 1.5, REBOOT_CONTINUITY_MS = 15000, START_RADIUS_M = 0.6, LIFT_SETTLE_MS = 1500;
  double TAG_OFFSET_MIN_TURN_DEG = 30, TAG_OFFSET_KNOWN_RAD = 1.5, TAG_OFFSET_DECAY = 0.85, TAG_OFFSET_MAX_M = 0.40;
  double STALE_FIX_MS = 800, OVERALL_TIMEOUT_MS = 180000;
};
extern NavTune TUNE;     // one set of numbers for the whole rover (the rover settings change some of them)

struct P2 { double x = 0, y = 0; };

struct NavGyroIn {       // the gyro as the navigation sees it
  double yaw = 0, rate = 0;          // radians, rad/s (+ = counter-clockwise)
  bool hasEpoch = false; long epoch = 0;
  int resetReason = -1;              // -1 = unknown
  bool lifted = false;
};

struct NavOut {          // what the navigation wants the rover to do
  const char *mode = "stop";         // "stop", "turn", "drive"
  bool hasYawTarget = false; double yawTargetDeg = 0;
  double speed = 0, left = 0, right = 0;
  const char *navState = "idle";
  bool hasDistance = false; double distance = 0;
  bool hasHeading = false; double headingDeg = 0;
  bool hasBearing = false; double bearingDeg = 0;
  bool hasReason = false; std::string reason;
  int legs = 0;
};

struct NavStatus {       // a few learned values (for the log and the Serial Monitor)
  bool offsetKnown = false; double offsetDeg = 0, offsetSigmaDeg = 0;
  int disagreements = 0, corrections = 0, replans = 0;
  bool turnMismatch = false;
  bool hasLastEvent = false; std::string lastEvent;
  int stopAdjCm = 0;
};

class NavController {
 public:
  NavController(bool hasStartHeading, double startHeadingRad, bool hasStartPos, P2 startPos,
                bool hasTagOffset, P2 tagOffset, bool navPointCenter);
  NavOut tick(const P2 *pos, const P2 *target, double now, const NavGyroIn *gyro);
  const char *navState() const { return navState_; }
  NavStatus status() const;
  // ---- heading without a fixed start direction
  bool headingKnown() const { return offKnown_; }
  bool mapHeading(double gyroYawRad, double &headingRad) const {          // which way the rover faces on the map
    if (!offKnown_) return false;
    headingRad = std::remainder(gyroYawRad + offValue_, 2 * 3.14159265358979323846);
    return true;
  }
  // Learn the heading from a straight run driven some other way (e.g. by hand with the arrow keys): samples = (time s,
  // x, y) of the positions during the run, sinS / cosS / nYaw = sums of sin / cos of the gyro yaw while driving,
  // reverse = it drove backwards. Same rules as the navigation's own straight legs (>= 0.4 m, steady heading).
  // Returns true when the run was good enough to be used.
  bool learnHeadingFromRun(const std::vector<std::array<double, 3>> &samples, double sinS, double cosS, int nYaw, bool reverse);

 private:
  struct Hop { double w = 0, t = 0, d = 0, tt = 0, td = 0; int n = 0; };
  struct Anchor { P2 p; double sigma = 0; };
  struct Segment { bool hasAnchor = false; Anchor anchor; std::vector<std::array<double, 3>> samples;
                   double sinS = 0, cosS = 0; int nYaw = 0; bool hasStartedAt = false; double startedAt = 0; };
  struct Settle { double startedAt = 0; std::vector<double> xs, ys; bool hasAvgMs = false; double avgMs = 0;
                  bool afterTurn = false; bool hasPairFrom = false; P2 pairTag; double pairHeading = 0; };
  struct Align { P2 c0; double sigma0 = 0; P2 tag0; double heading0 = 0; P2 cT; double bearing = 0; bool reverse = false;
                 double legLen = 0, yawTarget = 0, startedAt = 0, startErr = 0; bool hasGoodSince = false;
                 double goodSince = 0; bool resettle = false; };
  struct Leg {
    P2 p0; bool hasCT = false; P2 cT; double bearing = 0; bool reverse = false; P2 u; double startedAt = 0;
    bool probe = false; double legLen = 0; std::vector<std::array<double, 2>> hist; double progA = 0, progAt = 0;
    bool hasYawCmd = false; double yawCmd = 0; bool hasLastPos = false; P2 lastPos; double xtI = 0, xtF = 0;
    bool hasXtLastAt = false; double xtLastAt = 0; double lastReplanAt = 0; bool hasSeg = false; Segment seg; P2 segStart;
    double driveStartedAt = 0; bool hasDriveTime = false; double driveTime = 0; bool hasOpenLoopT = false; double openLoopT = 0;
    bool hasEst = false; double estRemaining = 0, estSpeed = 0, estAt = 0; double holdYaw = 0;
    bool diverged = false, endedNormally = false, reachedTarget = false, replanned = false, dirConfirmed = false;
    bool hasDevSince = false; double devSince = 0; bool hasOffsetUsed = false; double offsetUsed = 0;
    bool hasYawCmdAt = false; double yawCmdAt = 0;
    bool hasMinIn = false; double minIn = 0;          // closest distance to the target while inside the stop radius
    double creepBoost = 0, creepAt = 0, creepA = 0;   // extra PWM for a creep move that does not get going
  };

  void setOffset(double v, double sigmaDeg);
  void hopLearn(int dir, double T, double d);
  bool hopTime(int dir, double L, double &out);
  double capHop(double t, double L);
  void event(const std::string &t) { hasLastEvent_ = true; lastEvent_ = t; }
  void learnTagOffset(P2 tag0, double h0, P2 tag1, double h1);
  void offsetMeasurement(double m, double sigma, bool confirmed);
  Segment newSegment(bool hasAnchor, Anchor a);
  void closeSegment(Leg &l, const Anchor *end, bool confirmed);
  bool measureSegment(const Segment &sg, const Anchor *end, bool reverse, bool confirmed);
  bool learnFromWrongWay(Leg &l, P2 endC, double endSigma, const NavGyroIn *gyro);
  void startSettle(double now);
  void startLeg(const Align &a, double now);
  void startProbe(P2 p0, double sigma0, double now, double gyroYaw);
  void afterSettle(P2 tagMed, double sigma, P2 target, double now, const NavGyroIn &gyro, const Settle &st);
  double blindRoomLeft(double now);
  NavOut out(const char *mode, const P2 *pos, const P2 *target, const NavGyroIn *gyro);
  P2 centreOf(P2 tagPos, double heading) const;

  // settings given at the start
  bool hasStartHeading_; double startHeading_; bool hasStartPos_; P2 startPos_; bool navPointCenter_;
  // the gyro-to-map heading offset (a scalar Kalman filter)
  bool offKnown_ = false; double offValue_ = 0, offP_ = 0;
  bool hasPendingOutlier_ = false; double pendingOutlier_ = 0;
  // where the tag sits on the rover (from the turning centre)
  double toX_ = 0, toY_ = 0, toA_[3] = {0, 0, 0}, toG_[2] = {0, 0}, toTurnRad_ = 0; bool toKnown_ = false;
  // state
  const char *navState_ = "idle";
  bool hasTargetKey_ = false; long long tkx_ = 0, tky_ = 0;
  bool hasEpoch_ = false; long epoch_ = 0; bool hasLastGyroAt_ = false; double lastGyroAt_ = 0;
  bool hasLastMapHeading_ = false; double lastMapHeading_ = 0;
  int legsDone_ = 0; double attemptStartedAt_ = 0, bestDist_ = INFINITY; int legsNoImprove_ = 0, nearLegs_ = 0;
  bool hasSettle_ = false, hasAlign_ = false, hasLeg_ = false; Settle settle_; Align align_; Leg leg_;
  bool hasLastPosAt_ = false; double lastPosAt_ = 0;
  bool hasLastDriveOut_ = false; NavOut lastDriveOut_;
  double stopAdj_ = 0;
  Hop hopF_, hopB_;
  bool hasVApproach_ = false; double vApproach_ = 0;
  bool hasLiftedSince_ = false; double liftedSince_ = 0; bool hasPutDownAt_ = false; double putDownAt_ = 0;
  double arriveR_ = 0.10;
  int disagreements_ = 0, corrections_ = 0, replans_ = 0; bool turnMismatch_ = false;
  bool hasFailReason_ = false; std::string failReason_;
  bool hasLastEvent_ = false; std::string lastEvent_;
};
