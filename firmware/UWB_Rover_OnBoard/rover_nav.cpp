// rover_nav.cpp - see rover_nav.h. Line-by-line port of server/navigation.js (v1.11); comments there explain each rule.
#include "rover_nav.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

NavTune TUNE;

static const double PI_D = 3.14159265358979323846;
static const double D2R = PI_D / 180.0;
static const int ESP_RST_POWERON_CODE = 1;

static double jsRound(double x) { return std::floor(x + 0.5); }                       // JavaScript Math.round
static double degOf(double r) { return jsRound((r / D2R) * 10) / 10; }                // deg(): 0.1 deg steps
static double wrapAngle(double a) { a = std::fmod(a + PI_D, 2 * PI_D); if (a < 0) a += 2 * PI_D; return a - PI_D; }
static double distP(P2 a, P2 b) { return std::hypot(b.x - a.x, b.y - a.y); }
static double clampD(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }
static double medianOf(std::vector<double> s) {
  std::sort(s.begin(), s.end()); size_t n = s.size();
  return n % 2 ? s[n >> 1] : (s[n / 2 - 1] + s[n / 2]) / 2;
}
static double madSigma(const std::vector<double> &arr, double med) {
  std::vector<double> d; d.reserve(arr.size());
  for (double v : arr) d.push_back(std::fabs(v - med));
  return 1.4826 * medianOf(d);
}
static double sig2(double d) { return (d * D2R) * (d * D2R); }
static P2 rot(double th, P2 v) { return P2{std::cos(th) * v.x - std::sin(th) * v.y, std::sin(th) * v.x + std::cos(th) * v.y}; }

NavController::NavController(bool hasStartHeading, double startHeadingRad, bool hasStartPos, P2 startPos,
                             bool hasTagOffset, P2 tagOffset, bool navPointCenter)
    : hasStartHeading_(hasStartHeading), startHeading_(startHeadingRad), hasStartPos_(hasStartPos), startPos_(startPos),
      navPointCenter_(navPointCenter) {
  if (hasStartHeading_) setOffset(startHeading_, TUNE.OFFSET_PRESET_SIGMA_DEG);
  if (hasTagOffset) {
    toX_ = tagOffset.x; toY_ = tagOffset.y;
    const double w = 4;
    toA_[0] = w; toA_[1] = 0; toA_[2] = w; toG_[0] = w * toX_; toG_[1] = w * toY_; toTurnRad_ = TUNE.TAG_OFFSET_KNOWN_RAD; toKnown_ = true;
  }
}

void NavController::setOffset(double v, double sigmaDeg) { offKnown_ = true; offValue_ = wrapAngle(v); offP_ = sig2(sigmaDeg); }
P2 NavController::centreOf(P2 tagPos, double heading) const { P2 o = rot(heading, P2{toX_, toY_}); return P2{tagPos.x - o.x, tagPos.y - o.y}; }

void NavController::hopLearn(int dir, double T, double d) {
  Hop &h = dir > 0 ? hopF_ : hopB_; const double k = TUNE.HOP_DECAY;
  h.w = h.w * k + 1; h.t = h.t * k + T; h.d = h.d * k + d; h.tt = h.tt * k + T * T; h.td = h.td * k + T * d; h.n++;
}
double NavController::capHop(double t, double L) {
  if (hasVApproach_ && vApproach_ > TUNE.HOP_MIN_SPEED_MS) t = std::min(t, L / (0.7 * vApproach_) + TUNE.HOP_START_S);
  return t;
}
bool NavController::hopTime(int dir, double L, double &out) {
  const Hop &h = dir > 0 ? hopF_ : hopB_;
  if (h.n >= TUNE.HOP_MIN_POINTS) {
    const double det = h.w * h.tt - h.t * h.t;
    if (det > 1e-6 * h.w * h.w) {
      const double a = (h.w * h.td - h.t * h.d) / det, b = (h.d - a * h.t) / h.w;
      if (a > TUNE.HOP_MIN_SPEED_MS) { out = capHop(clampD((L - b) / a, 0.1, TUNE.HOP_MAX_S), L); return true; }
    }
  }
  if (hasVApproach_ && vApproach_ > TUNE.HOP_MIN_SPEED_MS) { out = capHop(clampD(L / vApproach_ + TUNE.HOP_START_S, 0.1, TUNE.HOP_MAX_S), L); return true; }
  return false;
}

void NavController::learnTagOffset(P2 tag0, double h0, P2 tag1, double h1) {
  const double dTurn = std::fabs(wrapAngle(h1 - h0));
  if (dTurn < TUNE.TAG_OFFSET_MIN_TURN_DEG * D2R) return;
  const double c1 = std::cos(h1) - std::cos(h0), s1 = std::sin(h1) - std::sin(h0);
  const double M00 = c1, M01 = -s1, M10 = s1, M11 = c1;
  const double d0 = tag1.x - tag0.x, d1 = tag1.y - tag0.y, k = TUNE.TAG_OFFSET_DECAY;
  toA_[0] = k * toA_[0] + M00 * M00 + M10 * M10;
  toA_[1] = k * toA_[1] + M00 * M01 + M10 * M11;
  toA_[2] = k * toA_[2] + M01 * M01 + M11 * M11;
  toG_[0] = k * toG_[0] + M00 * d0 + M10 * d1;
  toG_[1] = k * toG_[1] + M01 * d0 + M11 * d1;
  const double det = toA_[0] * toA_[2] - toA_[1] * toA_[1];
  if (!(det > 1e-6)) return;
  const double ox = (toA_[2] * toG_[0] - toA_[1] * toG_[1]) / det;
  const double oy = (toA_[0] * toG_[1] - toA_[1] * toG_[0]) / det;
  if (std::hypot(ox, oy) > TUNE.TAG_OFFSET_MAX_M) return;
  toX_ = ox; toY_ = oy;
  toTurnRad_ = toTurnRad_ * k + dTurn;
  if (!toKnown_ && toTurnRad_ >= TUNE.TAG_OFFSET_KNOWN_RAD) {
    toKnown_ = true;
    char b[160]; snprintf(b, sizeof b, "tag position on the rover measured: %.0f cm forward, %.0f cm left of the turning centre", ox * 100, oy * 100);
    event(b);
  }
}

void NavController::offsetMeasurement(double m, double sigma, bool confirmed) {
  const double R = sigma * sigma;
  if (!offKnown_) { offKnown_ = true; offValue_ = m; offP_ = R; return; }
  const double diff = wrapAngle(m - offValue_);
  const double S = offP_ + R;
  if (diff * diff <= TUNE.OFFSET_GATE_SIGMA * TUNE.OFFSET_GATE_SIGMA * S) {
    const double K = offP_ / S;
    offValue_ = wrapAngle(offValue_ + clampD(K * diff, -TUNE.OFFSET_MAX_STEP_DEG * D2R, TUNE.OFFSET_MAX_STEP_DEG * D2R));
    offP_ = std::max((1 - K) * offP_, sig2(TUNE.OFFSET_MIN_SIGMA_DEG));
    hasPendingOutlier_ = false;
    return;
  }
  const bool twice = hasPendingOutlier_ && std::fabs(wrapAngle(m - pendingOutlier_)) < 15 * D2R;
  if (confirmed || twice) {
    disagreements_++;
    char b[120]; snprintf(b, sizeof b, "heading reference corrected by %g deg (measured while driving)", degOf(diff));
    event(b);
    offValue_ = m; offP_ = std::max(R, sig2(TUNE.OFFSET_MIN_SIGMA_DEG));
    hasPendingOutlier_ = false;
  } else { hasPendingOutlier_ = true; pendingOutlier_ = m; }
}

NavController::Segment NavController::newSegment(bool hasAnchor, Anchor a) {
  Segment s; s.hasAnchor = hasAnchor; if (hasAnchor) s.anchor = a; return s;
}

void NavController::closeSegment(Leg &l, const Anchor *end, bool confirmed) {
  if (!l.hasSeg) return;
  Segment sg = l.seg;
  l.hasSeg = false;
  if (!offKnown_) return;
  measureSegment(sg, end, l.reverse, confirmed);
}

bool NavController::learnHeadingFromRun(const std::vector<std::array<double, 3>> &samples, double sinS, double cosS, int nYaw, bool reverse) {
  Segment sg; sg.hasAnchor = false; sg.samples = samples; sg.sinS = sinS; sg.cosS = cosS; sg.nYaw = nYaw;
  return measureSegment(sg, nullptr, reverse, false);         // works whether the heading is known yet or not
}

// The direction actually driven (UWB) minus the gyro yaw during the run = the gyro-to-map heading offset.
bool NavController::measureSegment(const Segment &sg, const Anchor *end, bool reverse, bool confirmed) {
  if (sg.nYaw < 3) return false;
  const double R = std::hypot(sg.sinS, sg.cosS) / sg.nYaw;
  const double spread = std::sqrt(std::max(0.0, -2 * std::log(clampD(R, 1e-9, 1))));
  if (spread > TUNE.LEARN_MAX_YAW_SPREAD_DEG * D2R) return false;
  const double meanYaw = std::atan2(sg.sinS, sg.cosS);
  double dir, sigma;
  if (sg.hasAnchor && end) {
    const double len = distP(sg.anchor.p, end->p);
    if (len < TUNE.LEARN_MIN_LEG_M) return false;
    dir = std::atan2(end->p.y - sg.anchor.p.y, end->p.x - sg.anchor.p.x);
    sigma = std::hypot(sg.anchor.sigma, end->sigma) / len;
  } else {
    const auto &S = sg.samples;
    if (S.size() < 8) return false;
    double tm = 0, xm = 0, ym = 0;
    for (const auto &s : S) tm += s[0];
    tm /= S.size();
    for (const auto &s : S) xm += s[1];
    xm /= S.size();
    for (const auto &s : S) ym += s[2];
    ym /= S.size();
    double stt = 0, stx = 0, sty = 0;
    for (const auto &s : S) { stt += (s[0] - tm) * (s[0] - tm); stx += (s[0] - tm) * (s[1] - xm); sty += (s[0] - tm) * (s[2] - ym); }
    if (!(stt > 0)) return false;
    const double bx = stx / stt, by = sty / stt, sp = std::hypot(bx, by);
    const double len = sp * std::sqrt(12 * stt / S.size());
    if (len < TUNE.LEARN_MIN_LEG_M || sp < 0.02) return false;
    double res = 0;
    for (const auto &s : S) {
      const double ex = s[1] - (xm + bx * (s[0] - tm)), ey = s[2] - (ym + by * (s[0] - tm));
      res += ex * ex + ey * ey;
    }
    const double sRes = std::sqrt(res / (2 * std::max<double>(1, (double)S.size() - 2)));
    dir = std::atan2(by, bx);
    sigma = std::sqrt(3.0) * sRes / std::sqrt(stt) / sp;
  }
  if (reverse) dir = wrapAngle(dir + PI_D);
  sigma = std::hypot(sigma, TUNE.LEG_MODEL_SIGMA_DEG * D2R);
  offsetMeasurement(wrapAngle(dir - meanYaw), sigma, confirmed);
  return true;
}

bool NavController::learnFromWrongWay(Leg &l, P2 endC, double endSigma, const NavGyroIn *gyro) {
  const P2 start = l.segStart;
  const double len = distP(start, endC);
  if (len < TUNE.WRONG_WAY_MIN_M) return false;
  double meanYaw;
  if (l.hasSeg && l.seg.nYaw >= 3) meanYaw = std::atan2(l.seg.sinS, l.seg.cosS);
  else if (gyro) meanYaw = gyro->yaw;
  else return false;
  double dir = std::atan2(endC.y - start.y, endC.x - start.x);
  if (l.reverse) dir = wrapAngle(dir + PI_D);
  const double s0 = l.hasSeg && l.seg.hasAnchor ? l.seg.anchor.sigma : endSigma;
  const double sigma = std::hypot(std::hypot(s0, endSigma) / len, TUNE.LEG_MODEL_SIGMA_DEG * D2R);
  l.hasSeg = false;
  offsetMeasurement(wrapAngle(dir - meanYaw), sigma, true);
  return true;
}

void NavController::startSettle(double now) {
  settle_ = Settle(); settle_.startedAt = now; hasSettle_ = true;
  navState_ = "settling";
}

void NavController::startLeg(const Align &a, double now) {
  Leg l;
  l.p0 = a.c0; l.hasCT = true; l.cT = a.cT; l.bearing = a.bearing; l.reverse = a.reverse;
  l.u = P2{std::cos(a.bearing), std::sin(a.bearing)}; l.startedAt = now; l.probe = false; l.legLen = a.legLen;
  l.progA = 0; l.progAt = now; l.lastReplanAt = now;
  Anchor an; an.p = a.c0; an.sigma = a.sigma0;
  l.hasSeg = true; l.seg = newSegment(toKnown_ || a.startErr <= 10 * D2R, an);
  l.segStart = a.c0; l.driveStartedAt = now;
  l.hasEst = true; l.estRemaining = a.legLen; l.estSpeed = 0; l.estAt = now;
  if (a.legLen <= TUNE.OPEN_LOOP_MAX_M) { double t; if (hopTime(a.reverse ? -1 : 1, a.legLen, t)) { l.hasOpenLoopT = true; l.openLoopT = t; } }
  leg_ = l; hasLeg_ = true;
  navState_ = "driving";
}

void NavController::startProbe(P2 p0, double sigma0, double now, double gyroYaw) {
  Leg l;
  l.p0 = p0; l.bearing = NAN; l.reverse = false; l.u = P2{0, 0}; l.startedAt = now; l.probe = true; l.holdYaw = gyroYaw;
  l.progA = 0; l.progAt = now; l.lastReplanAt = now;
  Anchor an; an.p = p0; an.sigma = sigma0;
  l.hasSeg = true; l.seg = newSegment(true, an); l.segStart = p0;
  leg_ = l; hasLeg_ = true;
  navState_ = "probing";
}

void NavController::afterSettle(P2 tagMed, double sigma, P2 target, double now, const NavGyroIn &gyro, const Settle &st) {
  const bool enteredRadius = hasLeg_ && leg_.reachedTarget;   // it was inside the stop radius when it was stopped
  const bool hasHeading = offKnown_;
  const double heading = hasHeading ? wrapAngle(gyro.yaw + offValue_) : 0;
  if (st.afterTurn && st.hasPairFrom && hasHeading) learnTagOffset(st.pairTag, st.pairHeading, tagMed, heading);
  const P2 c = hasHeading ? centreOf(tagMed, heading) : tagMed;
  if (hasLeg_) {
    Leg &l = leg_;
    if (l.probe && !offKnown_) {
      const double len = distP(l.p0, c);
      if (len >= TUNE.LEARN_MIN_LEG_M && l.hasSeg && l.seg.nYaw >= 3) {
        const double meanYaw = std::atan2(l.seg.sinS, l.seg.cosS);
        offsetMeasurement(wrapAngle(std::atan2(c.y - l.p0.y, c.x - l.p0.x) - meanYaw), std::hypot(sigma, sigma) / len, false);
      }
    } else if (l.diverged && learnFromWrongWay(l, c, sigma, &gyro)) {
    } else {
      Anchor endA; endA.p = c; endA.sigma = sigma;
      closeSegment(l, &endA, l.diverged);
      if (l.endedNormally && l.legLen > TUNE.APPROACH_M && !l.hasOpenLoopT) {
        const double along = (l.cT.x - c.x) * l.u.x + (l.cT.y - c.y) * l.u.y;
        stopAdj_ = clampD(stopAdj_ - TUNE.STOP_ADJ_GAIN * along, -TUNE.STOP_ADJ_MAX_M, TUNE.STOP_ADJ_MAX_M);
      }
      if (l.endedNormally && l.legLen <= TUNE.APPROACH_M && l.hasDriveTime && !l.replanned) {
        const double moved = (c.x - l.p0.x) * l.u.x + (c.y - l.p0.y) * l.u.y;
        if (moved > 0.02) hopLearn(l.reverse ? -1 : 1, l.driveTime, moved);
      }
    }
    hasLeg_ = false;
  }
  const double errNow = !navPointCenter_ ? distP(tagMed, target) : distP(c, target);
  if (errNow + std::min(TUNE.ARRIVE_MARGIN_MAX_M, sigma) <= arriveR_ ||
      (enteredRadius && errNow <= arriveR_ + TUNE.ARRIVE_ENTERED_TOL_M)) { navState_ = "arrived"; return; }
  if (!offKnown_) { startProbe(tagMed, sigma, now, gyro.yaw); return; }
  if (!st.afterTurn) {
    const bool nearZone = errNow <= TUNE.CORRECTION_ZONE_M;
    if (errNow < bestDist_ - TUNE.IMPROVE_M) { bestDist_ = errNow; legsNoImprove_ = 0; } else if (nearZone) legsNoImprove_++;
    if (nearZone) nearLegs_++;
    // two corrections done and close: that is arrived (no further back-and-forth around the target)
    if (nearLegs_ >= 3 && errNow <= TUNE.NEAR_ACCEPT_FACTOR * arriveR_) { navState_ = "arrived"; return; }
    if (nearLegs_ > TUNE.MAX_LEGS || legsNoImprove_ >= TUNE.NO_IMPROVE_LEGS) {
      navState_ = errNow <= TUNE.NEAR_RADIUS_M ? "near" : "stuck";
      hasFailReason_ = true;
      char b[200];
      if (errNow <= TUNE.NEAR_RADIUS_M) snprintf(b, sizeof b, "Stopped %.0f cm from the target: further corrections were not getting closer (position noise).", errNow * 100);
      else snprintf(b, sizeof b, "Did not get closer than %.2f m after %d legs.", errNow, legsDone_);
      failReason_ = b;
      return;
    }
    legsDone_++;
  }
  const double ox = !navPointCenter_ ? toX_ : 0, oy = !navPointCenter_ ? toY_ : 0;
  // SHORT CORRECTION along the rover's own line: the target lies (almost) straight ahead or behind - creep forward or
  // back without turning. Turning for a correction of a few cm is where position jitter sent the rover in odd directions.
  if (errNow <= TUNE.CORRECTION_ZONE_M) {
    const double ux = std::cos(heading), uy = std::sin(heading), Ex = target.x - c.x, Ey = target.y - c.y;
    const double along = Ex * ux + Ey * uy - ox, cross = ux * Ey - uy * Ex;
    if (std::fabs(cross) <= TUNE.STRAIGHT_CORR_FRAC * arriveR_ && std::fabs(along) >= TUNE.MIN_LEG_M) {
      Align a; a.c0 = c; a.sigma0 = sigma; a.tag0 = tagMed; a.heading0 = heading;
      a.reverse = along < 0; a.bearing = a.reverse ? wrapAngle(heading + PI_D) : heading;
      a.cT = P2{c.x + along * ux, c.y + along * uy}; a.legLen = std::fabs(along);
      a.yawTarget = gyro.yaw; a.startedAt = now; a.startErr = 0; a.hasGoodSince = false; a.resettle = false;
      align_ = a; hasAlign_ = true; navState_ = "aligning";
      return;
    }
  }
  const double Dx = target.x - c.x, Dy = target.y - c.y, r = std::hypot(Dx, Dy), alpha = std::atan2(Dy, Dx);
  const double beta = r > 1e-6 ? std::asin(clampD(oy / r, -1, 1)) : 0;
  struct Cand { double phi, s, cost; };
  std::vector<Cand> cands = {{wrapAngle(alpha - beta), r * std::cos(beta) - ox, 0}, {wrapAngle(alpha + beta - PI_D), -(r * std::cos(beta) + ox), 0}};
  std::vector<Cand> ok;
  for (auto k : cands) if (k.s >= 0 || -k.s <= TUNE.REVERSE_MAX_M) { k.cost = std::fabs(k.s) + TUNE.TURN_COST_M_PER_RAD * std::fabs(wrapAngle(k.phi - heading)); ok.push_back(k); }
  std::stable_sort(ok.begin(), ok.end(), [](const Cand &p, const Cand &q) { return p.cost < q.cost; });
  const Cand best = ok[0];
  const double face = best.phi; const bool reverse = best.s < 0;
  const double bearing = reverse ? wrapAngle(face + PI_D) : face;
  const P2 cT{c.x + best.s * std::cos(face), c.y + best.s * std::sin(face)};
  const double yawTarget = wrapAngle(face - offValue_);
  const double turn = std::fabs(wrapAngle(yawTarget - gyro.yaw));
  const bool resettle = !st.afterTurn && !toKnown_ && turn > TUNE.POST_TURN_SETTLE_DEG * D2R;
  Align a; a.c0 = c; a.sigma0 = sigma; a.tag0 = tagMed; a.heading0 = heading; a.cT = cT; a.bearing = bearing; a.reverse = reverse;
  a.legLen = std::fabs(best.s); a.yawTarget = yawTarget; a.startedAt = now; a.startErr = turn; a.hasGoodSince = false; a.resettle = resettle;
  align_ = a; hasAlign_ = true;
  navState_ = "aligning";
}

double NavController::blindRoomLeft(double now) {
  if (!hasLeg_ || !leg_.hasEst) return -INFINITY;
  const double blindS = std::max(0.0, now - leg_.estAt) / 1000;
  return leg_.estRemaining - std::max(1.3 * leg_.estSpeed, TUNE.BLIND_ASSUMED_SPEED_MS) * blindS;
}

NavOut NavController::out(const char *mode, const P2 *pos, const P2 *target, const NavGyroIn *gyro) {
  NavOut o;
  o.mode = mode; o.navState = navState_;
  if (pos && target) { o.hasDistance = true; o.distance = jsRound(distP(*pos, *target) * 1000) / 1000; }
  if (gyro && offKnown_) { o.hasHeading = true; o.headingDeg = degOf(wrapAngle(gyro->yaw + offValue_)); }
  o.hasReason = hasFailReason_; if (hasFailReason_) o.reason = failReason_;
  o.legs = legsDone_;
  return o;
}

static bool isEndState(const char *s) { return !strcmp(s, "arrived") || !strcmp(s, "near") || !strcmp(s, "stuck"); }

NavOut NavController::tick(const P2 *pos, const P2 *target, double now, const NavGyroIn *gyro) {
  arriveR_ = TUNE.ARRIVE_RADIUS_M;
  const bool hasKey = target != nullptr;
  const long long kx = hasKey ? (long long)jsRound(target->x * 1000) : 0, ky = hasKey ? (long long)jsRound(target->y * 1000) : 0;
  if (hasKey != hasTargetKey_ || (hasKey && (kx != tkx_ || ky != tky_))) {
    hasTargetKey_ = hasKey; tkx_ = kx; tky_ = ky;
    legsDone_ = 0; nearLegs_ = 0; attemptStartedAt_ = now; hasLeg_ = false; hasAlign_ = false; hasFailReason_ = false; failReason_.clear();
    bestDist_ = INFINITY; legsNoImprove_ = 0; turnMismatch_ = false; hasLastDriveOut_ = false;
    if (target) startSettle(now); else navState_ = "idle";
  }
  if (gyro && gyro->hasEpoch && (!hasEpoch_ || gyro->epoch != epoch_)) {
    if (hasEpoch_) {
      const double gap = !hasLastGyroAt_ ? INFINITY : now - lastGyroAt_;
      const bool hasReason = gyro->resetReason >= 0;
      const bool freshStart = !hasReason
        ? (pos && hasStartPos_ && distP(*pos, startPos_) <= TUNE.START_RADIUS_M)
        : (gyro->resetReason == ESP_RST_POWERON_CODE && gap > TUNE.REBOOT_CONTINUITY_MS);
      if (freshStart && hasStartHeading_) setOffset(startHeading_, TUNE.OFFSET_PRESET_SIGMA_DEG);
      else if (hasLastMapHeading_) setOffset(lastMapHeading_ - gyro->yaw, TUNE.OFFSET_CONTINUITY_SIGMA_DEG);
      else if (hasStartHeading_) setOffset(startHeading_, TUNE.OFFSET_PRESET_SIGMA_DEG);
      else { offKnown_ = false; offP_ = 0; }
      event(std::string("rover restarted (") + (freshStart ? "fresh start: heading = start heading" : "heading kept") + ")");
      hasLeg_ = false; hasAlign_ = false; hasLastDriveOut_ = false;
      if (target && !isEndState(navState_)) startSettle(now);
    }
    hasEpoch_ = true; epoch_ = gyro->epoch;
  }
  if (gyro) { hasLastGyroAt_ = true; lastGyroAt_ = now; }
  if (gyro && offKnown_) { hasLastMapHeading_ = true; lastMapHeading_ = wrapAngle(gyro->yaw + offValue_); }
  if (pos) { hasLastPosAt_ = true; lastPosAt_ = now; }
  if (gyro && gyro->lifted) {
    if (!hasLiftedSince_) { hasLiftedSince_ = true; liftedSince_ = now; event("rover lifted - stopped"); }
    if (strcmp(navState_, "idle")) { navState_ = "lifted"; hasLeg_ = false; hasAlign_ = false; hasSettle_ = false; hasLastDriveOut_ = false; }
    hasPutDownAt_ = false;
    return out("stop", pos, target, gyro);
  }
  if (hasLiftedSince_) {
    if (!hasPutDownAt_) { hasPutDownAt_ = true; putDownAt_ = now; }
    if (now - putDownAt_ < TUNE.LIFT_SETTLE_MS) return out("stop", pos, target, gyro);
    hasLiftedSince_ = false; hasPutDownAt_ = false;
    if (offKnown_) offP_ = std::max(offP_, sig2(TUNE.OFFSET_LIFT_SIGMA_DEG));
    event("rover put down - measuring its position and heading again");
    if (target) { legsDone_ = 0; nearLegs_ = 0; bestDist_ = INFINITY; legsNoImprove_ = 0; startSettle(now); } else navState_ = "idle";
  }
  if (!target) { navState_ = "idle"; return out("stop", pos, target, gyro); }
  if (!pos && gyro && !strcmp(navState_, "driving") && hasLastDriveOut_ && hasLastPosAt_ && now - lastPosAt_ <= TUNE.DRIVE_BLIND_MS &&
      hasLeg_ && (leg_.probe || blindRoomLeft(now) > TUNE.BLIND_STOP_MARGIN_M)) {
    return lastDriveOut_;
  }
  if (!pos || !gyro) {
    if (!isEndState(navState_)) {
      navState_ = !pos ? "no-fix" : "no-gyro";
      hasAlign_ = false; hasSettle_ = false; hasLastDriveOut_ = false;
    }
    return out("stop", pos, target, gyro);
  }
  if (!strcmp(navState_, "no-fix") || !strcmp(navState_, "no-gyro") || !strcmp(navState_, "lifted")) startSettle(now);
  if (!isEndState(navState_) && now - attemptStartedAt_ > TUNE.OVERALL_TIMEOUT_MS) {
    navState_ = "stuck"; hasFailReason_ = true; failReason_ = "The trip took longer than 3 minutes, so it was stopped (mission timeout).";
  }
  const NavGyroIn &g = *gyro;
  const P2 P = *pos, T = *target;

  if (!strcmp(navState_, "settling")) {
    Settle &s = settle_;
    const double t = now - s.startedAt;
    if (!s.hasAvgMs) { s.hasAvgMs = true; s.avgMs = distP(P, T) < TUNE.SETTLE_NEAR_M ? TUNE.SETTLE_AVG_NEAR_MS : TUNE.SETTLE_AVG_FAR_MS; }
    if (t >= TUNE.SETTLE_WAIT_MS) { s.xs.push_back(P.x); s.ys.push_back(P.y); }
    if (t >= TUNE.SETTLE_WAIT_MS + s.avgMs && (int)s.xs.size() >= TUNE.SETTLE_MIN_FIXES) {
      const double mx = medianOf(s.xs), my = medianOf(s.ys);
      const double sSample = (madSigma(s.xs, mx) + madSigma(s.ys, my)) / 2;
      const double nEff = std::max(1.0, s.xs.size() / 3.0);
      const double sigma = std::max(TUNE.UWB_SIGMA_FLOOR_M, 1.25 * sSample / std::sqrt(nEff));
      const bool near = s.avgMs == TUNE.SETTLE_AVG_NEAR_MS;
      if (!near || sigma <= TUNE.SETTLE_TARGET_SIGMA_M || t >= TUNE.SETTLE_WAIT_MS + TUNE.SETTLE_NEAR_MAX_MS) {
        const Settle copy = s;
        afterSettle(P2{mx, my}, sigma, T, now, g, copy);
        return tick(pos, target, now, gyro);
      }
    }
    return out("stop", pos, target, gyro);
  }

  if (!strcmp(navState_, "aligning")) {
    Align &a = align_;
    const double err = wrapAngle(a.yawTarget - g.yaw);
    const bool ok = std::fabs(err) <= TUNE.ALIGN_DONE_DEG * D2R && std::fabs(g.rate) <= TUNE.ALIGN_STILL_DPS * D2R;
    if (ok) {
      if (!a.hasGoodSince) { a.hasGoodSince = true; a.goodSince = now; }
      if (now - a.goodSince >= TUNE.ALIGN_HOLD_MS) {
        const Align ac = a; hasAlign_ = false;
        offP_ += (TUNE.OFFSET_TURN_SIGMA_FRAC * ac.startErr) * (TUNE.OFFSET_TURN_SIGMA_FRAC * ac.startErr);
        if (ac.resettle) {
          startSettle(now); settle_.afterTurn = true; settle_.hasPairFrom = true; settle_.pairTag = ac.tag0; settle_.pairHeading = ac.heading0;
          return out("stop", pos, target, gyro);
        }
        startLeg(ac, now);
        return tick(pos, target, now, gyro);
      }
    } else a.hasGoodSince = false;
    if (now - a.startedAt > TUNE.ALIGN_ACCEPT_MS && std::fabs(err) <= TUNE.ALIGN_ACCEPT_DEG * D2R &&
        std::fabs(g.rate) <= 3 * TUNE.ALIGN_STILL_DPS * D2R && !a.resettle) {
      const Align ac = a; hasAlign_ = false;
      offP_ += (TUNE.OFFSET_TURN_SIGMA_FRAC * ac.startErr) * (TUNE.OFFSET_TURN_SIGMA_FRAC * ac.startErr);
      startLeg(ac, now);
      return tick(pos, target, now, gyro);
    }
    if (now - a.startedAt > TUNE.ALIGN_MISMATCH_MS && std::fabs(err) > a.startErr + TUNE.ALIGN_MISMATCH_DEG * D2R) {
      turnMismatch_ = true; navState_ = "stuck"; hasFailReason_ = true;
      failReason_ = "The rover turned AWAY from the wanted direction: check SWAP_SIDES / LEFT_DIR / RIGHT_DIR in the tag sketch (test with the serial command t90).";
      return out("stop", pos, target, gyro);
    }
    if (now - a.startedAt > TUNE.ALIGN_TIMEOUT_MS) {
      navState_ = "stuck"; hasFailReason_ = true;
      failReason_ = "Could not finish turning (raise TURN_MIN_PWM in the tag sketch, or a wheel is blocked).";
      return out("stop", pos, target, gyro);
    }
    NavOut o = out("turn", pos, target, gyro);
    o.hasYawTarget = true; o.yawTargetDeg = degOf(a.yawTarget); o.hasBearing = true; o.bearingDeg = degOf(a.bearing);
    return o;
  }

  if (!strcmp(navState_, "driving") || !strcmp(navState_, "probing")) {
    Leg &l = leg_;
    const bool hasHeading = offKnown_;
    const double heading = hasHeading ? wrapAngle(g.yaw + offValue_) : 0;
    const P2 pc = l.probe || !hasHeading ? P : centreOf(P, heading);
    const bool fresh = !l.hasLastPos || l.lastPos.x != P.x || l.lastPos.y != P.y;
    if (l.hasSeg) {
      if (!l.seg.hasStartedAt) { l.seg.hasStartedAt = true; l.seg.startedAt = now; }
      if (now - l.seg.startedAt > 300) { l.seg.sinS += std::sin(g.yaw); l.seg.cosS += std::cos(g.yaw); l.seg.nYaw++; }
      if (fresh) l.seg.samples.push_back({now / 1000, pc.x, pc.y});
    }
    const double rx = pc.x - l.p0.x, ry = pc.y - l.p0.y;
    // Stop on the target, or - once inside the stop radius - as soon as it starts moving away again (closest point passed):
    // it then never drives past the target. Anywhere inside the radius counts as arrived (no correction moves).
    const double dNow = !navPointCenter_ ? distP(P, T) : distP(pc, T);
    bool reachedNow = dNow <= TUNE.STOP_AT_TARGET_M;
    if (dNow <= arriveR_) {
      if (!l.hasMinIn || dNow < l.minIn) { l.hasMinIn = true; l.minIn = dNow; }
      else if (dNow > l.minIn + TUNE.PASSING_M) reachedNow = true;
    }
    if (l.probe) {
      l.hasLastPos = true; l.lastPos = P;
      if (dNow <= arriveR_) { startSettle(now); hasLastDriveOut_ = false; return out("stop", pos, target, gyro); }
      if (std::hypot(rx, ry) >= TUNE.PROBE_M) { startSettle(now); hasLastDriveOut_ = false; return out("stop", pos, target, gyro); }
      if (now - l.startedAt > TUNE.PROBE_TIMEOUT_MS) {
        navState_ = "stuck"; hasFailReason_ = true; failReason_ = "The rover did not move during the heading measurement run.";
        return out("stop", pos, target, gyro);
      }
      NavOut o = out("drive", pos, target, gyro);
      o.hasYawTarget = true; o.yawTargetDeg = degOf(l.holdYaw); o.speed = TUNE.APPROACH_SPEED;
      lastDriveOut_ = o; hasLastDriveOut_ = true;
      return o;
    }
    const double along = rx * l.u.x + ry * l.u.y;
    const double xt = l.u.x * ry - l.u.y * rx;
    const double remaining = (l.cT.x - pc.x) * l.u.x + (l.cT.y - pc.y) * l.u.y;
    if (fresh) {
      l.hist.push_back({now, along}); l.hasLastPos = true; l.lastPos = P;
      l.xtF += TUNE.XT_FILTER * (xt - l.xtF);
      if (l.hasXtLastAt && remaining > TUNE.XT_FREEZE_M) {
        const double dt = std::min(now - l.xtLastAt, 500.0) / 1000;
        l.xtI = clampD(l.xtI - TUNE.XT_I_DEG_PER_M_S * l.xtF * dt, -TUNE.XT_I_MAX_DEG, TUNE.XT_I_MAX_DEG);
      }
      l.hasXtLastAt = true; l.xtLastAt = now;
    }
    while (l.hist.size() > 2 && now - l.hist[0][0] > TUNE.ALONG_FIT_MS) l.hist.erase(l.hist.begin());
    double speed = 0, alongFit = along;
    if (l.hist.size() >= 4 && l.hist.back()[0] - l.hist[0][0] >= 400) {
      double tm = 0, am = 0;
      for (const auto &h : l.hist) tm += h[0];
      tm /= l.hist.size();
      for (const auto &h : l.hist) am += h[1];
      am /= l.hist.size();
      double stt = 0, sta = 0;
      for (const auto &h : l.hist) { stt += (h[0] - tm) * (h[0] - tm); sta += (h[0] - tm) * (h[1] - am); }
      const double slope = stt > 0 ? sta / stt : 0;
      speed = std::max(0.0, slope * 1000);
      alongFit = am + slope * (now - tm);
    }
    const double remainingFit = remaining + (along - alongFit);
    l.hasEst = true; l.estRemaining = remainingFit; l.estSpeed = speed; l.estAt = now;
    if (!l.hasOpenLoopT && l.legLen > TUNE.APPROACH_M && remaining < TUNE.APPROACH_M - 0.15 && speed > 0.03 &&
        l.hist.size() >= 4 && l.hist[0][1] >= l.legLen - TUNE.APPROACH_M) {
      vApproach_ = !hasVApproach_ ? speed : vApproach_ + 0.3 * (speed - vApproach_); hasVApproach_ = true;
    }
    const double vLead = l.legLen <= TUNE.APPROACH_M ? std::max(speed, hasVApproach_ ? vApproach_ : TUNE.APPROACH_SPEED_GUESS_MS) : speed;
    const double lead = clampD(vLead * TUNE.STOP_LAG_S + (l.legLen > TUNE.APPROACH_M ? stopAdj_ : 0), TUNE.STOP_LEAD_MIN_M,
                               std::min(TUNE.STOP_LEAD_MAX_M, std::max(TUNE.STOP_LEAD_MIN_M, 0.6 * l.legLen)));
    auto stopNow = [&]() -> NavOut {
      l.hasDriveTime = true; l.driveTime = (now - l.driveStartedAt) / 1000; startSettle(now); hasLastDriveOut_ = false;
      return out("stop", pos, target, gyro);
    };
    if (reachedNow) { l.reachedTarget = true; return stopNow(); }
    const double sx = pc.x - l.segStart.x, sy = pc.y - l.segStart.y;
    const double travelled = std::hypot(sx, sy);
    const double dirErr = std::fabs(wrapAngle(std::atan2(sy, sx) - l.bearing));
    const bool unsure = !l.dirConfirmed && std::sqrt(offP_) > TUNE.HEADING_SURE_DEG * D2R;
    if (unsure && travelled >= TUNE.CONFIRM_DIR_M && dirErr <= TUNE.CONFIRM_DIR_DEG * D2R) l.dirConfirmed = true;
    if (travelled >= (unsure ? TUNE.DIVERGE_UNSURE_M : TUNE.DIVERGE_CHECK_M) && dirErr > TUNE.DIVERGE_DEG * D2R) {
      corrections_++; l.diverged = true;
      event("rover was not moving towards the target: stopped to re-measure its heading");
      return stopNow();
    }
    if (l.hasOpenLoopT) {
      if ((now - l.driveStartedAt) / 1000 >= l.openLoopT) { l.endedNormally = true; return stopNow(); }
      if (remainingFit < -TUNE.OPEN_LOOP_PAST_M) { event("short move ran past its end: stopped by position"); return stopNow(); }
    } else if (remainingFit <= lead) { l.endedNormally = true; return stopNow(); }
    const double dHere = distP(P, T);
    if (dHere > TUNE.REALIGN_MIN_DIST_M && !l.probe) {
      if (std::fabs(l.xtF) > TUNE.HARD_XT_M) { event("skidded off the line: stopped to turn towards the target again"); return stopNow(); }
      const double toT = std::atan2(T.y - P.y, T.x - P.x);
      const double devT = hasHeading ? std::fabs(wrapAngle(toT - (l.reverse ? wrapAngle(heading + PI_D) : heading))) : 0;
      const double devG = l.hasYawCmd ? std::fabs(wrapAngle(l.yawCmd - g.yaw)) : 0;
      if (devT > TUNE.REALIGN_DEG * D2R || devG > TUNE.REALIGN_DEG * D2R) {
        if (!l.hasDevSince) { l.hasDevSince = true; l.devSince = now; }
        if (now - l.devSince >= TUNE.REALIGN_CONFIRM_MS) {
          char b[120]; snprintf(b, sizeof b, "off course by %.0f deg: stopped to turn towards the target again", jsRound(std::max(devT, devG) / D2R));
          event(b);
          return stopNow();
        }
      } else l.hasDevSince = false;
    }
    if (std::fabs(l.xtF) > TUNE.REPLAN_XT_M && remaining > std::max(TUNE.APPROACH_M, 0.6) && now - l.lastReplanAt >= TUNE.REPLAN_MIN_INTERVAL_MS) {
      const double nb = std::atan2(l.cT.y - pc.y, l.cT.x - pc.x);
      const double face = l.reverse ? wrapAngle(nb + PI_D) : nb;
      if (std::fabs(wrapAngle(face - heading)) > TUNE.REPLAN_MAX_TURN_DEG * D2R) return stopNow();
      closeSegment(l, nullptr, false);
      l.p0 = pc; l.segStart = pc; l.bearing = nb; l.u = P2{std::cos(nb), std::sin(nb)};
      l.xtF = 0; l.hist.clear(); l.progA = 0; l.progAt = now; l.lastReplanAt = now; l.hasSeg = true; l.seg = newSegment(false, Anchor()); l.replanned = true;
      replans_++;
      NavOut o = tick(pos, target, now, gyro);
      lastDriveOut_ = o; hasLastDriveOut_ = true;
      return o;
    }
    if (along > l.progA + TUNE.DRIVE_STALL_M) { l.progA = along; l.progAt = now; }
    else if (now - l.progAt > TUNE.DRIVE_STALL_MS) {
      navState_ = "stuck"; hasFailReason_ = true; failReason_ = "No progress while driving (obstacle, stuck wheel or flat battery).";
      return out("stop", pos, target, gyro);
    }
    if (remaining > TUNE.XT_FREEZE_M || !l.hasYawCmd) {
      const double corr = clampD(-TUNE.XT_GAIN_DEG_PER_M * l.xtF + l.xtI, -TUNE.XT_MAX_DEG, TUNE.XT_MAX_DEG) * D2R;
      const double face = l.reverse ? l.bearing + PI_D : l.bearing;
      if (!l.hasOffsetUsed) { l.hasOffsetUsed = true; l.offsetUsed = offValue_; }
      const double want = wrapAngle(face + corr - l.offsetUsed);
      if (!l.hasYawCmd) {   // start: hold the exact wanted heading (the small rest of the turn is corrected at once)
        l.hasYawCmd = true;
        l.yawCmd = std::fabs(wrapAngle(want - g.yaw)) <= TUNE.START_SNAP_DEG * D2R ? want : g.yaw;
      }
      else {
        const double since = (l.hasYawCmdAt && l.yawCmdAt != 0) ? l.yawCmdAt : now;
        const double maxStep = TUNE.YAW_CMD_SLEW_DPS * D2R * std::max(0.02, std::min(0.5, (now - since) / 1000));
        l.yawCmd = wrapAngle(l.yawCmd + clampD(wrapAngle(want - l.yawCmd), -maxStep, maxStep));
      }
      l.hasYawCmdAt = true; l.yawCmdAt = now;
    }
    double v = remaining > TUNE.APPROACH_M && l.legLen > TUNE.APPROACH_M && !unsure ? TUNE.DRIVE_SPEED : TUNE.APPROACH_SPEED;
    if (l.legLen <= TUNE.CORRECTION_ZONE_M) {          // a short correction: creep (raised a little if it does not move)
      if (l.creepAt == 0) { l.creepAt = now; l.creepA = along; }
      if (along > l.creepA + 0.02) { l.creepAt = now; l.creepA = along; }
      else if (now - l.creepAt > 1200 && TUNE.CREEP_SPEED + l.creepBoost < TUNE.APPROACH_SPEED) { l.creepBoost += 4; l.creepAt = now; }
      v = std::min(TUNE.APPROACH_SPEED, TUNE.CREEP_SPEED + l.creepBoost);
    }
    if (l.reverse) v = -v;
    NavOut o = out("drive", pos, target, gyro);
    o.hasYawTarget = true; o.yawTargetDeg = degOf(l.yawCmd); o.speed = v; o.hasBearing = true; o.bearingDeg = degOf(l.bearing);
    lastDriveOut_ = o; hasLastDriveOut_ = true;
    return o;
  }
  return out("stop", pos, target, gyro);    // arrived, near, stuck and anything else: stay stopped
}

NavStatus NavController::status() const {
  NavStatus s;
  s.offsetKnown = offKnown_; s.offsetDeg = offKnown_ ? degOf(offValue_) : 0;
  s.offsetSigmaDeg = offKnown_ ? jsRound(std::sqrt(offP_) / D2R * 10) / 10 : 0;
  s.disagreements = disagreements_; s.corrections = corrections_; s.replans = replans_; s.turnMismatch = turnMismatch_;
  s.hasLastEvent = hasLastEvent_; s.lastEvent = lastEvent_; s.stopAdjCm = (int)jsRound(stopAdj_ * 100);
  return s;
}
