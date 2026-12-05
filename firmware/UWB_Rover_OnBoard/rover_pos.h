// ============================================================================================================
// rover_pos.h - POSITION from the four UWB distances (C++ port of server/positioning.js and the server's range filter)
//   * RangeFilter: median of the last 3 readings, then exponential smoothing (0.5); a missed reading holds the last value
//     for up to 2 cycles.
//   * posSolve(): linear least squares start, Gauss-Newton on the true 3-D (slant) distances - the anchors hang higher
//     than the tag - and one bad anchor (error > 0.5 m) dropped when all four replied.
// Plain C++ (no Arduino functions), so it can be tested on a PC as well.
// ============================================================================================================
#pragma once
#include <cmath>
#include <algorithm>

static const int POS_NUM_ANCHORS = 4;
static const double POS_OUTLIER_M = 0.5;
static const int POS_MIN_ANCHORS = 3;

class RangeFilter {
 public:
  void reset() { n_ = 0; hasSmooth_ = false; misses_ = 0; }
  // metres, or a negative value for "no reading this cycle"; returns false when there is no value
  bool update(double metres, double &out) {
    if (metres < 0) {
      if (++misses_ > HOLD) { reset(); return false; }
      if (!hasSmooth_) return false;
      out = smooth_; return true;
    }
    misses_ = 0;
    if (n_ < MEDIAN) buf_[n_++] = metres; else { buf_[0] = buf_[1]; buf_[1] = buf_[2]; buf_[2] = metres; }
    double s[MEDIAN]; for (int i = 0; i < n_; i++) s[i] = buf_[i];
    std::sort(s, s + n_);
    const double med = s[n_ >> 1];
    smooth_ = !hasSmooth_ ? med : ALPHA * med + (1 - ALPHA) * smooth_;
    hasSmooth_ = true; out = smooth_; return true;
  }
 private:
  static const int MEDIAN = 3, HOLD = 2;
  static constexpr double ALPHA = 0.5;
  double buf_[3] = {0, 0, 0}; int n_ = 0; bool hasSmooth_ = false; double smooth_ = 0; int misses_ = 0;
};

struct PosResult { bool ok = false; double x = 0, y = 0, rms = 0; int used = 0; int dropped = -1; const char *reason = ""; };

static inline double posFlat(double r, double dz) {
  if (!dz) return r;
  const double h2 = r * r - dz * dz;
  return h2 > 0.0004 ? std::sqrt(h2) : 0.02;
}

// anchors[i][0..1] (metres, A0 = origin); ranges[i] slant metres (or <= 0 / NaN = no reply); dz = anchor height - tag height
static inline bool posSolveSubset(const double anchors[][2], const double *ranges, const int *idx, int n, double dz,
                                  double &x, double &y, double &rms, int &worstAnchor, double &worstErr) {
  const int k = idx[0];
  const double x0 = anchors[k][0], y0 = anchors[k][1], r0 = posFlat(ranges[k], dz);
  double a = 0, b = 0, c = 0, g1 = 0, g2 = 0;
  for (int m = 1; m < n; m++) {
    const int i = idx[m];
    const double ax = 2 * (anchors[i][0] - x0), ay = 2 * (anchors[i][1] - y0), hi = posFlat(ranges[i], dz);
    const double rhs = r0 * r0 - hi * hi + (anchors[i][0] * anchors[i][0] + anchors[i][1] * anchors[i][1]) - (x0 * x0 + y0 * y0);
    a += ax * ax; b += ax * ay; c += ay * ay; g1 += ax * rhs; g2 += ay * rhs;
  }
  double det = a * c - b * b;
  if (!(a * c > 0) || det / (a * c) < 1e-6) return false;
  x = (c * g1 - b * g2) / det; y = (a * g2 - b * g1) / det;
  const double dz2 = dz * dz;
  for (int it = 0; it < 30; it++) {                   // Gauss-Newton on the slant distances
    double A = 0, B = 0, Cc = 0, G1 = 0, G2 = 0;
    for (int m = 0; m < n; m++) {
      const int i = idx[m];
      const double dx = x - anchors[i][0], dy = y - anchors[i][1];
      const double d = std::max(std::sqrt(dx * dx + dy * dy + dz2), 1e-9), e = d - ranges[i];
      const double jx = dx / d, jy = dy / d;
      A += jx * jx; B += jx * jy; Cc += jy * jy; G1 += jx * e; G2 += jy * e;
    }
    const double D = A * Cc - B * B;
    if (!(std::fabs(D) > 1e-12)) break;
    const double sx = (Cc * G1 - B * G2) / D, sy = (A * G2 - B * G1) / D;
    x -= sx; y -= sy;
    if (std::hypot(sx, sy) < 1e-7) break;
  }
  if (!std::isfinite(x) || !std::isfinite(y)) return false;
  double s2 = 0; int worst = 0; double we = -1;
  for (int m = 0; m < n; m++) {
    const int i = idx[m];
    const double e = std::sqrt((x - anchors[i][0]) * (x - anchors[i][0]) + (y - anchors[i][1]) * (y - anchors[i][1]) + dz2) - ranges[i];
    s2 += e * e;
    if (std::fabs(e) > we) { we = std::fabs(e); worst = m; }
  }
  rms = std::sqrt(s2 / n); worstAnchor = idx[worst]; worstErr = we;
  return true;
}

static inline PosResult posSolve(const double anchors[][2], const double *ranges, double dz) {
  PosResult r;
  int idx[POS_NUM_ANCHORS], n = 0;
  for (int i = 0; i < POS_NUM_ANCHORS; i++) if (std::isfinite(ranges[i]) && ranges[i] > 0) idx[n++] = i;
  if (n < POS_MIN_ANCHORS) { r.reason = "few"; r.used = n; return r; }
  double x, y, rms, we; int wa;
  if (!posSolveSubset(anchors, ranges, idx, n, dz, x, y, rms, wa, we)) { r.reason = "line"; return r; }
  int used = n, dropped = -1;
  if (n >= 4 && we > POS_OUTLIER_M) {
    int idx2[POS_NUM_ANCHORS], n2 = 0;
    for (int m = 0; m < n; m++) if (idx[m] != wa) idx2[n2++] = idx[m];
    double x2, y2, rms2, we2; int wa2;
    if (posSolveSubset(anchors, ranges, idx2, n2, dz, x2, y2, rms2, wa2, we2)) { x = x2; y = y2; rms = rms2; used = n2; dropped = wa; }
  }
  r.ok = true; r.x = x; r.y = y; r.rms = rms; r.used = used; r.dropped = dropped;
  return r;
}
