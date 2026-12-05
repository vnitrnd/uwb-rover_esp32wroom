// ============================================================================================================
// rover_kf.h - POSITION FILTER (Kalman filter) - smooth AND without lag
//
// Why: the UWB positions jump by several centimetres from one reading to the next. Averaging them (as before: median +
// smoothing) removes the jitter but makes the position ~0.4 s late - at 0.5 m/s the rover is then already ~20 cm further
// than the page and the navigation think, which is the overshoot.
//
// This filter keeps position AND velocity and uses what the rover knows about its own motion:
//   * stopped        -> the velocity is ~0: readings are averaged strongly (little jitter)
//   * driving        -> it moves along its gyro heading (no sideways sliding): smooth along the line of travel
//   * at any moment  -> the position is predicted forward to "now" with the velocity (no lag)
//   * a reading that disagrees by more than 4 standard deviations is ignored (reflections, blocked anchors); if that
//     happens 3 times in a row, the filter starts again from the readings (the rover really is somewhere else)
// State: x, y (m), vx, vy (m/s). Plain C++ (no Arduino functions).
// ============================================================================================================
#pragma once
#include <cmath>

class PosKF {
 public:
  enum Motion { STILL = 0, TURNING = 1, DRIVING = 2 };

  bool ready() const { return ready_; }
  void reset() { ready_ = false; rejects_ = 0; }
  double time() const { return t_; }
  int rejectRun() const { return rejects_; }       // readings rejected in a row (0 = the last one was accepted)

  // start (or restart) at a measured position, standing still
  void init(double t, double x, double y, double sigma) {
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) P_[i][j] = 0;
    s_[0] = x; s_[1] = y; s_[2] = 0; s_[3] = 0;
    P_[0][0] = P_[1][1] = sigma * sigma; P_[2][2] = P_[3][3] = 0.3 * 0.3;
    t_ = t; ready_ = true; rejects_ = 0;
  }

  // move the state forward to time t (s)
  void predict(double t, Motion m) {
    double dt = t - t_;
    if (dt <= 0) return;
    if (dt > 1.0) dt = 1.0;                         // long gap: do not extrapolate wildly
    t_ = t;
    s_[0] += s_[2] * dt; s_[1] += s_[3] * dt;
    // P = F P F' with F = [I dt*I; 0 I]
    for (int a = 0; a < 2; a++) {
      for (int k = 0; k < 4; k++) P_[a][k] += dt * P_[a + 2][k];
      for (int k = 0; k < 4; k++) P_[k][a] += dt * P_[k][a + 2];
    }
    // process noise (white acceleration); the rover changes speed quickly only while driving
    const double q = m == DRIVING ? Q_DRIVE : m == TURNING ? Q_TURN : Q_STILL;
    const double dt2 = dt * dt, dt3 = dt2 * dt;
    for (int a = 0; a < 2; a++) {
      P_[a][a] += q * dt3 / 3; P_[a][a + 2] += q * dt2 / 2; P_[a + 2][a] += q * dt2 / 2; P_[a + 2][a + 2] += q * dt;
    }
  }

  // a UWB position (m) with its standard deviation; returns false if it was ignored as an outlier
  bool update(double mx, double my, double sigma) {
    const double R = sigma * sigma;
    const double S00 = P_[0][0] + R, S01 = P_[0][1], S11 = P_[1][1] + R;
    const double det = S00 * S11 - S01 * S01;
    const double nx = mx - s_[0], ny = my - s_[1];
    const double d2 = (S11 * nx * nx - 2 * S01 * nx * ny + S00 * ny * ny) / det;      // Mahalanobis distance^2
    if (d2 > GATE2) {
      if (++rejects_ >= 3) { init(t_, mx, my, sigma); return true; }               // it really moved: start again
      return false;
    }
    rejects_ = 0;
    const double hx[4] = {1, 0, 0, 0}, hy[4] = {0, 1, 0, 0};
    scalar(hx, mx, R);
    scalar(hy, my, R);
    return true;
  }

  // the rover is not driving: its velocity is about 0 (sigma in m/s)
  void zeroVelocity(double sigma) {
    const double hvx[4] = {0, 0, 1, 0}, hvy[4] = {0, 0, 0, 1};
    scalar(hvx, 0, sigma * sigma);
    scalar(hvy, 0, sigma * sigma);
  }

  // driving: no sideways velocity relative to the heading psi (rad, map frame); sigma in m/s
  void alongHeading(double psi, double sigma) {
    const double h[4] = {0, 0, -std::sin(psi), std::cos(psi)};
    scalar(h, 0, sigma * sigma);
  }

  // the rover cannot be faster than V_MAX: keeps one bad reading from giving the filter a runaway velocity
  void limitSpeed() {
    const double v = std::hypot(s_[2], s_[3]);
    if (v > V_MAX) { s_[2] *= V_MAX / v; s_[3] *= V_MAX / v; }
  }

  // the position at time t (predicted forward with the velocity, at most MAX_AHEAD_S), without changing the filter
  void estimate(double t, double &x, double &y) const {
    double dt = t - t_;
    if (dt < 0) dt = 0;
    if (dt > MAX_AHEAD_S) dt = MAX_AHEAD_S;
    x = s_[0] + s_[2] * dt; y = s_[1] + s_[3] * dt;
  }
  double speed() const { return std::hypot(s_[2], s_[3]); }

  // tuning
  static constexpr double Q_DRIVE = 1.5, Q_TURN = 0.05, Q_STILL = 0.002;  // (m/s^2)^2 per Hz
  static constexpr double GATE2 = 16.0;                                     // 4 standard deviations
  static constexpr double MAX_AHEAD_S = 0.35;
  static constexpr double V_MAX = 1.0;                                      // m/s

 private:
  // one scalar measurement z = h.s with variance r (Joseph-free form, P kept symmetric)
  void scalar(const double h[4], double z, double r) {
    double Ph[4];
    for (int i = 0; i < 4; i++) { Ph[i] = 0; for (int k = 0; k < 4; k++) Ph[i] += P_[i][k] * h[k]; }
    double S = r; for (int i = 0; i < 4; i++) S += h[i] * Ph[i];
    if (!(S > 1e-12)) return;
    double hs = 0; for (int i = 0; i < 4; i++) hs += h[i] * s_[i];
    const double innov = z - hs;
    for (int i = 0; i < 4; i++) s_[i] += Ph[i] / S * innov;
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) P_[i][j] -= Ph[i] * Ph[j] / S;
    for (int i = 0; i < 4; i++) for (int j = i + 1; j < 4; j++) { const double m = 0.5 * (P_[i][j] + P_[j][i]); P_[i][j] = P_[j][i] = m; }
  }

  bool ready_ = false;
  double t_ = 0, s_[4] = {0, 0, 0, 0}, P_[4][4] = {{0}};
  int rejects_ = 0;
};
