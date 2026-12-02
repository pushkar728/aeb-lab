#include "src/kalman_tracker.h"

namespace aeb {

KalmanTracker::KalmanTracker(KalmanConfig config) : config_(config) {}

void KalmanTracker::Update(double measured_gap_m, double dt_s) {
  const double r = config_.measurement_noise_std_m *
                   config_.measurement_noise_std_m;

  if (!initialized_) {
    gap_m_ = measured_gap_m;
    gap_rate_mps_ = 0.0;
    p00_ = r;
    p01_ = 0.0;
    p11_ = config_.initial_velocity_std_mps * config_.initial_velocity_std_mps;
    initialized_ = true;
    return;
  }

  // ---- Predict: x = F x, P = F P F^T + Q, with F = [[1, dt], [0, 1]] ----
  const double q = config_.accel_noise_std_mps2 * config_.accel_noise_std_mps2;
  const double dt2 = dt_s * dt_s;
  gap_m_ += dt_s * gap_rate_mps_;
  const double p00 =
      p00_ + 2.0 * dt_s * p01_ + dt2 * p11_ + q * dt2 * dt2 / 4.0;
  const double p01 = p01_ + dt_s * p11_ + q * dt2 * dt_s / 2.0;
  const double p11 = p11_ + q * dt2;

  // ---- Correct: measurement z = gap, H = [1, 0], noise variance r ----
  const double s = p00 + r;        // innovation variance
  const double k0 = p00 / s;       // Kalman gain for gap
  const double k1 = p01 / s;       // Kalman gain for gap rate
  const double innovation = measured_gap_m - gap_m_;
  gap_m_ += k0 * innovation;
  gap_rate_mps_ += k1 * innovation;
  p00_ = (1.0 - k0) * p00;
  p01_ = (1.0 - k0) * p01;
  p11_ = p11 - k1 * p01;
}

}  // namespace aeb
