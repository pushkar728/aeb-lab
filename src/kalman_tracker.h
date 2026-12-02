#pragma once

namespace aeb {

struct KalmanConfig {
  double accel_noise_std_mps2 = 3.0;      // how much the target can accelerate
  double measurement_noise_std_m = 0.5;   // radar range noise
  double initial_velocity_std_mps = 10.0; // uncertainty before first estimate
};

// Constant-velocity Kalman filter. State: gap (m) and gap rate (m/s).
// Measurement: noisy gap from the radar.
class KalmanTracker {
 public:
  explicit KalmanTracker(KalmanConfig config = KalmanConfig{});

  // Feed one radar measurement; dt_s is the time since the previous one.
  void Update(double measured_gap_m, double dt_s);

  bool initialized() const { return initialized_; }
  double gap_m() const { return gap_m_; }
  // Positive when the target is getting closer.
  double closing_speed_mps() const { return -gap_rate_mps_; }

 private:
  KalmanConfig config_;
  bool initialized_ = false;
  double gap_m_ = 0.0;
  double gap_rate_mps_ = 0.0;
  // Covariance matrix [[p00, p01], [p01, p11]] (symmetric).
  double p00_ = 0.0;
  double p01_ = 0.0;
  double p11_ = 0.0;
};

}  // namespace aeb
