#include "src/kalman_tracker.h"

#include <random>

#include <gtest/gtest.h>

TEST(KalmanTrackerTest, FirstMeasurementInitializesTracker) {
  aeb::KalmanTracker tracker;
  EXPECT_FALSE(tracker.initialized());
  tracker.Update(40.0, 0.01);
  EXPECT_TRUE(tracker.initialized());
  EXPECT_DOUBLE_EQ(tracker.gap_m(), 40.0);
}

TEST(KalmanTrackerTest, TracksConstantClosingSpeedWithoutNoise) {
  aeb::KalmanTracker tracker;
  double true_gap = 0.0;
  for (int i = 0; i < 300; ++i) {
    true_gap = 40.0 - 10.0 * (i * 0.01);
    tracker.Update(true_gap, 0.01);
  }
  EXPECT_NEAR(tracker.gap_m(), true_gap, 0.1);
  EXPECT_NEAR(tracker.closing_speed_mps(), 10.0, 0.1);
}

TEST(KalmanTrackerTest, SmoothsNoisyRadar) {
  std::mt19937 rng(42);  // fixed seed: the test is repeatable
  std::normal_distribution<double> noise(0.0, 0.5);
  aeb::KalmanTracker tracker;
  double true_gap = 0.0;
  for (int i = 0; i < 500; ++i) {
    true_gap = 60.0 - 8.0 * (i * 0.01);
    tracker.Update(true_gap + noise(rng), 0.01);
  }
  EXPECT_NEAR(tracker.gap_m(), true_gap, 0.5);
  EXPECT_NEAR(tracker.closing_speed_mps(), 8.0, 1.0);
}
