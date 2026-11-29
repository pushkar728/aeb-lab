#include "src/aeb_controller.h"

#include <limits>

#include <gtest/gtest.h>

using aeb::AebController;
using aeb::AebState;

TEST(AebControllerTest, FarTargetStaysIdle) {
  AebController aeb;
  auto out = aeb.Update(5.0);
  EXPECT_EQ(out.state, AebState::kIdle);
  EXPECT_DOUBLE_EQ(out.brake_decel_mps2, 0.0);
}

TEST(AebControllerTest, WarningDoesNotBrake) {
  AebController aeb;
  auto out = aeb.Update(2.5);
  EXPECT_EQ(out.state, AebState::kWarning);
  EXPECT_DOUBLE_EQ(out.brake_decel_mps2, 0.0);
}

TEST(AebControllerTest, PartialBrakeBelowThreshold) {
  AebController aeb;
  auto out = aeb.Update(1.5);
  EXPECT_EQ(out.state, AebState::kPartialBrake);
  EXPECT_DOUBLE_EQ(out.brake_decel_mps2, 4.0);
}

TEST(AebControllerTest, FullBrakeBelowThreshold) {
  AebController aeb;
  auto out = aeb.Update(0.8);
  EXPECT_EQ(out.state, AebState::kFullBrake);
  EXPECT_DOUBLE_EQ(out.brake_decel_mps2, 9.0);
}

TEST(AebControllerTest, BrakingLatchesWhileTtcImprovesSlightly) {
  AebController aeb;
  aeb.Update(0.8);                 // full brake
  auto out = aeb.Update(1.5);      // TTC better, but not recovered
  EXPECT_EQ(out.state, AebState::kFullBrake);
}

TEST(AebControllerTest, ReleasesWhenTtcRecovers) {
  AebController aeb;
  aeb.Update(0.8);
  auto out = aeb.Update(std::numeric_limits<double>::infinity());
  EXPECT_EQ(out.state, AebState::kIdle);
  EXPECT_DOUBLE_EQ(out.brake_decel_mps2, 0.0);
}

TEST(AebControllerTest, KeepsBrakingWhileStillClosingEvenIfTtcIsLarge) {
  AebController aeb;
  aeb.Update(0.8);                // full brake
  auto out = aeb.Update(10.0);    // slow creep: TTC large but still finite
  EXPECT_EQ(out.state, AebState::kFullBrake);
  EXPECT_DOUBLE_EQ(out.brake_decel_mps2, 9.0);
}
