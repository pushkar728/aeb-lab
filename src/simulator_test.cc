#include "src/simulator.h"

#include <gtest/gtest.h>

namespace {

aeb::ScenarioConfig CcrsAt50Kph() {
  aeb::ScenarioConfig c;
  c.name = "CCRs_50kph";
  c.ego_speed_mps = 50.0 / 3.6;
  c.lead_speed_mps = 0.0;
  c.initial_gap_m = 40.0;
  return c;
}

}  // namespace

TEST(SimulatorTest, AebAvoidsStationaryTarget) {
  auto result = aeb::RunScenario(CcrsAt50Kph());
  EXPECT_FALSE(result.collided);
  EXPECT_GT(result.min_gap_m, 0.0);
}

TEST(SimulatorTest, WithoutAebTheCarCollides) {
  auto config = CcrsAt50Kph();
  config.aeb_enabled = false;
  auto result = aeb::RunScenario(config);
  EXPECT_TRUE(result.collided);
  EXPECT_NEAR(result.impact_speed_mps, 50.0 / 3.6, 0.1);
}
