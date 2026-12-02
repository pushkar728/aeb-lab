#pragma once

#include <cstdint>
#include <iosfwd>
#include <string>

namespace aeb {

struct ScenarioConfig {
  std::string name = "unnamed";
  double ego_speed_mps = 0.0;
  double lead_speed_mps = 0.0;
  double initial_gap_m = 0.0;
  double lead_decel_mps2 = 0.0;    // lead car braking (0 = constant speed)
  double lead_brake_start_s = 0.0;
  double duration_s = 15.0;
  double dt_s = 0.01;
  bool aeb_enabled = true;
  double radar_noise_std_m = 0.5;  // synthetic radar range noise (0 = perfect)
  std::uint32_t radar_seed = 42;   // fixed seed: runs are repeatable
  double required_min_gap_m = 1.0;  // pass criterion: stop at least this far away
};

struct ScenarioResult {
  bool collided = false;
  double min_gap_m = 0.0;
  double impact_speed_mps = 0.0;   // relative speed at impact
  double collision_time_s = 0.0;
};

// Runs one scenario. If `log` is not null, writes a CSV row per time step.
ScenarioResult RunScenario(const ScenarioConfig& config,
                           std::ostream* log = nullptr);

}  // namespace aeb
