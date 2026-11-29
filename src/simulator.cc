#include "src/simulator.h"

#include <algorithm>
#include <ostream>

#include "src/aeb_controller.h"
#include "src/ttc.h"

namespace aeb {

ScenarioResult RunScenario(const ScenarioConfig& config, std::ostream* log) {
  AebController aeb;
  double ego_pos = 0.0;
  double lead_pos = config.initial_gap_m;
  double ego_v = config.ego_speed_mps;
  double lead_v = config.lead_speed_mps;

  ScenarioResult result;
  result.min_gap_m = config.initial_gap_m;

  if (log != nullptr) {
    *log << "t,ego_speed,lead_speed,gap,ttc,state,brake_decel\n";
  }

  const int steps = static_cast<int>(config.duration_s / config.dt_s);
  for (int i = 0; i < steps; ++i) {
    const double t = i * config.dt_s;
    const double gap = lead_pos - ego_pos;
    const double closing = ego_v - lead_v;
    const double ttc = ComputeTtc(gap, closing);

    AebOutput out{AebState::kIdle, 0.0};
    if (config.aeb_enabled) {
      out = aeb.Update(ttc);
    }

    if (log != nullptr) {
      *log << t << "," << ego_v << "," << lead_v << "," << gap << "," << ttc
           << "," << static_cast<int>(out.state) << "," << out.brake_decel_mps2
           << "\n";
    }

    if (gap <= 0.0) {
      result.collided = true;
      result.min_gap_m = 0.0;
      result.impact_speed_mps = closing;
      result.collision_time_s = t;
      break;
    }
    result.min_gap_m = std::min(result.min_gap_m, gap);

    const double lead_decel =
        (t >= config.lead_brake_start_s) ? config.lead_decel_mps2 : 0.0;
    lead_v = std::max(0.0, lead_v - lead_decel * config.dt_s);
    ego_v = std::max(0.0, ego_v - out.brake_decel_mps2 * config.dt_s);
    lead_pos += lead_v * config.dt_s;
    ego_pos += ego_v * config.dt_s;
  }
  return result;
}

}  // namespace aeb
