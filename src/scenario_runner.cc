#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "src/simulator.h"

namespace {

constexpr double kKph = 1.0 / 3.6;

aeb::ScenarioConfig Make(const std::string& name, double ego_kph,
                         double lead_kph, double gap_m,
                         double lead_decel = 0.0, double brake_start_s = 0.0) {
  aeb::ScenarioConfig c;
  c.name = name;
  c.ego_speed_mps = ego_kph * kKph;
  c.lead_speed_mps = lead_kph * kKph;
  c.initial_gap_m = gap_m;
  c.lead_decel_mps2 = lead_decel;
  c.lead_brake_start_s = brake_start_s;
  return c;
}

std::vector<aeb::ScenarioConfig> BuildScenarios() {
  return {
      Make("CCRs_20kph", 20, 0, 40),
      Make("CCRs_30kph", 30, 0, 40),
      Make("CCRs_50kph", 50, 0, 40),
      Make("CCRm_50_vs_20kph", 50, 20, 40),
      Make("CCRb_50kph", 50, 50, 40, 2.0, 1.0),
  };
}

}  // namespace

int main(int argc, char** argv) {
  const std::filesystem::path out_dir = (argc > 1) ? argv[1] : "logs";
  std::filesystem::create_directories(out_dir);

  std::cout << std::left << std::setw(20) << "Scenario" << std::setw(8)
            << "Result" << std::setw(12) << "MinGap(m)" << "Impact(m/s)\n";

  int failures = 0;
  for (const auto& config : BuildScenarios()) {
    std::ofstream csv(out_dir / (config.name + ".csv"));
    const aeb::ScenarioResult r = aeb::RunScenario(config, &csv);
    const bool passed = !r.collided && r.min_gap_m >= config.required_min_gap_m;
    if (!passed) ++failures;
    std::cout << std::left << std::setw(20) << config.name << std::setw(8)
              << (passed ? "PASS" : "FAIL") << std::setw(12) << std::fixed
              << std::setprecision(2) << r.min_gap_m << r.impact_speed_mps
              << "\n";
  }
  std::cout << (failures == 0 ? "ALL SCENARIOS PASSED\n"
                              : "SCENARIO FAILURES DETECTED\n");
  return failures == 0 ? 0 : 1;
}
