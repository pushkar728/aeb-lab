#include <algorithm>
#include <chrono>
#include <cstddef>
#include <iostream>
#include <random>
#include <vector>

#include "src/aeb_controller.h"
#include "src/kalman_tracker.h"
#include "src/ttc.h"

int main() {
  constexpr std::size_t kIterations = 1000000;
  constexpr double kDt = 0.01;

  aeb::KalmanTracker tracker;
  aeb::AebController controller;
  std::mt19937 rng(42);
  std::normal_distribution<double> noise(0.0, 0.5);

  std::vector<double> latencies_ns;
  latencies_ns.reserve(kIterations);
  volatile double sink = 0.0;  // keeps the optimizer from removing the work

  double true_gap = 60.0;
  for (std::size_t i = 0; i < kIterations; ++i) {
    true_gap -= 0.05;
    if (true_gap < 1.0) true_gap = 60.0;
    const double radar_gap = true_gap + noise(rng);

    const auto start = std::chrono::steady_clock::now();
    tracker.Update(radar_gap, kDt);
    const double ttc =
        aeb::ComputeTtc(tracker.gap_m(), tracker.closing_speed_mps());
    const aeb::AebOutput out = controller.Update(ttc);
    const auto end = std::chrono::steady_clock::now();

    sink = out.brake_decel_mps2;
    latencies_ns.push_back(
        std::chrono::duration<double, std::nano>(end - start).count());
  }

  static_cast<void>(sink);
  std::sort(latencies_ns.begin(), latencies_ns.end());
  double sum = 0.0;
  for (const double v : latencies_ns) sum += v;

  std::cout << "AEB decision path (Kalman update + TTC + state machine)\n";
  std::cout << "iterations: " << kIterations << "\n";
  std::cout << "mean: " << sum / static_cast<double>(kIterations) << " ns\n";
  std::cout << "p50:  " << latencies_ns[kIterations / 2] << " ns\n";
  std::cout << "p99:  " << latencies_ns[kIterations * 99 / 100] << " ns\n";
  std::cout << "max:  " << latencies_ns.back() << " ns\n";
  return 0;
}
