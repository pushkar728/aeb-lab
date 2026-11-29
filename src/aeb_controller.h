#pragma once

#include <cstdint>

namespace aeb {

enum class AebState : std::uint8_t { kIdle, kWarning, kPartialBrake, kFullBrake };

struct AebConfig {
  double warning_ttc_s = 2.6;
  double partial_brake_ttc_s = 1.6;
  double full_brake_ttc_s = 0.9;
  double partial_decel_mps2 = 4.0;
  double full_decel_mps2 = 9.0;
};

struct AebOutput {
  AebState state;
  double brake_decel_mps2;
};

class AebController {
 public:
  explicit AebController(AebConfig config = AebConfig{});

  // Call once per cycle with the latest TTC (seconds).
  AebOutput Update(double ttc_s);

  AebState state() const { return state_; }

 private:
  AebConfig config_;
  AebState state_ = AebState::kIdle;
};

}  // namespace aeb
