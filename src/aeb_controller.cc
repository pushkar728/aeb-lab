#include "src/aeb_controller.h"

#include <cmath>

namespace aeb {
namespace {

AebState StateFromTtc(const AebConfig& config, double ttc_s) {
  if (ttc_s <= config.full_brake_ttc_s) return AebState::kFullBrake;
  if (ttc_s <= config.partial_brake_ttc_s) return AebState::kPartialBrake;
  if (ttc_s <= config.warning_ttc_s) return AebState::kWarning;
  return AebState::kIdle;
}

bool IsBraking(AebState state) {
  return state == AebState::kPartialBrake || state == AebState::kFullBrake;
}

double DecelFor(const AebConfig& config, AebState state) {
  switch (state) {
    case AebState::kPartialBrake:
      return config.partial_decel_mps2;
    case AebState::kFullBrake:
      return config.full_decel_mps2;
    default:
      return 0.0;
  }
}

}  // namespace

AebController::AebController(AebConfig config) : config_(config) {}

AebOutput AebController::Update(double ttc_s) {
  const AebState target = StateFromTtc(config_, ttc_s);

  // Latch: once braking, keep braking until the threat is gone, i.e. the ego
  // car is no longer closing in on the target (TTC becomes infinite).
  const bool threat_remains = std::isfinite(ttc_s);
  const bool hold = IsBraking(state_) && threat_remains && target < state_;
  if (!hold) {
    state_ = target;
  }
  return AebOutput{state_, DecelFor(config_, state_)};
}

}  // namespace aeb
