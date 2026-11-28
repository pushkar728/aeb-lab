#pragma once

namespace aeb {

// Time-to-collision in seconds.
// Returns infinity if the target is not getting closer.
double ComputeTtc(double gap_m, double closing_speed_mps);

}  // namespace aeb
