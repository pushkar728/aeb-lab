#include "src/ttc.h"

#include <limits>

namespace aeb {

double ComputeTtc(double gap_m, double closing_speed_mps) {
  if (closing_speed_mps <= 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  return gap_m / closing_speed_mps;
}

}  // namespace aeb
