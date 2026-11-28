#include "src/ttc.h"

#include <cmath>

#include <gtest/gtest.h>

TEST(TtcTest, ClosingTargetGivesFiniteTtc) {
  EXPECT_DOUBLE_EQ(aeb::ComputeTtc(40.0, 10.0), 4.0);
}

TEST(TtcTest, OpeningTargetGivesInfinity) {
  EXPECT_TRUE(std::isinf(aeb::ComputeTtc(40.0, -5.0)));
}
