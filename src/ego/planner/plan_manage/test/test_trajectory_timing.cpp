#include <gtest/gtest.h>

#include <cmath>

#include <plan_manage/trajectory_timing.h>

namespace ego_planner
{
namespace
{

TEST(TrajectoryTiming, ShortPassThroughDoesNotReceiveTwelveSeconds)
{
  const double minimum_time = accelerationLimitedTraversalTime(
      0.5, 0.03, 0.12, 0.30, 0.20);

  ASSERT_TRUE(std::isfinite(minimum_time));
  EXPECT_GT(minimum_time, 0.0);
  EXPECT_LT(minimum_time * 1.2, 4.0);
}

TEST(TrajectoryTiming, RejectsInvalidLimits)
{
  EXPECT_FALSE(std::isfinite(accelerationLimitedTraversalTime(
      0.5, 0.0, 0.12, 0.30, 0.0)));
  EXPECT_FALSE(std::isfinite(accelerationLimitedTraversalTime(
      0.0, 0.0, 0.12, 0.30, 0.20)));
}

} // namespace
} // namespace ego_planner

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
