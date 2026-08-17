#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include <plan_manage/course_trajectory_timing.h>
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

TEST(TrajectoryTiming, CourseFinalStretchUsesRequiredRatioWithMargin)
{
  EXPECT_NEAR(
      boundedCourseTimeStretchStep(1.25, 1.0, 1.50, 2.00, 1.01),
      1.2625, 1e-9);
}

TEST(TrajectoryTiming, CourseFinalStretchHonorsStepAndTotalLimits)
{
  EXPECT_DOUBLE_EQ(
      boundedCourseTimeStretchStep(2.0, 1.0, 1.50, 2.00, 1.01), 1.50);
  EXPECT_DOUBLE_EQ(
      boundedCourseTimeStretchStep(1.4, 1.6, 1.50, 2.00, 1.01), 1.25);
  EXPECT_DOUBLE_EQ(
      boundedCourseTimeStretchStep(1.2, 2.0, 1.50, 2.00, 1.01), 1.0);
}

TEST(TrajectoryTiming, CourseFinalStretchRejectsInvalidInputs)
{
  EXPECT_DOUBLE_EQ(
      boundedCourseTimeStretchStep(1.0, 1.0, 1.50, 2.00, 1.01), 1.0);
  EXPECT_DOUBLE_EQ(
      boundedCourseTimeStretchStep(
          std::numeric_limits<double>::quiet_NaN(),
          1.0, 1.50, 2.00, 1.01),
      1.0);
}

} // namespace
} // namespace ego_planner

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
