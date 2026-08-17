#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include <bspline_opt/uniform_bspline.h>
#include <plan_manage/close_goal_stop_trajectory.h>

namespace ego_planner
{
namespace
{

TEST(CloseGoalStopTrajectory, SelectsOnlySlowStopSegments)
{
  const Eigen::Vector3d start(3.671, -1.574, 1.351);
  const Eigen::Vector3d goal(3.671, -1.574, 1.300);
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();

  EXPECT_TRUE(isCloseGoalStopSegment(
      true, true, start, goal, zero, zero, 0.25, 0.12));
  EXPECT_FALSE(isCloseGoalStopSegment(
      false, true, start, goal, zero, zero, 0.25, 0.12));
  EXPECT_FALSE(isCloseGoalStopSegment(
      true, false, start, goal, zero, zero, 0.25, 0.12));
  EXPECT_FALSE(isCloseGoalStopSegment(
      true, true, start, goal, Eigen::Vector3d(0.13, 0.0, 0.0),
      zero, 0.25, 0.12));
}

TEST(CloseGoalStopTrajectory, CorrectsObservedFiveCentimeterResidual)
{
  const Eigen::Vector3d start(3.671, -1.574, 1.351);
  const Eigen::Vector3d goal(3.671, -1.574, 1.300);
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  double duration = closeGoalStopDuration(
      (goal - start).norm(), 0.0, 0.30, 0.25, 1.25);
  ASSERT_TRUE(std::isfinite(duration));

  UniformBspline trajectory;
  Eigen::MatrixXd control_points;
  bool feasible = false;
  for (int attempt = 0; attempt < 8; ++attempt)
  {
    ASSERT_TRUE(buildCloseGoalStopBspline(
        start, zero, zero, goal, duration, trajectory, control_points));
    trajectory.setPhysicalLimits(0.30, 0.25, 0.0);
    double required_ratio = 1.0;
    if (trajectory.checkFeasibility(required_ratio, false))
    {
      feasible = true;
      break;
    }
    ASSERT_TRUE(std::isfinite(required_ratio));
    ASSERT_GT(required_ratio, 1.0);
    duration *= required_ratio * 1.03;
  }
  ASSERT_TRUE(feasible);

  const double actual_duration = trajectory.getTimeSum();
  UniformBspline velocity = trajectory.getDerivative();
  UniformBspline acceleration = velocity.getDerivative();
  EXPECT_NEAR(
      (trajectory.evaluateDeBoorT(0.0) - start).norm(), 0.0, 1e-3);
  EXPECT_NEAR(
      (trajectory.evaluateDeBoorT(actual_duration) - goal).norm(), 0.0, 1e-6);
  EXPECT_NEAR(velocity.evaluateDeBoorT(actual_duration).norm(), 0.0, 1e-6);
  EXPECT_NEAR(acceleration.evaluateDeBoorT(actual_duration).norm(), 0.0, 1e-6);
}

} // namespace
} // namespace ego_planner

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
