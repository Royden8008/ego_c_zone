#include <gtest/gtest.h>

#include <bspline_opt/uniform_bspline.h>
#include <plan_manage/terminal_state_control_points.h>

namespace ego_planner
{
namespace
{

TEST(TerminalStateControlPoints, CubicSplineEndsAtRequestedState)
{
  Eigen::MatrixXd control_points = Eigen::MatrixXd::Random(3, 9);
  const double interval = 0.4;
  const Eigen::Vector3d position(3.2, -0.1, 1.35);
  const Eigen::Vector3d velocity(0.08, 0.04, 0.0);
  const Eigen::Vector3d acceleration(0.02, -0.01, 0.03);

  ASSERT_TRUE(enforceCubicTerminalStateControlPoints(
      control_points, interval, position, velocity, acceleration));

  UniformBspline spline(control_points, 3, interval);
  UniformBspline velocity_spline = spline.getDerivative();
  UniformBspline acceleration_spline = velocity_spline.getDerivative();
  const double duration = spline.getTimeSum();

  EXPECT_LT((spline.evaluateDeBoorT(duration) - position).norm(), 1e-10);
  EXPECT_LT((velocity_spline.evaluateDeBoorT(duration) - velocity).norm(), 1e-10);
  EXPECT_LT((acceleration_spline.evaluateDeBoorT(duration) - acceleration).norm(), 1e-10);
}

TEST(TerminalStateControlPoints, StopUsesThreeEqualTerminalPoints)
{
  Eigen::MatrixXd control_points = Eigen::MatrixXd::Random(3, 7);
  const Eigen::Vector3d position(1.0, 2.0, 1.35);

  ASSERT_TRUE(enforceCubicTerminalStateControlPoints(
      control_points, 0.25, position,
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()));

  const int last = control_points.cols() - 1;
  EXPECT_TRUE(control_points.col(last - 2).isApprox(position));
  EXPECT_TRUE(control_points.col(last - 1).isApprox(position));
  EXPECT_TRUE(control_points.col(last).isApprox(position));
}

TEST(TerminalStateControlPoints, RestoresTerminalStateAfterControlPointDrift)
{
  Eigen::MatrixXd control_points = Eigen::MatrixXd::Random(3, 9);
  const double interval = 0.4;
  const Eigen::Vector3d position(3.2, -0.1, 1.35);

  ASSERT_TRUE(enforceCubicTerminalStateControlPoints(
      control_points, interval, position,
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()));

  UniformBspline stretched_spline(control_points, 3, interval);
  stretched_spline.lengthenTime(1.08);
  const Eigen::VectorXd stretched_knots = stretched_spline.getKnot();

  // Simulate refinement moving a terminal point after non-uniform retiming.
  control_points = stretched_spline.getControlPoint();
  control_points.col(control_points.cols() - 2) +=
      Eigen::Vector3d(0.01, -0.02, 0.03);
  UniformBspline spline(control_points, 3, interval);
  spline.setKnot(stretched_knots);
  UniformBspline drifted_acceleration = spline.getDerivative().getDerivative();
  EXPECT_GT(drifted_acceleration.evaluateDeBoorT(spline.getTimeSum()).norm(), 0.05);

  ASSERT_TRUE(enforceCubicTerminalStateTrajectory(
      spline, position, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()));
  UniformBspline velocity_spline = spline.getDerivative();
  UniformBspline acceleration_spline = velocity_spline.getDerivative();
  const double duration = spline.getTimeSum();

  EXPECT_LT((spline.evaluateDeBoorT(duration) - position).norm(), 1e-10);
  EXPECT_LT(velocity_spline.evaluateDeBoorT(duration).norm(), 1e-10);
  EXPECT_LT(acceleration_spline.evaluateDeBoorT(duration).norm(), 1e-10);
  EXPECT_TRUE(spline.getKnot().isApprox(stretched_knots));
}

TEST(TerminalStateControlPoints, TimeStretchPreservesPassThroughVelocity)
{
  Eigen::MatrixXd control_points = Eigen::MatrixXd::Random(3, 9);
  const double interval = 0.3;
  const Eigen::Vector3d position(5.75, -0.45, 1.54);
  const Eigen::Vector3d velocity(-0.01, -0.12, -0.004);
  const Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();

  ASSERT_TRUE(enforceCubicTerminalStateControlPoints(
      control_points, interval, position, velocity, acceleration));
  UniformBspline spline(control_points, 3, interval);

  ASSERT_TRUE(lengthenAndRestoreCubicTerminalState(
      spline, 1.08, position, velocity, acceleration));

  UniformBspline velocity_spline = spline.getDerivative();
  UniformBspline acceleration_spline = velocity_spline.getDerivative();
  const double duration = spline.getTimeSum();
  EXPECT_LT((spline.evaluateDeBoorT(duration) - position).norm(), 1e-10);
  EXPECT_LT((velocity_spline.evaluateDeBoorT(duration) - velocity).norm(), 1e-10);
  EXPECT_LT((acceleration_spline.evaluateDeBoorT(duration) - acceleration).norm(),
            1e-10);
}

TEST(TerminalStateControlPoints, SmallStretchMakesPassThroughVelocityFeasible)
{
  const double interval = 0.4;
  Eigen::MatrixXd control_points(3, 9);
  control_points.setZero();
  control_points(1, 5) = -0.32 * interval;

  const Eigen::Vector3d terminal_velocity(0.0, -0.12, 0.0);
  const Eigen::Vector3d terminal_position(
      0.0, control_points(1, 5) + terminal_velocity.y() * interval, 1.35);
  control_points.row(2).setConstant(1.35);
  ASSERT_TRUE(enforceCubicTerminalStateControlPoints(
      control_points, interval, terminal_position, terminal_velocity,
      Eigen::Vector3d::Zero()));

  UniformBspline spline(control_points, 3, interval);
  spline.setPhysicalLimits(0.30, 10.0, 0.0);
  double ratio = 1.0;
  EXPECT_FALSE(spline.checkFeasibility(ratio, false));
  EXPECT_GT(ratio, 1.0);
  EXPECT_LT(ratio, 1.10);

  bool feasible = false;
  double cumulative_stretch = 1.0;
  for (int attempt = 0; attempt < 3 && !feasible; ++attempt)
  {
    spline.checkFeasibility(ratio, false);
    ASSERT_GT(ratio, 1.0);
    ASSERT_LT(ratio, 1.10);
    double stretch = ratio * 1.01;
    if (cumulative_stretch * stretch > 1.25)
      stretch = 1.25 / cumulative_stretch;
    cumulative_stretch *= stretch;
    ASSERT_LE(cumulative_stretch, 1.25);
    ASSERT_TRUE(lengthenAndRestoreCubicTerminalState(
        spline, stretch, terminal_position, terminal_velocity,
        Eigen::Vector3d::Zero()));
    spline.setPhysicalLimits(0.30, 10.0, 0.0);
    double stretched_ratio = 1.0;
    feasible = spline.checkFeasibility(stretched_ratio, false);
  }
  EXPECT_TRUE(feasible);

  const double duration = spline.getTimeSum();
  EXPECT_LT((spline.getDerivative().evaluateDeBoorT(duration) -
             terminal_velocity)
                .norm(),
            1e-10);
}

} // namespace
} // namespace ego_planner

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
