#include <gtest/gtest.h>

#include <bspline_opt/uniform_bspline.h>

namespace ego_planner
{
namespace
{

TEST(UniformBsplineFeasibility, RejectsThreeDimensionalVelocityNorm)
{
  Eigen::MatrixXd control_points(3, 6);
  for (int i = 0; i < control_points.cols(); ++i)
    control_points.col(i) = i * Eigen::Vector3d(0.8, 0.8, 0.0);

  UniformBspline spline(control_points, 3, 1.0);
  spline.setPhysicalLimits(1.0, 10.0, 0.0);

  double ratio = 1.0;
  EXPECT_FALSE(spline.checkFeasibility(ratio));
  EXPECT_GT(ratio, 1.1);
}

TEST(UniformBsplineFeasibility, AcceptsVelocityWhoseNormIsWithinLimit)
{
  Eigen::MatrixXd control_points(3, 6);
  for (int i = 0; i < control_points.cols(); ++i)
    control_points.col(i) = i * Eigen::Vector3d(0.6, 0.6, 0.0);

  UniformBspline spline(control_points, 3, 1.0);
  spline.setPhysicalLimits(1.0, 10.0, 0.0);

  double ratio = 1.0;
  EXPECT_TRUE(spline.checkFeasibility(ratio));
}

TEST(UniformBsplineFeasibility, RejectsThreeDimensionalAccelerationNorm)
{
  Eigen::MatrixXd control_points(3, 6);
  const Eigen::Vector3d second_difference(0.8, 0.8, 0.0);
  for (int i = 0; i < control_points.cols(); ++i)
    control_points.col(i) = 0.5 * i * (i - 1) * second_difference;

  UniformBspline spline(control_points, 3, 1.0);
  spline.setPhysicalLimits(100.0, 1.0, 0.0);

  double ratio = 1.0;
  EXPECT_FALSE(spline.checkFeasibility(ratio));
  EXPECT_GT(ratio, 1.0);
}

} // namespace
} // namespace ego_planner

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
