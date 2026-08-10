#include <gtest/gtest.h>

#include <bspline_opt/uniform_bspline.h>
#include <plan_manage/pass_through_constraint.h>

namespace ego_planner
{
namespace
{

UniformBspline makeCrossingSpline(const double lateral_offset)
{
  Eigen::MatrixXd control_points(3, 9);
  for (int index = 0; index < control_points.cols(); ++index)
  {
    control_points(0, index) = -1.0 + 0.25 * index;
    control_points(1, index) = lateral_offset;
    control_points(2, index) = 1.35;
  }
  return UniformBspline(control_points, 3, 0.2);
}

TEST(PassThroughConstraint, MeasuresCenterPlaneCrossing)
{
  UniformBspline trajectory = makeCrossingSpline(0.03);
  const PassThroughCheck result = evaluatePassThroughConstraint(
      trajectory, Eigen::Vector3d(0.0, 0.0, 1.35),
      Eigen::Vector3d::UnitX());

  EXPECT_TRUE(result.crosses_plane);
  EXPECT_NEAR(result.lateral_distance, 0.03, 1e-6);
  EXPECT_LT(result.lateral_distance, 0.08);
}

TEST(PassThroughConstraint, DetectsPathThatBypassesCenter)
{
  UniformBspline trajectory = makeCrossingSpline(0.12);
  const PassThroughCheck result = evaluatePassThroughConstraint(
      trajectory, Eigen::Vector3d(0.0, 0.0, 1.35),
      Eigen::Vector3d::UnitX());

  EXPECT_TRUE(result.crosses_plane);
  EXPECT_GT(result.lateral_distance, 0.08);
}

} // namespace
} // namespace ego_planner

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
