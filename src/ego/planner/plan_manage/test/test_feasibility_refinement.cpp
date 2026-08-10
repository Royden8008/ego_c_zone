#include <gtest/gtest.h>

#include <plan_manage/feasibility_refinement.h>

namespace ego_planner
{
namespace
{

TEST(FeasibilityRefinement, RejectsAfterExactlyThreeFailedRefinements)
{
  int check_calls = 0;
  int refine_calls = 0;
  int attempts = 0;

  const bool feasible = runBoundedFeasibilityRefinement(
      3,
      [&](double &ratio) {
        ++check_calls;
        ratio = 1.2;
        return false;
      },
      [&](double ratio, int attempt) {
        ++refine_calls;
        EXPECT_DOUBLE_EQ(ratio, 1.2);
        EXPECT_EQ(attempt, refine_calls);
        return true;
      },
      attempts);

  EXPECT_FALSE(feasible);
  EXPECT_EQ(attempts, 3);
  EXPECT_EQ(refine_calls, 3);
  EXPECT_EQ(check_calls, 4);
}

TEST(FeasibilityRefinement, AcceptsTrajectoryMadeFeasibleOnThirdAttempt)
{
  int refinements = 0;
  int attempts = 0;

  const bool feasible = runBoundedFeasibilityRefinement(
      3,
      [&](double &ratio) {
        ratio = 1.1;
        return refinements == 3;
      },
      [&](double, int) {
        ++refinements;
        return true;
      },
      attempts);

  EXPECT_TRUE(feasible);
  EXPECT_EQ(attempts, 3);
}

} // namespace
} // namespace ego_planner

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
