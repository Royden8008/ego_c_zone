#include <gtest/gtest.h>

#include <plan_manage/tracking_recovery_policy.h>

namespace ego_planner
{
  TEST(TrackingRecoveryPolicy, UsesConfiguredScaleOnlyWhileActive)
  {
    EXPECT_DOUBLE_EQ(trackingRecoveryTimeScale(false, 1.4), 1.0);
    EXPECT_DOUBLE_EQ(trackingRecoveryTimeScale(true, 1.4), 1.4);
    EXPECT_DOUBLE_EQ(trackingRecoveryTimeScale(true, 0.8), 1.0);
  }

  TEST(TrackingRecoveryPolicy, RequiresBothErrorsInsideReleaseBand)
  {
    EXPECT_TRUE(trackingRecoveryErrorSettled(
        0.07, 0.06, 0.12, 0.11, 0.65));
    EXPECT_FALSE(trackingRecoveryErrorSettled(
        0.09, 0.06, 0.12, 0.11, 0.65));
    EXPECT_FALSE(trackingRecoveryErrorSettled(
        0.07, 0.08, 0.12, 0.11, 0.65));
  }

  TEST(TrackingRecoveryPolicy, RejectsInvalidConfiguration)
  {
    EXPECT_FALSE(trackingRecoveryErrorSettled(
        0.01, 0.01, 0.12, 0.11, 1.0));
    EXPECT_FALSE(trackingRecoveryErrorSettled(
        0.01, 0.01, 0.12, 0.11, 0.0));
  }
} // namespace ego_planner

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
