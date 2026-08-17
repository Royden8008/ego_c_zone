#ifndef _TRACKING_RECOVERY_POLICY_H_
#define _TRACKING_RECOVERY_POLICY_H_

#include <algorithm>
#include <cmath>

namespace ego_planner
{
  inline double trackingRecoveryTimeScale(bool active, double configured_scale)
  {
    if (!active || !std::isfinite(configured_scale))
      return 1.0;
    return std::max(1.0, configured_scale);
  }

  inline bool trackingRecoveryErrorSettled(
      double total_error, double lateral_error, double total_trigger,
      double lateral_trigger, double release_ratio)
  {
    if (!std::isfinite(total_error) || !std::isfinite(lateral_error) ||
        !std::isfinite(total_trigger) || !std::isfinite(lateral_trigger) ||
        !std::isfinite(release_ratio) || total_trigger <= 0.0 ||
        lateral_trigger <= 0.0 || release_ratio <= 0.0 ||
        release_ratio >= 1.0)
      return false;

    return total_error <= total_trigger * release_ratio &&
           lateral_error <= lateral_trigger * release_ratio;
  }
} // namespace ego_planner

#endif
