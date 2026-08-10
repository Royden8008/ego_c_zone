#ifndef _FEASIBILITY_REFINEMENT_H_
#define _FEASIBILITY_REFINEMENT_H_

namespace ego_planner
{

  template <typename CheckFn, typename RefineFn>
  bool runBoundedFeasibilityRefinement(const int max_attempts,
                                       CheckFn check,
                                       RefineFn refine,
                                       int &attempts)
  {
    attempts = 0;
    double ratio = 1.0;
    while (!check(ratio))
    {
      if (attempts >= max_attempts)
        return false;

      ++attempts;
      if (!refine(ratio, attempts))
        return false;

      ratio = 1.0;
    }
    return true;
  }

} // namespace ego_planner

#endif
