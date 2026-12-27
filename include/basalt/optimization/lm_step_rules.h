/**
 * @file lm_step_rules.h
 * @brief Step and stop rules shared by the two calibration solvers,
 * PosesOptimization (cameras) and SplineOptimization (cameras and IMU).
 *
 * Both damp the normal equations as H + lambda * diag(H), Marquardt's form,
 * so the same rules hold for both. They live here so the two cannot drift
 * apart.
 */
#pragma once

#include <cmath>

namespace basalt {

/// @brief True when a Levenberg-Marquardt trial step is taken: the cost did
/// not rise, the step quality is not negative, the new cost is finite and no
/// grid corner dropped out of the cost.
/// @param cost_drop cost before the step minus the cost after it.
/// @param step_quality actual over predicted cost decrease; NaN is rejected.
/// @param new_cost cost after the trial step.
/// @param corners_before corners in the cost before the step.
/// @param corners_after corners in the cost after the step.
/// @return true when the step is kept, false when it is rolled back.
// WHY: a step whose predicted drop was negative (a near-singular solve) and
// whose cost rose has a positive quality, so it was taken: one raised the
// cost from 56 to 5e29 and moved the time offset out of the recording.
// WHY: a cost over fewer corners is not comparable. A nearly undamped step
// with the time offset free moved it off the recording, every corner left
// the spline, the IMU terms alone cost less, and the step was taken; the
// next solve had no corners and the run failed.
[[nodiscard]] inline bool lmStepAccepted(double cost_drop, double step_quality,
                                         double new_cost, int corners_before,
                                         int corners_after) {
  return cost_drop >= 0 && step_quality >= 0 && std::isfinite(new_cost) &&
         corners_after >= corners_before;
}

/// Which test ended a solve.
enum class LmStopRule {
  NONE,       ///< not converged
  INCREMENT,  ///< lmIncrementConverged()
  REL_COST,   ///< accepted steps in a row with a small relative cost drop
  SETTLED     ///< SettledAnswer, set by the camera-IMU calibrator
};

/// @brief Name of a stop rule as written to the run status files.
[[nodiscard]] inline const char *lmStopRuleName(LmStopRule rule) {
  switch (rule) {
    case LmStopRule::INCREMENT:
      return "increment";
    case LmStopRule::REL_COST:
      return "relative_cost";
    case LmStopRule::SETTLED:
      return "settled_answer";
    case LmStopRule::NONE:
      break;
  }
  return "none";
}

/// @brief True when the largest increment shows the solve has reached a
/// minimum: it is under stop_thresh even with the damping taken out.
///
/// For weakly correlated parameters Marquardt damping divides each increment
/// by about (1 + lambda), so max_inc * (1 + lambda) estimates the undamped
/// increment. It is an estimate, not a bound: for strongly correlated
/// parameters at high damping it is in effect a test of the gradient scaled
/// by the curvature, max |b_i / H_ii|. The test holds whether the trial step
/// was then accepted or not: at a true minimum the last step is often
/// rejected on rounding.
/// @param max_inc largest absolute entry of the damped increment.
/// @param lambda damping the increment was solved with, >= 0.
/// @param stop_thresh threshold on the undamped increment.
/// @return true when converged; false for any value that is not finite, a
/// negative lambda, or a stop_thresh of zero or less.
// WHY: the raw max_inc was tested, and at the damping cap of 100 every
// increment is about 100 times smaller than the undamped one. A solve stuck
// 4 percent above its minimum, rejecting every step, reached max_inc 7e-9,
// under 1e-8, so it was reported as converged and saved with exit 0.
[[nodiscard]] inline bool lmIncrementConverged(double max_inc, double lambda,
                                               double stop_thresh) {
  return std::isfinite(max_inc) && std::isfinite(lambda) && lambda >= 0 &&
         max_inc * (1 + lambda) < stop_thresh;
}

}  // namespace basalt
