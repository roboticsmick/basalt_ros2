/**
BSD 3-Clause License

This file is part of the Basalt project.
https://gitlab.com/VladyslavUsenko/basalt.git

Copyright (c) 2019, Vladyslav Usenko and Nikolaus Demmel.
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/
#pragma once

#include <basalt/calibration/aprilgrid.h>
#include <basalt/io/dataset_io.h>
#include <basalt/utils/common_types.h>
#include <basalt/calibration/calibration.hpp>

#include <tbb/concurrent_unordered_map.h>
#include <algorithm>
#include <map>
#include <set>
#include <unordered_map>
#include <vector>

namespace basalt {

struct CalibCornerData {
  Eigen::aligned_vector<Eigen::Vector2d> corners;
  std::vector<int> corner_ids;
  std::vector<double> radii;  //!< threshold used for maximum displacement
                              //! during sub-pix refinement; Search region is
  //! slightly larger.
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct ProjectedCornerData {
  Eigen::aligned_vector<Eigen::Vector2d> corners_proj;
  std::vector<bool> corners_proj_success;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct CalibInitPoseData {
  Sophus::SE3d T_a_c;
  size_t num_inliers;

  Eigen::aligned_vector<Eigen::Vector2d> reprojected_corners;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

using CalibCornerMap = tbb::concurrent_unordered_map<TimeCamId, CalibCornerData,
                                                     std::hash<TimeCamId>>;

// Using std::unordered_map instead of tbb::concurrent_unordered_map
// to avoid alignment issues with Eigen types in CalibInitPoseData
using CalibInitPoseMap =
    std::unordered_map<TimeCamId, CalibInitPoseData, std::hash<TimeCamId>>;

class CalibHelper {
 public:
  /// @brief Long image side, in pixels, above which detectCorners() warns.
  ///
  /// Measured on one camera only: 2784 x 2436 detects every frame and
  /// 5568 x 4872 does not; the value between them is an assumption.
  static constexpr size_t DETECT_WARN_LONG_SIDE_PX = 4000;
  static_assert(DETECT_WARN_LONG_SIDE_PX > 0, "divisor in detectDownscale");

  /// @brief Whether an image is large enough for the tag detector to miss tags.
  /// @param width Image width in pixels.
  /// @param height Image height in pixels.
  /// @return True when the longer side exceeds DETECT_WARN_LONG_SIDE_PX.
  [[nodiscard]] static bool imageMayLoseTags(size_t width, size_t height) {
    return std::max(width, height) > DETECT_WARN_LONG_SIDE_PX;
  }

  /// @brief Smallest integer downscale that brings the longer side to
  /// DETECT_WARN_LONG_SIDE_PX or less.
  /// @param width Image width in pixels.
  /// @param height Image height in pixels.
  /// @return 1 for an image that needs no downscale, else the factor.
  [[nodiscard]] static size_t detectDownscale(size_t width, size_t height) {
    const size_t long_side = std::max(width, height);
    if (long_side <= DETECT_WARN_LONG_SIDE_PX) return 1;
    return (long_side + DETECT_WARN_LONG_SIDE_PX - 1) / DETECT_WARN_LONG_SIDE_PX;
  }

  static void detectCorners(const VioDatasetPtr& vio_data,
                            const AprilGrid& april_grid,
                            CalibCornerMap& calib_corners,
                            CalibCornerMap& calib_corners_rejected);

  static void initCamPoses(
      const Calibration<double>::Ptr& calib,
      const Eigen::aligned_vector<Eigen::Vector4d>& aprilgrid_corner_pos_3d,
      CalibCornerMap& calib_corners, CalibInitPoseMap& calib_init_poses);

  static bool initializeIntrinsics(
      const Eigen::aligned_vector<Eigen::Vector2d>& corners,
      const std::vector<int>& corner_ids, const AprilGrid& aprilgrid, int cols,
      int rows, Eigen::Vector4d& init_intr);

  static bool initializeIntrinsicsPinhole(
      const std::vector<CalibCornerData*> pinhole_corners,
      const AprilGrid& aprilgrid, int cols, int rows,
      Eigen::Vector4d& init_intr);

 private:
  inline static double square(double x) { return x * x; }

  inline static double hypot(double a, double b) {
    return sqrt(square(a) + square(b));
  }

  /// @param[out] refit_kept optional; true when the refit on the RANSAC
  /// inliers replaced the minimal-sample pose.
  static void computeInitialPose(
      const Calibration<double>::Ptr& calib, size_t cam_id,
      const Eigen::aligned_vector<Eigen::Vector4d>& aprilgrid_corner_pos_3d,
      const basalt::CalibCornerData& cd, basalt::CalibInitPoseData& cp,
      bool* refit_kept = nullptr);

  static size_t computeReprojectionError(
      const UnifiedCamera<double>& cam_calib,
      const Eigen::aligned_vector<Eigen::Vector2d>& corners,
      const std::vector<int>& corner_ids,
      const Eigen::aligned_vector<Eigen::Vector4d>& aprilgrid_corner_pos_3d,
      const Sophus::SE3d& T_target_camera, double& error);
};

/// @brief Rule for rejecting corners after a solve.
struct CornerRejectRule {
  double threshold_px = 0.0;  //!< reject a corner whose error is above this
  double max_rejected_fraction = 0.5;  //!< drop a frame that loses more
  size_t min_kept = 15;  //!< drop a frame left with fewer corners than this
};

/// @brief Corners and frames to leave out of the next solve.
struct CornerRejection {
  /// Per frame, indices into CalibCornerData::corners, ascending. A frame
  /// with no rejected corner has no entry.
  std::map<TimeCamId, std::vector<size_t>> corners;
  std::set<TimeCamId> frames;  //!< frames dropped whole

  bool operator==(const CornerRejection& o) const {
    return corners == o.corners && frames == o.frames;
  }
  bool operator!=(const CornerRejection& o) const { return !(*this == o); }
};

/// @brief The worse of two exit codes of basalt_calibrate, where 0 is
/// done, 1 is failed and 2 is saved but not converged.
/// @param a first exit code, 0, 1 or 2.
/// @param b second exit code, 0, 1 or 2.
/// @return 1 when either is 1, else the larger.
// WHY: a plain maximum ranks 2 above 1, so a script that got "not converged"
// from one step and a failure from another reported only the first.
inline int worseExitCode(int a, int b) {
  if (a == 1 || b == 1) return 1;
  return a > b ? a : b;
}

/// @brief Scale a rejection threshold given for an 800 px high image.
/// @param px_at_800 threshold in pixels at 800 px image height, above 0.
/// @param image_height height of the calibrated image in pixels, above 0.
/// @return threshold in pixels of the calibrated image.
inline double scaledRejectThreshold(double px_at_800, int image_height) {
  BASALT_ASSERT(px_at_800 > 0 && image_height > 0);
  return px_at_800 * static_cast<double>(image_height) / 800.0;
}

/// @brief Decide which corners and frames the next solve leaves out.
///
/// The decision uses only the errors passed in, never an earlier decision,
/// so a corner or frame comes back when the errors passed in are under the
/// threshold again. How the caller scores a dropped frame decides whether
/// that can happen. An error that is not finite counts as rejected.
/// @param errors_px per frame, the reprojection error of every detected
/// corner against the current model, in CalibCornerData::corners order.
/// @param rule threshold and frame rule; threshold_px above 0.
/// @return the rejected set, in TimeCamId order.
inline CornerRejection selectRejectedCorners(
    const std::map<TimeCamId, std::vector<double>>& errors_px,
    const CornerRejectRule& rule) {
  BASALT_ASSERT(rule.threshold_px > 0);
  BASALT_ASSERT(rule.max_rejected_fraction >= 0 &&
                rule.max_rejected_fraction <= 1);

  CornerRejection out;
  for (const auto& kv : errors_px) {
    const std::vector<double>& errors = kv.second;
    std::vector<size_t> rejected;
    for (size_t k = 0; k < errors.size(); k++) {
      // Written so that NaN, which fails every comparison, is rejected.
      if (!(errors[k] <= rule.threshold_px)) rejected.emplace_back(k);
    }
    if (rejected.empty()) continue;

    const size_t kept = errors.size() - rejected.size();
    const bool most_lost =
        static_cast<double>(rejected.size()) >
        rule.max_rejected_fraction * static_cast<double>(errors.size());
    if (most_lost || kept < rule.min_kept) out.frames.insert(kv.first);
    out.corners.emplace(kv.first, std::move(rejected));
  }
  return out;
}

/// @brief Outcome of runRejectPasses.
struct RejectPassResult {
  int refits = 0;       //!< refits done
  bool stable = false;  //!< the rejected set stopped changing
  bool ok = true;       //!< false when a refit failed
};

/// @brief Score, reject and refit until the rejected set stops changing.
/// @param max_passes most refits allowed, above 0.
/// @param[in,out] current the rejected set the model was last fitted with.
/// @param score callable returning the CornerRejection for the current model.
/// @param refit callable taking the pass index; refits the model with
/// current and returns false on failure, which ends the passes.
/// @return refits done, whether the set settled, and whether a refit failed.
template <class ScoreFn, class RefitFn>
RejectPassResult runRejectPasses(int max_passes, CornerRejection& current,
                                 ScoreFn&& score, RefitFn&& refit) {
  BASALT_ASSERT(max_passes > 0);
  RejectPassResult res;
  for (int pass = 0; pass < max_passes && !res.stable; pass++) {
    CornerRejection next = score();
    if (next == current) {
      res.stable = true;
      continue;
    }
    current = std::move(next);
    if (!refit(pass)) {
      res.ok = false;
      return res;
    }
    res.refits++;
  }
  // WHY: the loop scores before each refit, so the model from the last
  // allowed refit was never scored and a run that settled on it was reported
  // as not stable. Score it once more.
  if (!res.stable) res.stable = score() == current;
  return res;
}

}  // namespace basalt

namespace cereal {
template <class Archive>
void serialize(Archive& ar, basalt::CalibCornerData& c) {
  ar(c.corners, c.corner_ids, c.radii);
}

template <class Archive>
void serialize(Archive& ar, basalt::CalibInitPoseData& c) {
  ar(c.T_a_c, c.num_inliers, c.reprojected_corners);
}
}  // namespace cereal
