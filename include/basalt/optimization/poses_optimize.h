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
#include <basalt/calibration/calibration_helper.h>
#include <basalt/optimization/lm_step_rules.h>
#include <basalt/optimization/poses_linearize.h>

#include <cmath>

#include <tbb/parallel_reduce.h>

namespace basalt {

class PosesOptimization {
  static constexpr size_t POSE_SIZE = 6;

  using Scalar = double;

  typedef LinearizePosesOpt<Scalar, SparseHashAccumulator<Scalar>> LinearizeT;

  using SE3 = typename LinearizeT::SE3;
  using Vector2 = typename LinearizeT::Vector2;
  using Vector3 = typename LinearizeT::Vector3;
  using Vector4 = typename LinearizeT::Vector4;
  using VectorX = typename LinearizeT::VectorX;

  using AprilgridCornersDataIter =
      typename Eigen::aligned_vector<AprilgridCornersData>::const_iterator;

 public:
  PosesOptimization()
      : lambda(1e-6), min_lambda(1e-12), max_lambda(100), lambda_vee(2) {}

  /// @brief The damping and its growth factor, as the next optimize() uses
  /// them. init() keeps both.
  std::pair<Scalar, Scalar> damping() const { return {lambda, lambda_vee}; }

  /// @brief Set the damping and its growth factor, for a solve that starts
  /// again from other values. @param state a value damping() returned.
  void setDamping(const std::pair<Scalar, Scalar> &state) {
    lambda = state.first;
    lambda_vee = state.second;
  }

  Vector2 getOpticalCenter(size_t i) {
    return calib->intrinsics[i].getParam().template segment<2>(2);
  }

  void resetCalib(size_t num_cams, const std::vector<std::string> &cam_types) {
    BASALT_ASSERT(cam_types.size() == num_cams);

    calib.reset(new Calibration<Scalar>);
    fixed_intrinsics.clear();

    for (size_t i = 0; i < cam_types.size(); i++) {
      calib->intrinsics.emplace_back(
          GenericCamera<Scalar>::fromString(cam_types[i]));

      if (calib->intrinsics.back().getName() != cam_types[i]) {
        std::cerr << "Unknown camera type " << cam_types[i] << " default to "
                  << calib->intrinsics.back().getName() << std::endl;
      }
    }
    calib->T_i_c.resize(num_cams);
  }

  /// @brief Load calibration.json from a folder.
  ///
  /// A file that cannot be opened or parsed leaves the calibration and the
  /// fixed intrinsics as they were; a loaded file replaces the calibration
  /// object, so a caller can tell the two apart.
  /// @param p folder path ending in a separator.
  void loadCalib(const std::string &p) {
    std::string path = p + "calibration.json";

    std::ifstream is(path);

    if (!is.good()) {
      std::cout << "No calibration found" << std::endl;
      return;
    }
    std::shared_ptr<Calibration<Scalar>> loaded(new Calibration<Scalar>);
    // WHY: cereal throws on a truncated or empty file, and the exception
    // ended the GUI at load_dataset.
    try {
      cereal::JSONInputArchive archive(is);
      archive(*loaded);
    } catch (const std::exception &e) {
      std::cerr << "ERROR: " << path << " cannot be read: " << e.what()
                << std::endl;
      return;
    }
    calib = loaded;
    fixed_intrinsics.clear();
    std::cout << "Loaded calibration from: " << path << std::endl;
  }

  /// @brief Hold some intrinsic parameters of one camera fixed in optimize().
  ///
  /// The parameters keep their current value. The list is dropped when the
  /// calibration is reset or loaded, because the model may change.
  /// @param cam_id camera index, below the number of cameras.
  /// @param indices parameter indices in the model's getParam() order, each
  /// in [0, getN()). Empty frees every parameter of this camera.
  /// @return false, with nothing changed, when there is no calibration or an
  /// argument is out of range.
  [[nodiscard]] bool setFixedIntrinsics(size_t cam_id, const std::vector<int> &indices) {
    if (!calib || cam_id >= calib->intrinsics.size()) return false;
    const int n = static_cast<int>(calib->intrinsics[cam_id].getN());
    for (const int k : indices) {
      if (k < 0 || k >= n) return false;
    }
    fixed_intrinsics.resize(calib->intrinsics.size());
    fixed_intrinsics[cam_id] = indices;
    return true;
  }

  /// @brief Hold the transforms between the cameras fixed in optimize().
  /// Their rows of the system are then empty and their increment is zero.
  /// The setting stays until it is changed; init(), resetCalib() and
  /// loadCalib() keep it.
  /// @param fix true to hold them fixed.
  void setFixExtrinsics(bool fix) { ccd.fix_extrinsics = fix; }

  /// @brief Per camera, the intrinsic indices held fixed; empty when no
  /// camera has a list.
  const std::vector<std::vector<int>> &fixedIntrinsics() const {
    return fixed_intrinsics;
  }

  bool calibInitialized() const { return calib != nullptr; }
  bool initialized() const { return true; }

  /// Measurements per reduce leaf. WHY: a floating-point sum depends on its
  /// grouping, and the grouping of a deterministic reduce depends only on the
  /// grain. A grain derived from the core count would bring back results that
  /// change from machine to machine, so this stays a constant.
  static constexpr size_t REDUCE_GRAIN = 16;

  /// Accepted steps in a row that must pass the relative cost test.
  static constexpr int REL_COST_STEPS_NEEDED = 2;

  /// Default for the relative cost stop test, see optimize().
  static constexpr double DEFAULT_REL_COST_THRESH = 1e-9;

  /// @brief True when the cost drop of an accepted step is small enough to
  /// count towards the relative cost stop test.
  /// @param f_diff cost before minus cost after the step.
  /// @param cost cost before the step.
  /// @param rel_cost_thresh fraction of the cost; zero or less turns it off.
  static bool costDropIsSmall(double f_diff, double cost,
                              double rel_cost_thresh) {
    return rel_cost_thresh > 0 && f_diff >= 0 &&
           f_diff <= rel_cost_thresh * cost;
  }

  /// @brief One Levenberg-Marquardt step.
  /// @param opt_intrinsics also optimise the intrinsics, not only the poses.
  /// @param huber_thresh Huber loss threshold in pixels.
  /// @param stop_thresh converged when the largest parameter increment,
  /// with the damping taken out, is below this (lmIncrementConverged()).
  /// @param[out] error cost after an accepted step, else the cost before it;
  /// not finite if the data is not.
  /// @param[out] num_points corners that entered the cost.
  /// @param[out] reprojection_error summed reprojection error in pixels.
  /// @param rel_cost_thresh converged when REL_COST_STEPS_NEEDED accepted
  /// steps in a row each lower the cost by less than this fraction of the
  /// cost. Zero or less turns the test off.
  /// @return true when converged.
  bool optimize(bool opt_intrinsics, double huber_thresh, double stop_thresh,
                double &error, int &num_points, double &reprojection_error,
                double rel_cost_thresh = DEFAULT_REL_COST_THRESH) {
    // Only the value no caller passes from user input is asserted. The callers
    // check huber_thresh; any stop_thresh is safe, 0 or less never fires.
    BASALT_ASSERT(rel_cost_thresh < 1);

    stop_rule_ = LmStopRule::NONE;
    stop_lambda_ = lambda;
    error = 0;
    num_points = 0;

    ccd.opt_intrinsics = opt_intrinsics;
    ccd.huber_thresh = huber_thresh;
    ccd.fixed_intrinsics =
        fixed_intrinsics.empty() ? nullptr : &fixed_intrinsics;

    LinearizePosesOpt<double, SparseHashAccumulator<double>> lopt(
        problem_size, timestam_to_pose, ccd);

    tbb::blocked_range<AprilgridCornersDataIter> april_range(
        aprilgrid_corners_measurements.begin(),
        aprilgrid_corners_measurements.end(), REDUCE_GRAIN);
    if (!linearizeCost(lopt, april_range, error, num_points,
                       reprojection_error)) {
      return false;
    }

    lopt.accum.setup_solver();
    Eigen::VectorXd Hdiag = lopt.accum.Hdiagonal();

    bool converged = false;
    const char *stop_reason = "";
    bool step = false;
    int max_iter = 10;

    while (!step && max_iter > 0 && !converged) {
      Eigen::VectorXd Hdiag_lambda = dampedDiagonal(Hdiag);

      Eigen::VectorXd inc = -lopt.accum.solve(&Hdiag_lambda);
      // WHY: a failed factorisation gives a non-finite increment, and
      // applying one aborts inside Sophus. Treat it as a rejected step and
      // retry with more damping.
      if (!inc.allFinite()) {
        std::cout << "\t[REJECTED] lambda:" << lambda
                  << " increment is not finite" << std::endl;
        increaseDamping();
        max_iter--;
        continue;
      }
      if (!fixed_intrinsics.empty()) zeroFixedIncrement(inc);
      double max_inc = inc.array().abs().maxCoeff();
      stop_lambda_ = lambda;
      if (lmIncrementConverged(max_inc, lambda, stop_thresh)) {
        converged = true;
        stop_rule_ = LmStopRule::INCREMENT;
        stop_reason = "max increment below stop_thresh";
      }

      bool rel_cost_converged = false;
      step = trialStep(lopt, april_range, inc, max_inc, rel_cost_thresh, error,
                       num_points, reprojection_error, rel_cost_converged);
      if (rel_cost_converged && !converged) {
        converged = true;
        stop_rule_ = LmStopRule::REL_COST;
        stop_reason = "relative cost decrease below rel_cost_thresh";
      }
      max_iter--;
    }

    if (converged) {
      small_cost_steps = 0;
      std::cout << "[CONVERGED] " << stop_reason << std::endl;
    }

    return converged;
  }

  /// @brief The test that ended the last optimize() as converged, NONE when
  /// it did not converge.
  LmStopRule lastStopRule() const { return stop_rule_; }

  /// @brief Damping of the last increment the last optimize() solved.
  double lastStopLambda() const { return stop_lambda_; }

  void recompute_size() {
    offset_poses.clear();
    offset_T_i_c.clear();
    offset_cam_intrinsics.clear();

    size_t curr_offset = 0;

    for (const auto &kv : timestam_to_pose) {
      offset_poses[kv.first] = curr_offset;
      curr_offset += POSE_SIZE;
    }

    offset_T_i_c.emplace_back(curr_offset);
    for (size_t i = 0; i < calib->T_i_c.size(); i++)
      offset_T_i_c.emplace_back(offset_T_i_c.back() + POSE_SIZE);

    offset_cam_intrinsics.emplace_back(offset_T_i_c.back());
    for (size_t i = 0; i < calib->intrinsics.size(); i++)
      offset_cam_intrinsics.emplace_back(offset_cam_intrinsics.back() +
                                         calib->intrinsics[i].getN());

    problem_size = offset_cam_intrinsics.back();
  }

  Sophus::SE3d getT_w_i(int64_t i) {
    auto it = timestam_to_pose.find(i);

    if (it == timestam_to_pose.end())
      return Sophus::SE3d();
    else
      return it->second;
  }

  void setAprilgridCorners3d(const Eigen::aligned_vector<Eigen::Vector4d> &v) {
    aprilgrid_corner_pos_3d = v;
  }

  void init() {
    recompute_size();
    // A new problem must not inherit a small-step count from the last one.
    small_cost_steps = 0;

    ccd.calibration = calib.get();
    ccd.aprilgrid_corner_pos_3d = &aprilgrid_corner_pos_3d;
    ccd.offset_poses = &offset_poses;
    ccd.offset_T_i_c = &offset_T_i_c;
    ccd.offset_intrinsics = &offset_cam_intrinsics;
  }

  void addAprilgridMeasurement(
      int64_t t_ns, int cam_id,
      const Eigen::aligned_vector<Eigen::Vector2d> &corners_pos,
      const std::vector<int> &corner_id) {
    aprilgrid_corners_measurements.emplace_back();

    aprilgrid_corners_measurements.back().timestamp_ns = t_ns;
    aprilgrid_corners_measurements.back().cam_id = cam_id;
    aprilgrid_corners_measurements.back().corner_pos = corners_pos;
    aprilgrid_corners_measurements.back().corner_id = corner_id;
  }

  /// @brief True when an initial pose was added for this timestamp, i.e. the
  /// frame takes part in the optimisation.
  bool hasPose(int64_t t_ns) const { return timestam_to_pose.count(t_ns) > 0; }

  void addPoseMeasurement(int64_t t_ns, const Sophus::SE3d &pose) {
    timestam_to_pose[t_ns] = pose;
  }

  /// @brief Remove every AprilGrid measurement. Poses and the calibration
  /// keep their current values, so a new measurement set refits from them.
  /// Call init() before the next optimize().
  void clearAprilgridMeasurements() { aprilgrid_corners_measurements.clear(); }

  /// @brief Remove one frame's pose from the problem.
  ///
  /// The caller must not leave a measurement for that frame, and must call
  /// init() before the next optimize().
  /// @param t_ns frame timestamp.
  /// @return false, with nothing changed, when the frame had no pose.
  [[nodiscard]] bool erasePose(int64_t t_ns) { return timestam_to_pose.erase(t_ns) > 0; }

  void setVignette(const std::vector<basalt::RdSpline<1, 4>> &vign) {
    calib->vignette = vign;
  }

  void setResolution(const Eigen::aligned_vector<Eigen::Vector2i> &resolution) {
    calib->resolution = resolution;
  }

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  std::shared_ptr<Calibration<Scalar>> calib;

 private:
  /// @brief Linearise the problem and report the cost.
  /// @param[in,out] lopt linearisation; holds the normal equations after.
  /// @param april_range measurements to reduce over.
  /// @param[out] error cost before the step.
  /// @param[out] num_points corners that entered the cost.
  /// @param[out] reprojection_error summed reprojection error in pixels.
  /// @return false when the cost is not finite, in which case the state is
  /// left unchanged.
  bool linearizeCost(
      LinearizeT &lopt,
      const tbb::blocked_range<AprilgridCornersDataIter> &april_range,
      double &error, int &num_points, double &reprojection_error) {
    // WHY: tbb::parallel_reduce splits the range by which threads are free,
    // so the cost and the normal equations were summed in a different order
    // on every run and the last bits of the result changed. The deterministic
    // reduce with a simple partitioner always splits the same way.
    tbb::parallel_deterministic_reduce(april_range, lopt,
                                       tbb::simple_partitioner());

    error = lopt.error;
    num_points = lopt.num_points;
    reprojection_error = lopt.reprojection_error;

    std::cout << "[LINEARIZE] Error: " << lopt.error << " num points "
              << lopt.num_points << std::endl;

    // WHY: a non-finite corner or pose makes the whole cost NaN. The solve
    // then returned a NaN increment, and applying it aborted inside Sophus.
    // No step can be trusted from here, so stop before touching the state.
    if (!std::isfinite(lopt.error)) {
      std::cerr << "ERROR: cost is not finite; the calibration state is left "
                   "unchanged"
                << std::endl;
      return false;
    }
    return true;
  }

  /// @brief Diagonal damping for the solve: Hdiag times lambda, floored at
  /// min_lambda.
  Eigen::VectorXd dampedDiagonal(const Eigen::VectorXd &Hdiag) const {
    Eigen::VectorXd Hdiag_lambda = Hdiag * lambda;
    for (int i = 0; i < Hdiag_lambda.size(); i++)
      Hdiag_lambda[i] = std::max(Hdiag_lambda[i], min_lambda);
    return Hdiag_lambda;
  }

  /// @brief Print one trial step line; tag is "ACCEPTED" or "REJECTED".
  /// Call before the damping changes: undamped_inc is the value
  /// lmIncrementConverged() tests, which max_inc alone is not.
  void logTrialStep(const char *tag, double step_quality, double max_inc,
                    double cost, int points) const {
    std::cout << "\t[" << tag << "] lambda:" << lambda
              << " step_quality: " << step_quality << " max_inc: " << max_inc
              << " Error: " << cost << " num points " << points
              << " undamped_inc: " << max_inc * (1 + lambda) << std::endl;
  }

  /// @brief Apply an increment, evaluate the new cost and accept or roll back.
  /// @param[in,out] lopt linearisation of the current state.
  /// @param april_range measurements to reduce over.
  /// @param inc finite increment for all parameters.
  /// @param max_inc largest absolute entry of inc, for the log line.
  /// @param rel_cost_thresh see optimize().
  /// @param[out] error cost after the step, set only when accepted.
  /// @param[out] num_points corners in the cost, set only when accepted.
  /// @param[out] reprojection_error set only when accepted.
  /// @param[out] rel_cost_converged set true when the relative cost test fires.
  /// @return true when the step was accepted.
  bool trialStep(LinearizeT &lopt,
                 const tbb::blocked_range<AprilgridCornersDataIter> &april_range,
                 const Eigen::VectorXd &inc, double max_inc,
                 double rel_cost_thresh, double &error, int &num_points,
                 double &reprojection_error, bool &rel_cost_converged) {
    Eigen::aligned_unordered_map<int64_t, Sophus::SE3d>
        timestam_to_pose_backup = timestam_to_pose;
    Calibration<Scalar> calib_backup = *calib;

    applyIncrement(inc);

    ComputeErrorPosesOpt<double> eopt(problem_size, timestam_to_pose, ccd);
    tbb::parallel_deterministic_reduce(april_range, eopt,
                                       tbb::simple_partitioner());

    double f_diff = (lopt.error - eopt.error);
    double l_diff = 0.5 * inc.dot(inc * lambda - lopt.accum.getB());

    // std::cout << "f_diff " << f_diff << " l_diff " << l_diff << std::endl;

    double step_quality = f_diff / l_diff;

    // WHY: a near-singular solve gives a negative predicted drop, so a step
    // that raised the cost had a positive quality and was taken.
    if (!lmStepAccepted(f_diff, step_quality, eopt.error, lopt.num_points,
                        eopt.num_points)) {
      logTrialStep("REJECTED", step_quality, max_inc, eopt.error,
                   eopt.num_points);
      increaseDamping();

      timestam_to_pose = timestam_to_pose_backup;
      *calib = calib_backup;
      return false;
    }

    logTrialStep("ACCEPTED", step_quality, max_inc, eopt.error,
                 eopt.num_points);

    decreaseDamping(step_quality);

    error = eopt.error;
    num_points = eopt.num_points;
    reprojection_error = eopt.reprojection_error;

    rel_cost_converged = updateSmallStepCount(
        costDropIsSmall(f_diff, lopt.error, rel_cost_thresh));
    return true;
  }

  /// @brief Raise the damping after a rejected step.
  void increaseDamping() {
    lambda = std::min(max_lambda, lambda_vee * lambda);
    lambda_vee *= 2;
  }

  /// @brief Lower the damping after an accepted step.
  /// @param step_quality actual over predicted cost decrease, not negative.
  void decreaseDamping(double step_quality) {
    lambda = std::max(
        min_lambda,
        lambda * std::max(1.0 / 3, 1 - std::pow(2 * step_quality - 1, 3.0)));
    lambda_vee = 2;
  }

  /// @brief Apply a parameter increment to the poses, the extrinsics and the
  /// intrinsics.
  /// @param inc increment for all parameters, laid out by the offset tables.
  void applyIncrement(const Eigen::VectorXd &inc) {
    for (auto &kv : timestam_to_pose) {
      kv.second *=
          Sophus::se3_expd(inc.segment<POSE_SIZE>(offset_poses[kv.first]));
    }

    for (size_t i = 0; i < calib->T_i_c.size(); i++) {
      calib->T_i_c[i] *=
          Sophus::se3_expd(inc.segment<POSE_SIZE>(offset_T_i_c[i]));
    }

    for (size_t i = 0; i < calib->intrinsics.size(); i++) {
      auto &c = calib->intrinsics[i];
      c.applyInc(inc.segment(offset_cam_intrinsics[i], c.getN()));
    }
  }

  /// @brief Set the increment of every fixed intrinsic parameter to zero.
  ///
  /// Their rows of the normal equations are already zero, so the solve
  /// returns zero for them; this makes "fixed" exact whatever the solver.
  /// @param[in,out] inc increment for all parameters.
  void zeroFixedIncrement(Eigen::VectorXd &inc) const {
    BASALT_ASSERT(fixed_intrinsics.size() == calib->intrinsics.size());
    for (size_t i = 0; i < fixed_intrinsics.size(); i++) {
      for (const int k : fixed_intrinsics[i]) {
        inc[offset_cam_intrinsics[i] + static_cast<size_t>(k)] = 0;
      }
    }
  }

  /// @brief Count an accepted step towards the relative cost stop test.
  /// @param small_step true when the cost drop of this step was small.
  /// @return true when REL_COST_STEPS_NEEDED small steps came in a row.
  // WHY: max_inc is an absolute test over mixed units (pixels, radians,
  // metres, distortion terms), so on some datasets it never fired and
  // the run ended on the iteration cap with a "did not converge"
  // warning, although the cost had stopped moving. A relative cost
  // drop is unit-free. Only an accepted step that did not raise the
  // cost can trigger it.
  // One small step is not enough: a single heavily damped step is
  // small whatever the state of the fit. Two accepted steps in a row
  // must both pass.
  bool updateSmallStepCount(bool small_step) {
    small_cost_steps = small_step ? small_cost_steps + 1 : 0;
    return small_cost_steps >= REL_COST_STEPS_NEEDED;
  }
  typename LinearizePosesOpt<
      Scalar, SparseHashAccumulator<Scalar>>::CalibCommonData ccd;

  Scalar lambda, min_lambda, max_lambda, lambda_vee;

  size_t problem_size;

  /// Accepted steps in a row under the relative cost threshold.
  int small_cost_steps = 0;
  LmStopRule stop_rule_ = LmStopRule::NONE;  //!< see lastStopRule()
  double stop_lambda_ = 0;  //!< see lastStopLambda()

  std::unordered_map<int64_t, size_t> offset_poses;
  std::vector<size_t> offset_cam_intrinsics;
  std::vector<size_t> offset_T_i_c;

  /// Per camera, intrinsic parameter indices held fixed; empty = all free.
  std::vector<std::vector<int>> fixed_intrinsics;

  // frame poses
  Eigen::aligned_unordered_map<int64_t, Sophus::SE3d> timestam_to_pose;

  Eigen::aligned_vector<AprilgridCornersData> aprilgrid_corners_measurements;

  Eigen::aligned_vector<Eigen::Vector4d> aprilgrid_corner_pos_3d;
};

}  // namespace basalt
