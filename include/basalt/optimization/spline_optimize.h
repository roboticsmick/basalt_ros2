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

#include <basalt/optimization/accumulator.h>
#include <basalt/optimization/lm_step_rules.h>
#include <basalt/optimization/spline_linearize.h>

#include <basalt/calibration/calibration.hpp>

#include <basalt/camera/unified_camera.hpp>

#include <basalt/image/image.h>

#include <basalt/serialization/headers_serialization.h>
#include <basalt/utils/filesystem.h>

#include <tbb/parallel_reduce.h>

#include <chrono>
#include <cmath>

namespace basalt {

/// Standard deviation of the knot angular-velocity prior, in rad/s. Hand-held
/// calibration motion peaks at about 2 to 5 rad/s, so the prior holds only
/// knots the measurements leave free.
inline constexpr double KNOT_RATE_PRIOR_STD = 10.0;

/// @brief Adds a weak prior on the rotation between neighbouring spline knots.
///
/// The residual for knots i and i+1 is \f$ r = \log(R_{i+1} R_i^T) \f$ with
/// weight \f$ 1 / (\sigma \Delta t)^2 \f$, where \f$ \sigma \f$ is
/// ::KNOT_RATE_PRIOR_STD and \f$ \Delta t \f$ the knot spacing: a prior on
/// the mean angular velocity between the two knots. Knot increments are left
/// increments, \f$ R' = \exp(\delta) R \f$, as in Se3Spline::applyInc.
///
/// @param[in] spline spline whose rotation knots are used.
/// @param[in] pose_size length of one knot's block in the state vector.
/// @param[in] rot_offset offset of the rotation inside a knot's block.
/// @param[in,out] accum when not null, gets the prior's Hessian blocks (lower
///   triangle only) and gradient; null to compute the cost only.
/// @return the prior's cost, \f$ \sum r^T W r \f$, the same form as the
///   other terms of the solver.
template <class SplineT, class AccumT>
double addKnotRotationPrior(const SplineT& spline, int pose_size,
                            int rot_offset, AccumT* accum) {
  using Scalar = typename SplineT::SO3::Scalar;
  using Vec3 = Eigen::Matrix<Scalar, 3, 1>;
  using Mat3 = Eigen::Matrix<Scalar, 3, 3>;
  BASALT_ASSERT(spline.getDtNs() > 0);
  BASALT_ASSERT(rot_offset >= 0 && rot_offset + 3 <= pose_size);
  const Scalar dt_s = static_cast<Scalar>(spline.getDtNs()) * Scalar(1e-9);
  const Scalar weight =
      Scalar(1) / (Scalar(KNOT_RATE_PRIOR_STD * KNOT_RATE_PRIOR_STD) * dt_s *
                   dt_s);
  double cost = 0;
  for (size_t i = 0; i + 1 < spline.numKnots(); i++) {
    const Vec3 r =
        (spline.getKnotSO3(i + 1) * spline.getKnotSO3(i).inverse()).log();
    cost += weight * r.squaredNorm();
    if (accum == nullptr) continue;
    Mat3 J_next;
    Mat3 J_this;
    Sophus::leftJacobianInvSO3(r, J_next);
    Sophus::rightJacobianInvSO3(r, J_this);
    J_this = -J_this;
    const int idx_this = pose_size * static_cast<int>(i) + rot_offset;
    const int idx_next = idx_this + pose_size;
    accum->template addH<3, 3>(idx_this, idx_this,
                               (weight * J_this.transpose() * J_this).eval());
    accum->template addH<3, 3>(idx_next, idx_next,
                               (weight * J_next.transpose() * J_next).eval());
    accum->template addH<3, 3>(idx_next, idx_this,
                               (weight * J_next.transpose() * J_this).eval());
    accum->template addB<3>(idx_this, (weight * J_this.transpose() * r).eval());
    accum->template addB<3>(idx_next, (weight * J_next.transpose() * r).eval());
  }
  BASALT_ASSERT(std::isfinite(cost));
  return cost;
}

/// @brief Cost of addKnotRotationPrior() alone, without Hessian or gradient.
template <class SplineT>
double knotRotationPriorCost(const SplineT& spline, int pose_size,
                             int rot_offset) {
  using Scalar = typename SplineT::SO3::Scalar;
  return addKnotRotationPrior(spline, pose_size, rot_offset,
                              static_cast<DenseAccumulator<Scalar>*>(nullptr));
}

template <int N, typename Scalar>
class SplineOptimization {
 public:
  typedef LinearizeSplineOpt<N, Scalar, SparseHashAccumulator<Scalar>>
      LinearizeT;

  typedef typename LinearizeT::SE3 SE3;
  typedef typename LinearizeT::Vector2 Vector2;
  typedef typename LinearizeT::Vector3 Vector3;
  typedef typename LinearizeT::Vector4 Vector4;
  typedef typename LinearizeT::VectorX VectorX;
  typedef typename LinearizeT::Matrix24 Matrix24;

  static const int POSE_SIZE = LinearizeT::POSE_SIZE;
  static const int POS_SIZE = LinearizeT::POS_SIZE;
  static const int POS_OFFSET = LinearizeT::POS_OFFSET;
  static const int ROT_SIZE = LinearizeT::ROT_SIZE;
  static const int ROT_OFFSET = LinearizeT::ROT_OFFSET;
  static const int ACCEL_BIAS_SIZE = LinearizeT::ACCEL_BIAS_SIZE;
  static const int GYRO_BIAS_SIZE = LinearizeT::GYRO_BIAS_SIZE;
  static const int G_SIZE = LinearizeT::G_SIZE;

  static const int ACCEL_BIAS_OFFSET = LinearizeT::ACCEL_BIAS_OFFSET;
  static const int GYRO_BIAS_OFFSET = LinearizeT::GYRO_BIAS_OFFSET;
  static const int G_OFFSET = LinearizeT::G_OFFSET;

  const Scalar pose_var;

  Scalar pose_var_inv;

  typedef Eigen::Matrix<Scalar, 3, 3> Matrix3;

  typedef Eigen::Matrix<Scalar, 6, 1> Vector6;

  typedef Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic> MatrixX;

  typedef Se3Spline<N, Scalar> SplineT;

  SplineOptimization(int64_t dt_ns = 1e7, double init_lambda = 1e-12)
      : pose_var(1e-4),
        mocap_initialized(false),
        lambda(init_lambda),
        min_lambda(1e-18),
        max_lambda(100),
        lambda_vee(2),
        spline(dt_ns),
        dt_ns(dt_ns) {
    pose_var_inv = 1.0 / pose_var;

    // reasonable default values
    // calib.accelerometer_noise_var = 2e-2;
    // calib.gyroscope_noise_var = 1e-4;

    g.setZero();

    min_time_us = std::numeric_limits<int64_t>::max();
    max_time_us = std::numeric_limits<int64_t>::min();
  }

  int64_t getCamTimeOffsetNs() const { return calib->cam_time_offset_ns; }
  int64_t getMocapTimeOffsetNs() const {
    return mocap_calib->mocap_time_offset_ns;
  }

  const SE3& getCamT_i_c(size_t i) const { return calib->T_i_c[i]; }
  SE3& getCamT_i_c(size_t i) { return calib->T_i_c[i]; }

  VectorX getIntrinsics(size_t i) const {
    return calib->intrinsics[i].getParam();
  }

  const CalibAccelBias<Scalar>& getAccelBias() const {
    return calib->calib_accel_bias;
  }
  const CalibGyroBias<Scalar>& getGyroBias() const {
    return calib->calib_gyro_bias;
  }

  void resetCalib(size_t num_cams, const std::vector<std::string>& cam_types) {
    BASALT_ASSERT(cam_types.size() == num_cams);

    calib.reset(new Calibration<Scalar>);

    calib->intrinsics.resize(num_cams);
    calib->T_i_c.resize(num_cams);

    mocap_calib.reset(new MocapCalibration<Scalar>);
  }

  void resetMocapCalib() { mocap_calib.reset(new MocapCalibration<Scalar>); }

  /// @brief Load calibration.json from a folder.
  ///
  /// A file that cannot be opened or parsed leaves the calibration as it was.
  /// @param p folder path ending in a separator.
  void loadCalib(const std::string& p) {
    std::string path = p + "calibration.json";

    std::ifstream is(path);

    if (!is.good()) {
      std::cerr << "No calibration found. Run camera calibration first!!!"
                << std::endl;
      return;
    }
    typename Calibration<Scalar>::Ptr loaded(new Calibration<Scalar>);
    // WHY: cereal throws on a truncated or empty file, and the exception
    // ended the program at load_dataset.
    try {
      cereal::JSONInputArchive archive(is);
      archive(*loaded);
    } catch (const std::exception& e) {
      std::cerr << "ERROR: " << path << " cannot be read: " << e.what()
                << std::endl;
      return;
    }
    calib = loaded;
    std::cout << "Loaded calibration from: " << path << std::endl;
  }

  /// @brief Write mocap_calibration.json into a folder.
  /// @param path folder path ending in a separator.
  /// @param mocap_to_imu_offset_ns clock offset to store with it.
  /// @return false after printing an error, with an older file as it was.
  [[nodiscard]] bool saveMocapCalib(const std::string& path,
                                    int64_t mocap_to_imu_offset_ns = 0) const {
    BASALT_ASSERT(mocap_calib);
    mocap_calib->mocap_to_imu_offset_ns = mocap_to_imu_offset_ns;
    return replaceFile(path + "mocap_calibration.json",
                       [this](std::ofstream& os) {
                         cereal::JSONOutputArchive archive(os);
                         archive(*mocap_calib);
                       });
  }

  bool calibInitialized() const { return calib != nullptr; }

  bool initialized() const { return spline.numKnots() > 0; }

  /// Clear all measurements and reset time bounds for re-initialization
  void resetMeasurements() {
    pose_measurements.clear();
    gyro_measurements.clear();
    accel_measurements.clear();
    aprilgrid_corners_measurements.clear();
    mocap_measurements.clear();
    min_time_us = std::numeric_limits<int64_t>::max();
    max_time_us = std::numeric_limits<int64_t>::min();
  }

  void initSpline(const SE3& pose, int num_knots) {
    spline.setKnots(pose, num_knots);
  }

  void initSpline(const SplineT& other) {
    spline.setKnots(other);

    // std::cerr << "spline.numKnots() " << spline.numKnots() << std::endl;
    // std::cerr << "other.numKnots() " << other.numKnots() << std::endl;

    size_t num_knots = spline.numKnots();

    for (size_t i = 0; i < num_knots; i++) {
      Eigen::Vector3d rot_rand_inc = Eigen::Vector3d::Random() / 20;
      Eigen::Vector3d trans_rand_inc = Eigen::Vector3d::Random();

      // std::cerr << "rot_rand_inc " << rot_rand_inc.transpose() << std::endl;
      // std::cerr << "trans_rand_inc " << trans_rand_inc.transpose() <<
      // std::endl;

      spline.getKnotSO3(i) *= Sophus::SO3d::exp(rot_rand_inc);
      spline.getKnotPos(i) += trans_rand_inc;
    }
  }

  const SplineT& getSpline() const { return spline; }

  Vector3 getG() const { return g; }

  void setG(const Vector3& g_a) { g = g_a; }

  // const Calibration& getCalib() const { return calib; }
  // void setCalib(const Calibration& c) { calib = c; }

  SE3 getT_w_moc() const { return mocap_calib->T_moc_w.inverse(); }
  void setT_w_moc(const SE3& val) { mocap_calib->T_moc_w = val.inverse(); }

  SE3 getT_mark_i() const { return mocap_calib->T_i_mark.inverse(); }
  void setT_mark_i(const SE3& val) { mocap_calib->T_i_mark = val.inverse(); }

  Eigen::Vector3d getTransAccelWorld(int64_t t_ns) const {
    return spline.transAccelWorld(t_ns);
  }

  Eigen::Vector3d getRotVelBody(int64_t t_ns) const {
    return spline.rotVelBody(t_ns);
  }

  SE3 getT_w_i(int64_t t_ns) { return spline.pose(t_ns); }

  void setAprilgridCorners3d(const Eigen::aligned_vector<Eigen::Vector4d>& v) {
    aprilgrid_corner_pos_3d = v;
  }

  void addPoseMeasurement(int64_t t_ns, const SE3& pose) {
    min_time_us = std::min(min_time_us, t_ns);
    max_time_us = std::max(max_time_us, t_ns);

    pose_measurements.emplace_back();
    pose_measurements.back().timestamp_ns = t_ns;
    pose_measurements.back().data = pose;
  }

  void addMocapMeasurement(int64_t t_ns, const SE3& pose) {
    mocap_measurements.emplace_back();
    mocap_measurements.back().timestamp_ns = t_ns;
    mocap_measurements.back().data = pose;
  }

  void addAccelMeasurement(int64_t t_ns, const Vector3& meas) {
    min_time_us = std::min(min_time_us, t_ns);
    max_time_us = std::max(max_time_us, t_ns);

    accel_measurements.emplace_back();
    accel_measurements.back().timestamp_ns = t_ns;
    accel_measurements.back().data = meas;
  }

  void addGyroMeasurement(int64_t t_ns, const Vector3& meas) {
    min_time_us = std::min(min_time_us, t_ns);
    max_time_us = std::max(max_time_us, t_ns);

    gyro_measurements.emplace_back();
    gyro_measurements.back().timestamp_ns = t_ns;
    gyro_measurements.back().data = meas;
  }

  void addAprilgridMeasurement(
      int64_t t_ns, int cam_id,
      const Eigen::aligned_vector<Eigen::Vector2d>& corners_pos,
      const std::vector<int>& corner_id) {
    min_time_us = std::min(min_time_us, t_ns);
    max_time_us = std::max(max_time_us, t_ns);

    aprilgrid_corners_measurements.emplace_back();
    aprilgrid_corners_measurements.back().timestamp_ns = t_ns;
    aprilgrid_corners_measurements.back().cam_id = cam_id;
    aprilgrid_corners_measurements.back().corner_pos = corners_pos;
    aprilgrid_corners_measurements.back().corner_id = corner_id;
  }

  Scalar getMinTime() const { return min_time_us * 1e-9; }
  Scalar getMaxTime() const { return max_time_us * 1e-9; }

  int64_t getMinTimeNs() const { return min_time_us; }
  int64_t getMaxTimeNs() const { return max_time_us; }

  /// Spline's actual evaluatable time range (may differ from min/max_time_us)
  int64_t getSplineMinTimeNs() const { return spline.minTimeNs(); }
  int64_t getSplineMaxTimeNs() const { return spline.maxTimeNs(); }

  /// @brief Start every spline knot at the pose measurement interpolated
  /// at the knot's time, holding the first and last pose outside them.
  // WHY: all knots started at the first pose, so the first steps had to
  // move the whole trajectory. With one camera, or IMU noise set a little
  // low, those steps were rejected and the solve stalled near 100 px.
  void setKnotsFromPoses() {
    BASALT_ASSERT(!pose_measurements.empty());
    const int64_t num_knots = static_cast<int64_t>(spline.numKnots());
    size_t j = 0;
    for (int64_t i = 0; i < num_knots; i++) {
      // Knot i has its largest weight at this time.
      const int64_t t_ns = min_time_us + (2 * i - (N - 2)) * dt_ns / 2;
      while (j + 1 < pose_measurements.size() &&
             pose_measurements[j + 1].timestamp_ns <= t_ns) {
        j++;
      }
      const PoseData& a = pose_measurements[j];
      Sophus::SE3d pose = a.data;
      if (j + 1 < pose_measurements.size() && t_ns > a.timestamp_ns &&
          pose_measurements[j + 1].timestamp_ns > a.timestamp_ns) {
        const PoseData& b = pose_measurements[j + 1];
        const double u = static_cast<double>(t_ns - a.timestamp_ns) /
                         static_cast<double>(b.timestamp_ns - a.timestamp_ns);
        const Sophus::SO3d rot =
            a.data.so3() *
            Sophus::SO3d::exp(u * (a.data.so3().inverse() * b.data.so3()).log());
        pose = Sophus::SE3d(rot, a.data.translation() +
                                     u * (b.data.translation() -
                                          a.data.translation()));
      }
      spline.setKnot(pose, i);
    }
  }

  /// Most spline knots init() builds: just under 10^4 s at the default 10 ms.
  static constexpr int64_t MAX_KNOTS = 1000000;

  /// @brief Knots a spline needs to span a time range.
  /// @param min_ns first measurement time, 0 or later.
  /// @param max_ns last measurement time.
  /// @return the number of knots, 0 when max_ns is before min_ns.
  int64_t knotsNeeded(int64_t min_ns, int64_t max_ns) const {
    if (max_ns < min_ns) return 0;
    // WHY: the signed difference of two stamps far apart overflows, and a
    // negative knot count passed the MAX_KNOTS check.
    const uint64_t span =
        static_cast<uint64_t>(max_ns) - static_cast<uint64_t>(min_ns);
    return static_cast<int64_t>(span / static_cast<uint64_t>(dt_ns)) + N + 1;
  }

  /// @brief Knots init() needs to span every measurement added so far.
  int64_t knotsNeeded() const { return knotsNeeded(min_time_us, max_time_us); }

  /// @brief Build the spline over the measurements, then size the problem.
  /// Needs at least one pose measurement and knotsNeeded() <= MAX_KNOTS.
  void init() {
    if (spline.numKnots() == 0) {
      // WHY: one message stamped far from the rest (an IMU stamp of 0 in a
      // bag of epoch stamps) asked for 10^11 knots, past int, and the
      // knot times in setKnotsFromPoses overflowed.
      BASALT_ASSERT(knotsNeeded() <= MAX_KNOTS);
      spline.setStartTimeNs(min_time_us);
      spline.setKnots(pose_measurements.front().data,
                      static_cast<int>(knotsNeeded()));
      setKnotsFromPoses();
    }
    small_cost_steps_ = 0;

    recompute_size();

    //    std::cout << "spline.minTimeNs() " << spline.minTimeNs() << std::endl;
    //    std::cout << "spline.maxTimeNs() " << spline.maxTimeNs() << std::endl;

    while (!mocap_measurements.empty() &&
           mocap_measurements.front().timestamp_ns <=
               spline.minTimeNs() + spline.getDtNs())
      mocap_measurements.pop_front();

    while (!mocap_measurements.empty() &&
           mocap_measurements.back().timestamp_ns >=
               spline.maxTimeNs() - spline.getDtNs())
      mocap_measurements.pop_back();

    ccd.calibration = calib.get();
    ccd.mocap_calibration = mocap_calib.get();
    ccd.aprilgrid_corner_pos_3d = &aprilgrid_corner_pos_3d;
    ccd.g = &g;
    ccd.offset_intrinsics = &offset_cam_intrinsics;
    ccd.offset_T_i_c = &offset_T_i_c;
    ccd.bias_block_offset = bias_block_offset;
    ccd.mocap_block_offset = mocap_block_offset;

    ccd.opt_g = true;

    ccd.pose_var_inv = pose_var_inv;
    ccd.gyro_var_inv =
        calib->dicrete_time_gyro_noise_std().array().square().inverse();
    ccd.accel_var_inv =
        calib->dicrete_time_accel_noise_std().array().square().inverse();
    ccd.mocap_var_inv = pose_var_inv;
  }

  void recompute_size() {
    offset_cam_intrinsics.clear();
    offset_T_i_c.clear();

    size_t num_knots = spline.numKnots();

    bias_block_offset = POSE_SIZE * num_knots;

    size_t T_i_c_block_offset =
        bias_block_offset + ACCEL_BIAS_SIZE + GYRO_BIAS_SIZE + G_SIZE;

    offset_T_i_c.emplace_back(T_i_c_block_offset);
    for (size_t i = 0; i < calib->T_i_c.size(); i++)
      offset_T_i_c.emplace_back(offset_T_i_c.back() + POSE_SIZE);

    offset_cam_intrinsics.emplace_back(offset_T_i_c.back());
    for (size_t i = 0; i < calib->intrinsics.size(); i++)
      offset_cam_intrinsics.emplace_back(offset_cam_intrinsics.back() +
                                         calib->intrinsics[i].getN());

    mocap_block_offset = offset_cam_intrinsics.back();

    opt_size = mocap_block_offset + 2 * POSE_SIZE + 2;

    //    std::cerr << "bias_block_offset " << bias_block_offset << std::endl;
    //    std::cerr << "mocap_block_offset " << mocap_block_offset << std::endl;
    //    std::cerr << "opt_size " << opt_size << std::endl;
    //    std::cerr << "offset_T_i_c.back() " << offset_T_i_c.back() <<
    //    std::endl; std::cerr << "offset_cam_intrinsics.back() " <<
    //    offset_cam_intrinsics.back()
    //              << std::endl;
  }

  /// @brief One Levenberg-Marquardt step.
  ///
  /// The cost in error includes the knot rate prior (addKnotRotationPrior()),
  /// so it is not comparable with a cost from a build without the prior;
  /// compare reprojection_error instead. When the cost is not finite, error is
  /// returned as it is and nothing is changed. The same, with error NaN, when corners are asked for and none
  /// is used.
  /// @return true when converged, or when there is no spline to optimise.
  bool optimize(bool use_intr, bool use_poses, bool use_april_corners,
                bool opt_cam_time_offset, bool opt_imu_scale, bool use_mocap,
                double huber_thresh, double stop_thresh, double& error,
                int& num_points, double& reprojection_error,
                bool print_info = true) {
    step_accepted_ = false;
    stop_rule_ = LmStopRule::NONE;
    stop_lambda_ = lambda;
    if (spline.numKnots() == 0) {
      std::cerr << "Spline not initialized. Run init_opt first!" << std::endl;
      error = 0;
      num_points = 0;
      reprojection_error = 0;
      return true;
    }

    ccd.opt_intrinsics = use_intr;
    ccd.opt_cam_time_offset = opt_cam_time_offset;
    ccd.opt_imu_scale = opt_imu_scale;
    ccd.huber_thresh = huber_thresh;

    LinearizeT lopt(opt_size, &spline, ccd);

    // auto t1 = std::chrono::high_resolution_clock::now();

    tbb::blocked_range<PoseDataIter> pose_range(pose_measurements.begin(),
                                                pose_measurements.end());
    tbb::blocked_range<AprilgridCornersDataIter> april_range(
        aprilgrid_corners_measurements.begin(),
        aprilgrid_corners_measurements.end());

    tbb::blocked_range<MocapPoseDataIter> mocap_pose_range(
        mocap_measurements.begin(), mocap_measurements.end());

    tbb::blocked_range<AccelDataIter> accel_range(accel_measurements.begin(),
                                                  accel_measurements.end());

    tbb::blocked_range<GyroDataIter> gyro_range(gyro_measurements.begin(),
                                                gyro_measurements.end());

    if (use_poses) {
      tbb::parallel_reduce(pose_range, lopt);
      // lopt(pose_range);
    }

    if (use_april_corners) {
      tbb::parallel_reduce(april_range, lopt);
      // lopt(april_range);
    }

    if (use_mocap && mocap_initialized) {
      tbb::parallel_reduce(mocap_pose_range, lopt);
      // lopt(mocap_pose_range);
    } else if (use_mocap && !mocap_initialized) {
      std::cout << "Mocap residuals are not used. Initialize Mocap first!"
                << std::endl;
    }

    tbb::parallel_reduce(accel_range, lopt);
    tbb::parallel_reduce(gyro_range, lopt);
    // WHY: the last knots the data reach were held only by one IMU sample
    // early in its knot interval. Marquardt damping scales with that tiny
    // curvature, so those knots grew until one turned pi, the SO(3) log
    // wrapped, the cost jumped and every later step was rejected at the
    // damping cap. A weak rate prior keeps them physical.
    lopt.error += addKnotRotationPrior(spline, POSE_SIZE, ROT_OFFSET,
                                       &lopt.accum);

    error = lopt.error;
    num_points = lopt.num_points;
    reprojection_error = lopt.reprojection_error;

    if (print_info)
      std::cout << "[LINEARIZE] Error: " << lopt.error << " num points "
                << lopt.num_points << std::endl;

    // WHY: "NaN < 0" is false, so a step with a NaN cost was accepted and NaN
    // was written into the calibration.
    if (!std::isfinite(lopt.error)) {
      std::cerr << "ERROR: cost is not finite; the calibration state is left "
                   "unchanged"
                << std::endl;
      return false;
    }
    // WHY: a camera time offset longer than the recording moves every frame
    // off the spline. The IMU terms alone then converged and the result was
    // saved as a camera-IMU calibration.
    if (use_april_corners && num_points == 0) {
      std::cerr << "ERROR: no corner is used at the camera time offset of "
                << calib->cam_time_offset_ns
                << " ns; the calibration state is left unchanged" << std::endl;
      error = std::numeric_limits<double>::quiet_NaN();
      return false;
    }

    lopt.accum.setup_solver();
    Eigen::VectorXd Hdiag = lopt.accum.Hdiagonal();

    bool converged = false;
    bool step = false;
    int max_iter = 10;

    while (!step && max_iter > 0 && !converged) {
      Eigen::VectorXd Hdiag_lambda = Hdiag * lambda;
      for (int i = 0; i < Hdiag_lambda.size(); i++)
        Hdiag_lambda[i] = std::max(Hdiag_lambda[i], min_lambda);

      VectorX inc_full = -lopt.accum.solve(&Hdiag_lambda);
      // WHY: a failed factorisation gives a non-finite increment, and applying
      // one aborts inside Sophus. Retry with more damping.
      if (!inc_full.allFinite()) {
        lambda = std::min(max_lambda, lambda_vee * lambda);
        lambda_vee *= 2;
        max_iter--;
        continue;
      }
      double max_inc = inc_full.array().abs().maxCoeff();

      stop_lambda_ = lambda;
      if (lmIncrementConverged(max_inc, lambda, stop_thresh)) {
        converged = true;
        stop_rule_ = LmStopRule::INCREMENT;
      }

      Calibration<Scalar> calib_backup = *calib;
      MocapCalibration<Scalar> mocap_calib_backup = *mocap_calib;
      SplineT spline_backup = spline;
      Vector3 g_backup = g;

      applyInc(inc_full, offset_cam_intrinsics);

      ComputeErrorSplineOpt eopt(opt_size, &spline, ccd);
      if (use_poses) {
        tbb::parallel_reduce(pose_range, eopt);
      }

      if (use_april_corners) {
        tbb::parallel_reduce(april_range, eopt);
      }

      if (use_mocap && mocap_initialized) {
        tbb::parallel_reduce(mocap_pose_range, eopt);
      } else if (use_mocap && !mocap_initialized) {
        std::cout << "Mocap residuals are not used. Initialize Mocap first!"
                  << std::endl;
      }

      tbb::parallel_reduce(accel_range, eopt);
      tbb::parallel_reduce(gyro_range, eopt);
      eopt.error += knotRotationPriorCost(spline, POSE_SIZE, ROT_OFFSET);

      double f_diff = (lopt.error - eopt.error);
      double l_diff = 0.5 * inc_full.dot(inc_full * lambda - lopt.accum.getB());

      // std::cout << "f_diff " << f_diff << " l_diff " << l_diff << std::endl;

      double step_quality = f_diff / l_diff;

      if (!lmStepAccepted(f_diff, step_quality, eopt.error, lopt.num_points,
                          eopt.num_points)) {
        if (print_info)
          std::cout << "\t[REJECTED] lambda:" << lambda
                    << " step_quality: " << step_quality
                    << " max_inc: " << max_inc << " Error: " << eopt.error
                    << " num points " << eopt.num_points
                    << " undamped_inc: " << max_inc * (1 + lambda)
                    << std::endl;
        lambda = std::min(max_lambda, lambda_vee * lambda);
        lambda_vee *= 2;

        spline = spline_backup;
        *calib = calib_backup;
        *mocap_calib = mocap_calib_backup;
        g = g_backup;

      } else {
        if (print_info)
          std::cout << "\t[ACCEPTED] lambda:" << lambda
                    << " step_quality: " << step_quality
                    << " max_inc: " << max_inc << " Error: " << eopt.error
                    << " num points " << eopt.num_points
                    << " undamped_inc: " << max_inc * (1 + lambda)
                    << std::endl;

        lambda = std::max(
            min_lambda,
            lambda *
                std::max(1.0 / 3, 1 - std::pow(2 * step_quality - 1, 3.0)));
        lambda_vee = 2;

        error = eopt.error;
        num_points = eopt.num_points;
        reprojection_error = eopt.reprojection_error;

        // WHY: max_inc never fell under stop_thresh on real data although
        // the cost had stopped changing, so every run ended "not
        // converged". Same rule as the camera stage: two accepted steps in
        // a row that each lower the cost by under 1e-9 of it.
        const bool small_drop =
            f_diff >= 0 && f_diff <= REL_COST_THRESH * lopt.error;
        small_cost_steps_ = small_drop ? small_cost_steps_ + 1 : 0;
        if (small_cost_steps_ >= 2 && !converged) {
          converged = true;
          stop_rule_ = LmStopRule::REL_COST;
        }

        step = true;
        step_accepted_ = true;
      }
      max_iter--;
    }

    if (converged && print_info) {
      std::cout << "[CONVERGED]" << std::endl;
    }
    if (converged) small_cost_steps_ = 0;

    return converged;
  }

  /// @brief Whether the last optimize() changed the state. False when every
  /// step it tried was rejected.
  bool lastStepAccepted() const { return step_accepted_; }

  /// @brief The test that ended the last optimize() as converged, NONE when
  /// it did not converge.
  LmStopRule lastStopRule() const { return stop_rule_; }

  /// @brief Damping of the last increment the last optimize() solved.
  double lastStopLambda() const { return stop_lambda_; }

  typename Calibration<Scalar>::Ptr calib;
  typename MocapCalibration<Scalar>::Ptr mocap_calib;
  bool mocap_initialized;

  /// Fraction of the cost under which an accepted step counts as small.
  static constexpr double REL_COST_THRESH = 1e-9;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
 private:
  int small_cost_steps_ = 0;  //!< accepted small-drop steps in a row
  bool step_accepted_ = false;  //!< see lastStepAccepted()
  LmStopRule stop_rule_ = LmStopRule::NONE;  //!< see lastStopRule()
  double stop_lambda_ = 0;  //!< see lastStopLambda()

  typedef typename Eigen::aligned_deque<PoseData>::const_iterator PoseDataIter;
  typedef typename Eigen::aligned_deque<GyroData>::const_iterator GyroDataIter;
  typedef
      typename Eigen::aligned_deque<AccelData>::const_iterator AccelDataIter;
  typedef typename Eigen::aligned_deque<AprilgridCornersData>::const_iterator
      AprilgridCornersDataIter;
  typedef typename Eigen::aligned_deque<MocapPoseData>::const_iterator
      MocapPoseDataIter;

  void applyInc(VectorX& inc_full,
                const std::vector<size_t>& offset_cam_intrinsics) {
    size_t num_knots = spline.numKnots();

    for (size_t i = 0; i < num_knots; i++) {
      Vector6 inc = inc_full.template segment<POSE_SIZE>(POSE_SIZE * i);

      // std::cerr << "i: " << i << " inc: " << inc.transpose() << std::endl;

      spline.applyInc(i, inc);
    }

    size_t bias_block_offset = POSE_SIZE * num_knots;
    calib->calib_accel_bias += inc_full.template segment<ACCEL_BIAS_SIZE>(
        bias_block_offset + ACCEL_BIAS_OFFSET);

    calib->calib_gyro_bias += inc_full.template segment<GYRO_BIAS_SIZE>(
        bias_block_offset + GYRO_BIAS_OFFSET);
    g += inc_full.template segment<G_SIZE>(bias_block_offset + G_OFFSET);

    size_t T_i_c_block_offset =
        bias_block_offset + ACCEL_BIAS_SIZE + GYRO_BIAS_SIZE + G_SIZE;
    for (size_t i = 0; i < calib->T_i_c.size(); i++) {
      calib->T_i_c[i] *= Sophus::se3_expd(inc_full.template segment<POSE_SIZE>(
          T_i_c_block_offset + i * POSE_SIZE));
    }

    for (size_t i = 0; i < calib->intrinsics.size(); i++) {
      calib->intrinsics[i].applyInc(inc_full.segment(
          offset_cam_intrinsics[i], calib->intrinsics[i].getN()));
    }

    size_t mocap_block_offset = offset_cam_intrinsics.back();

    mocap_calib->T_moc_w *= Sophus::se3_expd(
        inc_full.template segment<POSE_SIZE>(mocap_block_offset));
    mocap_calib->T_i_mark *= Sophus::se3_expd(
        inc_full.template segment<POSE_SIZE>(mocap_block_offset + POSE_SIZE));

    mocap_calib->mocap_time_offset_ns +=
        1e9 * inc_full[mocap_block_offset + 2 * POSE_SIZE];

    calib->cam_time_offset_ns +=
        1e9 * inc_full[mocap_block_offset + 2 * POSE_SIZE + 1];

    //    std::cout << "bias_block_offset " << bias_block_offset << std::endl;
    //    std::cout << "mocap_block_offset " << mocap_block_offset << std::endl;
  }

  Scalar lambda, min_lambda, max_lambda, lambda_vee;

  int64_t min_time_us, max_time_us;

  Eigen::aligned_deque<PoseData> pose_measurements;
  Eigen::aligned_deque<GyroData> gyro_measurements;
  Eigen::aligned_deque<AccelData> accel_measurements;
  Eigen::aligned_deque<AprilgridCornersData> aprilgrid_corners_measurements;
  Eigen::aligned_deque<MocapPoseData> mocap_measurements;

  typename LinearizeT::CalibCommonData ccd;

  std::vector<size_t> offset_cam_intrinsics;
  std::vector<size_t> offset_T_i_c;
  size_t mocap_block_offset;
  size_t bias_block_offset;
  size_t opt_size;

  SplineT spline;
  Vector3 g;

  Eigen::aligned_vector<Eigen::Vector4d> aprilgrid_corner_pos_3d;

  int64_t dt_ns;
};  // namespace basalt

}  // namespace basalt
