/**
 * @file calib_guards_selftest.cpp
 * @brief Self-test for calibration guards that the basalt_calibrate binary
 * cannot be driven into from image data: non-finite corners reaching the pose
 * initialisation and the camera solver.
 *
 * Prints one "PASS <name>" line per case and exits 0, or exits 1 on the first
 * failure. Run by scripts/test_mono_euroc_calibrate.py.
 */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

#include <basalt/calibration/calib_yaml_io.h>
#include <basalt/calibration/calibration_helper.h>
#include <basalt/calibration/cam_calib.h>
#include <basalt/calibration/cam_imu_calib.h>
#include <basalt/io/dataset_io_rosbag2.h>
#include <basalt/optimization/lm_step_rules.h>
#include <basalt/optimization/poses_optimize.h>
#include <basalt/optimization/spline_optimize.h>
#include <basalt/serialization/headers_serialization.h>
#include <basalt/utils/filesystem.h>
#include <cereal/archives/json.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace {

constexpr int GRID_SIDE = 6;
constexpr int NUM_FRAMES = 4;
constexpr int MAX_STEPS = 20;
const double NAN_D = std::numeric_limits<double>::quiet_NaN();

Eigen::aligned_vector<Eigen::Vector4d> makeGrid() {
  Eigen::aligned_vector<Eigen::Vector4d> grid;
  for (int y = 0; y < GRID_SIDE; y++) {
    for (int x = 0; x < GRID_SIDE; x++) {
      grid.emplace_back(0.1 * x, 0.1 * y, 0.0, 1.0);
    }
  }
  return grid;
}

/// Camera pose in the target frame: about 1 m in front of the board, tilted.
Sophus::SE3d makePose(int i) {
  Sophus::SE3d::Tangent xi;
  xi << 0.25 + 0.02 * i, 0.25 - 0.02 * i, -1.0, 0.1 * i, -0.08 * i, 0.05 * i;
  return Sophus::SE3d::exp(xi);
}

void setPinhole(basalt::PosesOptimization &po) {
  po.resetCalib(1, {"pinhole"});
  po.calib->intrinsics[0].setFromInit(Eigen::Vector4d(600, 600, 400, 300));
  po.calib->T_i_c[0] = Sophus::SE3d();
}

bool check(bool ok, const std::string &name) {
  std::cout << (ok ? "PASS " : "FAIL ") << name << std::endl;
  return ok;
}

/// H-G1c: corners that are not finite must give "no pose", not an abort.
bool ransacSurvivesNonFiniteCorners() {
  basalt::PosesOptimization po;
  setPinhole(po);
  const auto grid = makeGrid();

  basalt::CalibCornerData cd;
  for (size_t i = 0; i < grid.size(); i++) {
    cd.corners.emplace_back(NAN_D, NAN_D);
    cd.corner_ids.emplace_back(static_cast<int>(i));
    cd.radii.emplace_back(2.0);
  }
  basalt::CalibCornerMap corners;
  const basalt::TimeCamId tcid(1000, 0);
  corners.emplace(tcid, cd);
  basalt::CalibInitPoseMap poses;
  basalt::CalibHelper::initCamPoses(po.calib, grid, corners, poses);
  const auto it = poses.find(tcid);
  return check(it != poses.end() && it->second.num_inliers == 0,
               "ransac_survives_non_finite_corners");
}

/// H-G1d: a NaN cost must never be accepted into the calibration.
bool solverRejectsNanCost() {
  basalt::PosesOptimization po;
  setPinhole(po);
  const auto grid = makeGrid();
  po.setAprilgridCorners3d(grid);

  for (int f = 0; f < NUM_FRAMES; f++) {
    const int64_t t_ns = 1000 + f;
    const Sophus::SE3d T_w_c = makePose(f);
    Eigen::aligned_vector<Eigen::Vector2d> corners;
    std::vector<int> ids;
    for (size_t i = 0; i < grid.size(); i++) {
      Eigen::Vector2d px;
      const Eigen::Vector4d p_c = T_w_c.inverse() * grid[i];
      if (!po.calib->intrinsics[0].project(p_c, px)) return check(false, "setup");
      corners.emplace_back(px);
      ids.emplace_back(static_cast<int>(i));
    }
    if (f == 0) corners[0] = Eigen::Vector2d(NAN_D, NAN_D);
    po.addPoseMeasurement(t_ns, T_w_c);
    po.addAprilgridMeasurement(t_ns, 0, corners, ids);
  }
  po.init();

  const Eigen::VectorXd before = po.calib->intrinsics[0].getParam();
  std::vector<Eigen::Matrix4d> poses_before;
  for (int f = 0; f < NUM_FRAMES; f++) {
    poses_before.emplace_back(po.getT_w_i(1000 + f).matrix());
  }
  bool ok = true;
  for (int it = 0; it < MAX_STEPS && ok; it++) {
    double error = 0;
    double reprojection_error = 0;
    int num_points = 0;
    const bool converged =
        po.optimize(true, 1.0, 1e-8, error, num_points, reprojection_error);
    // Must report "not converged", a non-finite cost, and an untouched state.
    ok = !converged && !std::isfinite(error) &&
         po.calib->intrinsics[0].getParam() == before;
    for (int f = 0; f < NUM_FRAMES && ok; f++) {
      ok = po.getT_w_i(1000 + f).matrix() == poses_before[f];
    }
  }
  return check(ok, "solver_rejects_nan_cost");
}

/// H-G1d: a step whose new cost or quality is not finite is never accepted.
bool stepDecisionRejectsNonFinite() {
  const double inf = std::numeric_limits<double>::infinity();
  const bool ok = basalt::lmStepAccepted(1.0, 0.5, 10.0, 9, 9) &&
                  !basalt::lmStepAccepted(1.0, NAN_D, 10.0, 9, 9) &&
                  !basalt::lmStepAccepted(NAN_D, 0.5, 10.0, 9, 9) &&
                  !basalt::lmStepAccepted(1.0, 0.5, NAN_D, 9, 9) &&
                  !basalt::lmStepAccepted(1.0, 0.5, inf, 9, 9);
  return check(ok, "step_decision_rejects_non_finite");
}

// A step with a negative predicted drop and a cost that rose has a positive
// quality; the IMU solver took one that raised the cost from 56 to 5e29.
// Both solvers use this rule.
bool lmStepRejectsCostRise() {
  const bool ok = basalt::lmStepAccepted(1.0, 0.5, 10.0, 9, 9) &&
                  basalt::lmStepAccepted(0.0, 0.0, 10.0, 9, 9) &&
                  !basalt::lmStepAccepted(-1.0, 7.6e18, 10.0, 9, 9) &&
                  !basalt::lmStepAccepted(1.0, -0.1, 10.0, 9, 9);
  return check(ok, "lm_step_rejects_cost_rise");
}

// The logged step: the time offset moved off every frame, 1440 corners fell
// to 0 and the IMU terms alone cost 22.13 against 55.45, so it was taken.
bool lmStepRejectsLostCorners() {
  const bool ok = !basalt::lmStepAccepted(55.454 - 22.1304, 0.9, 22.1304,
                                          1440, 0) &&
                  !basalt::lmStepAccepted(1.0, 0.5, 10.0, 1440, 1439) &&
                  basalt::lmStepAccepted(1.0, 0.5, 10.0, 1440, 1441) &&
                  basalt::lmStepAccepted(1.0, 0.5, 10.0, 0, 0);
  return check(ok, "lm_step_rejects_lost_corners");
}

// The numbers are the last steps of two logged solves. B02_start stalled 4
// percent above its minimum at the damping cap and was reported converged;
// the gate recording's two passes ended on a step rejected on rounding at a
// true minimum, with almost no damping, and must still converge.
bool incrementTestRemovesDamping() {
  const double stop = 1e-8;
  const double inf = std::numeric_limits<double>::infinity();
  const bool stalled_at_cap = basalt::lmIncrementConverged(7.0144e-09, 100.0,
                                                           stop);
  const bool ok = !stalled_at_cap &&
                  basalt::lmIncrementConverged(1.25885e-09, 4.11523e-15,
                                               stop) &&
                  basalt::lmIncrementConverged(6.47767e-09, 6.98262e-06,
                                               stop) &&
                  !basalt::lmIncrementConverged(3.40903e-08, 2e-16, stop) &&
                  !basalt::lmIncrementConverged(1e-12, 1.0, 0.0) &&
                  !basalt::lmIncrementConverged(NAN_D, 1.0, stop) &&
                  !basalt::lmIncrementConverged(1e-12, inf, stop) &&
                  !basalt::lmIncrementConverged(1e-12, -0.5, stop);
  return check(ok, "increment_test_removes_damping");
}

// The run status files name the stop rule; scripts match on these strings.
bool stopRuleNamesAreFixed() {
  using basalt::LmStopRule;
  const auto is = [](LmStopRule rule, const char *name) {
    return std::string(basalt::lmStopRuleName(rule)) == name;
  };
  const bool ok = is(LmStopRule::NONE, "none") &&
                  is(LmStopRule::INCREMENT, "increment") &&
                  is(LmStopRule::REL_COST, "relative_cost") &&
                  is(LmStopRule::SETTLED, "settled_answer");
  return check(ok, "stop_rule_names_are_fixed");
}

// The window looked up rejected corners with .at(), which throws for a frame
// that has detected corners and no rejected ones.
bool rejectedCornerLookupIsChecked() {
  basalt::CalibCornerMap rejected;
  const basalt::TimeCamId kept(1000, 0);
  const basalt::TimeCamId missing(2000, 0);
  basalt::CalibCornerData cd;
  cd.corners.emplace_back(1.0, 2.0);
  cd.corner_ids.push_back(7);
  rejected.emplace(kept, cd);
  bool ok = false;
  try {
    const basalt::CalibCornerData &none =
        basalt::cornersOrEmpty(rejected, missing);
    const basalt::CalibCornerData &one = basalt::cornersOrEmpty(rejected, kept);
    ok = none.corners.empty() && none.corner_ids.empty() &&
         one.corner_ids.size() == 1 && one.corner_ids[0] == 7 &&
         &one == &rejected.find(kept)->second;
  } catch (const std::exception &) {
    ok = false;
  }
  return check(ok, "rejected_corner_lookup_is_checked");
}

/// H-G7i2: how a frame took part in the solve, for the image view.
bool frameOverlayStateCase() {
  const basalt::TimeCamId cam0(1000, 0);
  const basalt::TimeCamId cam1(1000, 1);
  const std::set<int64_t> no_holdout;
  const basalt::CornerRejection no_rejection;
  const size_t min_corners = 15;

  const auto plain = basalt::frameOverlayState(cam0, 20, min_corners, true,
                                               no_holdout, no_rejection);
  bool ok = plain.has_pose && !plain.held_out && !plain.dropped &&
            plain.rejected.empty();
  // Too few corners, or no pose in the solver: no solved marks.
  ok = ok && !basalt::frameOverlayState(cam0, 14, min_corners, true,
                                        no_holdout, no_rejection)
                  .has_pose;
  ok = ok && basalt::frameOverlayState(cam0, 15, min_corners, true, no_holdout,
                                       no_rejection)
                 .has_pose;
  ok = ok && !basalt::frameOverlayState(cam0, 20, min_corners, false,
                                        no_holdout, no_rejection)
                  .has_pose;

  const std::set<int64_t> holdout = {1000};
  const auto held = basalt::frameOverlayState(cam0, 20, min_corners, true,
                                              holdout, no_rejection);
  ok = ok && held.held_out && held.has_pose && !held.dropped;
  ok = ok && !basalt::frameOverlayState(basalt::TimeCamId(2000, 0), 20,
                                        min_corners, true, holdout,
                                        no_rejection)
                  .held_out;

  basalt::CornerRejection rejection;
  rejection.frames.insert(cam0);
  rejection.corners[cam1] = {2, 5};
  const auto dropped = basalt::frameOverlayState(cam0, 20, min_corners, true,
                                                 no_holdout, rejection);
  ok = ok && dropped.dropped && !dropped.has_pose && dropped.rejected.empty();
  const auto partly = basalt::frameOverlayState(cam1, 20, min_corners, true,
                                                no_holdout, rejection);
  ok = ok && !partly.dropped && partly.has_pose &&
       partly.rejected == std::vector<size_t>({2, 5});
  return check(ok, "frame_overlay_state");
}

/// The marks of a frame: solved points only with a pose, and the mean the
/// reprojection report gives (rejected and unprojected corners left out).
bool frameOverlayMarks() {
  basalt::CalibCornerData detected;
  detected.corner_ids = {3, 7, 9};
  detected.corners.emplace_back(10.0, 10.0);
  detected.corners.emplace_back(50.0, 20.0);
  detected.corners.emplace_back(90.0, 30.0);
  basalt::CalibCornerData refused;
  refused.corners.emplace_back(5.0, 6.0);
  refused.corner_ids.push_back(11);
  basalt::CalibInitPoseData guess;
  guess.reprojected_corners.emplace_back(1.0, 2.0);
  basalt::ProjectedCornerData projected;
  for (int i = 0; i < 12; i++) {
    projected.corners_proj.emplace_back(0.0, 0.0);
    projected.corners_proj_success.push_back(i != 9);
  }
  projected.corners_proj[3] = Eigen::Vector2d(10.0, 110.0);  // 100 px off
  projected.corners_proj[7] = Eigen::Vector2d(53.0, 24.0);   // 5 px off
  projected.corners_proj[9] = Eigen::Vector2d(90.0, 30.0);   // not projected

  basalt::FrameOverlayState state;
  state.has_pose = true;
  state.rejected = {0};  // the corner with id 3
  const basalt::FrameOverlay with_pose = basalt::makeFrameOverlay(
      detected, refused, &guess, &projected, state);
  bool ok = with_pose.corners.size() == 3 && with_pose.corner_ids[1] == 7 &&
            with_pose.detector_rejected.size() == 1 &&
            with_pose.first_guess.size() == 1 &&
            with_pose.solved.size() == 11 && with_pose.solved_ids.size() == 11;
  for (const int id : with_pose.solved_ids) ok = ok && id != 9;
  // Only id 7 counts: id 3 is rejected and id 9 has no solved mark.
  ok = ok && std::abs(basalt::frameOverlayMeanPx(with_pose) - 5.0) < 1e-6;

  state.rejected.clear();
  const basalt::FrameOverlay all = basalt::makeFrameOverlay(
      detected, refused, &guess, &projected, state);
  ok = ok && std::abs(basalt::frameOverlayMeanPx(all) - 52.5) < 1e-6;

  state.has_pose = false;
  const basalt::FrameOverlay no_pose = basalt::makeFrameOverlay(
      detected, refused, nullptr, &projected, state);
  ok = ok && no_pose.solved.empty() && no_pose.solved_ids.empty() &&
       no_pose.first_guess.empty() && no_pose.corners.size() == 3 &&
       basalt::frameOverlayMeanPx(no_pose) < 0;

  basalt::CalibOverlay overlay;
  overlay.timestamps = {1000, 2000};
  overlay.num_cams = 1;
  overlay.frames.emplace(basalt::TimeCamId(2000, 0), with_pose);
  ok = ok && overlay.at(0, 0).corners.empty() &&
       overlay.at(1, 0).corners.size() == 3 &&
       overlay.at(2, 0).corners.empty() && overlay.at(1, 1).corners.empty();
  return check(ok, "frame_overlay_marks");
}

/// 15d: thinning keeps every sample of a short recording and never more than
/// the limit of a long one, and a kept sample lands in every series.
bool motionPlotsThinning() {
  using Plots = basalt::MotionPlots;
  const size_t max = Plots::MAX_SAMPLES;
  bool ok = Plots::stride(0) == 1 && Plots::stride(1) == 1 &&
            Plots::stride(max) == 1 && Plots::stride(max + 1) == 2 &&
            Plots::stride(2 * max) == 2 && Plots::stride(2 * max + 1) == 3;
  const size_t sizes[] = {max - 1, max, max + 1, 3 * max - 1, 25 * max + 7};
  for (const size_t n : sizes) {
    const size_t step = Plots::stride(n);
    const size_t kept = (n + step - 1) / step;
    // Never over the limit, and no coarser than needed.
    ok = ok && kept <= max && (step == 1 || (n + step - 2) / (step - 1) > max);
  }

  Plots plots;
  const Eigen::Vector3d none =
      Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
  plots.addImu(0.5, Eigen::Vector3d(1, 2, 3), none, Eigen::Vector3d(4, 5, 6),
               Eigen::Vector3d(7, 8, 9));
  plots.addPose(0.25, none, Eigen::Vector3d(1, 2, 3), none[0]);
  ok = ok && plots.imu_t_s.size() == 1 && plots.pose_t_s.size() == 1 &&
       plots.rotation_error_deg.size() == 1;
  for (size_t k = 0; k < 3; k++) {
    ok = ok && plots.accel_raw[k].size() == 1 &&
         plots.accel_raw[k][0] == static_cast<double>(k + 1) &&
         std::isnan(plots.accel_fit[k][0]) &&
         plots.gyro_raw[k][0] == static_cast<double>(k + 4) &&
         plots.gyro_fit[k][0] == static_cast<double>(k + 7) &&
         std::isnan(plots.position_measured[k][0]) &&
         plots.position_fit[k][0] == static_cast<double>(k + 1);
  }
  return check(ok, "motion_plots_thinning");
}

/// 15c: every corner lands in one bin of each plot, the bin centres stay
/// inside the axes, and the two angles at the very end of an axis do not
/// fall off it.
bool angleErrorBins() {
  using Bins = basalt::AngleErrorBins;
  bool ok = Bins::ANGLE_BINS == 90 && Bins::DIRECTION_BINS == 180;
  ok = ok && Bins::centreDeg(0, Bins::ANGLE_FIRST_DEG) == 1.0 &&
       Bins::centreDeg(89, Bins::ANGLE_FIRST_DEG) == 179.0;
  ok = ok && Bins::centreDeg(0, Bins::DIRECTION_FIRST_DEG) == -179.0 &&
       Bins::centreDeg(90, Bins::DIRECTION_FIRST_DEG) == 1.0 &&
       Bins::centreDeg(179, Bins::DIRECTION_FIRST_DEG) == 179.0;
  ok = ok && Bins::binOf(0.0, 0.0, 90) == 0 && Bins::binOf(1.99, 0.0, 90) == 0 &&
       Bins::binOf(2.0, 0.0, 90) == 1 && Bins::binOf(180.0, 0.0, 90) == 89 &&
       Bins::binOf(-180.0, -180.0, 180) == 0 &&
       Bins::binOf(180.0, -180.0, 180) == 179;

  Bins b;
  // On the axis: angle 0. Direction atan2(0, 0) is 0, the first bin above 0.
  b.add(Eigen::Vector3d(0.0, 0.0, 1.0), 1.0);
  // 45 degrees off the axis towards +x: direction 90.
  b.add(Eigen::Vector3d(1.0, 0.0, 1.0), 3.0);
  b.add(Eigen::Vector3d(2.0, 0.0, 2.0), 5.0);
  // 45 degrees off the axis towards +y: direction 0.
  b.add(Eigen::Vector3d(0.0, 1.0, 1.0), 7.0);
  // Straight behind the camera, angle exactly 180; and towards -y, direction
  // exactly 180. Both are the last bin, not one past it.
  b.add(Eigen::Vector3d(0.0, 0.0, -1.0), 11.0);
  b.add(Eigen::Vector3d(0.0, -1.0, 1.0), 13.0);
  // Just on the -x side of -y: direction just above -180, the first bin.
  b.add(Eigen::Vector3d(-1e-9, -1.0, 1.0), 17.0);
  // Exactly -180, the lower end of the axis: x is minus zero.
  b.add(Eigen::Vector3d(-0.0, -1.0, 1.0), 19.0);

  uint32_t angle_total = 0;
  uint32_t direction_total = 0;
  for (const uint32_t n : b.angle_num) angle_total += n;
  for (const uint32_t n : b.direction_num) direction_total += n;
  ok = ok && angle_total == 8 && direction_total == 8;
  ok = ok && b.angle_num[0] == 1 && b.angle_sum[0] == 1.0;
  ok = ok && b.angle_num[22] == 6 &&
       b.angle_sum[22] == 3.0 + 5.0 + 7.0 + 13.0 + 17.0 + 19.0;
  ok = ok && b.angle_num[89] == 1 && b.angle_sum[89] == 11.0;
  ok = ok && b.direction_num[135] == 2 && b.direction_sum[135] == 8.0;
  ok = ok && b.direction_num[90] == 3 && b.direction_sum[90] == 1.0 + 7.0 + 11.0;
  ok = ok && b.direction_num[179] == 1 && b.direction_sum[179] == 13.0;
  ok = ok && b.direction_num[0] == 2 && b.direction_sum[0] == 17.0 + 19.0;
  return check(ok, "angle_error_bins");
}

/// 15c, H-G7i5: only corners the solve used are counted: not a frame without
/// a pose, not a held-out frame, not a rejected or unprojected corner.
bool angleErrorsOfAFrame() {
  basalt::CalibCornerData detected;
  detected.corner_ids = {0, 1, 2, 3};
  basalt::ProjectedCornerData projected;
  Eigen::aligned_vector<Eigen::Vector4d> grid;
  for (int i = 0; i < 4; i++) {
    detected.corners.emplace_back(100.0 + i, 50.0);
    // Errors of 1, 2, 4 and 8 px, so every sum names its corners.
    projected.corners_proj.emplace_back(100.0 + i, 50.0 + (1 << i));
    projected.corners_proj_success.push_back(i != 3);
    grid.emplace_back(0.0, 0.0, 0.0, 1.0);
  }
  // The pose puts the grid 1 m in front of the camera, on its axis.
  Eigen::Matrix4d T_c_w = Eigen::Matrix4d::Identity();
  T_c_w(2, 3) = 1.0;
  const auto total = [&](const basalt::FrameOverlayState& state, double& sum) {
    basalt::AngleErrorBins bins;
    basalt::addAngleErrors(detected, projected, state, T_c_w, grid, bins);
    uint32_t n = 0;
    sum = 0;
    for (size_t i = 0; i < bins.angle_num.size(); i++) {
      n += bins.angle_num[i];
      sum += bins.angle_sum[i];
    }
    // On the axis, so everything is in the first angle bin.
    return n == bins.angle_num[0] ? n : 999u;
  };
  double sum = 0;
  basalt::FrameOverlayState state;
  bool ok = total(state, sum) == 0;  // no pose
  state.has_pose = true;
  ok = ok && total(state, sum) == 3 && sum == 7.0;  // corner 3 did not project
  state.rejected = {1};
  ok = ok && total(state, sum) == 2 && sum == 5.0;
  state.held_out = true;
  ok = ok && total(state, sum) == 0;
  state.held_out = false;
  state.rejected.clear();
  detected.corner_ids[0] = 9;  // a corner number the grid does not have
  ok = ok && total(state, sum) == 2 && sum == 6.0;
  // A solved position that is not a number is left out, not counted.
  projected.corners_proj[1][0] = std::nan("");
  ok = ok && total(state, sum) == 1 && sum == 4.0;

  // The pose is applied as world to camera: a quarter turn about the axis
  // takes a corner 1 m along world x to camera y, 45 degrees off the axis
  // at direction 0. Applied the other way round it lands at direction 180.
  Eigen::Matrix4d turn = Eigen::Matrix4d::Identity();
  turn.block<3, 3>(0, 0) =
      Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  turn(2, 3) = 1.0;
  basalt::CalibCornerData one;
  one.corner_ids = {0};
  one.corners.emplace_back(10.0, 10.0);
  basalt::ProjectedCornerData one_proj;
  one_proj.corners_proj.emplace_back(13.0, 14.0);  // 5 px off
  one_proj.corners_proj_success.push_back(true);
  Eigen::aligned_vector<Eigen::Vector4d> one_grid;
  one_grid.emplace_back(1.0, 0.0, 0.0, 1.0);
  basalt::AngleErrorBins turned;
  basalt::addAngleErrors(one, one_proj, state, turn, one_grid, turned);
  ok = ok && turned.angle_num[22] == 1 && turned.angle_sum[22] == 5.0 &&
       turned.direction_num[90] == 1;
  return check(ok, "angle_errors_of_a_frame");
}

/// H-G1: the relative cost test fires only on a small, non-negative drop.
bool costDropDecision() {
  using PO = basalt::PosesOptimization;
  const bool ok = PO::costDropIsSmall(1e-10, 1.0, 1e-9) &&
                  PO::costDropIsSmall(0.0, 1.0, 1e-9) &&
                  !PO::costDropIsSmall(1e-8, 1.0, 1e-9) &&
                  !PO::costDropIsSmall(-1e-12, 1.0, 1e-9) &&
                  !PO::costDropIsSmall(NAN_D, 1.0, 1e-9) &&
                  !PO::costDropIsSmall(1e-10, NAN_D, 1e-9) &&
                  !PO::costDropIsSmall(1e-10, 1.0, 0.0);
  return check(ok, "cost_drop_decision");
}

/// The held-out fit of a stereo pair refitted the transform between the
/// cameras: fixed, it must not move in a solve that would otherwise move it.
bool fixedExtrinsicsStayFixed() {
  bool ok = true;
  double moved[2] = {0, 0};
  for (const bool fix : {true, false}) {
    basalt::PosesOptimization po;
    po.resetCalib(2, {"pinhole", "pinhole"});
    const Sophus::SE3d T_c0_c1(Sophus::SO3d(), Eigen::Vector3d(0.1, 0, 0));
    for (size_t c = 0; c < 2; c++) {
      po.calib->intrinsics[c].setFromInit(Eigen::Vector4d(600, 600, 400, 300));
    }
    po.calib->T_i_c[0] = Sophus::SE3d();
    po.calib->T_i_c[1] = T_c0_c1;
    const auto grid = makeGrid();
    po.setAprilgridCorners3d(grid);
    for (int f = 0; f < NUM_FRAMES; f++) {
      const Sophus::SE3d T_w_c0 = makePose(f);
      for (int c = 0; c < 2; c++) {
        Eigen::aligned_vector<Eigen::Vector2d> corners;
        std::vector<int> ids;
        const Sophus::SE3d T_w_c = T_w_c0 * po.calib->T_i_c[c];
        for (size_t i = 0; i < grid.size(); i++) {
          Eigen::Vector2d px;
          const Eigen::Vector4d p_c = T_w_c.inverse() * grid[i];
          if (!po.calib->intrinsics[c].project(p_c, px)) continue;
          corners.emplace_back(px);
          ids.emplace_back(static_cast<int>(i));
        }
        po.addAprilgridMeasurement(1000 + f, c, corners, ids);
      }
      po.addPoseMeasurement(1000 + f, T_w_c0);
    }
    // A wrong baseline, so the data pulls on the transform.
    const Sophus::SE3d start(Sophus::SO3d(), Eigen::Vector3d(0.11, 0, 0));
    po.calib->T_i_c[1] = start;
    po.setFixExtrinsics(fix);
    po.init();
    for (int it = 0; it < 5 && ok; it++) {
      double error = 0;
      double reprojection_error = 0;
      int num_points = 0;
      (void)po.optimize(false, 1.0, 1e-8, error, num_points,
                        reprojection_error);
      ok = std::isfinite(error) && num_points > 0;
    }
    moved[fix ? 0 : 1] =
        (po.calib->T_i_c[1].translation() - start.translation()).norm();
  }
  ok = ok && moved[0] < 1e-12 && moved[1] > 1e-3;
  return check(ok, "fixed_extrinsics_stay_fixed");
}

/// H-G2: fixed intrinsic parameters keep their exact value through a solve
/// while the free ones move, and a bad index or camera is refused.
bool fixedIntrinsicsStayFixed() {
  basalt::PosesOptimization po;
  po.resetCalib(1, {"pinhole-radtan8"});
  Eigen::Matrix<double, 12, 1> truth;
  truth << 600, 600, 400, 300, -0.2, 0.05, 0.001, -0.001, 0.01, 0.02, -0.01,
      0.005;
  po.calib->intrinsics[0].applyInc(truth);
  po.calib->T_i_c[0] = Sophus::SE3d();
  const auto grid = makeGrid();
  po.setAprilgridCorners3d(grid);

  for (int f = 0; f < NUM_FRAMES; f++) {
    const Sophus::SE3d T_w_c = makePose(f);
    Eigen::aligned_vector<Eigen::Vector2d> corners;
    std::vector<int> ids;
    for (size_t i = 0; i < grid.size(); i++) {
      Eigen::Vector2d px;
      const Eigen::Vector4d p_c = T_w_c.inverse() * grid[i];
      if (!po.calib->intrinsics[0].project(p_c, px)) return check(false, "setup");
      corners.emplace_back(px);
      ids.emplace_back(static_cast<int>(i));
    }
    po.addPoseMeasurement(1000 + f, T_w_c);
    po.addAprilgridMeasurement(1000 + f, 0, corners, ids);
  }

  // Start from a four-term model, so the data pulls on k3 to k6.
  po.calib->intrinsics[0].setFromInit(Eigen::Vector4d(590, 590, 405, 295));
  const std::vector<int> fixed = {8, 9, 10, 11};
  bool ok = !po.setFixedIntrinsics(1, fixed) &&
            !po.setFixedIntrinsics(0, {12}) && !po.setFixedIntrinsics(0, {-1}) &&
            po.setFixedIntrinsics(0, fixed);
  po.init();

  bool converged = false;
  for (int it = 0; it < MAX_STEPS && ok && !converged; it++) {
    double error = 0;
    double reprojection_error = 0;
    int num_points = 0;
    converged =
        po.optimize(true, 1.0, 1e-8, error, num_points, reprojection_error);
    ok = std::isfinite(error);
  }
  const Eigen::VectorXd p = po.calib->intrinsics[0].getParam();
  for (const int k : fixed) ok = ok && p[k] == 0.0;
  ok = ok && p[4] != 0.0 && p[5] != 0.0 && p[0] != 590.0;
  return check(ok, "fixed_intrinsics_stay_fixed");
}

/// H-G2f: with k3 to k6 held at zero the solve finds a four-term camera in a
/// few steps. If the fixed parameters stay in the normal equations, every step
/// is solved for twelve terms and cut to eight, which needs many more.
bool fourTermSolveFindsFourTerms() {
  constexpr int MAX_FOUR_TERM_STEPS = 12;
  basalt::PosesOptimization po;
  po.resetCalib(1, {"pinhole-radtan8"});
  Eigen::Matrix<double, 12, 1> truth;
  truth << 600, 590, 400, 300, -0.2, 0.05, 0.002, -0.001, 0, 0, 0, 0;
  po.calib->intrinsics[0].applyInc(truth);
  const auto grid = makeGrid();
  po.setAprilgridCorners3d(grid);
  for (int f = 0; f < NUM_FRAMES; f++) {
    const Sophus::SE3d T_w_c = makePose(f);
    Eigen::aligned_vector<Eigen::Vector2d> corners;
    std::vector<int> ids;
    for (size_t i = 0; i < grid.size(); i++) {
      Eigen::Vector2d px;
      const Eigen::Vector4d p_c = T_w_c.inverse() * grid[i];
      if (!po.calib->intrinsics[0].project(p_c, px)) return check(false, "setup");
      corners.emplace_back(px);
      ids.emplace_back(static_cast<int>(i));
    }
    po.addPoseMeasurement(1000 + f, T_w_c);
    po.addAprilgridMeasurement(1000 + f, 0, corners, ids);
  }
  po.calib->intrinsics[0].setFromInit(Eigen::Vector4d(580, 580, 405, 295));
  if (!po.setFixedIntrinsics(0, {8, 9, 10, 11})) return check(false, "setup");
  po.init();
  bool converged = false;
  int steps = 0;
  while (!converged && steps < MAX_FOUR_TERM_STEPS) {
    double error = 0;
    double reprojection_error = 0;
    int num_points = 0;
    converged =
        po.optimize(true, 1.0, 1e-8, error, num_points, reprojection_error);
    steps++;
  }
  const double off = (po.calib->intrinsics[0].getParam() - truth).norm();
  const bool ok = converged && off < 1e-5;
  if (!ok) std::cout << "  " << steps << " steps, off by " << off << std::endl;
  return check(ok, "four_term_solve_finds_four_terms");
}

/// H-G2f: the fixed-parameter mask is dropped with the model it was set
/// for (resetCalib, a calibration.json that loads) and kept when nothing
/// replaces the model (no file, a file that cannot be parsed). An empty list
/// frees the camera.
bool maskFollowsTheModel() {
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() /
                       ("calib_guards_mask_" + std::to_string(::getpid()));
  fs::create_directories(dir);
  const std::string folder = dir.string() + "/";
  const std::vector<int> high = {8, 9, 10, 11};
  basalt::PosesOptimization po;
  po.resetCalib(1, {"pinhole-radtan8"});
  if (!basalt::saveCalibFiles(folder, *po.calib)) return check(false, "setup");
  const auto mask_is = [&po](const std::vector<int> &want) {
    return po.fixedIntrinsics().size() == 1 && po.fixedIntrinsics()[0] == want;
  };

  bool ok = po.setFixedIntrinsics(0, high) && mask_is(high);
  po.resetCalib(1, {"pinhole-radtan8"});
  ok = ok && po.fixedIntrinsics().empty();

  ok = ok && po.setFixedIntrinsics(0, high);
  po.loadCalib(folder + "missing/");
  ok = ok && mask_is(high);
  fs::create_directories(dir / "broken");
  std::ofstream(folder + "broken/calibration.json") << "{\"value0\": {";
  po.loadCalib(folder + "broken/");
  ok = ok && mask_is(high);
  po.loadCalib(folder);
  ok = ok && po.fixedIntrinsics().empty();

  ok = ok && po.setFixedIntrinsics(0, high) && po.setFixedIntrinsics(0, {}) &&
       mask_is({});
  std::error_code ec;
  fs::remove_all(dir, ec);
  return check(ok, "mask_follows_the_model");
}

/// H-G2: the mask zeroes the rows, columns and gradient of the fixed
/// parameters in one image's blocks and leaves every other entry alone.
bool maskZeroesOnlyFixedBlocks() {
  using Lin = basalt::LinearizePosesOpt<double,
                                        basalt::SparseHashAccumulator<double>>;
  constexpr int N = 12;
  basalt::LinearizeBase<double>::PoseCalibH<N> cph;
  cph.H_intr_pose_accum.setOnes();
  cph.H_intr_accum.setOnes();
  cph.b_intr_accum.setOnes();
  cph.H_pose_accum.setOnes();
  cph.b_pose_accum.setOnes();
  const std::vector<int> fixed = {8, 9, 10, 11};
  Lin::zeroFixedIntrinsics<N>(cph, fixed);

  bool ok = cph.H_pose_accum.minCoeff() == 1.0 &&
            cph.b_pose_accum.minCoeff() == 1.0;
  for (int r = 0; r < N && ok; r++) {
    const bool r_fixed = r >= 8;
    ok = cph.b_intr_accum[r] == (r_fixed ? 0.0 : 1.0);
    for (int c = 0; c < 6 && ok; c++) {
      ok = cph.H_intr_pose_accum(r, c) == (r_fixed ? 0.0 : 1.0);
    }
    for (int c = 0; c < N && ok; c++) {
      ok = cph.H_intr_accum(r, c) == ((r_fixed || c >= 8) ? 0.0 : 1.0);
    }
  }
  return check(ok, "mask_zeroes_only_fixed_blocks");
}

/// Add frame f with exact pinhole(600, 600, 400, 300) corners; a corrupt
/// frame gets corner errors of up to 20 px that no pose can absorb.
void addExactFrame(basalt::PosesOptimization &po,
                   const Eigen::aligned_vector<Eigen::Vector4d> &grid, int f,
                   bool corrupt) {
  const Sophus::SE3d T_w_c = makePose(f);
  Eigen::aligned_vector<Eigen::Vector2d> corners;
  std::vector<int> ids;
  for (size_t i = 0; i < grid.size(); i++) {
    const Eigen::Vector4d p_c = T_w_c.inverse() * grid[i];
    Eigen::Vector2d px(600 * p_c[0] / p_c[2] + 400, 600 * p_c[1] / p_c[2] + 300);
    if (corrupt) px[0] += 20.0 * std::sin(static_cast<double>(i));
    corners.emplace_back(px);
    ids.emplace_back(static_cast<int>(i));
  }
  po.addPoseMeasurement(1000 + f, T_w_c);
  po.addAprilgridMeasurement(1000 + f, 0, corners, ids);
}

/// Solve to convergence. @return fx, or NaN when the cost is not finite.
double solveForFx(basalt::PosesOptimization &po) {
  po.init();
  bool converged = false;
  for (int it = 0; it < 5 * MAX_STEPS && !converged; it++) {
    double error = 0;
    double reprojection_error = 0;
    int num_points = 0;
    converged =
        po.optimize(true, 1.0, 1e-8, error, num_points, reprojection_error);
    if (!std::isfinite(error)) return NAN_D;
  }
  return po.calib->intrinsics[0].getParam()[0];
}

/// H-G3a: after the measurements are cleared and a frame's pose erased, a
/// refit on the remaining frames is free of the removed frame.
bool measurementsCanBeReplaced() {
  constexpr int BAD_FRAME = NUM_FRAMES - 1;
  basalt::PosesOptimization po;
  setPinhole(po);
  const auto grid = makeGrid();
  po.setAprilgridCorners3d(grid);
  for (int f = 0; f < NUM_FRAMES; f++) {
    addExactFrame(po, grid, f, f == BAD_FRAME);
  }
  po.calib->intrinsics[0].setFromInit(Eigen::Vector4d(590, 590, 405, 295));
  const double fx_bad = solveForFx(po);
  bool ok = std::isfinite(fx_bad) && std::abs(fx_bad - 600.0) > 1e-3;

  po.clearAprilgridMeasurements();
  ok = ok && po.erasePose(1000 + BAD_FRAME) && !po.hasPose(1000 + BAD_FRAME) &&
       !po.erasePose(1000 + BAD_FRAME);
  for (int f = 0; f < BAD_FRAME; f++) addExactFrame(po, grid, f, false);
  const double fx_good = solveForFx(po);
  ok = ok && std::abs(fx_good - 600.0) < 1e-6 && po.hasPose(1000);
  return check(ok, "measurements_can_be_replaced");
}

/// H-G3b: a corner over the threshold or with a non-finite error is
/// rejected, one at the threshold is kept, and the decision is undone when
/// the errors drop.
bool rejectRuleSelectsCorners() {
  using basalt::TimeCamId;
  basalt::CornerRejectRule rule;
  rule.threshold_px = 5.0;
  rule.min_kept = 2;
  std::map<TimeCamId, std::vector<double>> errors;
  errors[TimeCamId(200, 0)] = {1.0, 5.0, 7.0, 0.5, NAN_D, 0.1};
  errors[TimeCamId(100, 0)] = {0.2, 9.0, 0.3, 0.4};
  errors[TimeCamId(300, 0)] = {0.2, 0.3};

  const basalt::CornerRejection first =
      basalt::selectRejectedCorners(errors, rule);
  basalt::CornerRejection expected;
  expected.corners[TimeCamId(100, 0)] = {1};
  expected.corners[TimeCamId(200, 0)] = {2, 4};
  bool ok = first == expected && first.frames.empty() &&
            first == basalt::selectRejectedCorners(errors, rule);

  // A better model brings every corner back under the threshold.
  errors[TimeCamId(100, 0)][1] = 4.0;
  errors[TimeCamId(200, 0)][2] = 4.9;
  errors[TimeCamId(200, 0)][4] = 0.3;
  const basalt::CornerRejection second =
      basalt::selectRejectedCorners(errors, rule);
  ok = ok && second != first && second.corners.empty() &&
       second.frames.empty();

  ok = ok && basalt::scaledRejectThreshold(1.0, 800) == 1.0 &&
       basalt::scaledRejectThreshold(0.5, 4872) == 0.5 * 4872.0 / 800.0;
  return check(ok, "reject_rule_selects_corners");
}

/// H-G3b: a frame is dropped when more than the allowed fraction of its
/// corners is rejected or too few are left, and not at exactly the fraction.
bool rejectRuleDropsFrames() {
  using basalt::TimeCamId;
  basalt::CornerRejectRule rule;
  rule.threshold_px = 1.0;
  rule.max_rejected_fraction = 0.5;
  rule.min_kept = 2;
  std::map<TimeCamId, std::vector<double>> errors;
  errors[TimeCamId(1, 0)] = {9, 9, 9, 0, 0, 0};  // exactly half: stays
  errors[TimeCamId(2, 0)] = {9, 9, 9, 9, 0, 0};  // over half: dropped
  errors[TimeCamId(3, 0)] = {9, 0, 0, 0, 0, 0};  // one corner: stays
  basalt::CornerRejection r = basalt::selectRejectedCorners(errors, rule);
  bool ok = r.frames == std::set<TimeCamId>{TimeCamId(2, 0)} &&
            r.corners.size() == 3 &&
            r.corners.at(TimeCamId(2, 0)) == std::vector<size_t>{0, 1, 2, 3};

  // Frame 3 keeps 5 of 6: under the fraction, but too few once 6 are needed.
  rule.min_kept = 6;
  rule.max_rejected_fraction = 1.0;
  r = basalt::selectRejectedCorners(errors, rule);
  ok = ok && r.frames.size() == 3;
  rule.min_kept = 5;
  r = basalt::selectRejectedCorners(errors, rule);
  ok = ok && r.frames == std::set<TimeCamId>{TimeCamId(1, 0), TimeCamId(2, 0)};
  return check(ok, "reject_rule_drops_frames");
}

/// Run runRejectPasses with a scripted list of scores and count the calls.
basalt::RejectPassResult scriptedPasses(
    const std::vector<basalt::CornerRejection> &scores, int max_passes,
    int fail_at_pass, size_t &score_calls) {
  basalt::CornerRejection current;
  score_calls = 0;
  return basalt::runRejectPasses(
      max_passes, current,
      [&]() { return scores.at(score_calls++); },
      [fail_at_pass](int pass) { return pass != fail_at_pass; });
}

/// H-G3h5: the passes stop when the rejected set repeats, the model from the
/// last allowed refit is still scored, and a failed refit ends the passes.
bool rejectPassesStopRule() {
  using basalt::TimeCamId;
  basalt::CornerRejection none, a, b, c;
  a.corners[TimeCamId(1, 0)] = {0};
  b.corners[TimeCamId(1, 0)] = {1};
  c.corners[TimeCamId(2, 0)] = {0};
  size_t calls = 0;

  basalt::RejectPassResult r = scriptedPasses({none}, 3, -1, calls);
  bool ok = r.ok && r.stable && r.refits == 0 && calls == 1;

  r = scriptedPasses({a, a}, 3, -1, calls);
  ok = ok && r.ok && r.stable && r.refits == 1 && calls == 2;

  // Settles on the last allowed refit: one more score must confirm it.
  r = scriptedPasses({a, b, c, c}, 3, -1, calls);
  ok = ok && r.ok && r.stable && r.refits == 3 && calls == 4;

  // Never settles: capped at 3 refits and reported as not stable.
  r = scriptedPasses({a, b, a, b}, 3, -1, calls);
  ok = ok && r.ok && !r.stable && r.refits == 3 && calls == 4;

  // Only the corner list of a dropped frame changes: the solve is the same.
  basalt::CornerRejection d = c, e = c;
  d.frames = e.frames = {TimeCamId(2, 0)};
  e.corners[TimeCamId(2, 0)] = {0, 1};
  r = scriptedPasses({d, e}, 3, -1, calls);
  ok = ok && d == e && d != c && r.stable && r.refits == 1 && calls == 2;

  r = scriptedPasses({a, b, c, c}, 3, 1, calls);
  ok = ok && !r.ok && !r.stable && r.refits == 1 && calls == 2;
  return check(ok, "reject_passes_stop_rule");
}

bool exitCodesRankFailureFirst() {
  using basalt::worseExitCode;
  const bool ok = worseExitCode(0, 0) == 0 && worseExitCode(0, 2) == 2 &&
                  worseExitCode(2, 0) == 2 && worseExitCode(2, 1) == 1 &&
                  worseExitCode(1, 2) == 1 && worseExitCode(0, 1) == 1 &&
                  worseExitCode(2, 2) == 2 && worseExitCode(1, 0) == 1 &&
                  worseExitCode(1, 1) == 1;
  return check(ok, "exit_codes_rank_failure_first");
}

// Regression for H-G4f: every spline knot started at the first pose, and
// the camera-IMU solve of one camera stalled near 100 px.
bool splineKnotsFollowPoses() {
  basalt::SplineOptimization<5, double> opt;
  opt.calib.reset(new basalt::Calibration<double>);
  const int64_t end_ns = 1000000000;
  const Sophus::SE3d first;
  const Sophus::SE3d last(Sophus::SO3d::rotZ(0.5), Eigen::Vector3d(1, 0, 0));
  opt.addPoseMeasurement(0, first);
  opt.addPoseMeasurement(end_ns, last);
  opt.init();

  const Sophus::SE3d mid = opt.getT_w_i(end_ns / 2);
  const Sophus::SE3d start = opt.getT_w_i(end_ns / 100);
  const bool ok =
      std::abs(mid.translation().x() - 0.5) < 1e-3 &&
      std::abs(mid.so3().log().z() - 0.25) < 1e-3 &&
      std::abs(start.translation().x() - 0.01) < 1e-3 &&
      std::abs(opt.getT_w_i(end_ns * 9 / 10).translation().x() - 0.9) < 1e-3;
  return check(ok, "spline_knots_follow_poses");
}

// H-G4i: knots across more than two poses, with two poses at one time, and
// knots before the first and past the last pose, which hold those poses.
bool splineKnotsAcrossPoses() {
  constexpr int64_t KNOT_DT_NS = 100000000;
  constexpr int64_t MS = 1000000;
  basalt::SplineOptimization<5, double> opt(KNOT_DT_NS);
  opt.calib.reset(new basalt::Calibration<double>);
  const auto at_x = [](double x) {
    return Sophus::SE3d(Sophus::SO3d(), Eigen::Vector3d(x, 0, 0));
  };
  opt.addPoseMeasurement(0, at_x(0));
  opt.addPoseMeasurement(500 * MS, at_x(1));
  opt.addPoseMeasurement(500 * MS, at_x(1));
  opt.addPoseMeasurement(1000 * MS, at_x(3));
  opt.init();

  // Knot i peaks at (2i - 3) * 50 ms: -150, -50, 50, ..., 1350 ms.
  const std::vector<double> expected = {0,   0,   0.1, 0.3, 0.5, 0.7, 0.9, 1.2,
                                        1.6, 2.0, 2.4, 2.8, 3,   3,   3,   3};
  const auto &spline = opt.getSpline();
  bool ok = spline.numKnots() == expected.size();
  for (size_t i = 0; ok && i < expected.size(); i++) {
    const Eigen::Vector3d p = spline.getKnot(i).translation();
    ok = p.allFinite() && std::abs(p.x() - expected[i]) < 1e-9;
    if (!ok) std::cout << "  knot " << i << " x " << p.x() << std::endl;
  }
  return check(ok, "spline_knots_across_poses");
}

// Regression for H-G4g4: on real bags the largest increment never fell under
// stop_thresh, so the camera-IMU solve ran to its limit and reported "not
// converged". stop_thresh 0 switches the increment test off, so only the
// relative-cost stop can end this solve.
bool splineRelativeCostStop() {
  constexpr int64_t KNOT_DT_NS = 100000000;  // 10 knots a second
  constexpr int64_t POSE_DT_NS = 10000000;   // 10 poses per knot
  constexpr int NUM_POSES = 101;
  constexpr int MAX_CALLS = 60;
  basalt::SplineOptimization<5, double> opt(KNOT_DT_NS);
  opt.resetCalib(1, {"pinhole"});
  for (int i = 0; i < NUM_POSES; i++) {
    const double t = 0.01 * i;
    // Smooth path plus a fixed jitter large enough that the last small steps
    // stay well above rounding noise, whose sign would otherwise decide them.
    const double jitter = 0.1 * std::sin(7.3 * i) * std::cos(3.1 * i);
    const Sophus::SE3d pose(
        Sophus::SO3d::exp(Eigen::Vector3d(0.3 * t + jitter, 0.2 * t * t, 0)),
        Eigen::Vector3d(t, 0.5 * t * t + jitter, -jitter));
    opt.addPoseMeasurement(i * POSE_DT_NS, pose);
  }
  opt.init();

  double error = 0;
  double reproj = 0;
  int num_points = 0;
  int calls = 0;
  bool converged = false;
  bool accepted = !opt.lastStepAccepted();
  while (!converged && calls < MAX_CALLS) {
    converged = opt.optimize(false, true, false, false, false, false, 1.0, 0.0,
                             error, num_points, reproj, false);
    accepted = accepted && opt.lastStepAccepted();
    calls++;
  }
  // The first call must do work: an uninitialised spline also returns true.
  // Two small accepted steps are needed, so it cannot stop before call 3.
  const bool ok = converged && accepted && calls >= 3 && error > 0;
  if (!ok) {
    std::cout << "  converged " << converged << " after " << calls
              << " calls, error " << error << std::endl;
  }
  return check(ok, "spline_relative_cost_stop");
}

using KnotSpline = basalt::Se3Spline<5, double>;
using PriorSolver = basalt::SplineOptimization<5, double>;

/// Prior cost, and its gradient in b, for a spline.
double knotPriorCost(const KnotSpline &spline, Eigen::VectorXd *b) {
  basalt::SparseHashAccumulator<double> accum;
  const int size = PriorSolver::POSE_SIZE * static_cast<int>(spline.numKnots());
  accum.reset(size);
  const double cost = basalt::addKnotRotationPrior(
      spline, PriorSolver::POSE_SIZE, PriorSolver::ROT_OFFSET, &accum);
  if (b != nullptr) *b = accum.getB();
  return cost;
}

/// A spline of knots turned by the given rotation vectors about one axis.
KnotSpline makeKnotSpline(const std::vector<Eigen::Vector3d> &rotations) {
  KnotSpline spline(10000000);
  spline.setKnots(Sophus::SE3d(), static_cast<int>(rotations.size()));
  for (size_t i = 0; i < rotations.size(); i++) {
    spline.getKnotSO3(i) = Sophus::SO3d::exp(rotations[i]);
  }
  return spline;
}

// Knots that all agree have no rotation between them, so the prior must cost
// nothing and push nothing. A prior that pulled on a still trajectory would
// bias every calibration.
bool knotPriorIsZeroForEqualKnots() {
  const KnotSpline spline = makeKnotSpline(std::vector<Eigen::Vector3d>(
      8, Eigen::Vector3d(0.3, -0.2, 0.5)));
  Eigen::VectorXd b;
  const double cost = knotPriorCost(spline, &b);
  const bool ok = std::abs(cost) < 1e-24 && b.size() == 48 && b.isZero(1e-9);
  return check(ok, "knot_prior_is_zero_for_equal_knots");
}

// The gradient b must be the derivative of the cost under the left increments
// the solver applies: d cost / d delta = 2 b. A wrong Jacobian makes the step
// climb the cost, and every step is rejected.
bool knotPriorGradientMatchesCost() {
  const KnotSpline spline = makeKnotSpline(
      {{0.1, 0.0, 0.0}, {0.5, 0.3, -0.2}, {0.9, 0.4, 0.1}, {1.4, 0.2, 0.3},
       {1.8, -0.3, 0.2}, {2.1, -0.5, 0.0}});
  Eigen::VectorXd b;
  const double cost = knotPriorCost(spline, &b);
  constexpr double EPS = 1e-6;
  bool ok = cost > 0 && b.allFinite();
  double worst = 0;
  for (size_t k = 0; ok && k < spline.numKnots(); k++) {
    for (int axis = 0; axis < 3; axis++) {
      Eigen::Matrix<double, 6, 1> inc = Eigen::Matrix<double, 6, 1>::Zero();
      inc[PriorSolver::ROT_OFFSET + axis] = EPS;
      KnotSpline plus = spline;
      KnotSpline minus = spline;
      plus.applyInc(static_cast<int>(k), inc);
      minus.applyInc(static_cast<int>(k), -inc);
      const double slope =
          (knotPriorCost(plus, nullptr) - knotPriorCost(minus, nullptr)) /
          (2 * EPS);
      const double analytic =
          2 * b[PriorSolver::POSE_SIZE * static_cast<int>(k) +
                PriorSolver::ROT_OFFSET + axis];
      const double err = std::abs(slope - analytic) /
                         std::max(1.0, std::max(std::abs(slope), std::abs(analytic)));
      worst = std::max(worst, err);
      ok = ok && err < 1e-5;
    }
  }
  if (!ok) std::cout << "  worst relative gradient error " << worst << std::endl;
  return check(ok, "knot_prior_gradient_matches_cost");
}

// The Hessian blocks must be w J^T J with J the derivative of the residual
// r = log(R_{i+1} R_i^T) under the left increments the solver applies. The
// gradient test cannot see this: for either inverse SO(3) Jacobian J^T r = r,
// so a left/right swap, a wrong coefficient, a transposed cross block or a
// block in the upper triangle passes it. J is taken here by central
// differences of r itself, since differencing b adds a second-order term when
// r != 0.
bool knotPriorHessianMatchesResidualJacobian() {
  const KnotSpline spline = makeKnotSpline(
      {{0.1, 0.0, 0.0}, {0.9, 0.5, -0.2}, {0.4, 1.2, 0.1}, {1.0, 0.7, 0.9},
       {0.2, -0.6, 1.1}});
  constexpr double EPS = 1e-6;
  constexpr double TOL = 1e-6;  // a left/right swap is off by order 1
  const int pose_size = PriorSolver::POSE_SIZE;
  const int rot = PriorSolver::ROT_OFFSET;
  const double dt_s = static_cast<double>(spline.getDtNs()) * 1e-9;
  const double w = 1.0 / (basalt::KNOT_RATE_PRIOR_STD *
                          basalt::KNOT_RATE_PRIOR_STD * dt_s * dt_s);

  basalt::DenseAccumulator<double> accum;
  accum.reset(pose_size * static_cast<int>(spline.numKnots()));
  basalt::addKnotRotationPrior(spline, pose_size, rot, &accum);
  const Eigen::MatrixXd &H = accum.getH();

  auto residual = [](const KnotSpline &s, int i) {
    return (s.getKnotSO3(i + 1) * s.getKnotSO3(i).inverse()).log().eval();
  };
  // d r_i / d (left increment of knot k), by central differences.
  auto jacobian = [&](int i, int k) {
    Eigen::Matrix3d J;
    for (int axis = 0; axis < 3; axis++) {
      Eigen::Matrix<double, 6, 1> inc = Eigen::Matrix<double, 6, 1>::Zero();
      inc[rot + axis] = EPS;
      KnotSpline plus = spline;
      KnotSpline minus = spline;
      plus.applyInc(k, inc);
      minus.applyInc(k, -inc);
      J.col(axis) = (residual(plus, i) - residual(minus, i)) / (2 * EPS);
    }
    return J;
  };

  bool ok = H.allFinite();
  double worst = 0;
  double max_rel = 0;
  auto compare = [&](const Eigen::Matrix3d &expected, int row, int col) {
    const Eigen::Matrix3d got = H.block<3, 3>(row, col);
    worst = std::max(worst, (got - expected).cwiseAbs().maxCoeff());
    ok = ok && (got - expected).cwiseAbs().maxCoeff() <
                   TOL * std::max(1.0, expected.cwiseAbs().maxCoeff());
  };
  for (int i = 0; i + 1 < static_cast<int>(spline.numKnots()); i++) {
    max_rel = std::max(max_rel, residual(spline, i).norm());
    const Eigen::Matrix3d J_this = jacobian(i, i);
    const Eigen::Matrix3d J_next = jacobian(i, i + 1);
    const int idx_this = pose_size * i + rot;
    const int idx_next = idx_this + pose_size;
    // Diagonal blocks add up over the pairs sharing a knot, so compare the
    // cross block and the upper triangle per pair, and the diagonal in total
    // below.
    compare(w * J_next.transpose() * J_this, idx_next, idx_this);
    ok = ok && H.block<3, 3>(idx_this, idx_next).isZero(0.0);
  }
  // Diagonal: knot k collects J_this of pair k and J_next of pair k-1.
  for (int k = 0; k < static_cast<int>(spline.numKnots()); k++) {
    Eigen::Matrix3d expected = Eigen::Matrix3d::Zero();
    if (k + 1 < static_cast<int>(spline.numKnots())) {
      const Eigen::Matrix3d J = jacobian(k, k);
      expected += w * J.transpose() * J;
    }
    if (k > 0) {
      const Eigen::Matrix3d J = jacobian(k - 1, k);
      expected += w * J.transpose() * J;
    }
    compare(expected, pose_size * k + rot, pose_size * k + rot);
  }
  ok = ok && max_rel > 0.5;  // the test must reach large relative rotations
  if (!ok) {
    std::cout << "  worst Hessian block error " << worst
              << ", largest relative rotation " << max_rel << std::endl;
  }
  return check(ok, "knot_prior_hessian_matches_residual_jacobian");
}

// Regression for the tail runaway: the last knots the data reach were held by
// one gyro sample early (u = 0.2) in its knot interval, growing to pi. With no
// prior the solve fits that sample exactly by turning the free tail knots, here to
// 3.13 rad between neighbours, one step from the SO(3) log wrapping at pi. The
// prior keeps them near 0.03 rad. Covers the runaway itself on a small case;
// the later rejection stall at max_lambda needs a real bag and is not
// reproduced here.
bool knotTailStaysPhysical() {
  constexpr int64_t MS = 1000000;
  constexpr int MAX_CALLS = 30;
  constexpr double RATE = 2.0;  // rad/s about x, 0.3 of it about y at the tail
  constexpr double MAX_NEIGHBOUR_RAD = 0.5;
  PriorSolver opt(10 * MS);
  opt.resetCalib(1, {"pinhole"});
  for (int t = 0; t <= 400; t += 20) {
    opt.addPoseMeasurement(
        t * MS, Sophus::SE3d(Sophus::SO3d::exp(Eigen::Vector3d(RATE * t * 1e-3, 0, 0)),
                             Eigen::Vector3d::Zero()));
  }
  for (int t = 0; t <= 400; t += 5) {
    opt.addGyroMeasurement(t * MS, Eigen::Vector3d(RATE, 0, 0));
  }
  // Interval 50 starts at 500 ms; this sample sits 2 ms into it, 100 ms past
  // the last pose.
  opt.addGyroMeasurement(502 * MS, Eigen::Vector3d(RATE, 0.3 * RATE, 0));
  opt.init();

  double error = 0;
  double reproj = 0;
  int num_points = 0;
  int calls = 0;
  bool converged = false;
  while (!converged && calls < MAX_CALLS) {
    converged = opt.optimize(false, true, false, false, false, false, 1.0, 1e-8,
                             error, num_points, reproj, false);
    calls++;
  }
  double worst = 0;
  const auto &spline = opt.getSpline();
  for (size_t i = 0; i + 1 < spline.numKnots(); i++) {
    const double angle =
        (spline.getKnotSO3(i + 1) * spline.getKnotSO3(i).inverse()).log().norm();
    worst = std::max(worst, angle);
  }
  const bool ok = converged && std::isfinite(error) && worst < MAX_NEIGHBOUR_RAD;
  if (!ok) {
    std::cout << "  converged " << converged << " after " << calls
              << " calls, largest neighbour angle " << worst << " rad"
              << std::endl;
  }
  return check(ok, "knot_tail_stays_physical");
}

/// Feeds a rule steps that each move the offset and the second camera, and
/// lower the cost by a fraction of its first value.
/// @return the step that settled it, or 0 when none of them did.
int settledAt(basalt::SettledAnswer &rule, int steps, bool accepted,
              int64_t offset_step_ns, double position_step_m,
              double cost_step = 0) {
  Eigen::aligned_vector<Sophus::SE3d> T_i_c(2);
  int64_t offset_ns = -2270000;
  for (int i = 1; i <= steps; i++) {
    offset_ns += offset_step_ns;
    T_i_c[1].translation().x() += position_step_m;
    const double cost = 400000 * (1 - cost_step * i);
    if (rule.add(accepted, cost, offset_ns, T_i_c)) return i;
  }
  return 0;
}

// Two lens models solved on under half of a recording's usable frames and
// exited 0 with nothing said.
bool usedFrameShareWarns() {
  const bool ok = basalt::usedFrameShareIsLow(696, 1935) &&
                  basalt::usedFrameShareIsLow(1456, 1935) &&
                  basalt::usedFrameShareIsLow(79, 100) &&
                  !basalt::usedFrameShareIsLow(80, 100) &&
                  !basalt::usedFrameShareIsLow(6, 6) &&
                  !basalt::usedFrameShareIsLow(0, 0);
  return check(ok, "used_frame_share_warns");
}

// Images within 5 ms became one frame and a second image of a camera
// replaced the first, with nothing printed.
bool imageSyncStatsCount() {
  basalt::ImageSyncStats stats;
  stats.add(1000, 1000, false);
  stats.add(1000, 1000, false);
  const bool in_step = stats.maxSpreadNs() == 0 && stats.replaced() == 0;
  // Three cameras at 0, +4 and -4 ms of the first are 8 ms apart, not 4.
  stats.add(50000000, 50000000, false);
  stats.add(54000000, 50000000, false);
  stats.add(46000000, 50000000, true);
  const bool ok = in_step && stats.maxSpreadNs() == 8000000 &&
                  stats.maxSpreadNs() > basalt::ImageSyncStats::WARN_SPREAD_NS &&
                  stats.replaced() == 1;
  return check(ok, "image_sync_stats_count");
}

// A real recording with the offset free ended "not converged" although its
// answer had settled. A stall does not move either, and must not count.
bool settledAnswerRule() {
  using basalt::SettledAnswer;
  constexpr int LIMIT = 200;
  // Ten steps need eleven states. 99 ns and 0.99 um a step stay under both
  // limits over ten steps, 100 ns and 1.01 um do not.
  constexpr int FIRST = static_cast<int>(SettledAnswer::STEPS) + 1;
  SettledAnswer still, slow, offset_moves, position_moves, stalled;
  bool ok = settledAt(still, LIMIT, true, 0, 0) == FIRST &&
            settledAt(slow, LIMIT, true, 99, 0.99e-6) == FIRST &&
            settledAt(offset_moves, LIMIT, true, 100, 0) == 0 &&
            settledAt(position_moves, LIMIT, true, 0, 1.01e-6) == 0 &&
            settledAt(stalled, LIMIT, false, 0, 0) == 0;

  // Stalled, but with steps accepted: only the cost still moves, by under and
  // by over the limit of 1e-5 in ten steps. A cost that is no number is not
  // settled.
  SettledAnswer cost_still, cost_falls, cost_nan;
  ok = ok && settledAt(cost_still, LIMIT, true, 0, 0, 0.9e-6) == FIRST &&
       settledAt(cost_falls, LIMIT, true, 0, 0, 1.1e-6) == 0 &&
       settledAt(cost_nan, LIMIT, true, 0, 0, NAN_D) == 0;

  // Rejected steps do not fill the count, and do not clear it.
  SettledAnswer mixed;
  ok = ok && settledAt(mixed, FIRST - 1, true, 0, 0) == 0 &&
       settledAt(mixed, LIMIT, false, 0, 0) == 0 &&
       settledAt(mixed, 1, true, 0, 0) == 1;

  // One large step starts the count again.
  SettledAnswer jump;
  ok = ok && settledAt(jump, FIRST - 1, true, 0, 0) == 0 &&
       settledAt(jump, 1, true, 5000, 0) == 0 &&
       settledAt(jump, LIMIT, true, 0, 0) == FIRST;
  return check(ok, "settled_answer_rule");
}

// Regression for H-G8: 5568 x 4872 stills lost tags with no message.
bool largeImageRule() {
  using basalt::CalibHelper;
  const bool ok = !CalibHelper::imageMayLoseTags(4000, 16) &&
                  CalibHelper::imageMayLoseTags(4001, 16) &&
                  CalibHelper::imageMayLoseTags(16, 4001) &&
                  !CalibHelper::imageMayLoseTags(0, 0) &&
                  !CalibHelper::imageMayLoseTags(4000, 4000) &&
                  CalibHelper::detectDownscale(4000, 3000) == 1 &&
                  CalibHelper::detectDownscale(5568, 4872) == 2 &&
                  CalibHelper::detectDownscale(16, 8000) == 2 &&
                  CalibHelper::detectDownscale(8001, 16) == 3;
  return check(ok, "large_image_rule");
}

/// A run on saved corners is charged no detection, and one short of RAM is
/// given the threads that fit instead of a figure above what is free.
bool memoryFitsTheRun() {
  constexpr uint64_t GB = 1000000000ULL;
  basalt::ImageMemoryEstimate stills;  // the GoPro set at downscale 2
  stills.known = true;
  stills.largest_frame_pixels = 2784ULL * 2436ULL;
  const unsigned most = basalt::detectionThreads();
  const uint64_t each = basalt::runMemoryBytes(stills, 1) - basalt::runMemoryBytes(stills, 0);
  unsigned cached = 9;
  unsigned roomy = 0;
  unsigned tight = 0;
  unsigned none = 0;
  const uint64_t kept = basalt::runMemoryBytes(stills, 0);
  const bool ok =
      basalt::fittedRunMemoryBytes(stills, 1 * GB, true, cached) == kept && cached == 0 &&
      basalt::fittedRunMemoryBytes(stills, 1000 * GB, false, roomy) == basalt::runMemoryBytes(stills, most) &&
      roomy == most &&
      // Some of what is free is kept back: 10 GB free does not hold 10 GB of detection.
      basalt::fittedRunMemoryBytes(stills, 10 * GB, false, tight) <= 10 * GB * 85 / 100 &&
      basalt::fittedRunMemoryBytes(stills, kept + each + each / 2, false, tight) == kept + each &&
      (tight == 1 || most == 1) &&
      // Not even one thread fits: the figure is above what is free, so the run is refused or warned.
      basalt::fittedRunMemoryBytes(stills, kept, false, none) > kept && none == 1 &&
      basalt::detectionThreadsThatFit(1000, 0, 4) == 1 && basalt::detectionThreadsThatFit(0, 0, 4) == 4 &&
      basalt::detectionThreadsThatFit(1000, UINT64_MAX, 4) == 4;
  return check(ok, "memory_fits_the_run");
}

/// The RAM estimate covers the measured peaks and leaves small sets unlocked.
bool runMemoryCoversMeasuredPeaks() {
  constexpr uint64_t OAK_PX = 1280ULL * 800ULL;
  basalt::ImageMemoryEstimate air02;  // stereo_imu_air_02, 3980 bgr8 frames
  air02.known = true;
  air02.stored_bytes = 3980 * OAK_PX;
  air02.largest_frame_pixels = OAK_PX;
  basalt::ImageMemoryEstimate gate;  // small gate bag, 387 bgr8 frames
  gate.known = true;
  gate.stored_bytes = 387 * OAK_PX;
  gate.largest_frame_pixels = OAK_PX;
  basalt::ImageMemoryEstimate gopro_ds2;  // 152 stills, read from disk
  gopro_ds2.known = true;
  gopro_ds2.largest_frame_pixels = 2784ULL * 2436ULL;
  basalt::ImageMemoryEstimate gopro_full;  // the same stills at full size
  gopro_full.known = true;
  gopro_full.largest_frame_pixels = 5568ULL * 4872ULL;
  const bool ok = basalt::runMemoryBytes(air02, 8) >= 5141140ULL * 1024ULL &&
                  basalt::runMemoryBytes(gopro_full, 2) >= 5243340ULL * 1024ULL &&
                  basalt::runMemoryBytes(gopro_full, 4) >= 10297612ULL * 1024ULL &&
                  // Not more than a fifth over what was measured.
                  basalt::runMemoryBytes(gopro_full, 4) < 10297612ULL * 1024ULL * 6 / 5 &&
                  basalt::runMemoryBytes(gate, 8) >= 399536ULL * 1024ULL &&
                  basalt::runMemoryBytes(gate, 8) < 2000000000ULL &&
                  basalt::runMemoryBytes(gopro_ds2, 4) >= 2690000000ULL &&
                  basalt::runMemoryBytes(gopro_ds2, 8) > 2000000000ULL &&
                  basalt::detectionThreads() >= 1;
  return check(ok, "run_memory_covers_measured_peaks");
}

/// Free RAM is checked before the lock; unknown sizes take the lock; huge
/// estimates saturate instead of wrapping to a small number.
bool ramDecisions() {
  constexpr uint64_t GB = 1000000000ULL;
  const uint64_t large = 2 * GB;
  const basalt::RamDecision small = basalt::decideRam(1 * GB, 10 * GB, large, true);
  const basalt::RamDecision big = basalt::decideRam(5 * GB, 10 * GB, large, true);
  const basalt::RamDecision unknown = basalt::decideRam(0, 10 * GB, large, true);
  const basalt::RamDecision refused = basalt::decideRam(12 * GB, 10 * GB, large, true);
  const basalt::RamDecision warned = basalt::decideRam(12 * GB, 10 * GB, large, false);
  const basalt::RamDecision no_meminfo = basalt::decideRam(12 * GB, 0, large, true);
  basalt::ImageMemoryEstimate huge;
  huge.known = true;
  huge.stored_bytes = UINT64_MAX - 5;
  huge.largest_frame_pixels = UINT64_MAX / 3;
  const bool ok =
      !small.lock && !small.refuse && !small.warn && big.lock && !big.refuse &&
      unknown.lock && !unknown.refuse && refused.refuse && !refused.lock &&
      warned.warn && warned.lock && !warned.refuse && no_meminfo.lock &&
      !no_meminfo.refuse && basalt::runMemoryBytes(huge, 8) == UINT64_MAX &&
      basalt::saturatingMul(UINT64_MAX / 2, 3) == UINT64_MAX &&
      basalt::saturatingAdd(UINT64_MAX, 1) == UINT64_MAX &&
      basalt::saturatingMul(0, UINT64_MAX) == 0;
  return check(ok, "ram_decisions");
}

/// True when a second open file can take the flock on path.
bool lockIsFree(const std::string &path) {
  const int fd = open(path.c_str(), O_RDWR);
  if (fd < 0) return false;
  const bool free = flock(fd, LOCK_EX | LOCK_NB) == 0;
  close(fd);
  return free;
}

/// A refused load drops the lock; a kept load holds it until released.
bool largeRunLockIsReleased() {
  const std::string dir = std::filesystem::temp_directory_path().string() +
                          "/basalt_selftest_lock_" + std::to_string(getpid());
  std::filesystem::create_directories(dir);
  std::filesystem::permissions(dir, std::filesystem::perms::owner_all,
                               std::filesystem::perm_options::replace);
  const char *old_runtime = std::getenv("XDG_RUNTIME_DIR");
  const std::string saved_runtime = old_runtime ? old_runtime : "";
  setenv("BASALT_CALIB_LOCK_DIR", dir.c_str(), 1);
  setenv("BASALT_CALIB_LARGE_RUN_BYTES", "1", 1);
  const std::string path = dir + "/basalt_calib.lock";
  bool ok = basalt::largeRunLockPath() == path;
  {
    basalt::LargeRunLockGuard guard;  // refused load: not kept
    // An unknown type gives an unknown size, which takes the lock.
    ok = ok && basalt::reserveMemoryForRun("kitti", "/nonexistent", {}, true);
    ok = ok && !lockIsFree(path);
  }
  ok = ok && lockIsFree(path);
  {
    basalt::LargeRunLockGuard guard;
    ok = ok && basalt::reserveMemoryForRun("kitti", "/nonexistent", {}, true);
    guard.keep();
  }
  ok = ok && !lockIsFree(path);
  basalt::releaseLargeRunLock();
  ok = ok && lockIsFree(path);
  // A lock file other users can write is refused, and nothing is held.
  ok = ok && chmod(path.c_str(), 0644) == 0;
  ok = ok && !basalt::reserveMemoryForRun("kitti", "/nonexistent", {}, true);
  ok = ok && lockIsFree(path);
  unsetenv("BASALT_CALIB_LOCK_DIR");
  unsetenv("BASALT_CALIB_LARGE_RUN_BYTES");
  // Without the override the path never comes from XDG_RUNTIME_DIR.
  setenv("XDG_RUNTIME_DIR", dir.c_str(), 1);
  ok = ok && basalt::largeRunLockPath().rfind(dir, 0) != 0;
  if (old_runtime) {
    setenv("XDG_RUNTIME_DIR", saved_runtime.c_str(), 1);
  } else {
    unsetenv("XDG_RUNTIME_DIR");
  }
  std::filesystem::remove_all(dir);
  return check(ok, "large_run_lock_is_released");
}

/// A folder of this process under the temporary folder, removed at the end.
class TempFolder {
 public:
  explicit TempFolder(const std::string &name)
      : dir_(std::filesystem::temp_directory_path() /
             (name + "_" + std::to_string(::getpid()))) {
    std::filesystem::create_directories(dir_);
  }
  ~TempFolder() {
    std::error_code ec;
    std::filesystem::remove_all(dir_, ec);
  }
  std::string path(const std::string &name) const { return dir_.string() + "/" + name; }

 private:
  std::filesystem::path dir_;
};

std::string readFile(const std::string &path) {
  std::ifstream is(path);
  return std::string((std::istreambuf_iterator<char>(is)), std::istreambuf_iterator<char>());
}

// H-G4j6: a write that fails at any point leaves the older file, a link is
// followed and not replaced, and nothing unfinished stays behind.
bool replacedFilesAreWholeOrOld() {
  namespace fs = std::filesystem;
  const TempFolder dir("calib_guards_files");
  const std::string file = dir.path("a.json");
  const auto put = [](const std::string &text) {
    return [text](std::ofstream &os) { os << text; };
  };
  bool ok = basalt::replaceFile(file, put("old")) && readFile(file) == "old";

  // Stops after part of the content.
  ok = ok && !basalt::replaceFile(file, [](std::ofstream &os) {
    os << "half";
    throw std::runtime_error("stopped");
  });
  // Every write refused, as on a full disk.
  fs::create_symlink("/dev/full", file + ".tmp");
  ok = ok && !basalt::replaceFile(file, put("new"));
  ok = ok && readFile(file) == "old" && !fs::is_symlink(file + ".tmp");
  {
    basalt::PendingFile never_committed(file);
    ok = ok && never_committed.write(put("new")) && fs::exists(file + ".tmp");
  }
  ok = ok && readFile(file) == "old" && !fs::exists(file + ".tmp");

  const std::string link = dir.path("link.json");
  fs::create_symlink(file, link);
  ok = ok && basalt::replaceFile(link, put("new")) && fs::is_symlink(link) &&
       readFile(file) == "new";

  // A link whose file is not there yet, through a second, relative link.
  const std::string late = dir.path("late.json");
  fs::create_symlink("late_target.json", late);
  fs::create_symlink("late.json", dir.path("outer.json"));
  ok = ok && basalt::replaceFile(dir.path("outer.json"), put("made")) &&
       fs::is_symlink(late) && fs::is_symlink(dir.path("outer.json")) &&
       readFile(dir.path("late_target.json")) == "made";
  return check(ok, "replaced_files_are_whole_or_old");
}

/// Save a calibration as a camera run. @return what finish() returned.
bool saveRun(const std::string &folder, const basalt::Calibration<double> &calib,
             const std::string &yaml = "") {
  basalt::RunFolder run(folder, "camera");
  return run.create(1000000000) && basalt::saveCalibFiles(run.path(), calib, yaml) &&
         run.finish({});
}

/// Names in runs/ of a result folder, in order.
std::vector<std::string> runNames(const std::string &folder) {
  std::vector<std::string> names;
  std::error_code ec;
  for (const auto &entry : std::filesystem::directory_iterator(folder + "runs", ec)) {
    names.push_back(entry.path().filename().string());
  }
  std::sort(names.begin(), names.end());
  return names;
}

// H-G4j6: calibration.json and calibration.yaml change together or not at all.
bool calibrationFilesAreSavedTogether() {
  namespace fs = std::filesystem;
  const TempFolder dir("calib_guards_save");
  basalt::PosesOptimization po;
  setPinhole(po);
  bool ok = saveRun(dir.path(""), *po.calib, "first");
  const std::string json = readFile(dir.path("calibration.json"));
  po.calib->intrinsics[0].setFromInit(Eigen::Vector4d(700, 700, 400, 300));
  for (const char *blocked : {"calibration.json.tmp", "calibration.yaml.tmp"}) {
    fs::create_symlink("/dev/full", dir.path(blocked));
    ok = ok && !saveRun(dir.path(""), *po.calib, "second") &&
         readFile(dir.path("calibration.json")) == json &&
         readFile(dir.path("calibration.yaml")) == "first";
  }
  // A refused save leaves no run folder, finished or not.
  ok = ok && runNames(dir.path("")).size() == 1;
  ok = ok && !json.empty() && saveRun(dir.path(""), *po.calib, "second") &&
       readFile(dir.path("calibration.json")) != json &&
       readFile(dir.path("calibration.yaml")) == "second";
  // A save without YAML moves the one of the older save away.
  ok = ok && saveRun(dir.path(""), *po.calib) &&
       !fs::exists(dir.path("calibration.yaml")) &&
       readFile(dir.path("calibration.yaml.old")) == "second";
  // The next one does not replace the first, and a read-only one is kept.
  ok = ok && saveRun(dir.path(""), *po.calib, "third") && saveRun(dir.path(""), *po.calib) &&
       readFile(dir.path("calibration.yaml.old")) == "second" &&
       readFile(dir.path("calibration.yaml.old2")) == "third" &&
       saveRun(dir.path(""), *po.calib, "fourth");
  if (::geteuid() != 0) {   // root may write into a read-only file
    fs::permissions(dir.path("calibration.yaml"), fs::perms::owner_read);
    ok = ok && !saveRun(dir.path(""), *po.calib) &&
         readFile(dir.path("calibration.yaml")) == "fourth";
  }
  return check(ok, "calibration_files_are_saved_together");
}

// H-G7o: run folders never share a name, sort in the order they finished, and
// are only there when complete.
bool runFoldersAreCompleteAndInOrder() {
  namespace fs = std::filesystem;
  const TempFolder dir("calib_guards_runs");
  basalt::PosesOptimization po;
  setPinhole(po);
  constexpr std::time_t NOW = 1000000000;
  const auto save = [&](const std::string &step, std::time_t now) {
    basalt::RunFolder run(dir.path(""), step);
    return run.create(now) && basalt::saveCalibFiles(run.path(), *po.calib) && run.finish({});
  };
  // Twice in one second, then with the clock set back an hour.
  bool ok = save("camera", NOW) && save("imu", NOW) && save("camera", NOW - 3600);
  const std::vector<std::string> names = runNames(dir.path(""));
  ok = ok && names.size() == 3 && names[0].substr(14) == "_camera" &&
       names[1].substr(14) == "_imu" && names[2].substr(14) == "_camera";
  {
    basalt::RunFolder unfinished(dir.path(""), "camera");
    ok = ok && unfinished.create(NOW) && !unfinished.finish({}) && !unfinished.isKept() &&
         unfinished.path().find("_camera.tmp/") != std::string::npos;
  }
  const std::string json = readFile(dir.path("calibration.json"));
  {
    basalt::RunFolder empty(dir.path(""), "camera");   // a file that could not be written in full
    ok = ok && empty.create(NOW);
    std::ofstream(empty.path() + "calibration.json");
    ok = ok && !empty.finish({}) && !empty.isKept();
  }
  {
    // A record that cannot be removed is found before anything changes.
    fs::create_directories(dir.path("record/in_the_way"));
    basalt::RunFolder blocked(dir.path(""), "camera");
    std::ofstream(dir.path("topics.txt")) << "old";
    ok = ok && blocked.create(NOW) && basalt::saveCalibFiles(blocked.path(), *po.calib) &&
         !blocked.finish({"topics.txt", "record"}) && !blocked.isKept() &&
         readFile(dir.path("topics.txt")) == "old";
  }
  ok = ok && runNames(dir.path("")) == names && readFile(dir.path("calibration.json")) == json;

  // What describes the older calibration goes; a link is followed, not removed.
  std::ofstream(dir.path("old_record.txt")) << "old";
  std::ofstream(dir.path("shared.json")) << "old";
  fs::create_symlink("shared.json", dir.path("status.json"));
  basalt::RunFolder run(dir.path(""), "camera");
  ok = ok && run.create(NOW) && basalt::saveCalibFiles(run.path(), *po.calib) &&
       basalt::replaceFile(run.path() + "status.json", [](std::ofstream &os) { os << "new"; }) &&
       run.finish({"old_record.txt", "status.json"}) && run.isKept() &&
       !fs::exists(dir.path("old_record.txt")) && fs::is_symlink(dir.path("status.json")) &&
       readFile(dir.path("shared.json")) == "new" &&
       readFile(run.path() + "calibration.json") == readFile(dir.path("calibration.json"));

  // A kept result is not changed through a link to it.
  fs::remove(dir.path("calibration.json"));
  fs::create_symlink(run.path() + "calibration.json", dir.path("calibration.json"));
  ok = ok && !save("camera", NOW) && !basalt::resultFolderIsWritable(dir.path(""));
  fs::remove(dir.path("calibration.json"));
  fs::create_symlink(run.path() + "calibration.yaml", dir.path("calibration.yaml"));   // not there yet
  ok = ok && !basalt::resultFolderIsWritable(dir.path(""));
  fs::remove(dir.path("calibration.yaml"));
  const std::vector<std::string> kept = runNames(dir.path(""));
  ok = ok && basalt::resultFolderIsWritable(dir.path("")) && runNames(dir.path("")) == kept;

  // A folder left by a killed program holds its number; one at the limit leaves none.
  fs::create_directories(dir.path("runs/20990101000000_camera.tmp"));
  ok = ok && save("imu", NOW) && fs::exists(dir.path("runs/20990101000001_imu"));
  fs::create_directories(dir.path("runs/99999999999999_x"));
  ok = ok && !save("imu", NOW) && !basalt::resultFolderIsWritable(dir.path(""));
  return check(ok, "run_folders_are_complete_and_in_order");
}

// H-G7o: when a copy fails after the folder was kept, finish() says so and the folder stays.
bool keptRunSurvivesAFailedCopy() {
  namespace fs = std::filesystem;
  const TempFolder dir("calib_guards_copy");
  basalt::PosesOptimization po;
  setPinhole(po);
  bool ok = saveRun(dir.path(""), *po.calib, "first");
  for (int i = 1; i < 1000; i++) {   // no name is left to move the older YAML to
    std::ofstream(dir.path("calibration.yaml.old" + (i == 1 ? "" : std::to_string(i)))) << i;
  }
  basalt::RunFolder run(dir.path(""), "camera");
  ok = ok && run.create(1000000000) && basalt::saveCalibFiles(run.path(), *po.calib) &&
       !run.finish({}) && run.isKept() && fs::exists(run.path() + "calibration.json") &&
       run.path().find(".tmp") == std::string::npos &&
       readFile(dir.path("calibration.yaml.old999")) == "999" &&
       readFile(dir.path("calibration.yaml")) == "first";
  return check(ok, "kept_run_survives_a_failed_copy");
}

bool jsonTextIsEscaped() {
  const bool ok = basalt::jsonEscaped("a\"b\\c\x1f\n/") == "a\\\"b\\\\c\\u001f\\u000a/" &&
                  basalt::jsonEscaped("").empty();
  return check(ok, "json_text_is_escaped");
}

// H-G7o: the camera-IMU step starts from the camera run, not from an earlier
// camera-IMU result, and from a file that was put in the result folder by hand.
bool cameraRunIsFound() {
  namespace fs = std::filesystem;
  const TempFolder dir("calib_guards_find");
  const std::string root = dir.path("");
  const auto save = [&root](const std::string &step, const std::string &text,
                            const std::string &from = "") {
    basalt::RunFolder run(root, step);
    const auto put = [](const std::string &content) {
      return [content](std::ofstream &os) { os << content; };
    };
    (void)(run.create(1000000000) && basalt::replaceFile(run.path() + "calibration.json", put(text)) &&
           (from.empty() || basalt::replaceFile(run.path() + basalt::IMU_STATUS_FILE,
                                                put("\"" + from + "calibration.json\""))) &&
           run.finish({}));
    return run.path();
  };
  const auto finds = [&root](const std::string &folder) {
    std::string found;
    return basalt::cameraResultFolder(root, found) && found == folder;
  };
  std::string ignored;

  bool ok = finds(root);   // nothing there
  std::ofstream(root + "calibration.json") << "older version";
  ok = ok && finds(root);
  const std::string first = save("camera", "camera 1");
  const std::string second = save("camera", "camera 2");
  ok = ok && finds(second);
  (void)save("imu", "imu 1", second);
  const std::string imu = save("imu", "imu 2", second);
  ok = ok && finds(second);
  std::ofstream(root + "calibration.json") << "edited by hand";
  ok = ok && finds(root);
  // An older result that was copied back is that run, also as the start of a camera-IMU run.
  std::ofstream(root + "calibration.json") << "camera 1";
  ok = ok && finds(first);
  (void)save("imu", "imu 3", first);
  ok = ok && finds(first);
  // Unfinished and stray folders are no camera run.
  for (const char *name : {"runs/99990101000000_camera.tmp", "runs/not_a_stamp_camera"}) {
    fs::create_directories(root + name);
    std::ofstream(root + name + "/calibration.json") << "stray";
  }
  std::ofstream(root + "calibration.json") << "stray";
  ok = ok && finds(root);
  // Never from a camera-IMU result, also when its camera run was deleted.
  std::ofstream(root + "calibration.json") << "imu 2";
  ok = ok && finds(second);
  fs::remove_all(second);
  ok = ok && fs::exists(imu) && !basalt::cameraResultFolder(root, ignored);
  return check(ok, "camera_run_is_found");
}

bool usableCalibrationRule() {
  basalt::PosesOptimization po;
  setPinhole(po);
  const basalt::Calibration<double> good = *po.calib;
  const auto refused = [&good](const auto &change) {
    basalt::Calibration<double> c = good;
    change(c);
    return !basalt::calibIsUsable(c);
  };
  using Calib = basalt::Calibration<double>;
  const bool ok =
      basalt::calibIsUsable(good) && !basalt::calibIsUsable(Calib()) &&
      refused([](Calib &c) { c.T_i_c.clear(); }) &&
      refused([](Calib &c) {
        c.intrinsics[0].setFromInit(Eigen::Vector4d(NAN_D, 600, 400, 300));
      }) &&
      refused([](Calib &c) {
        c.intrinsics[0].setFromInit(Eigen::Vector4d(600, 0, 400, 300));
      }) &&
      refused([](Calib &c) { c.T_i_c[0].translation().x() = NAN_D; }) &&
      // Set as the JSON reader sets it, which does not normalise.
      refused([](Calib &c) { c.T_i_c[0].so3().data()[3] = 0.5; });
  return check(ok, "usable_calibration_rule");
}

// H-G1n: cached corners and poses for another frame, camera or grid.
bool foreignCacheEntriesAreDropped() {
  using basalt::TimeCamId;
  basalt::CalibCornerData corners;
  corners.corners.emplace_back(1, 1);
  corners.corner_ids.emplace_back(35);
  corners.radii.emplace_back(2);
  basalt::CalibCornerData off_grid = corners;
  off_grid.corner_ids[0] = 36;
  basalt::CalibCornerMap corner_map;
  corner_map.emplace(TimeCamId(100, 0), corners);
  corner_map.emplace(TimeCamId(100, 1), corners);
  corner_map.emplace(TimeCamId(999, 0), corners);
  corner_map.emplace(TimeCamId(200, 0), off_grid);
  bool ok = basalt::dropForeignCorners(corner_map, {100, 200}, 1, 36) == 3 &&
            corner_map.size() == 1 && corner_map.count(TimeCamId(100, 0)) == 1;

  basalt::CalibInitPoseMap poses;
  poses[TimeCamId(100, 0)].num_inliers = 20;
  poses[TimeCamId(100, 1)].num_inliers = 20;
  poses[TimeCamId(999, 0)].num_inliers = 20;
  poses[TimeCamId(200, 0)].T_a_c.translation().x() = NAN_D;
  poses[TimeCamId(300, 0)].T_a_c.so3().data()[3] = 0.5;
  ok = ok && basalt::dropForeignPoses(poses, {100, 200, 300}, 1) == 4 &&
       poses.size() == 1 && poses.count(TimeCamId(100, 0)) == 1;
  return check(ok, "foreign_cache_entries_are_dropped");
}

// H-G1j: rotation about one axis made the 3x3 fit singular.
bool rotationNeedsThreeAxes() {
  const Eigen::Matrix3d truth =
      Sophus::SO3d::exp(Eigen::Vector3d(0.4, -1.1, 0.7)).matrix();
  Eigen::aligned_vector<Eigen::Vector3d> from;
  Eigen::aligned_vector<Eigen::Vector3d> to;
  const auto set = [&](double x, double y, double z) {
    from.clear();
    to.clear();
    for (int i = 0; i < 50; i++) {
      from.emplace_back(x * std::sin(0.3 * i), y * std::sin(0.5 * i + 1),
                        z * std::sin(0.7 * i + 2));
      to.emplace_back(truth * from.back());
    }
  };
  Eigen::Matrix3d R = Eigen::Matrix3d::Zero();
  set(1, 1, 1);
  bool ok = basalt::rotationFromRates(from, to, R) && R.isApprox(truth, 1e-9);
  R.setZero();
  for (const Eigen::Vector3d &axes :
       {Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(1, 1, 0),
        Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 1, 0.001)}) {
    set(axes[0], axes[1], axes[2]);
    ok = ok && !basalt::rotationFromRates(from, to, R);
  }
  // A gyro that recorded nothing, or one axis only.
  set(1, 1, 1);
  for (auto &rate : to) rate.setZero();
  ok = ok && !basalt::rotationFromRates(from, to, R);
  for (size_t i = 0; i < to.size(); i++) to[i].x() = from[i].x();
  ok = ok && !basalt::rotationFromRates(from, to, R);
  set(1, 1, 1);
  to[7].y() = NAN_D;
  ok = ok && !basalt::rotationFromRates(from, to, R);
  from.resize(2);
  to.resize(2);
  ok = ok && !basalt::rotationFromRates(from, to, R) && R.isZero();
  return check(ok, "rotation_needs_three_axes");
}

// H-G4j9, H-G4j10: the IMU rate with one wrong stamp, one sample, equal stamps
// and wrong stamps past the first 101.
bool imuRateSurvivesWrongStamps() {
  const auto stamps = [](int n, int64_t dt_ns) {
    Eigen::aligned_vector<basalt::GyroData> gyro(static_cast<size_t>(n));
    for (int i = 0; i < n; i++) gyro[static_cast<size_t>(i)].timestamp_ns = i * dt_ns;
    return gyro;
  };
  const auto near = [](double a, double b) { return std::abs(a - b) < 1e-9 * b; };
  auto gyro = stamps(300, 5000000);
  bool ok = near(basalt::imuRateHz(gyro), 200) &&
            basalt::imuRateHz(stamps(1, 5000000)) == 0 &&
            basalt::imuRateHz(stamps(50, 0)) == 0 &&
            basalt::imuRateHz(stamps(50, -5000000)) == 0 &&
            near(basalt::imuRateHz(stamps(2, 5000000)), 200);
  // A wrong stamp later in the recording.
  gyro[200].timestamp_ns = 0;
  ok = ok && near(basalt::imuRateHz(gyro), 200);
  gyro[0].timestamp_ns = -100000000000;
  ok = ok && near(basalt::imuRateHz(gyro), 200);
  gyro = stamps(300, 5000000);
  gyro[100].timestamp_ns = 0;
  ok = ok && near(basalt::imuRateHz(gyro), 200);
  // Both ends wrong, the same way and opposite ways.
  for (const int64_t last : {INT64_C(0), INT64_C(900000000000)}) {
    gyro = stamps(300, 5000000);
    gyro[0].timestamp_ns = -100000000000;
    gyro[100].timestamp_ns = last;
    ok = ok && near(basalt::imuRateHz(gyro), 200);
  }
  // An IMU read in bursts of ten or fifty, one burst every 5 ms per sample.
  for (const int burst : {10, 50}) {
    gyro = stamps(600, 0);
    for (int i = 0; i < 600; i++) {
      gyro[static_cast<size_t>(i)].timestamp_ns =
          (i / burst) * (burst * INT64_C(5000000)) + (i % burst) * INT64_C(100000);
    }
    ok = ok && near(basalt::imuRateHz(gyro), 200);
  }
  // Few samples, with the first or the last one wrong.
  for (const size_t wrong : {size_t{0}, size_t{11}}) {
    gyro = stamps(12, 5000000);
    gyro[wrong].timestamp_ns = wrong == 0 ? -100000000000 : 900000000000;
    ok = ok && near(basalt::imuRateHz(gyro), 200);
  }
  return check(ok, "imu_rate_survives_wrong_stamps");
}

// H-G4j9: "NaN < 0" is false, so a step with a NaN cost was accepted.
bool splineRejectsNanCost() {
  basalt::SplineOptimization<5, double> opt(100000000);
  opt.resetCalib(1, {"pinhole"});
  for (int i = 0; i < 20; i++) {
    opt.addPoseMeasurement(i * 50000000, Sophus::SE3d());
    opt.addGyroMeasurement(i * 50000000, Eigen::Vector3d(0.1, i == 7 ? NAN_D : 0, 0));
  }
  opt.init();
  const Eigen::VectorXd bias = opt.getGyroBias().getParam();
  bool ok = true;
  // The message shows the check on the cost stopped it, not the one on the step.
  const std::ostringstream captured;
  std::streambuf *const cerr_buf = std::cerr.rdbuf(captured.rdbuf());
  for (int call = 0; call < 3 && ok; call++) {
    double error = 0;
    double reproj = 0;
    int num_points = 0;
    ok = !opt.optimize(false, true, false, false, false, false, 1.0, 1e-8, error,
                       num_points, reproj, false) &&
         !std::isfinite(error) && !opt.lastStepAccepted() &&
         opt.getGyroBias().getParam() == bias &&
         opt.getT_w_i(500000000).matrix().isIdentity(1e-12);
  }
  std::cerr.rdbuf(cerr_buf);
  ok = ok && captured.str().find("cost is not finite") != std::string::npos;
  return check(ok, "spline_rejects_nan_cost");
}

// With every frame moved off the spline the IMU terms alone converged.
bool splineNeedsACorner() {
  basalt::SplineOptimization<5, double> opt(100000000);
  opt.resetCalib(1, {"pinhole"});
  opt.calib->intrinsics[0].setFromInit(Eigen::Vector4d(600, 600, 400, 300));
  Eigen::aligned_vector<Eigen::Vector4d> grid;
  Eigen::aligned_vector<Eigen::Vector2d> corners;
  std::vector<int> ids;
  for (int i = 0; i < 16; i++) {
    grid.emplace_back(0.1 * (i % 4), 0.1 * (i / 4), 1, 1);
    corners.emplace_back(400 + 60 * (i % 4), 300 + 60 * (i / 4));
    ids.emplace_back(i);
  }
  opt.setAprilgridCorners3d(grid);
  for (int i = 0; i < 20; i++) {
    opt.addPoseMeasurement(i * 50000000, Sophus::SE3d());
    opt.addGyroMeasurement(i * 50000000, Eigen::Vector3d(0.1, 0, 0));
    opt.addAprilgridMeasurement(i * 50000000, 0, corners, ids);
  }
  opt.init();
  const auto step = [&opt](double &error) {
    double reproj = 0;
    int num_points = 0;
    (void)opt.optimize(false, true, true, false, false, false, 1.0, 1e-8, error,
                       num_points, reproj, false);
    return num_points;
  };
  double error = 0;
  const Eigen::VectorXd bias = opt.getGyroBias().getParam();
  opt.calib->cam_time_offset_ns = 100000000000;
  bool ok = step(error) == 0 && std::isnan(error) &&
            opt.getGyroBias().getParam() == bias;
  opt.calib->cam_time_offset_ns = 0;
  ok = ok && step(error) > 0 && std::isfinite(error);
  return check(ok, "spline_needs_a_corner");
}

// The time offset solve once took a step that moved frames off the spline:
// with their corners gone the cost fell, so the step was kept. Here the
// frames' corners ask for a +20 ms offset, and one frame 1 ns before the end
// of the spline has corners 200 px off; any later offset drops that frame
// and lowers the cost. The solve must keep every corner.
bool splineKeepsItsCorners() {
  constexpr int64_t KNOT_DT_NS = 100000000;
  constexpr int64_t TRUE_OFFSET_NS = 20000000;
  constexpr int NUM_GOOD_FRAMES = 8;
  constexpr int NUM_CORNERS = 16;
  constexpr int MAX_CALLS = 10;
  basalt::SplineOptimization<5, double> opt(KNOT_DT_NS);
  opt.resetCalib(1, {"pinhole"});
  opt.calib->intrinsics[0].setFromInit(Eigen::Vector4d(600, 600, 400, 300));
  Eigen::aligned_vector<Eigen::Vector4d> grid;
  for (int i = 0; i < NUM_CORNERS; i++) {
    grid.emplace_back(0.1 * (i % 4), 0.1 * (i / 4), 1, 1);
  }
  opt.setAprilgridCorners3d(grid);
  // The camera moves along x at 1 m/s and does not turn.
  for (int i = 0; i <= 20; i++) {
    const Eigen::Vector3d position(0.05 * i, 0, 0);
    opt.addPoseMeasurement(i * 50000000,
                           Sophus::SE3d(Sophus::SO3d(), position));
    opt.addGyroMeasurement(i * 50000000, Eigen::Vector3d::Zero());
  }
  opt.init();
  std::vector<int> ids;
  for (int i = 0; i < NUM_CORNERS; i++) ids.push_back(i);
  const auto corners_at = [&grid](double camera_x, double shift_px) {
    Eigen::aligned_vector<Eigen::Vector2d> corners;
    for (const Eigen::Vector4d &p : grid) {
      corners.emplace_back(400 + 600 * (p.x() - camera_x) + shift_px,
                           300 + 600 * p.y());
    }
    return corners;
  };
  for (int f = 1; f <= NUM_GOOD_FRAMES; f++) {
    const int64_t t_ns = f * KNOT_DT_NS;
    const double true_x = 1e-9 * static_cast<double>(t_ns + TRUE_OFFSET_NS);
    opt.addAprilgridMeasurement(t_ns, 0, corners_at(true_x, 0), ids);
  }
  const int64_t edge_ns = opt.getSplineMaxTimeNs() - 1;
  opt.addAprilgridMeasurement(
      edge_ns, 0, corners_at(1e-9 * static_cast<double>(edge_ns), 200), ids);

  constexpr int ALL_CORNERS = (NUM_GOOD_FRAMES + 1) * NUM_CORNERS;
  bool ok = true;
  for (int call = 0; call < MAX_CALLS && ok; call++) {
    double error = 0;
    double reproj = 0;
    int num_points = 0;
    (void)opt.optimize(false, true, true, true, false, false, 1.0, 1e-8, error,
                       num_points, reproj, false);
    ok = num_points == ALL_CORNERS && std::isfinite(error);
    if (!ok) {
      std::cout << "  call " << call << ": " << num_points << " of "
                << ALL_CORNERS << " corners, offset "
                << opt.getCamTimeOffsetNs() << " ns" << std::endl;
    }
  }
  return check(ok, "spline_keeps_its_corners");
}

bool recordedPoseRule() {
  const Eigen::Quaterniond unit = Eigen::Quaterniond::Identity();
  const Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  const bool ok =
      basalt::isRecordedPose(unit, origin) &&
      basalt::isRecordedPose(Eigen::Quaterniond(0.5, 0, 0, 0), origin) &&
      !basalt::isRecordedPose(Eigen::Quaterniond(0, 0, 0, 0), origin) &&
      !basalt::isRecordedPose(Eigen::Quaterniond(NAN_D, 0, 0, 1), origin) &&
      !basalt::isRecordedPose(unit, Eigen::Vector3d(0, NAN_D, 0));
  return check(ok, "recorded_pose_rule");
}

// H-G4j10: the knot count at the limit init_opt refuses past.
bool knotCountAtTheLimit() {
  const basalt::SplineOptimization<5, double> opt;
  constexpr int64_t DT_NS = 10000000;
  const int64_t last_ok = (opt.MAX_KNOTS - 5) * DT_NS - 1;
  const bool ok = opt.knotsNeeded() == 0 && opt.knotsNeeded(5, 4) == 0 &&
                  opt.knotsNeeded(7, 7) == 6 &&
                  opt.knotsNeeded(0, last_ok) == opt.MAX_KNOTS &&
                  opt.knotsNeeded(0, last_ok + 1) == opt.MAX_KNOTS + 1 &&
                  // The signed difference of these overflows.
                  opt.knotsNeeded(std::numeric_limits<int64_t>::min(),
                                  std::numeric_limits<int64_t>::max()) >
                      opt.MAX_KNOTS;
  return check(ok, "knot_count_at_the_limit");
}

// H-G7g: run_all puts back every option that changes its result, and says
// so only when one was changed.
bool runAllResetsSolverOptions() {
  using Opts = basalt::CamSolverOptions;
  Opts moved;
  moved.huber_thresh = 1.0;
  moved.stop_thresh = 1e-4;
  moved.opt_intr = false;
  moved.opt_until_convg = true;
  const bool reported = moved.resetForRunAll();
  const Opts fresh;
  bool ok = reported && moved.huber_thresh == Opts::DEFAULT_HUBER_THRESH &&
            moved.stop_thresh == Opts::DEFAULT_STOP_THRESH && moved.opt_intr &&
            !moved.opt_until_convg && fresh.huber_thresh == 4.0 &&
            fresh.stop_thresh == 1e-8 && fresh.opt_intr &&
            !fresh.opt_until_convg;
  // Each option on its own is reported.
  Opts one;
  one.opt_intr = false;
  ok = ok && one.resetForRunAll();
  one.huber_thresh = 2.0;
  ok = ok && one.resetForRunAll();
  one.stop_thresh = 1e-6;
  ok = ok && one.resetForRunAll();
  // Stepping is stopped without a message; defaults give no message.
  one.opt_until_convg = true;
  ok = ok && !one.resetForRunAll() && !one.opt_until_convg;
  const basalt::CamImuSolverOptions imu;
  ok = ok && !imu.opt_intr && !imu.opt_poses && imu.opt_corners &&
       !imu.opt_cam_time_offset && !imu.opt_imu_scale && !imu.opt_mocap &&
       imu.huber_thresh == 4.0 && !imu.opt_until_convg &&
       imu.stop_thresh == 1e-8;
  return check(ok, "run_all_resets_solver_options");
}

// A four-term camera result switches opt_intr off in the camera-IMU step,
// which would otherwise free k3 to k6. Any other result keeps it, with a
// warning.
bool fourTermResultLocksIntrinsics() {
  using basalt::IntrinsicsRule;
  using Cam = basalt::GenericCamera<double>;
  basalt::Calibration<double> calib;
  bool ok = !basalt::hasFourTermIntrinsics(calib);
  Eigen::Matrix<double, 12, 1> four;
  four << 600, 600, 400, 300, -0.2, 0.05, 0.001, -0.001, 0, 0, 0, 0;
  for (int i = 0; i < 2; i++) {
    calib.intrinsics.emplace_back(Cam::fromString("pinhole-radtan8"));
    calib.intrinsics.back().applyInc(four);
    const auto p = calib.intrinsics.back().getParam();
    ok = ok && p[4] == -0.2 && p[8] == 0 && p[11] == 0;
  }
  ok = ok && basalt::hasFourTermIntrinsics(calib);
  Eigen::Matrix<double, 12, 1> k5 = Eigen::Matrix<double, 12, 1>::Zero();
  k5[10] = 1e-9;
  calib.intrinsics[1].applyInc(k5);
  ok = ok && !basalt::hasFourTermIntrinsics(calib);
  basalt::Calibration<double> other;
  other.intrinsics.emplace_back(Cam::fromString("kb4"));
  ok = ok && !basalt::hasFourTermIntrinsics(other);

  basalt::CamImuSolverOptions o;
  ok = ok && o.applyIntrinsicsRule(true) == IntrinsicsRule::OFF && !o.opt_intr;
  o.opt_intr = true;
  ok = ok && o.applyIntrinsicsRule(true) == IntrinsicsRule::LOCKED_OFF &&
       !o.opt_intr;
  o.opt_intr = true;
  ok = ok && o.applyIntrinsicsRule(false) == IntrinsicsRule::ON_WARNING &&
       o.opt_intr;
  return check(ok, "four_term_result_locks_intrinsics");
}

// Every field of two calibrations is equal, bit for bit.
bool sameCalibration(const basalt::Calibration<double> &a,
                     const basalt::Calibration<double> &b) {
  bool ok = a.T_i_c.size() == b.T_i_c.size() &&
            a.intrinsics.size() == b.intrinsics.size() &&
            a.resolution == b.resolution &&
            a.vignette.size() == b.vignette.size();
  for (size_t i = 0; ok && i < a.T_i_c.size(); i++) {
    ok = a.T_i_c[i].matrix() == b.T_i_c[i].matrix();
  }
  for (size_t i = 0; ok && i < a.intrinsics.size(); i++) {
    ok = a.intrinsics[i].getName() == b.intrinsics[i].getName() &&
         a.intrinsics[i].getParam() == b.intrinsics[i].getParam();
    const auto *ra = std::get_if<basalt::PinholeRadtan8Camera<double>>(
        &a.intrinsics[i].variant);
    const auto *rb = std::get_if<basalt::PinholeRadtan8Camera<double>>(
        &b.intrinsics[i].variant);
    ok = ok && (ra == nullptr) == (rb == nullptr) &&
         (ra == nullptr || ra->getRpmax() == rb->getRpmax());
  }
  for (size_t i = 0; ok && i < a.vignette.size(); i++) {
    ok = a.vignette[i].minTimeNs() == b.vignette[i].minTimeNs() &&
         a.vignette[i].getTimeIntervalNs() ==
             b.vignette[i].getTimeIntervalNs() &&
         a.vignette[i].getKnots() == b.vignette[i].getKnots();
  }
  return ok && a.calib_accel_bias.getParam() == b.calib_accel_bias.getParam() &&
         a.calib_gyro_bias.getParam() == b.calib_gyro_bias.getParam() &&
         a.imu_update_rate == b.imu_update_rate &&
         a.accel_noise_std == b.accel_noise_std &&
         a.gyro_noise_std == b.gyro_noise_std &&
         a.accel_bias_std == b.accel_bias_std &&
         a.gyro_bias_std == b.gyro_bias_std &&
         a.cam_time_offset_ns == b.cam_time_offset_ns;
}

// A calibration with two cameras of the given model and every field set.
basalt::Calibration<double> fullCalibration(const std::string &type) {
  using Cam = basalt::GenericCamera<double>;
  basalt::Calibration<double> calib;
  for (int c = 0; c < 2; c++) {
    Cam cam = Cam::fromString(type);
    Eigen::VectorXd inc = Eigen::VectorXd::Zero(cam.getParam().size());
    inc.head<4>() << 600.123456789 + c, 601.5, 400.25, 300.75;
    for (int k = 4; k < inc.size(); k++) inc[k] = 0.1 / (k + c + 1);
    if (type == "ds" || type == "eucm" || type == "ucm") inc[4] = 0.55;
    cam.applyInc(inc);
    if (type == "pinhole-radtan8") {
      Eigen::Matrix<double, 12, 1> p = cam.getParam();
      cam.variant = basalt::PinholeRadtan8Camera<double>(p, 1.25 + c);
    }
    calib.intrinsics.push_back(cam);
    calib.T_i_c.emplace_back(
        Sophus::SO3d::exp(Eigen::Vector3d(0.1, -0.2, 0.3 + c)),
        Eigen::Vector3d(0.05, -0.012345678901, 0.003 * c));
    calib.resolution.emplace_back(1280, 800);
    basalt::RdSpline<1, 4, double> spline(5000000000LL, 0);
    for (int k = 0; k < 6; k++) {
      spline.knotsPushBack(Eigen::Matrix<double, 1, 1>(1.0 - 0.01 * k));
    }
    calib.vignette.push_back(spline);
  }
  calib.calib_accel_bias.setRandom();
  calib.calib_gyro_bias.setRandom();
  calib.imu_update_rate = 200.0;
  calib.accel_noise_std.setConstant(0.0214);
  calib.gyro_noise_std.setConstant(0.00123);
  calib.accel_bias_std.setConstant(0.000321);
  calib.gyro_bias_std.setConstant(0.0000456);
  calib.cam_time_offset_ns = -5000000000123LL;  // beyond int32
  return calib;
}

// calibration.yaml and calibration.json of the same calibration load back as
// the same calibration, for every camera model, with no warning.
bool yamlAndJsonLoadTheSame() {
  bool ok = true;
  for (const std::string type :
       {"pinhole", "pinhole-radtan8", "kb4", "ds", "eucm", "ucm"}) {
    const basalt::Calibration<double> calib = fullCalibration(type);
    std::stringstream json;
    {
      cereal::JSONOutputArchive out(json);
      out(calib);
    }
    basalt::Calibration<double> from_json;
    {
      cereal::JSONInputArchive in(json);
      in(from_json);
    }
    std::vector<std::string> warnings;
    const basalt::Calibration<double> from_yaml = basalt::calibFromYaml(
        YAML::Load(basalt::calibToYaml(calib)), warnings);
    const bool same = sameCalibration(from_json, from_yaml) &&
                      sameCalibration(calib, from_yaml) && warnings.empty();
    if (!same) std::cerr << "  differs for " << type << std::endl;
    ok = ok && same;
  }
  return check(ok, "yaml_and_json_load_the_same");
}

// What the YAML reader accepts, warns about and refuses.
bool yamlReaderLimits() {
  const std::string head = "intrinsics: [{camera_type: ";
  const auto load = [](const std::string &text,
                       std::vector<std::string> &warnings) {
    return basalt::calibFromYaml(YAML::Load(text), warnings);
  };
  const auto refused = [&load](const std::string &text) {
    std::vector<std::string> warnings;
    try {
      load(text, warnings);
    } catch (const std::runtime_error &) {
      return true;
    }
    return false;
  };
  const auto pose = [](const std::string &q) {
    return "T_imu_cam: [{px: 0, py: 0, pz: 0, " + q + "}]\n";
  };
  const std::string pinhole =
      head + "pinhole, intrinsics: {fx: 1, fy: 1, cx: 0, cy: 0}}]\n";
  const std::string unit = "qx: 0, qy: 0, qz: 0, qw: 1";
  // The variant's first model is not taken for an unknown name.
  bool ok = refused(pose(unit) + head +
                    "pinhole-radtan9, intrinsics: {fx: 1}}]\n");
  ok = ok && refused(pose("qx: 0, qy: 0, qz: 0, qw: .nan") + pinhole);
  ok = ok && refused(pose("qx: 0, qy: 0, qz: 0, qw: 0.5") + pinhole);
  // A hand-typed quaternion is normalised, with a warning.
  std::vector<std::string> warnings;
  const auto typed =
      load(pose("qx: 0.7071, qy: 0, qz: 0, qw: 0.7071") + pinhole, warnings);
  ok = ok && std::abs(typed.T_i_c[0].unit_quaternion().norm() - 1.0) < 1e-15;
  // Every optional field missing: loads, one warning each, plus the pose.
  ok = ok && warnings.size() == 10;
  // A radtan8 camera without rpmax computes it, as before rpmax was written.
  warnings.clear();
  const auto old = load(pose(unit) + head +
                            "pinhole-radtan8, intrinsics: {fx: 500, fy: 500, "
                            "cx: 320, cy: 240, k1: 0.1, k2: 0, p1: 0, p2: 0, "
                            "k3: 0, k4: 0, k5: 0, k6: 0}}]\n",
                        warnings);
  Eigen::Matrix<double, 12, 1> p;
  p << 500, 500, 320, 240, 0.1, 0, 0, 0, 0, 0, 0, 0;
  const auto *r = std::get_if<basalt::PinholeRadtan8Camera<double>>(
      &old.intrinsics[0].variant);
  ok = ok && r != nullptr &&
       r->getRpmax() == basalt::PinholeRadtan8Camera<double>(p).getRpmax();
  return check(ok, "yaml_reader_limits");
}

/// How much data an image of the encoding test bag has.
enum class DataLength {
  FULL,   //!< every row padded
  EXACT,  //!< the last row without its padding: the least that is accepted
  SHORT   //!< one byte less than EXACT
};

/// One image of the encoding test bag.
struct BagImage {
  std::string encoding;
  size_t bpp;  //!< bytes per pixel it claims
  DataLength length;
};

/// Grey value the bag reader gives a colour pixel, 16-bit scaled.
uint16_t greyOf(uint8_t r, uint8_t g, uint8_t b) {
  return static_cast<uint16_t>(
      static_cast<int>(0.299f * r + 0.587f * g + 0.114f * b) << 8);
}

/// Expected 16-bit pixel at (x, y) of an image message, as the reader gives it.
uint16_t expectedPixel(const sensor_msgs::msg::Image &m, size_t bpp,
                       uint32_t x, uint32_t y) {
  const uint8_t *p = m.data.data() + size_t(y) * m.step + x * bpp;
  if (bpp == 1) return static_cast<uint16_t>(p[0] << 8);
  if (bpp == 2) {
    uint16_t v = 0;
    std::memcpy(&v, p, 2);
    return v;
  }
  const bool bgr = m.encoding[0] == 'b';
  return greyOf(p[bgr ? 2 : 0], p[1], p[bgr ? 0 : 2]);
}

/// Image message of random bytes with 3 bytes of padding after each row.
sensor_msgs::msg::Image randomImage(const BagImage &spec, std::mt19937 &rng) {
  constexpr uint32_t W = 7;
  constexpr uint32_t H = 5;
  sensor_msgs::msg::Image m;
  m.header.stamp.sec = 1;
  m.header.frame_id = "2500000";  // exposure 2.5 ms
  m.width = W;
  m.height = H;
  m.encoding = spec.encoding;
  m.step = static_cast<uint32_t>(W * spec.bpp + 3);
  const size_t exact = size_t(H - 1) * m.step + W * spec.bpp;
  m.data.resize(spec.length == DataLength::FULL    ? size_t(H) * m.step
                : spec.length == DataLength::EXACT ? exact
                                                   : exact - 1);
  for (uint8_t &v : m.data) v = static_cast<uint8_t>(rng() & 0xFF);
  return m;
}

/// rgb8 colours whose weighted sum lies within 2e-7 of a whole number, so the
/// grey value depends on float rounding, and the grey the reader gives each.
// WHY: random pixels almost never hit such a colour, so a change in how the
// formula is computed would pass unseen; these values pin it.
constexpr int EDGE_COUNT = 10;
constexpr uint8_t EDGE_RGB[EDGE_COUNT][3] = {
    {71, 23, 55},   {112, 40, 88}, {153, 61, 39}, {174, 54, 134},
    {194, 68, 27},  {214, 78, 2},  {29, 15, 66},  {51, 27, 43},
    {132, 64, 26},  {235, 101, 232}};
constexpr uint8_t EDGE_GREY[EDGE_COUNT] = {41, 67, 86, 99, 101,
                                           109, 25, 36, 80, 156};

/// One-row rgb8 image of the EDGE_RGB colours.
sensor_msgs::msg::Image edgeImage() {
  sensor_msgs::msg::Image m;
  m.header.stamp.sec = 1;
  m.width = EDGE_COUNT;
  m.height = 1;
  m.encoding = "rgb8";
  m.step = 3 * EDGE_COUNT;
  for (const auto &rgb : EDGE_RGB) m.data.insert(m.data.end(), rgb, rgb + 3);
  return m;
}

/// Every encoding the bag reader takes gives grey pixels by the luminance
/// formula, mono16 as it is; an unsupported or short image gives no image.
bool bagImagesKeepTheirPixels() {
  const std::vector<BagImage> specs = {
      {"mono8", 1, DataLength::FULL},  {"mono16", 2, DataLength::FULL},
      {"bgr8", 3, DataLength::FULL},   {"rgb8", 3, DataLength::FULL},
      {"bgra8", 4, DataLength::FULL},  {"rgba8", 4, DataLength::FULL},
      {"bgr8", 3, DataLength::EXACT},  {"bgr8", 3, DataLength::SHORT},
      {"yuv422", 2, DataLength::FULL}};
  const std::string dir = (std::filesystem::temp_directory_path() /
                           ("selftest_bag_" + std::to_string(::getpid())))
                              .string();
  std::filesystem::remove_all(dir);
  std::mt19937 rng(7);
  std::vector<sensor_msgs::msg::Image> sent;
  {
    rosbag2_storage::StorageOptions options;
    options.uri = dir;
    options.storage_id = "mcap";
    rosbag2_cpp::Writer writer;
    writer.open(options);
    // Topic names /cam_0 to /cam_9 sort in camera order.
    for (size_t i = 0; i < specs.size(); i++) {
      sent.push_back(randomImage(specs[i], rng));
      writer.write(sent.back(), "/cam_" + std::to_string(i),
                   rclcpp::Time(1, 0));
    }
    writer.write(edgeImage(), "/cam_" + std::to_string(specs.size()),
                 rclcpp::Time(1, 0));
  }
  basalt::Rosbag2IO io;
  io.read(dir);
  const basalt::VioDatasetPtr data = io.get_data();
  bool ok = data && data->get_num_cams() == specs.size() + 1 &&
            data->get_image_timestamps().size() == 1;
  for (int pass = 0; ok && pass < 2; pass++) {  // a second read is the same
    const auto imgs = data->get_image_data(data->get_image_timestamps()[0]);
    for (size_t i = 0; ok && i < specs.size(); i++) {
      const bool usable = specs[i].length != DataLength::SHORT &&
                          specs[i].encoding != "yuv422";
      ok = (imgs[i].img != nullptr) == usable;
      if (!ok || !usable) continue;
      const auto &img = *imgs[i].img;
      ok = img.w == sent[i].width && img.h == sent[i].height &&
           std::abs(imgs[i].exposure - 2.5e-3) < 1e-15;
      for (uint32_t y = 0; ok && y < img.h; y++) {
        for (uint32_t x = 0; ok && x < img.w; x++) {
          ok = img(x, y) == expectedPixel(sent[i], specs[i].bpp, x, y);
        }
      }
      if (!ok) std::cerr << "  differs for camera " << i << std::endl;
    }
    const auto &edge = imgs[specs.size()].img;
    bool edge_ok = edge != nullptr && imgs[specs.size()].exposure == -1;
    for (int k = 0; edge_ok && k < EDGE_COUNT; k++) {
      if ((*edge)(k, 0) != EDGE_GREY[k] << 8) {
        std::cerr << "  edge colour " << k << " gives " << ((*edge)(k, 0) >> 8)
                  << std::endl;
        ok = false;
      }
    }
    ok = ok && edge_ok;
  }
  std::filesystem::remove_all(dir);
  return check(ok, "bag_images_keep_their_pixels");
}

}  // namespace

int main() {
  if (!ransacSurvivesNonFiniteCorners()) return 1;
  if (!solverRejectsNanCost()) return 1;
  if (!stepDecisionRejectsNonFinite()) return 1;
  if (!lmStepRejectsCostRise()) return 1;
  if (!lmStepRejectsLostCorners()) return 1;
  if (!incrementTestRemovesDamping()) return 1;
  if (!stopRuleNamesAreFixed()) return 1;
  if (!fixedExtrinsicsStayFixed()) return 1;
  if (!usedFrameShareWarns()) return 1;
  if (!imageSyncStatsCount()) return 1;
  if (!rejectedCornerLookupIsChecked()) return 1;
  if (!frameOverlayStateCase()) return 1;
  if (!frameOverlayMarks()) return 1;
  if (!angleErrorBins()) return 1;
  if (!motionPlotsThinning()) return 1;
  if (!angleErrorsOfAFrame()) return 1;
  if (!costDropDecision()) return 1;
  if (!fixedIntrinsicsStayFixed()) return 1;
  if (!fourTermSolveFindsFourTerms()) return 1;
  if (!maskZeroesOnlyFixedBlocks()) return 1;
  if (!maskFollowsTheModel()) return 1;
  if (!measurementsCanBeReplaced()) return 1;
  if (!rejectRuleSelectsCorners()) return 1;
  if (!rejectRuleDropsFrames()) return 1;
  if (!rejectPassesStopRule()) return 1;
  if (!exitCodesRankFailureFirst()) return 1;
  if (!splineKnotsFollowPoses()) return 1;
  if (!splineKnotsAcrossPoses()) return 1;
  if (!splineRelativeCostStop()) return 1;
  if (!knotPriorIsZeroForEqualKnots()) return 1;
  if (!knotPriorGradientMatchesCost()) return 1;
  if (!knotPriorHessianMatchesResidualJacobian()) return 1;
  if (!knotTailStaysPhysical()) return 1;
  if (!settledAnswerRule()) return 1;
  if (!largeImageRule()) return 1;
  if (!replacedFilesAreWholeOrOld()) return 1;
  if (!calibrationFilesAreSavedTogether()) return 1;
  if (!runFoldersAreCompleteAndInOrder()) return 1;
  if (!keptRunSurvivesAFailedCopy()) return 1;
  if (!jsonTextIsEscaped()) return 1;
  if (!cameraRunIsFound()) return 1;
  if (!usableCalibrationRule()) return 1;
  if (!foreignCacheEntriesAreDropped()) return 1;
  if (!rotationNeedsThreeAxes()) return 1;
  if (!imuRateSurvivesWrongStamps()) return 1;
  if (!splineRejectsNanCost()) return 1;
  if (!knotCountAtTheLimit()) return 1;
  if (!splineNeedsACorner()) return 1;
  if (!splineKeepsItsCorners()) return 1;
  if (!recordedPoseRule()) return 1;
  if (!runAllResetsSolverOptions()) return 1;
  if (!fourTermResultLocksIntrinsics()) return 1;
  if (!yamlAndJsonLoadTheSame()) return 1;
  if (!yamlReaderLimits()) return 1;
  if (!bagImagesKeepTheirPixels()) return 1;
  if (!runMemoryCoversMeasuredPeaks()) return 1;
  if (!memoryFitsTheRun()) return 1;
  if (!ramDecisions()) return 1;
  if (!largeRunLockIsReleased()) return 1;
  return 0;
}
