/**
 * @file calib_guards_selftest.cpp
 * @brief Self-test for calibration guards that the basalt_calibrate binary
 * cannot be driven into from image data: non-finite corners reaching the pose
 * initialisation and the camera solver.
 *
 * Prints one "PASS <name>" line per case and exits 0, or exits 1 on the first
 * failure. Run by scripts/test_mono_euroc_calibrate.py.
 */

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <unistd.h>

#include <basalt/calibration/calibration_helper.h>
#include <basalt/optimization/poses_optimize.h>
#include <basalt/optimization/spline_optimize.h>
#include <basalt/serialization/headers_serialization.h>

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
  using PO = basalt::PosesOptimization;
  const double inf = std::numeric_limits<double>::infinity();
  const bool ok = PO::stepAccepted(0.5, 10.0) && PO::stepAccepted(0.0, 10.0) &&
                  !PO::stepAccepted(-0.1, 10.0) &&
                  !PO::stepAccepted(NAN_D, 10.0) &&
                  !PO::stepAccepted(0.5, NAN_D) && !PO::stepAccepted(0.5, inf);
  return check(ok, "step_decision_rejects_non_finite");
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
  po.saveCalib(folder);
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
    // stay well above rounding noise; at 0.002 the second small step was
    // decided by the sign of rounding noise and 1 run in 30 never stopped.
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
  while (!converged && calls < MAX_CALLS) {
    converged = opt.optimize(false, true, false, false, false, false, 1.0, 0.0,
                             error, num_points, reproj, false);
    calls++;
  }
  // The first call must do work: an uninitialised spline also returns true.
  // Two small accepted steps are needed, so it cannot stop before call 3.
  const bool ok = converged && calls >= 3 && error > 0;
  if (!ok) {
    std::cout << "  converged " << converged << " after " << calls
              << " calls, error " << error << std::endl;
  }
  return check(ok, "spline_relative_cost_stop");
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

}  // namespace

int main() {
  if (!ransacSurvivesNonFiniteCorners()) return 1;
  if (!solverRejectsNanCost()) return 1;
  if (!stepDecisionRejectsNonFinite()) return 1;
  if (!costDropDecision()) return 1;
  if (!fixedIntrinsicsStayFixed()) return 1;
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
  if (!largeImageRule()) return 1;
  return 0;
}
