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
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include <basalt/calibration/calibration_helper.h>
#include <basalt/optimization/poses_optimize.h>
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

}  // namespace

int main() {
  if (!ransacSurvivesNonFiniteCorners()) return 1;
  if (!solverRejectsNanCost()) return 1;
  if (!stepDecisionRejectsNonFinite()) return 1;
  if (!costDropDecision()) return 1;
  if (!fixedIntrinsicsStayFixed()) return 1;
  if (!maskZeroesOnlyFixedBlocks()) return 1;
  return 0;
}
