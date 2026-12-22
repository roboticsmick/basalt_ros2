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

#include <basalt/calibration/cam_imu_calib.h>
#include <basalt/calibration/calib_yaml_io.h>

#include <basalt/utils/filesystem.h>
#include <basalt/utils/system_utils.h>

#include <algorithm>
#include <cmath>
#include <ctime>
#include <sstream>
#include <system_error>

#include <basalt/serialization/headers_serialization.h>

#include <basalt/optimization/spline_optimize.h>

namespace basalt {

namespace {

/// @brief Check the IMU samples an IMU action reads, and say why not.
/// @param dataset loaded dataset.
/// @param action name of the refused action, for the message.
/// @return the IMU rate in Hz, or 0 after printing an error.
double usableImuRateHz(VioDataset &dataset, const char *action) {
  const auto &accel = dataset.get_accel_data();
  const auto &gyro = dataset.get_gyro_data();
  const double rate = imuRateHz(gyro);
  if (!(rate > 0) || accel.size() != gyro.size()) {
    std::cerr << "ERROR: the dataset needs at least two IMU samples, with "
                 "timestamps that increase, and as many accel as gyro samples ("
              << accel.size() << " accel, " << gyro.size() << " gyro); "
              << action << " not run" << std::endl;
    return 0;
  }
  // WHY: one NaN reading made the whole cost NaN, and the solver took the step
  // and wrote NaN into the calibration.
  size_t bad = 0;
  for (const auto &a : accel) bad += a.data.allFinite() ? 0 : 1;
  for (const auto &g : gyro) bad += g.data.allFinite() ? 0 : 1;
  if (bad > 0) {
    std::cerr << "ERROR: " << bad << " IMU reading(s) are not finite; "
              << action << " not run" << std::endl;
    return 0;
  }
  return rate;
}

/// @brief Times of the first and last IMU sample.
/// @param dataset a dataset usableImuRateHz() accepts.
std::pair<int64_t, int64_t> imuTimeRange(VioDataset &dataset) {
  int64_t first_ns = std::numeric_limits<int64_t>::max();
  int64_t last_ns = std::numeric_limits<int64_t>::min();
  const auto cover = [&first_ns, &last_ns](int64_t t_ns) {
    first_ns = std::min(first_ns, t_ns);
    last_ns = std::max(last_ns, t_ns);
  };
  for (const auto &a : dataset.get_accel_data()) cover(a.timestamp_ns);
  for (const auto &g : dataset.get_gyro_data()) cover(g.timestamp_ns);
  return {first_ns, last_ns};
}

/// @brief Gyro reading nearest in time, the first sample left out.
/// @param gyro at least two samples.
/// @param t_ns time to look up.
/// @param[out] rate the reading, set only on success.
/// @return false when no sample lies within 50 ms.
// WHY: a time outside the recording took the first or last reading, and those
// false pairs turned the motion capture rotation by many degrees.
[[nodiscard]] bool nearestGyro(const Eigen::aligned_vector<GyroData> &gyro,
                               int64_t t_ns, Eigen::Vector3d &rate) {
  constexpr int64_t MAX_DISTANCE_NS = 50000000;
  BASALT_ASSERT(gyro.size() >= 2);
  size_t best = 1;
  for (size_t i = 2; i < gyro.size(); i++) {
    if (std::abs(gyro[i].timestamp_ns - t_ns) <
        std::abs(gyro[best].timestamp_ns - t_ns)) {
      best = i;
    }
  }
  if (std::abs(gyro[best].timestamp_ns - t_ns) > MAX_DISTANCE_NS) return false;
  rate = gyro[best].data;
  return true;
}

}  // namespace

CamImuCalib::CamImuCalib(const std::string &dataset_path,
                         const std::string &dataset_type,
                         const std::string &aprilgrid_path,
                         const std::string &cache_path,
                         const std::string &cache_dataset_name, int skip_images,
                         const std::vector<double> &imu_noise, bool show_gui,
                         bool save_yaml, bool open_window)
    : dataset_path(dataset_path),
      dataset_type(dataset_type),
      april_grid(aprilgrid_path),
      cache_path(ensure_trailing_slash(cache_path)),
      cache_dataset_name(cache_dataset_name),
      skip_images(skip_images),
      show_gui(show_gui),
      window_(show_gui && open_window),
      save_yaml_(save_yaml),
      imu_noise(imu_noise),
      show_frame("ui.show_frame", 0, 0, 1500),
      show_corners("ui.show_corners", true, false, true),
      show_corners_rejected("ui.show_corners_rejected", false, false, true),
      show_init_reproj("ui.show_init_reproj", false, false, true),
      show_opt("ui.show_opt", true, false, true),
      show_ids("ui.show_ids", false, false, true),
      show_accel("ui.show_accel", true, false, true),
      show_gyro("ui.show_gyro", false, false, true),
      show_pos("ui.show_pos", false, false, true),
      show_rot_error("ui.show_rot_error", false, false, true),
      show_mocap("ui.show_mocap", false, false, true),
      show_mocap_rot_error("ui.show_mocap_rot_error", false, false, true),
      show_mocap_rot_vel("ui.show_mocap_rot_vel", false, false, true),
      show_spline("ui.show_spline", true, false, true),
      show_data("ui.show_data", true, false, true) {
  if (window_) {
    attachSolverOptions(solver_opts_, "ui");
    initGui();
  }
}

CamImuCalib::~CamImuCalib() { waitForDetection(); }

void CamImuCalib::initGui() {
  pangolin::CreateWindowAndBind("Main", 1600, 1000);

  img_view_display =
      &pangolin::CreateDisplay()
           .SetBounds(0.5, 1.0, pangolin::Attach::Pix(UI_WIDTH), 1.0)
           .SetLayout(pangolin::LayoutEqual);

  pangolin::View &plot_display = pangolin::CreateDisplay().SetBounds(
      0.0, 0.5, pangolin::Attach::Pix(UI_WIDTH), 1.0);

  pangolin::CreatePanel("ui").SetBounds(0.0, 1.0, 0.0,
                                        pangolin::Attach::Pix(UI_WIDTH));

  plotter = new pangolin::Plotter(&imu_data_log, 0.0, 100.0, -10.0, 10.0, 0.01f,
                                  0.01f);
  plot_display.AddDisplay(*plotter);

  for (const auto &button : buttons()) {
    const ButtonAction action = button.second;
    pangolin::Var<std::function<void(void)>> var(
        "ui." + button.first, [this, action]() { (this->*action)(); });
  }

  setNumCameras(1);
}

const std::vector<std::pair<std::string, CamImuCalib::ButtonAction>> &
CamImuCalib::buttons() {
  static const std::vector<std::pair<std::string, ButtonAction>> table = {
      {"load_dataset", &CamImuCalib::loadDataset},
      {"detect_corners", &CamImuCalib::detectCorners},
      {"init_cam_poses", &CamImuCalib::initCamPoses},
      {"init_cam_imu", &CamImuCalib::initCamImuTransform},
      {"init_opt", &CamImuCalib::initOptimization},
      {"optimize", &CamImuCalib::optimize},
      {"init_mocap", &CamImuCalib::initMocap},
      {"save_calib", &CamImuCalib::saveCalib},
      {"save_mocap_calib", &CamImuCalib::saveMocapCalib},
      {"run_all", &CamImuCalib::runAllButton}};
  return table;
}

const std::vector<std::string> &CamImuCalib::buttonNames() {
  static const std::vector<std::string> names = [] {
    std::vector<std::string> out;
    for (const auto &button : buttons()) out.push_back(button.first);
    return out;
  }();
  return names;
}

int CamImuCalib::pressButton(const std::string &name) {
  if (name == "run_all") return runAll();
  return pressStep(name);
}

int CamImuCalib::pressStep(const std::string &name) {
  const auto &table = buttons();
  const auto it =
      std::find_if(table.begin(), table.end(),
                   [&name](const auto &button) { return button.first == name; });
  if (it == table.end()) {
    std::cerr << "ERROR: unknown button '" << name << "'" << std::endl;
    return 1;
  }
  if (name == "run_all") {
    std::cerr << "ERROR: run_all is not one step" << std::endl;
    return 1;
  }
  if (name != "load_dataset" && !datasetReady()) return 1;
  if (name == "optimize") return optimizeToConvergence();

  action_ok_ = false;
  // DEVIATION P10-9: one call through a member pointer, from a constant table.
  (this->*(it->second))();
  // WHY: detect_corners returns while its thread is still filling the
  // corner map, so the next scripted press would read it half filled.
  waitForDetection();
  if (!action_ok_) {
    std::cerr << "ERROR: " << name << " did not finish" << std::endl;
  }
  return action_ok_ ? 0 : 1;
}

void CamImuCalib::waitForDetection() {
  if (!processing_thread) return;
  processing_thread->join();
  processing_thread.reset();
}

bool CamImuCalib::datasetReady() const {
  if (vio_dataset) return true;
  std::cerr << "ERROR: no dataset loaded. Press load_dataset first."
            << std::endl;
  return false;
}

int CamImuCalib::runAll() {
  // Checked before the load, so a run that cannot be saved reads nothing.
  if (!resultFolderIsWritable(cache_path)) return 1;
  // WHY: a ticked opt_intr turned a four-term camera result into an
  // eight-term one fitted to IMU motion; run_all never frees it.
  if (solver_opts_.opt_intr) {
    std::cerr << "WARNING: run_all switches opt_intr off" << std::endl;
  }
  solver_opts_ = CamImuSolverOptions{};
  int code = pressStep("load_dataset");
  if (code == 0 && !calib_corners.empty()) {
    std::cout << "Corners: from the cache or the camera step, not detected "
                 "again"
              << std::endl;
  } else if (code == 0) {
    code = pressStep("detect_corners");
  }
  for (const char *step : {"init_cam_poses", "init_cam_imu", "init_opt"}) {
    if (code != 0) break;
    if (cancelRequested()) {
      std::cerr << "Cancelled; nothing saved" << std::endl;
      code = 1;
      break;
    }
    code = pressStep(step);
  }
  if (code == 0) code = optimizeToConvergence();
  if (code == 2) {
    std::cerr << "ERROR: run_all: optimize did not converge; nothing saved"
              << std::endl;
  }
  if (code == 0 && cancelRequested()) {
    std::cerr << "Cancelled; nothing saved" << std::endl;
    code = 1;
  }
  if (code == 0) code = pressStep("save_calib");
  std::cout << "run_all finished with exit code " << code
            << " (0 saved, 1 a step failed, 2 not converged)" << std::endl;
  return code;
}

void CamImuCalib::runAllButton() { action_ok_ = runAll() == 0; }

void CamImuCalib::shareCameraStep(VioDatasetPtr dataset,
                                  const CalibCornerMap &corners,
                                  const CalibCornerMap &rejected) {
  BASALT_ASSERT(dataset);
  shared_dataset_ = std::move(dataset);
  shared_corners_ = corners;
  shared_rejected_ = rejected;
}

int CamImuCalib::optimizeToConvergence() {
  // WHY: optimizeWithParam reports "converged" when there is nothing to
  // optimise, which a script would take for a finished calibration.
  if (!calib_opt || !calib_opt->calibInitialized() ||
      !calib_opt->initialized()) {
    std::cerr << "ERROR: optimisation not set up. Press init_opt first."
              << std::endl;
    return 1;
  }
  // Checked here as well as by save_calib: a scripted run that cannot save
  // would lose the solve.
  if (!resultFolderIsWritable(cache_path)) return 1;
  if (!free_time_offset_) return iterateUntilConverged(false);

  // The box of the window is put back as it was once both passes are done.
  const bool ticked = solver_opts_.opt_cam_time_offset;
  solver_opts_.opt_cam_time_offset = false;
  int code = iterateUntilConverged(false);
  if (code == 0) {
    std::cout << "Solving again with the camera time offset free" << std::endl;
    solver_opts_.opt_cam_time_offset = true;
    code = iterateUntilConverged(true);
  }
  solver_opts_.opt_cam_time_offset = ticked;
  return code;
}

int CamImuCalib::iterateUntilConverged(bool stop_when_settled) {
  SettledAnswer settled;
  for (int i = 0; i < MAX_OPT_ITERATIONS; i++) {
    if (cancelRequested()) {
      std::cerr << "Cancelled; nothing saved" << std::endl;
      return 1;
    }
    std::map<std::string, double> stats;
    if (optimizeWithParam(true, &stats)) return 0;
    const auto cost = stats.find("energy_error");
    if (cost == stats.end() || !std::isfinite(cost->second)) return 1;
    // WHY: with the offset free the cost of a real recording kept falling by
    // about 1e-7 of it a step, over the solver's limit of 1e-9, long after
    // the answer had settled, so optimize ended "not converged".
    if (stop_when_settled &&
        settled.add(calib_opt->lastStepAccepted(), cost->second,
                    calib_opt->getCamTimeOffsetNs(), calib_opt->calib->T_i_c)) {
      std::cout << "Optimization settled: over " << SettledAnswer::STEPS
                << " accepted steps the cost fell by under "
                << SettledAnswer::COST_DROP_LIMIT
                << " of it, the time offset moved under "
                << 1e-6 * SettledAnswer::OFFSET_LIMIT_NS
                << " ms and the camera positions under "
                << 1e3 * SettledAnswer::POSITION_LIMIT_M << " mm" << std::endl;
      last_step_.converged = true;
      return 0;
    }
  }
  std::cerr << "WARNING: optimize did not converge in " << MAX_OPT_ITERATIONS
            << " iterations" << std::endl;
  return 2;
}

void CamImuCalib::setNumCameras(size_t n) {
  while (img_view.size() < n && window_) {
    std::shared_ptr<pangolin::ImageView> iv(new pangolin::ImageView);

    size_t idx = img_view.size();
    img_view.push_back(iv);

    img_view_display->AddDisplay(*iv);
    iv->extern_draw_function = std::bind(&CamImuCalib::drawImageOverlay, this,
                                         std::placeholders::_1, idx);
  }
}

size_t CamImuCalib::shownFrame() {
  BASALT_ASSERT(vio_dataset && !vio_dataset->get_image_timestamps().empty());
  const int last =
      static_cast<int>(vio_dataset->get_image_timestamps().size()) - 1;
  const int frame = show_frame;
  // WHY: a slider can be dragged past its range, which read past the last
  // timestamp.
  const int clamped = std::max(0, std::min(frame, last));
  if (clamped != frame) show_frame = clamped;
  return static_cast<size_t>(clamped);
}

void CamImuCalib::renderingLoop() {
  while (!pangolin::ShouldQuit()) {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (vio_dataset.get()) {
      if (show_frame.GuiChanged()) {
        const size_t frame_id = shownFrame();
        int64_t timestamp = vio_dataset->get_image_timestamps()[frame_id];

        const std::vector<ImageData> &img_vec =
            vio_dataset->get_image_data(timestamp);

        for (size_t cam_id = 0; cam_id < vio_dataset->get_num_cams(); cam_id++)
          if (img_vec[cam_id].img.get()) {
            pangolin::GlPixFormat fmt;
            fmt.glformat = GL_LUMINANCE;
            fmt.gltype = GL_UNSIGNED_SHORT;
            fmt.scalable_internal_format = GL_LUMINANCE16;

            img_view[cam_id]->SetImage(
                img_vec[cam_id].img->ptr, img_vec[cam_id].img->w,
                img_vec[cam_id].img->h, img_vec[cam_id].img->pitch, fmt);
          } else {
            img_view[cam_id]->Clear();
          }
        drawPlots();
      }

      if (show_accel.GuiChanged() || show_gyro.GuiChanged() ||
          show_data.GuiChanged() || show_spline.GuiChanged() ||
          show_pos.GuiChanged() || show_rot_error.GuiChanged() ||
          show_mocap.GuiChanged() || show_mocap_rot_error.GuiChanged() ||
          show_mocap_rot_vel.GuiChanged()) {
        drawPlots();
      }
    }

    if (solver_opts_.opt_until_convg) {
      bool converged = optimizeWithParam(true);
      if (converged) solver_opts_.opt_until_convg = false;
    }

    pangolin::FinishFrame();
  }
}

void CamImuCalib::computeProjections() {
  reprojected_corners.clear();

  if (!calib_opt.get() || !vio_dataset.get()) return;

  for (size_t j = 0; j < vio_dataset->get_image_timestamps().size(); ++j) {
    int64_t timestamp_ns = vio_dataset->get_image_timestamps()[j];

    int64_t timestamp_corrected_ns =
        timestamp_ns + calib_opt->getCamTimeOffsetNs();

    if (!calib_opt->initialized() ||
        timestamp_corrected_ns < calib_opt->getSplineMinTimeNs() ||
        timestamp_corrected_ns >= calib_opt->getSplineMaxTimeNs())
      continue;

    for (size_t i = 0; i < calib_opt->calib->intrinsics.size(); i++) {
      TimeCamId tcid(timestamp_ns, i);

      ProjectedCornerData rc;

      Sophus::SE3d T_c_w_ = (calib_opt->getT_w_i(timestamp_corrected_ns) *
                             calib_opt->getCamT_i_c(i))
                                .inverse();

      Eigen::Matrix4d T_c_w = T_c_w_.matrix();

      calib_opt->calib->intrinsics[i].project(
          april_grid.aprilgrid_corner_pos_3d, T_c_w, rc.corners_proj,
          rc.corners_proj_success);

      reprojected_corners.emplace(tcid, rc);
    }
  }
}

void CamImuCalib::detectCorners() {
  if (!datasetReady()) return;
  waitForDetection();

  // WHY: the poses in memory and on disk belong to the corners being
  // replaced, and the stamp must never describe a cache that is half
  // written. Done here, not in the thread, because the GUI thread reads
  // the pose map while detection runs.
  const std::string prefix = cache_path + cache_dataset_name;
  std::error_code ec;
  fs::remove(prefix + "_dataset_stamp.txt", ec);
  if (!ec) fs::remove(prefix + "_init_poses.cereal", ec);
  if (ec) {
    std::cerr << "ERROR: cannot remove the old cache files in " << cache_path
              << ": " << ec.message() << std::endl;
    return;
  }
  calib_init_poses.clear();

  detecting_ = true;
  processing_thread.reset(new std::thread([this, prefix]() {
    detectAndCacheCorners(prefix);
    detecting_ = false;
  }));

  if (!show_gui) waitForDetection();
}

void CamImuCalib::detectAndCacheCorners(const std::string &prefix) {
  std::cout << "Started detecting corners" << std::endl;
  // WHY: an exception that leaves a thread ends the program.
  try {
    CalibHelper::detectCorners(vio_dataset, april_grid, calib_corners,
                               calib_corners_rejected);
    if (cancelRequested()) throw std::runtime_error("cancelled");
  } catch (const std::exception &e) {
    std::cerr << "ERROR: corner detection stopped: " << e.what() << std::endl;
    calib_corners.clear();
    calib_corners_rejected.clear();
    return;
  }
  if (!writeCornerCache(prefix)) return;

  std::cout << "Done detecting corners. Saved them here: " << prefix
            << "_detected_corners.cereal" << std::endl;
  for (const auto &kv : calib_corners) {
    if (!kv.second.corner_ids.empty()) action_ok_ = true;
  }
}

bool CamImuCalib::writeCornerCache(const std::string &prefix) {
  bool written = false;
  try {
    written = replaceFile(prefix + "_detected_corners.cereal",
                          [this](std::ofstream &os) {
                            cereal::BinaryOutputArchive archive(os);
                            archive(calib_corners);
                            archive(calib_corners_rejected);
                          });
  } catch (const std::exception &e) {
    std::cerr << "ERROR: corner cache not written: " << e.what() << std::endl;
    calib_corners.clear();
    calib_corners_rejected.clear();
  }
  // The stamp is written last, so it never describes a cache that is missing.
  if (!written || !replaceFile(prefix + "_dataset_stamp.txt",
                               [this](std::ofstream &os) {
                                 os << datasetStamp();
                               })) {
    std::cerr << "ERROR: cannot write the corner cache or its stamp in "
              << cache_path << std::endl;
    return false;
  }
  return true;
}

void CamImuCalib::initCamPoses() {
  waitForDetection();
  if (calib_corners.empty()) {
    std::cerr << "No corners detected. Press detect_corners to start corner "
                 "detection."
              << std::endl;
    return;
  }

  if (!calib_opt.get() || !calib_opt->calibInitialized()) {
    std::cerr << "No camera intrinsics. Calibrate camera using "
                 "basalt_calibrate first!"
              << std::endl;
    return;
  }

  std::cout << "Started initial camera pose computation " << std::endl;

  CalibHelper::initCamPoses(calib_opt->calib,
                            april_grid.aprilgrid_corner_pos_3d,
                            this->calib_corners, this->calib_init_poses);

  const std::string path =
      cache_path + cache_dataset_name + "_init_poses.cereal";
  // WHY: cereal throws when a write comes up short, which ended the program
  // from a button. The poses in memory are good, but a cache that is asked
  // for and missing is a failed press.
  if (!replaceFile(path, [this](std::ofstream &os) {
        cereal::BinaryOutputArchive archive(os);
        archive(calib_init_poses);
      })) {
    return;
  }
  std::cout << "Done initial camera pose computation. Saved them here: " << path
            << std::endl;
  action_ok_ = !calib_init_poses.empty();
}

void CamImuCalib::initCamImuTransform() {
  if (!calib_opt.get() || !calib_opt->calibInitialized()) {
    std::cerr << "No camera intrinsics. Calibrate camera using "
                 "basalt_calibrate first!"
              << std::endl;
    return;
  }

  if (calib_init_poses.empty()) {
    std::cerr << "Initialize camera poses first!" << std::endl;
    return;
  }
  if (!datasetReady()) return;
  // WHY: with fewer than two gyro samples the nearest-sample search below
  // found none and read get_gyro_data()[-1], before the buffer.
  if (usableImuRateHz(*vio_dataset, "init_cam_imu") <= 0) return;

  Eigen::aligned_vector<Eigen::Vector3d> rot_vel_cam;
  Eigen::aligned_vector<Eigen::Vector3d> rot_vel_imu;

  Sophus::SO3d R_i_c0_init = calib_opt->getCamT_i_c(0).so3();

  for (size_t i = 1; i < vio_dataset->get_image_timestamps().size(); i++) {
    int64_t timestamp0_ns = vio_dataset->get_image_timestamps()[i - 1];
    int64_t timestamp1_ns = vio_dataset->get_image_timestamps()[i];

    TimeCamId tcid0(timestamp0_ns, 0);
    TimeCamId tcid1(timestamp1_ns, 0);

    const auto cp0 = calib_init_poses.find(tcid0);
    const auto cp1 = calib_init_poses.find(tcid1);
    if (cp0 == calib_init_poses.end() || cp1 == calib_init_poses.end()) continue;
    // WHY: a frame whose pose init failed or is weak is still stored, with a
    // low num_inliers and an identity or poor pose. Only presence was
    // checked, so such a pose next to a good one gave a false rotation rate
    // for the gyro alignment.
    if (cp0->second.num_inliers < MIN_CORNERS ||
        cp1->second.num_inliers < MIN_CORNERS) {
      continue;
    }

    // WHY: two frames with one stamp divided by zero below, and the infinite
    // rate reached Sophus, which aborts.
    if (timestamp1_ns <= timestamp0_ns) continue;

    Sophus::SE3d T_a_c0 = cp0->second.T_a_c;
    Sophus::SE3d T_a_c1 = cp1->second.T_a_c;

    double dt = (timestamp1_ns - timestamp0_ns) * 1e-9;

    Eigen::Vector3d rot_vel_c0 =
        R_i_c0_init * (T_a_c0.so3().inverse() * T_a_c1.so3()).log() / dt;

    Eigen::Vector3d gyro_rate;
    if (!nearestGyro(vio_dataset->get_gyro_data(), timestamp0_ns, gyro_rate)) {
      continue;
    }
    rot_vel_cam.push_back(rot_vel_c0);
    rot_vel_imu.push_back(gyro_rate);
  }

  Eigen::Matrix3d R_i_c0;
  if (!rotationFromRates(rot_vel_cam, rot_vel_imu, R_i_c0)) {
    std::cerr << "ERROR: camera-IMU rotation not initialised from "
              << rot_vel_cam.size()
              << " consecutive frame pair(s) with a usable initial pose"
              << std::endl;
    return;
  }

  Sophus::SE3d T_i_c0(R_i_c0, Eigen::Vector3d::Zero());
  solved_ = false;  // the extrinsics below are a new starting point

  std::cout << "T_i_c0\n" << T_i_c0.matrix() << std::endl;

  for (size_t i = 0; i < vio_dataset->get_num_cams(); i++) {
    calib_opt->getCamT_i_c(i) = T_i_c0 * calib_opt->getCamT_i_c(i);
  }

  std::cout << "Done Camera-IMU extrinsics initialization:" << std::endl;
  for (size_t j = 0; j < vio_dataset->get_num_cams(); j++) {
    std::cout << "T_i_c" << j << ":\n"
              << calib_opt->getCamT_i_c(j).matrix() << std::endl;
  }
  action_ok_ = true;
}

std::set<int64_t> CamImuCalib::framesInsideImuTime(int64_t first_imu_ns,
                                                   int64_t last_imu_ns) const {
  const int64_t offset_ns = calib_opt->getCamTimeOffsetNs();
  std::set<int64_t> frames;
  for (const int64_t t_ns : vio_dataset->get_image_timestamps()) {
    const int64_t after_first = t_ns - first_imu_ns - IMU_COVER_MARGIN_NS;
    const int64_t before_last = last_imu_ns - t_ns - IMU_COVER_MARGIN_NS;
    // The pose residuals use the image time without the offset.
    if (after_first >= 0 && before_last >= 0 && offset_ns >= -after_first &&
        offset_ns <= before_last) {
      frames.insert(t_ns);
    }
  }
  return frames;
}

bool CamImuCalib::initialPoses(const std::set<int64_t> &frames,
                               Eigen::aligned_vector<PoseData> &poses,
                               Eigen::Vector3d &g_a_init) const {
  constexpr int64_t MAX_ACCEL_DT_NS = 3000000;
  poses.clear();
  bool g_initialized = false;

  for (const int64_t timestamp_ns : frames) {
    const auto cp_it = calib_init_poses.find(TimeCamId(timestamp_ns, 0));
    // WHY: a failed or weak pose init is stored with a low num_inliers and
    // an identity or poor pose. Only presence was checked, so it entered the
    // spline as a real pose measurement and could set the gravity
    // initialisation.
    if (cp_it == calib_init_poses.end() ||
        cp_it->second.num_inliers < MIN_CORNERS) {
      continue;
    }
    PoseData pose;
    pose.timestamp_ns = timestamp_ns;
    pose.data = cp_it->second.T_a_c * calib_opt->getCamT_i_c(0).inverse();
    poses.push_back(pose);
    if (g_initialized) continue;

    for (const basalt::AccelData &ad : vio_dataset->get_accel_data()) {
      if (std::abs(ad.timestamp_ns - timestamp_ns) < MAX_ACCEL_DT_NS) {
        g_a_init = pose.data.so3() * ad.data;
        g_initialized = true;
        std::cout << "g_a initialized with " << g_a_init.transpose()
                  << std::endl;
        break;
      }
    }
  }
  return g_initialized;
}

void CamImuCalib::initOptimization() {
  waitForDetection();
  if (!calib_opt.get() || !calib_opt->calibInitialized()) {
    std::cerr << "No camera intrinsics. Calibrate camera using "
                 "basalt_calibrate first!"
              << std::endl;
    return;
  }
  if (!datasetReady()) return;

  // WHY: the gyro list was read at every accel index and at samples 0 to 100
  // for the IMU rate, unchecked, so a bag with fewer IMU messages, or none,
  // was read past the end of the list.
  const double imu_rate_hz = usableImuRateHz(*vio_dataset, "init_opt");
  if (imu_rate_hz <= 0) return;

  // WHY: the measurements were replaced before the poses, gravity and the time
  // span were checked. A refused second init_opt left the spline of the first
  // beside the new measurements, and optimize and save_calib went on with
  // the mix. Everything that can fail comes first.
  const auto [first_imu_ns, last_imu_ns] = imuTimeRange(*vio_dataset);
  if (calib_opt->knotsNeeded(first_imu_ns, last_imu_ns) >
      calib_opt->MAX_KNOTS) {
    std::cerr << "ERROR: the IMU timestamps span "
              << 1e-9 * static_cast<double>(last_imu_ns - first_imu_ns)
              << " s, too long for the spline; a message may have a wrong "
                 "timestamp. Optimisation not set up"
              << std::endl;
    return;
  }

  // WHY: the spline also spanned images taken before the first IMU sample,
  // where its knots had no IMU data. Once a negative time offset moved the
  // first image off the spline, the last of those knots was held by one image
  // with a weight near zero. Steps threw that knot far away and were rejected,
  // so optimize stalled until its iteration limit.
  const std::set<int64_t> frames =
      framesInsideImuTime(first_imu_ns, last_imu_ns);
  const size_t num_frames = vio_dataset->get_image_timestamps().size();
  if (frames.empty()) {
    std::cerr << "ERROR: none of the " << num_frames
              << " frames lies inside the time range of the IMU data; "
                 "optimisation not set up"
              << std::endl;
    return;
  }
  std::cout << "Left out " << num_frames - frames.size() << " of " << num_frames
            << " frames: less than " << 1e-6 * IMU_COVER_MARGIN_NS
            << " ms inside the time range of the IMU data" << std::endl;

  Eigen::aligned_vector<PoseData> poses;
  Eigen::Vector3d g_a_init;
  if (!initialPoses(frames, poses, g_a_init)) {
    std::cerr << "ERROR: no frame has a usable initial pose, or gravity could "
                 "not be initialised; optimisation not set up"
              << std::endl;
    return;
  }

  std::set<uint64_t> invalid_timestamps;
  for (const auto &kv : calib_corners) {
    if (kv.second.corner_ids.size() < MIN_CORNERS ||
        frames.count(kv.first.frame_id) == 0)
      invalid_timestamps.insert(kv.first.frame_id);
  }

  solved_ = false;
  calib_opt->setAprilgridCorners3d(april_grid.aprilgrid_corner_pos_3d);

  // Clear previous measurements to avoid doubling on re-initialization
  calib_opt->resetMeasurements();

  for (size_t i = 0; i < vio_dataset->get_accel_data().size(); i++) {
    const basalt::AccelData &ad = vio_dataset->get_accel_data()[i];
    const basalt::GyroData &gd = vio_dataset->get_gyro_data()[i];

    calib_opt->addAccelMeasurement(ad.timestamp_ns, ad.data);
    calib_opt->addGyroMeasurement(gd.timestamp_ns, gd.data);
  }

  for (const auto &kv : calib_corners) {
    if (invalid_timestamps.find(kv.first.frame_id) == invalid_timestamps.end())
      calib_opt->addAprilgridMeasurement(kv.first.frame_id, kv.first.cam_id,
                                         kv.second.corners,
                                         kv.second.corner_ids);
  }

  for (size_t i = 0; i < vio_dataset->get_gt_timestamps().size(); i++) {
    calib_opt->addMocapMeasurement(vio_dataset->get_gt_timestamps()[i],
                                   vio_dataset->get_gt_pose_data()[i]);
  }
  for (const PoseData &pose : poses) {
    calib_opt->addPoseMeasurement(pose.timestamp_ns, pose.data);
  }

  std::cout << "IMU dt: " << 1.0 / imu_rate_hz << " freq: " << imu_rate_hz
            << std::endl;

  calib_opt->calib->imu_update_rate = imu_rate_hz;

  calib_opt->setG(g_a_init);
  calib_opt->init();
  if (window_) computeProjections();
  recomputeDataLog();

  std::cout << "Initialized optimization." << std::endl;
  action_ok_ = true;
}

void CamImuCalib::initMocap() {
  // WHY: before init_opt there is no spline to place the motion capture frame
  // in, and reading its pose tripped an assert.
  if (!calib_opt || !calib_opt->calibInitialized() ||
      !calib_opt->initialized()) {
    std::cerr << "Initalize optimization first!" << std::endl;
    return;
  }
  if (!datasetReady()) return;

  const std::vector<int64_t> &stamps = vio_dataset->get_gt_timestamps();
  const auto &mocap_poses = vio_dataset->get_gt_pose_data();
  if (stamps.empty()) {
    std::cerr << "The dataset contains no Mocap data!" << std::endl;
    return;
  }
  // init_opt refuses a dataset without usable IMU samples.
  BASALT_ASSERT(vio_dataset->get_gyro_data().size() >= 2);

  // WHY: the middle motion capture stamp was used as it was, and one outside
  // the spline, from a clock that differs from the camera's, ended the
  // program. Take the first from the middle on that the spline covers.
  size_t anchor = stamps.size() / 2;
  while (anchor < stamps.size() &&
         (stamps[anchor] < calib_opt->getSplineMinTimeNs() ||
          stamps[anchor] >= calib_opt->getSplineMaxTimeNs())) {
    anchor++;
  }
  if (anchor == stamps.size()) {
    std::cerr << "ERROR: no Mocap pose in the second half of the recording "
                 "lies inside the time range of the IMU data"
              << std::endl;
    return;
  }

  Eigen::aligned_vector<Eigen::Vector3d> rot_vel_mocap;
  Eigen::aligned_vector<Eigen::Vector3d> rot_vel_imu;
  const Sophus::SO3d R_i_mark_init = calib_opt->mocap_calib->T_i_mark.so3();
  for (size_t i = 1; i < stamps.size(); i++) {
    if (stamps[i] <= stamps[i - 1]) continue;
    Eigen::Vector3d gyro_rate;
    if (!nearestGyro(vio_dataset->get_gyro_data(), stamps[i - 1], gyro_rate)) {
      continue;
    }
    const double dt = (stamps[i] - stamps[i - 1]) * 1e-9;
    rot_vel_mocap.push_back(
        R_i_mark_init *
        (mocap_poses[i - 1].so3().inverse() * mocap_poses[i].so3()).log() / dt);
    rot_vel_imu.push_back(gyro_rate);
  }
  Eigen::Matrix3d R_i_mark;
  if (!rotationFromRates(rot_vel_mocap, rot_vel_imu, R_i_mark)) {
    std::cerr << "ERROR: Mocap rotation not initialised" << std::endl;
    return;
  }
  calib_opt->mocap_calib->T_i_mark =
      Sophus::SE3d(R_i_mark, Eigen::Vector3d::Zero()) *
      calib_opt->mocap_calib->T_i_mark;
  std::cout << "Initialized T_i_mark:\n"
            << calib_opt->mocap_calib->T_i_mark.matrix() << std::endl;

  const Sophus::SE3d T_w_moc = calib_opt->getT_w_i(stamps[anchor]) *
                               calib_opt->mocap_calib->T_i_mark *
                               mocap_poses[anchor].inverse();
  std::cout << "Initialized T_w_moc:\n" << T_w_moc.matrix() << std::endl;

  calib_opt->setT_w_moc(T_w_moc);
  calib_opt->mocap_initialized = true;

  recomputeDataLog();
  action_ok_ = true;
}

VioDatasetPtr CamImuCalib::readDataset() const {
  // The refusal has printed its own reason.
  if (!reserveMemoryForRun(dataset_type, dataset_path, cam_topics_,
                           window_ || refuse_low_ram_)) {
    return nullptr;
  }
  basalt::DatasetIoInterfacePtr dataset_io =
      basalt::DatasetIoFactory::getDatasetIo(dataset_type, false, cam_topics_);
  VioDatasetPtr dataset;
  if (dataset_io) {
    dataset_io->read(dataset_path);
    dataset = dataset_io->get_data();
  }
  // WHY: a failed read was dereferenced and ended the program, and a dataset
  // without images made the frame slider and the plots read element 0 of an
  // empty list.
  if (!dataset || dataset->get_image_timestamps().empty()) {
    std::cerr << "ERROR: dataset could not be read or has no images"
              << std::endl;
    return nullptr;
  }
  if (skip_images > 1) {
    std::vector<int64_t> kept;
    for (size_t i = 0; i < dataset->get_image_timestamps().size(); i++) {
      if (i % skip_images == 0) {
        kept.push_back(dataset->get_image_timestamps()[i]);
      }
    }
    dataset->get_image_timestamps() = kept;
  }
  return dataset;
}

std::shared_ptr<SplineOptimization<5, double>> CamImuCalib::loadCalibFor(
    size_t num_cams, const std::string &folder) const {
  std::shared_ptr<SplineOptimization<5, double>> opt(
      new SplineOptimization<5, double>);
  opt->loadCalib(folder);
  // WHY: without calibration.json the noise values were written through a
  // null calibration.
  if (!opt->calibInitialized()) return nullptr;

  // WHY: a bag with more cameras than calibration.json (a stereo bag and a
  // one-camera result, --cam-topics left out) read past T_i_c in the solver.
  if (opt->calib->intrinsics.size() != num_cams ||
      opt->calib->T_i_c.size() != num_cams) {
    std::cerr << "ERROR: dataset has " << num_cams << " camera(s) but "
              << folder << "calibration.json has "
              << opt->calib->intrinsics.size() << " intrinsics and "
              << opt->calib->T_i_c.size()
              << " extrinsics. Use --cam-topics to choose the cameras of a "
                 "bag."
              << std::endl;
    return nullptr;
  }
  // WHY: a hand-edited or merged file with a NaN or a quaternion that is not a
  // unit one was used as it was.
  if (!calibIsUsable(*opt->calib)) {
    std::cerr << "ERROR: " << folder
              << "calibration.json has intrinsics or extrinsics that are not "
                 "finite, a focal length of 0 or less, or a quaternion that is "
                 "not a unit one"
              << std::endl;
    return nullptr;
  }
  // WHY: a result folder from before runs/ holds the camera-IMU result in
  // place of the camera one. Solving again started from that answer and its
  // time offset, and would now keep it under the name of a camera run.
  if (isCameraImuResult(*opt->calib)) {
    std::cerr << "ERROR: " << folder
              << "calibration.json is already a camera-IMU result. To keep "
                 "it, run the camera calibration and then this step in a new "
                 "--result-path."
              << std::endl;
    return nullptr;
  }
  opt->calib->accel_noise_std.setConstant(imu_noise[0]);
  opt->calib->gyro_noise_std.setConstant(imu_noise[1]);
  opt->calib->accel_bias_std.setConstant(imu_noise[2]);
  opt->calib->gyro_bias_std.setConstant(imu_noise[3]);
  return opt;
}

std::string CamImuCalib::datasetStamp() const {
  BASALT_ASSERT(vio_dataset);
  BASALT_ASSERT(!vio_dataset->get_image_timestamps().empty());
  std::error_code ec;
  std::ostringstream os;
  os << "dataset_path=" << fs::weakly_canonical(dataset_path, ec).string()
     << '\n'
     << "dataset_type=" << dataset_type << '\n'
     << "num_cams=" << vio_dataset->get_num_cams() << '\n'
     << "num_frames=" << vio_dataset->get_image_timestamps().size() << '\n'
     << "first_frame_ns=" << vio_dataset->get_image_timestamps().front()
     << '\n'
     << "last_frame_ns=" << vio_dataset->get_image_timestamps().back() << '\n'
     << "skip_images=" << skip_images << '\n'
     << "aprilgrid=" << april_grid.getTagCols() << 'x'
     << april_grid.getTagRows() << ','
     << april_grid.aprilgrid_corner_pos_3d.back()[0] << ','
     << april_grid.aprilgrid_corner_pos_3d.back()[1] << '\n'
     << "cam_topics=";
  for (const std::string &topic : cam_topics_) os << topic << ' ';
  os << '\n';
  return os.str();
}

void CamImuCalib::loadCaches() {
  const std::string prefix = cache_path + cache_dataset_name;
  std::ifstream stamp_file(prefix + "_dataset_stamp.txt");
  std::stringstream stamp;
  stamp << stamp_file.rdbuf();
  // WHY: two topics of one bag have the same camera and frame counts, so
  // the corners of one camera were solved against the intrinsics of
  // another, with no error. A cache is used only with this dataset's stamp.
  if (!stamp_file.good() || stamp.str() != datasetStamp()) {
    std::cout << "No corner or pose cache for this dataset and these camera "
                 "topics in "
              << cache_path << ". Press detect_corners." << std::endl;
    return;
  }
  // WHY: a truncated cache made cereal throw and ended the program.
  try {
    std::ifstream corners(prefix + "_detected_corners.cereal",
                          std::ios::binary);
    if (corners.good()) {
      cereal::BinaryInputArchive archive(corners);
      archive(calib_corners);
      archive(calib_corners_rejected);
      std::cout << "Loaded detected corners from: " << prefix
                << "_detected_corners.cereal" << std::endl;
    }
    std::ifstream poses(prefix + "_init_poses.cereal", std::ios::binary);
    if (poses.good()) {
      cereal::BinaryInputArchive archive(poses);
      archive(calib_init_poses);
      std::cout << "Loaded initial poses from: " << prefix
                << "_init_poses.cereal" << std::endl;
    }
  } catch (const std::exception &e) {
    std::cerr << "ERROR: cache in " << cache_path << " cannot be read ("
              << e.what() << "). Press detect_corners." << std::endl;
    calib_corners.clear();
    calib_corners_rejected.clear();
    calib_init_poses.clear();
  }
  // WHY: an entry for a camera or a corner this run does not have was read
  // past the end of the extrinsics or the grid by the solver.
  const std::vector<int64_t> &stamps = vio_dataset->get_image_timestamps();
  const size_t cams = vio_dataset->get_num_cams();
  const size_t dropped =
      dropForeignCorners(calib_corners, stamps, cams,
                         april_grid.aprilgrid_corner_pos_3d.size()) +
      dropForeignPoses(calib_init_poses, stamps, cams);
  // Rejected corners are only drawn, so their ids are not range checked.
  (void)dropForeignCorners(calib_corners_rejected, stamps, cams, 0);
  if (dropped > 0) {
    std::cerr << "WARNING: ignored " << dropped
              << " cached corner set(s) or pose(s) that do not fit this "
                 "dataset or grid"
              << std::endl;
  }
}

void CamImuCalib::loadDataset() {
  // WHY: a refused load kept the caches and the solver of the load before
  // it, so a later click solved or drew them without a dataset. A second
  // load also replaced the calibration under a solver whose spline still
  // pointed at the old one. The dataset, caches and solver of an earlier
  // load go first; plots and images of it stay on screen until the next
  // successful load.
  // Detection reads the dataset and fills the corner maps on its own thread.
  waitForDetection();
  solved_ = false;
  vio_dataset.reset();
  calib_opt.reset();
  calib_corners.clear();
  calib_corners_rejected.clear();
  calib_init_poses.clear();
  reprojected_corners.clear();

  // WHY: as in CamCalib::loadDataset, the lock of an earlier large load
  // stayed with nothing large in memory. A shared recording keeps it.
  if (!shared_dataset_) releaseLargeRunLock();
  // Releases the one-large-run lock on every refusal below.
  LargeRunLockGuard lock_guard;
  // A shared recording is the camera step's, which keeps the lock.
  if (shared_dataset_) lock_guard.keep();
  const VioDatasetPtr dataset = shared_dataset_ ? shared_dataset_ : readDataset();
  if (!dataset) return;
  if (!cameraResultFolder(cache_path, camera_folder_)) return;
  const std::shared_ptr<SplineOptimization<5, double>> opt =
      loadCalibFor(dataset->get_num_cams(), camera_folder_);
  if (!opt || !calibTopicsMatch(camera_folder_, cam_topics_) ||
      !imageSizesMatch(*dataset, *opt->calib)) {
    return;
  }

  if (!rememberStartFiles()) return;

  vio_dataset = dataset;
  // WHY: an offset as long as the recording moves every frame off the spline,
  // and the IMU terms alone can still converge.
  const std::vector<int64_t> &stamps = dataset->get_image_timestamps();
  const int64_t offset_ns = opt->getCamTimeOffsetNs();
  const int64_t length_ns = stamps.back() - stamps.front();
  if (offset_ns != 0 && (offset_ns <= -length_ns || offset_ns >= length_ns)) {
    std::cerr << "ERROR: " << camera_folder_
              << "calibration.json has a camera time offset of " << offset_ns
              << " ns, longer than the recording (" << length_ns << " ns)"
              << std::endl;
    vio_dataset.reset();
    return;
  }
  calib_opt = opt;
  calib_opt->resetMocapCalib();
  setNumCameras(vio_dataset->get_num_cams());
  loadCaches();
  if (calib_corners.empty() && !shared_corners_.empty()) {
    // Swapped out of the shared copy, so only one copy stays for the solve.
    calib_corners.swap(shared_corners_);
    calib_corners_rejected.swap(shared_rejected_);
    shared_corners_.clear();
    shared_rejected_.clear();
    // WHY: as in detectCorners, poses on disk belong to other corners, and
    // the new stamp would make them pass as this recording's; the old stamp
    // goes first, so a failed write leaves no stamp on these corners.
    std::error_code pose_ec;
    fs::remove(cache_path + cache_dataset_name + "_dataset_stamp.txt", pose_ec);
    if (!pose_ec) {
      fs::remove(cache_path + cache_dataset_name + "_init_poses.cereal", pose_ec);
    }
    calib_init_poses.clear();
    if (pose_ec || !writeCornerCache(cache_path + cache_dataset_name)) {
      calib_corners.clear();
      calib_corners_rejected.clear();
    } else {
      std::cout << "Corners: shared by the camera step" << std::endl;
    }
  }
  lock_guard.keep();

  if (window_) {
    show_frame = 0;

    show_frame.Meta().range[1] = vio_dataset->get_image_timestamps().size() - 1;
    show_frame.Meta().gui_changed = true;

    plotter->ClearSeries();
    recomputeDataLog();
    drawPlots();
  }
  action_ok_ = true;
}

void CamImuCalib::optimize() { optimizeWithParam(true); }

void CamImuCalib::reportIntrinsicsRule(IntrinsicsRule rule) {
  // Said once per change, not on every step of opt_until_converge.
  if (rule == last_intrinsics_rule_) return;
  last_intrinsics_rule_ = rule;
  if (rule == IntrinsicsRule::LOCKED_OFF) {
    std::cerr << "WARNING: opt_intr switched off: the camera calibration has "
                 "four distortion terms, and this step would free k3 to k6"
              << std::endl;
  } else if (rule == IntrinsicsRule::ON_WARNING) {
    std::cerr << "WARNING: opt_intr is on, so this step changes the camera "
                 "intrinsics fitted by the camera step. Leave it off unless "
                 "the camera step could not see the whole image"
              << std::endl;
  }
}

bool CamImuCalib::optimizeWithParam(bool print_info,
                                    std::map<std::string, double> *stats) {
  if (!calib_opt.get() || !calib_opt->calibInitialized()) {
    std::cerr << "Initalize optimization first!" << std::endl;
    return true;
  }
  if (!datasetReady()) return true;
  waitForDetection();
  // WHY: the GUI sliders can be dragged past their range, and a Huber
  // threshold of zero or less gives meaningless weights. The tick is cleared
  // because the render loop would repeat the refusal on every frame.
  if (!(solver_opts_.huber_thresh > 0)) {
    std::cerr << "ERROR: huber_thresh must be above 0, got "
              << solver_opts_.huber_thresh
              << "; step skipped" << std::endl;
    solver_opts_.opt_until_convg = false;
    return false;
  }

  reportIntrinsicsRule(solver_opts_.applyIntrinsicsRule(
      hasFourTermIntrinsics(*calib_opt->calib)));

  bool converged = true;

  // calib_opt->compute_projections();
  double error;
  double reprojection_error;
  int num_points;

  auto start = std::chrono::high_resolution_clock::now();

  const CamImuSolverOptions &o = solver_opts_;
  converged = calib_opt->optimize(o.opt_intr, o.opt_poses, o.opt_corners,
                                  o.opt_cam_time_offset, o.opt_imu_scale,
                                  o.opt_mocap, o.huber_thresh, o.stop_thresh,
                                  error,
                                  num_points, reprojection_error);

  auto finish = std::chrono::high_resolution_clock::now();
  solved_ = std::isfinite(error);
  last_step_ = {converged, num_points,
                num_points > 0 ? reprojection_error / num_points : 0};
  if (!solved_) solver_opts_.opt_until_convg = false;

  if (stats) {
    stats->clear();

    stats->emplace("energy_error", error);
    stats->emplace("num_points", num_points);
    if (num_points > 0) {
      stats->emplace("mean_energy_error", error / num_points);
      stats->emplace("reprojection_error", reprojection_error);
      stats->emplace("mean_reprojection_error",
                     reprojection_error / num_points);
    }
  }

  if (print_info) {
    std::cout << "==================================" << std::endl;

    for (size_t i = 0; i < vio_dataset->get_num_cams(); i++) {
      std::cout << "intrinsics " << i << ": "
                << calib_opt->getIntrinsics(i).transpose() << std::endl;
      std::cout << "T_i_c" << i << ":\n"
                << calib_opt->getCamT_i_c(i).matrix() << std::endl;
    }

    std::cout << "T_w_moc:\n"
              << calib_opt->getT_w_moc().matrix() << std::endl;

    std::cout << "T_mark_i:\n"
              << calib_opt->getT_mark_i().matrix() << std::endl;

    std::cout << "cam_time_offset_ns: " << calib_opt->getCamTimeOffsetNs()
              << std::endl;

    std::cout << "mocap_time_offset_ns: " << calib_opt->getMocapTimeOffsetNs()
              << std::endl;
    {
      Eigen::Vector3d accel_bias;
      Eigen::Matrix3d accel_scale;
      calib_opt->getAccelBias().getBiasAndScale(accel_bias, accel_scale);

      std::cout << "accel_bias: " << accel_bias.transpose()
                << "\naccel_scale:\n"
                << Eigen::Matrix3d::Identity() + accel_scale << std::endl;

      Eigen::Vector3d gyro_bias;
      Eigen::Matrix3d gyro_scale;
      calib_opt->getGyroBias().getBiasAndScale(gyro_bias, gyro_scale);

      std::cout << "gyro_bias: " << gyro_bias.transpose() << "\ngyro_scale:\n"
                << Eigen::Matrix3d::Identity() + gyro_scale << std::endl;
    }

    std::cout << " g " << calib_opt->getG().transpose()
              << " norm: " << calib_opt->getG().norm() << " g_mocap: "
              << (calib_opt->getT_w_moc().inverse().so3() * calib_opt->getG())
                     .transpose()
              << std::endl;

    std::cout << "Current error: " << error << " num_points " << num_points
              << " mean_error " << (num_points > 0 ? error / num_points : 0)
              << " reprojection_error " << reprojection_error
              << " mean reprojection "
              << (num_points > 0 ? reprojection_error / num_points : 0)
              << " opt_time "
              << std::chrono::duration_cast<std::chrono::milliseconds>(
                     finish - start)
                     .count()
              << "ms." << std::endl;

    if (converged) std::cout << "Optimization Converged !!" << std::endl;

    std::cout << "==================================" << std::endl;
  }

  // calib_opt->compute_error(error, num_points);
  // std::cerr << "after opt error: " << error << " num_points " <<
  // num_points << std::endl;

  if (window_) {
    computeProjections();
    recomputeDataLog();
    drawPlots();
  }

  return converged;
}

void CamImuCalib::saveCalib() {
  // WHY: before init_opt this saved the camera result back unchanged and
  // reported success.
  if (!calib_opt || !calib_opt->initialized()) {
    std::cerr << "ERROR: nothing to save. Press init_opt and optimize first."
              << std::endl;
    return;
  }
  // WHY: init_opt alone was enough, so the camera result was replaced by a
  // starting point whose camera-to-IMU translation is zero.
  if (!solved_) {
    std::cerr << "ERROR: nothing to save; optimize has not run since init_opt, "
                 "or it failed"
              << std::endl;
    return;
  }
  if (!calibIsUsable(*calib_opt->calib)) {
    std::cerr << "ERROR: the calibration is not finite; nothing saved"
              << std::endl;
    return;
  }
  if (!keepStartCalibration()) return;
  RunFolder run(cache_path, "imu");
  if (!run.create(std::time(nullptr)) ||
      !saveCalibFiles(run.path(), *calib_opt->calib,
                      save_yaml_ ? calibToYaml(*calib_opt->calib) : "") ||
      !replaceFile(run.path() + IMU_STATUS_FILE, [this](std::ofstream &os) {
        os << runStatusJson();
      })) {
    return;
  }
  // NOTE: run_status.json stays in the result folder; it describes the camera
  // step, which this one does not replace.
  action_ok_ = run.finish({IMU_STATUS_FILE});
}

bool CamImuCalib::rememberStartFiles() {
  start_files_.clear();
  if (camera_folder_ != cache_path) return true;
  for (const char *name : {"calibration.json", CALIB_TOPICS_FILE}) {
    const std::string path = cache_path + name;
    std::error_code ec;
    // An empty topic record counts as none, as in calibTopicsMatch.
    if (!fs::exists(path, ec) || fs::file_size(path, ec) == 0) continue;
    if (!readWholeFile(path, start_files_[name])) {
      std::cerr << "ERROR: cannot read " << path << std::endl;
      return false;
    }
  }
  return true;
}

bool CamImuCalib::keepStartCalibration() {
  if (camera_folder_ != cache_path) return true;
  // WHY: a calibration.json that was edited or copied in by hand was replaced
  // by the first save, and the next load went back to an older camera run
  // without an error.
  RunFolder run(cache_path, "camera");
  if (!run.create(std::time(nullptr))) return false;
  for (const auto &file : start_files_) {
    if (!replaceFile(run.path() + file.first, [&file](std::ofstream &os) {
          os << file.second;
        })) {
      return false;
    }
  }
  if (!run.keep()) return false;
  camera_folder_ = run.path();
  std::cout << "The camera calibration this step started from is kept in "
            << camera_folder_ << std::endl;
  return true;
}

std::string CamImuCalib::runStatusJson() const {
  BASALT_ASSERT(calib_opt && calib_opt->initialized());
  BASALT_ASSERT(!camera_folder_.empty());
  const auto absolute = [](const std::string &path) {
    std::error_code ec;
    return jsonEscaped(fs::weakly_canonical(path, ec).string());
  };
  // JSON has no NaN. std::to_string writes 6 decimals.
  const auto number = [](double value) {
    return std::isfinite(value) ? std::to_string(value) : "null";
  };
  std::ostringstream os;
  os << "{\n  \"converged\": "
     << (last_step_.converged ? "true" : "false")
     << ",\n  \"dataset_path\": \"" << absolute(dataset_path)
     << "\",\n  \"camera_calibration\": \""
     << absolute(camera_folder_ + "calibration.json")
     << "\",\n  \"corners\": " << last_step_.num_points
     << ",\n  \"mean_px\": " << number(last_step_.mean_px)
     << ",\n  \"gravity_m_s2\": " << number(calib_opt->getG().norm())
     << ",\n  \"cam_time_offset_ns\": " << calib_opt->getCamTimeOffsetNs()
     << "\n}\n";
  return os.str();
}

void CamImuCalib::saveMocapCalib() {
  // WHY: before init_mocap this saved two identity poses and reported success.
  if (!datasetReady() || !calib_opt || !calib_opt->mocap_initialized) {
    std::cerr << "ERROR: no Mocap calibration to save. Press init_mocap first."
              << std::endl;
    return;
  }
  if (!calib_opt->saveMocapCalib(cache_path,
                                 vio_dataset->get_mocap_to_imu_offset_ns())) {
    return;
  }
  std::cout << "Saved Mocap calibration in " << cache_path
            << "mocap_calibration.json" << std::endl;
  action_ok_ = true;
}

void CamImuCalib::drawImageOverlay(pangolin::View &v, size_t cam_id) {
  UNUSED(v);

  size_t frame_id = show_frame;

  if (vio_dataset && frame_id < vio_dataset->get_image_timestamps().size()) {
    int64_t timestamp_ns = vio_dataset->get_image_timestamps()[frame_id];
    TimeCamId tcid(timestamp_ns, cam_id);

    // WHY: the detection thread clears and fills the maps read below.
    if (detecting_) {
      pangolin::GlFont::I().Text("Detecting corners").Draw(5, 50);
      return;
    }

    if (show_corners) {
      glLineWidth(1.0);
      glColor3f(1.0, 0.0, 0.0);
      glEnable(GL_BLEND);
      glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

      if (calib_corners.find(tcid) != calib_corners.end()) {
        const CalibCornerData &cr = calib_corners.at(tcid);
        static const CalibCornerData no_corners;
        const auto rej_it = calib_corners_rejected.find(tcid);
        const CalibCornerData &cr_rej =
            rej_it == calib_corners_rejected.end() ? no_corners : rej_it->second;

        for (size_t i = 0; i < cr.corners.size(); i++) {
          // the radius is the threshold used for maximum displacement. The
          // search region is slightly larger.
          const float radius = static_cast<float>(cr.radii[i]);
          const Eigen::Vector2f c = cr.corners[i].cast<float>();
          pangolin::glDrawCirclePerimeter(c[0], c[1], radius);

          if (show_ids)
            pangolin::GlFont::I().Text("%d", cr.corner_ids[i]).Draw(c[0], c[1]);
        }

        pangolin::GlFont::I()
            .Text("Detected %d corners (%d rejected)", cr.corners.size(),
                  cr_rej.corners.size())
            .Draw(5, 50);

        if (show_corners_rejected) {
          glColor3f(1.0, 0.5, 0.0);

          for (size_t i = 0; i < cr_rej.corners.size(); i++) {
            // the radius is the threshold used for maximum displacement. The
            // search region is slightly larger.
            const float radius = static_cast<float>(cr_rej.radii[i]);
            const Eigen::Vector2f c = cr_rej.corners[i].cast<float>();
            pangolin::glDrawCirclePerimeter(c[0], c[1], radius);

            if (show_ids)
              pangolin::GlFont::I()
                  .Text("%d", cr_rej.corner_ids[i])
                  .Draw(c[0], c[1]);
          }
        }

      } else {
        glLineWidth(1.0);

        pangolin::GlFont::I().Text("Corners not processed").Draw(5, 50);
      }
    }

    if (show_init_reproj) {
      glLineWidth(1.0);
      glColor3f(1.0, 1.0, 0.0);
      glEnable(GL_BLEND);
      glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

      if (calib_init_poses.find(tcid) != calib_init_poses.end()) {
        const CalibInitPoseData &cr = calib_init_poses.at(tcid);

        for (size_t i = 0; i < cr.reprojected_corners.size(); i++) {
          Eigen::Vector2d c = cr.reprojected_corners[i];
          pangolin::glDrawCirclePerimeter(c[0], c[1], 3.0);

          if (show_ids) pangolin::GlFont::I().Text("%d", i).Draw(c[0], c[1]);
        }

        pangolin::GlFont::I()
            .Text("Initial pose with %d inliers", cr.num_inliers)
            .Draw(5, 100);

      } else {
        pangolin::GlFont::I().Text("Initial pose not processed").Draw(5, 100);
      }
    }

    if (show_opt) {
      glLineWidth(1.0);
      glColor3f(1.0, 0.0, 1.0);
      glEnable(GL_BLEND);
      glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

      if (reprojected_corners.find(tcid) != reprojected_corners.end()) {
        if (calib_corners.count(tcid) > 0 &&
            calib_corners.at(tcid).corner_ids.size() >= MIN_CORNERS) {
          const auto &rc = reprojected_corners.at(tcid);

          for (size_t i = 0; i < rc.corners_proj.size(); i++) {
            if (!rc.corners_proj_success[i]) continue;

            Eigen::Vector2d c = rc.corners_proj[i];
            pangolin::glDrawCirclePerimeter(c[0], c[1], 3.0);

            if (show_ids) pangolin::GlFont::I().Text("%d", i).Draw(c[0], c[1]);
          }
        } else {
          pangolin::GlFont::I().Text("Too few corners detected.").Draw(5, 150);
        }
      }
    }
  }
}

void CamImuCalib::recomputeDataLog() {
  imu_data_log.Clear();
  pose_data_log.Clear();
  mocap_data_log.Clear();

  if (!vio_dataset || vio_dataset->get_accel_data().empty()) return;

  double min_time = vio_dataset->get_accel_data()[0].timestamp_ns * 1e-9;

  const size_t num_imu = std::min(vio_dataset->get_accel_data().size(),
                                  vio_dataset->get_gyro_data().size());
  for (size_t i = 0; i < num_imu; i++) {
    const basalt::AccelData &ad = vio_dataset->get_accel_data()[i];
    const basalt::GyroData &gd = vio_dataset->get_gyro_data()[i];

    Eigen::Vector3d a_sp(0, 0, 0), g_sp(0, 0, 0);

    if (calib_opt && calib_opt->calibInitialized() &&
        calib_opt->initialized() &&
        ad.timestamp_ns >= calib_opt->getSplineMinTimeNs() &&
        ad.timestamp_ns < calib_opt->getSplineMaxTimeNs()) {
      Sophus::SE3d pose_sp = calib_opt->getT_w_i(ad.timestamp_ns);
      Eigen::Vector3d a_sp_w = calib_opt->getTransAccelWorld(ad.timestamp_ns);

      a_sp = calib_opt->getAccelBias().invertCalibration(
          pose_sp.so3().inverse() * (a_sp_w + calib_opt->getG()));

      g_sp = calib_opt->getGyroBias().invertCalibration(
          calib_opt->getRotVelBody(ad.timestamp_ns));
    }

    std::vector<float> vals;
    double t = ad.timestamp_ns * 1e-9 - min_time;
    vals.push_back(t);

    for (int k = 0; k < 3; k++) vals.push_back(ad.data[k]);
    for (int k = 0; k < 3; k++) vals.push_back(a_sp[k]);
    for (int k = 0; k < 3; k++) vals.push_back(gd.data[k]);
    for (int k = 0; k < 3; k++) vals.push_back(g_sp[k]);

    imu_data_log.Log(vals);
  }

  for (size_t i = 0; i < vio_dataset->get_image_timestamps().size(); i++) {
    int64_t timestamp_ns = vio_dataset->get_image_timestamps()[i];

    TimeCamId tcid(timestamp_ns, 0);
    const auto &it = calib_init_poses.find(tcid);

    double t = timestamp_ns * 1e-9 - min_time;

    Sophus::SE3d pose_sp, pose_meas;
    if (calib_opt && calib_opt->initialized() &&
        timestamp_ns >= calib_opt->getSplineMinTimeNs() &&
        timestamp_ns < calib_opt->getSplineMaxTimeNs())
      pose_sp = calib_opt->getT_w_i(timestamp_ns);

    if (it != calib_init_poses.end() && it->second.num_inliers >= MIN_CORNERS &&
        calib_opt && calib_opt->calibInitialized())
      pose_meas = it->second.T_a_c * calib_opt->getCamT_i_c(0).inverse();

    Eigen::Vector3d p_sp = pose_sp.translation();
    Eigen::Vector3d p_meas = pose_meas.translation();

    double angle =
        pose_sp.unit_quaternion().angularDistance(pose_meas.unit_quaternion()) *
        180 / M_PI;

    pose_data_log.Log(t, p_meas[0], p_meas[1], p_meas[2], p_sp[0], p_sp[1],
                      p_sp[2], angle);
  }

  for (size_t i = 0; i < vio_dataset->get_gt_timestamps().size(); i++) {
    int64_t timestamp_ns = vio_dataset->get_gt_timestamps()[i];

    if (calib_opt && calib_opt->calibInitialized())
      timestamp_ns += calib_opt->getMocapTimeOffsetNs();

    double t = timestamp_ns * 1e-9 - min_time;

    Sophus::SE3d pose_sp, pose_mocap;
    if (calib_opt && calib_opt->calibInitialized()) {
      if (timestamp_ns < calib_opt->getMinTimeNs() ||
          timestamp_ns > calib_opt->getMaxTimeNs())
        continue;

      pose_sp = calib_opt->getT_w_i(timestamp_ns);
      pose_mocap = calib_opt->getT_w_moc() *
                   vio_dataset->get_gt_pose_data()[i] *
                   calib_opt->getT_mark_i();
    }

    Eigen::Vector3d p_sp = pose_sp.translation();
    Eigen::Vector3d p_mocap = pose_mocap.translation();

    double angle = pose_sp.unit_quaternion().angularDistance(
                       pose_mocap.unit_quaternion()) *
                   180 / M_PI;

    Eigen::Vector3d rot_vel(0, 0, 0);
    if (i > 0) {
      double dt = (vio_dataset->get_gt_timestamps()[i] -
                   vio_dataset->get_gt_timestamps()[i - 1]) *
                  1e-9;

      rot_vel = (vio_dataset->get_gt_pose_data()[i - 1].so3().inverse() *
                 vio_dataset->get_gt_pose_data()[i].so3())
                    .log() /
                dt;
    }

    std::vector<double> valsd = {t,          p_mocap[0], p_mocap[1], p_mocap[2],
                                 p_sp[0],    p_sp[1],    p_sp[2],    angle,
                                 rot_vel[0], rot_vel[1], rot_vel[2]};

    std::vector<float> vals(valsd.begin(), valsd.end());

    mocap_data_log.Log(vals);
  }
}

void CamImuCalib::drawPlots() {
  plotter->ClearSeries();
  plotter->ClearMarkers();

  if (show_accel) {
    if (show_data) {
      plotter->AddSeries("$0", "$1", pangolin::DrawingModeDashed,
                         pangolin::Colour::Red(), "a x");
      plotter->AddSeries("$0", "$2", pangolin::DrawingModeDashed,
                         pangolin::Colour::Green(), "a y");
      plotter->AddSeries("$0", "$3", pangolin::DrawingModeDashed,
                         pangolin::Colour::Blue(), "a z");
    }

    if (show_spline) {
      plotter->AddSeries("$0", "$4", pangolin::DrawingModeLine,
                         pangolin::Colour::Red(), "a x Spline");
      plotter->AddSeries("$0", "$5", pangolin::DrawingModeLine,
                         pangolin::Colour::Green(), "a y Spline");
      plotter->AddSeries("$0", "$6", pangolin::DrawingModeLine,
                         pangolin::Colour::Blue(), "a z Spline");
    }
  }

  if (show_gyro) {
    if (show_data) {
      plotter->AddSeries("$0", "$7", pangolin::DrawingModeDashed,
                         pangolin::Colour::Red(), "g x");
      plotter->AddSeries("$0", "$8", pangolin::DrawingModeDashed,
                         pangolin::Colour::Green(), "g y");
      plotter->AddSeries("$0", "$9", pangolin::DrawingModeDashed,
                         pangolin::Colour::Blue(), "g z");
    }

    if (show_spline) {
      plotter->AddSeries("$0", "$10", pangolin::DrawingModeLine,
                         pangolin::Colour::Red(), "g x Spline");
      plotter->AddSeries("$0", "$11", pangolin::DrawingModeLine,
                         pangolin::Colour::Green(), "g y Spline");
      plotter->AddSeries("$0", "$12", pangolin::DrawingModeLine,
                         pangolin::Colour::Blue(), "g z Spline");
    }
  }

  if (show_pos) {
    if (show_data) {
      plotter->AddSeries("$0", "$1", pangolin::DrawingModeDashed,
                         pangolin::Colour::Red(), "p x", &pose_data_log);
      plotter->AddSeries("$0", "$2", pangolin::DrawingModeDashed,
                         pangolin::Colour::Green(), "p y", &pose_data_log);
      plotter->AddSeries("$0", "$3", pangolin::DrawingModeDashed,
                         pangolin::Colour::Blue(), "p z", &pose_data_log);
    }

    if (show_spline) {
      plotter->AddSeries("$0", "$4", pangolin::DrawingModeLine,
                         pangolin::Colour::Red(), "p x Spline", &pose_data_log);
      plotter->AddSeries("$0", "$5", pangolin::DrawingModeLine,
                         pangolin::Colour::Green(), "p y Spline",
                         &pose_data_log);
      plotter->AddSeries("$0", "$6", pangolin::DrawingModeLine,
                         pangolin::Colour::Blue(), "p z Spline",
                         &pose_data_log);
    }
  }

  if (show_rot_error) {
    plotter->AddSeries("$0", "$7", pangolin::DrawingModeLine,
                       pangolin::Colour::White(), "rot error", &pose_data_log);
  }

  if (show_mocap) {
    if (show_data) {
      plotter->AddSeries("$0", "$1", pangolin::DrawingModeDashed,
                         pangolin::Colour::Red(), "p x", &mocap_data_log);
      plotter->AddSeries("$0", "$2", pangolin::DrawingModeDashed,
                         pangolin::Colour::Green(), "p y", &mocap_data_log);
      plotter->AddSeries("$0", "$3", pangolin::DrawingModeDashed,
                         pangolin::Colour::Blue(), "p z", &mocap_data_log);
    }

    if (show_spline) {
      plotter->AddSeries("$0", "$4", pangolin::DrawingModeLine,
                         pangolin::Colour::Red(), "p x Spline",
                         &mocap_data_log);
      plotter->AddSeries("$0", "$5", pangolin::DrawingModeLine,
                         pangolin::Colour::Green(), "p y Spline",
                         &mocap_data_log);
      plotter->AddSeries("$0", "$6", pangolin::DrawingModeLine,
                         pangolin::Colour::Blue(), "p z Spline",
                         &mocap_data_log);
    }
  }

  if (show_mocap_rot_error) {
    plotter->AddSeries("$0", "$7", pangolin::DrawingModeLine,
                       pangolin::Colour::White(), "rot error", &mocap_data_log);
  }

  if (show_mocap_rot_vel) {
    plotter->AddSeries("$0", "$8", pangolin::DrawingModeLine,
                       pangolin::Colour(1, 1, 0), "rot vel x", &mocap_data_log);
    plotter->AddSeries("$0", "$9", pangolin::DrawingModeLine,
                       pangolin::Colour(1, 0, 1), "rot vel y", &mocap_data_log);
    plotter->AddSeries("$0", "$10", pangolin::DrawingModeLine,
                       pangolin::Colour(0, 1, 1), "rot vel z", &mocap_data_log);
  }

  const size_t frame_id = shownFrame();
  double min_time = vio_dataset->get_accel_data().empty()
                        ? vio_dataset->get_image_timestamps()[0] * 1e-9
                        : vio_dataset->get_accel_data()[0].timestamp_ns * 1e-9;

  int64_t timestamp = vio_dataset->get_image_timestamps()[frame_id];
  if (calib_opt && calib_opt->calibInitialized())
    timestamp += calib_opt->getCamTimeOffsetNs();

  double t = timestamp * 1e-9 - min_time;
  plotter->AddMarker(pangolin::Marker::Vertical, t, pangolin::Marker::Equal,
                     pangolin::Colour::White());
}

bool CamImuCalib::hasCorners() const { return !calib_corners.empty(); }

}  // namespace basalt
