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
#include <sstream>
#include <system_error>

#include <basalt/serialization/headers_serialization.h>

#include <basalt/optimization/spline_optimize.h>

namespace basalt {

namespace {

/// Gyro sample gaps averaged for the IMU rate.
constexpr size_t IMU_RATE_SAMPLES = 100;

/// @brief Mean IMU rate in Hz over the first gyro sample gaps.
/// @param gyro gyro samples in time order.
/// @return the rate, or 0 with fewer than two samples or when sample 100,
/// or the last if there are fewer, is not later than the first.
double imuRateHz(const Eigen::aligned_vector<GyroData> &gyro) {
  if (gyro.size() < 2) return 0;
  const size_t gaps = std::min(IMU_RATE_SAMPLES, gyro.size() - 1);
  const double dt =
      1e-9 * static_cast<double>(gyro[gaps].timestamp_ns -
                                 gyro.front().timestamp_ns) /
      static_cast<double>(gaps);
  return (dt > 0 && std::isfinite(dt)) ? 1.0 / dt : 0;
}

/// @brief Check the IMU samples an IMU action reads, and say why not.
/// @param dataset loaded dataset.
/// @param action name of the refused action, for the message.
/// @return the IMU rate in Hz, or 0 after printing an error.
double usableImuRateHz(VioDataset &dataset, const char *action) {
  const double rate = imuRateHz(dataset.get_gyro_data());
  const size_t accel = dataset.get_accel_data().size();
  const size_t gyro = dataset.get_gyro_data().size();
  if (rate > 0 && accel == gyro) return rate;
  std::cerr << "ERROR: the dataset needs at least two IMU samples, sample "
               "100 (or the last) later than the first, and as many accel "
               "as gyro samples ("
            << accel << " accel, " << gyro << " gyro); " << action
            << " not run" << std::endl;
  return 0;
}

}  // namespace

CamImuCalib::CamImuCalib(const std::string &dataset_path,
                         const std::string &dataset_type,
                         const std::string &aprilgrid_path,
                         const std::string &cache_path,
                         const std::string &cache_dataset_name, int skip_images,
                         const std::vector<double> &imu_noise, bool show_gui,
                         bool save_yaml)
    : dataset_path(dataset_path),
      dataset_type(dataset_type),
      april_grid(aprilgrid_path),
      cache_path(ensure_trailing_slash(cache_path)),
      cache_dataset_name(cache_dataset_name),
      skip_images(skip_images),
      show_gui(show_gui),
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
      show_data("ui.show_data", true, false, true),
      opt_intr("ui.opt_intr", false, false, true),
      opt_poses("ui.opt_poses", false, false, true),
      opt_corners("ui.opt_corners", true, false, true),
      opt_cam_time_offset("ui.opt_cam_time_offset", false, false, true),
      opt_imu_scale("ui.opt_imu_scale", false, false, true),
      opt_mocap("ui.opt_mocap", false, false, true),
      huber_thresh("ui.huber_thresh", 4.0, 0.1, 10.0),
      opt_until_convg("ui.opt_until_converge", false, false, true),
      stop_thresh("ui.stop_thresh", 1e-8, 1e-10, 0.01, true) {
  if (show_gui) initGui();
}

CamImuCalib::~CamImuCalib() {
  if (processing_thread) {
    processing_thread->join();
  }
}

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

  pangolin::Var<std::function<void(void)>> load_dataset(
      "ui.load_dataset", std::bind(&CamImuCalib::loadDataset, this));

  pangolin::Var<std::function<void(void)>> detect_corners(
      "ui.detect_corners", std::bind(&CamImuCalib::detectCorners, this));

  pangolin::Var<std::function<void(void)>> init_cam_poses(
      "ui.init_cam_poses", std::bind(&CamImuCalib::initCamPoses, this));

  pangolin::Var<std::function<void(void)>> init_cam_imu(
      "ui.init_cam_imu", std::bind(&CamImuCalib::initCamImuTransform, this));

  pangolin::Var<std::function<void(void)>> init_opt(
      "ui.init_opt", std::bind(&CamImuCalib::initOptimization, this));

  pangolin::Var<std::function<void(void)>> optimize(
      "ui.optimize", std::bind(&CamImuCalib::optimize, this));

  pangolin::Var<std::function<void(void)>> init_mocap(
      "ui.init_mocap", std::bind(&CamImuCalib::initMocap, this));

  pangolin::Var<std::function<void(void)>> save_calib(
      "ui.save_calib", std::bind(&CamImuCalib::saveCalib, this));

  pangolin::Var<std::function<void(void)>> save_mocap_calib(
      "ui.save_mocap_calib", std::bind(&CamImuCalib::saveMocapCalib, this));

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
      {"optimize", nullptr},
      {"init_mocap", &CamImuCalib::initMocap},
      {"save_calib", &CamImuCalib::saveCalib},
      {"save_mocap_calib", &CamImuCalib::saveMocapCalib}};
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
  const auto &table = buttons();
  const auto it =
      std::find_if(table.begin(), table.end(),
                   [&name](const auto &button) { return button.first == name; });
  if (it == table.end()) {
    std::cerr << "ERROR: unknown button '" << name << "'" << std::endl;
    return 1;
  }
  if (name != "load_dataset" && !datasetReady()) return 1;
  if (it->second == nullptr) return optimizeToConvergence();

  action_ok_ = false;
  (this->*(it->second))();
  // WHY: detect_corners returns while its thread is still filling the
  // corner map, so the next scripted press would read it half filled.
  if (processing_thread) {
    processing_thread->join();
    processing_thread.reset();
  }
  if (!action_ok_) {
    std::cerr << "ERROR: " << name << " did not finish" << std::endl;
  }
  return action_ok_ ? 0 : 1;
}

bool CamImuCalib::datasetReady() const {
  if (vio_dataset) return true;
  std::cerr << "ERROR: no dataset loaded. Press load_dataset first."
            << std::endl;
  return false;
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
  for (int i = 0; i < MAX_OPT_ITERATIONS; i++) {
    if (optimizeWithParam(true)) return 0;
  }
  std::cerr << "WARNING: optimize did not converge in " << MAX_OPT_ITERATIONS
            << " iterations" << std::endl;
  return 2;
}

void CamImuCalib::setNumCameras(size_t n) {
  while (img_view.size() < n && show_gui) {
    std::shared_ptr<pangolin::ImageView> iv(new pangolin::ImageView);

    size_t idx = img_view.size();
    img_view.push_back(iv);

    img_view_display->AddDisplay(*iv);
    iv->extern_draw_function = std::bind(&CamImuCalib::drawImageOverlay, this,
                                         std::placeholders::_1, idx);
  }
}

void CamImuCalib::renderingLoop() {
  while (!pangolin::ShouldQuit()) {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (vio_dataset.get()) {
      if (show_frame.GuiChanged()) {
        size_t frame_id = static_cast<size_t>(show_frame);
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

    if (opt_until_convg) {
      bool converged = optimizeWithParam(true);
      if (converged) opt_until_convg = false;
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
  if (processing_thread) {
    processing_thread->join();
    processing_thread.reset();
  }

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

  processing_thread.reset(new std::thread([this, prefix]() {
    std::cout << "Started detecting corners" << std::endl;

    CalibHelper::detectCorners(this->vio_dataset, this->april_grid,
                               this->calib_corners,
                               this->calib_corners_rejected);

    const std::string path = prefix + "_detected_corners.cereal";
    bool written = false;
    // WHY: cereal throws when a write comes up short, and an exception
    // that leaves a thread ends the program.
    try {
      std::ofstream os(path, std::ios::binary);
      if (os.good()) {
        cereal::BinaryOutputArchive archive(os);
        archive(this->calib_corners);
        archive(this->calib_corners_rejected);
      }
      os.close();
      written = !os.fail();
    } catch (const std::exception &) {
      written = false;
    }
    if (written) {
      std::ofstream stamp(prefix + "_dataset_stamp.txt");
      stamp << datasetStamp();
      stamp.close();
      written = !stamp.fail();
    }
    if (!written) {
      std::cerr << "ERROR: cannot write the corner cache or its stamp in "
                << cache_path << std::endl;
      return;
    }

    std::cout << "Done detecting corners. Saved them here: " << path
              << std::endl;
    for (const auto &kv : this->calib_corners) {
      if (!kv.second.corner_ids.empty()) action_ok_ = true;
    }
  }));

  if (!show_gui) {
    processing_thread->join();
    processing_thread.reset();
  }
}

void CamImuCalib::initCamPoses() {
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

  if (processing_thread) {
    processing_thread->join();
    processing_thread.reset();
  }
  {
    std::cout << "Started initial camera pose computation " << std::endl;

    CalibHelper::initCamPoses(calib_opt->calib,
                              april_grid.aprilgrid_corner_pos_3d,
                              this->calib_corners, this->calib_init_poses);

    std::string path = cache_path + cache_dataset_name + "_init_poses.cereal";
    std::ofstream os(path, std::ios::binary);
    cereal::BinaryOutputArchive archive(os);

    archive(this->calib_init_poses);

    std::cout << "Done initial camera pose computation. Saved them here: "
              << path << std::endl;
    action_ok_ = !calib_init_poses.empty();
  };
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

  std::vector<int64_t> timestamps_cam;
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

    Sophus::SE3d T_a_c0 = cp0->second.T_a_c;
    Sophus::SE3d T_a_c1 = cp1->second.T_a_c;

    double dt = (timestamp1_ns - timestamp0_ns) * 1e-9;

    Eigen::Vector3d rot_vel_c0 =
        R_i_c0_init * (T_a_c0.so3().inverse() * T_a_c1.so3()).log() / dt;

    timestamps_cam.push_back(timestamp0_ns);
    rot_vel_cam.push_back(rot_vel_c0);
  }

  for (size_t j = 0; j < timestamps_cam.size(); j++) {
    int idx = -1;
    int64_t min_dist = std::numeric_limits<int64_t>::max();

    for (size_t i = 1; i < vio_dataset->get_gyro_data().size(); i++) {
      int64_t dist =
          vio_dataset->get_gyro_data()[i].timestamp_ns - timestamps_cam[j];
      if (std::abs(dist) < min_dist) {
        min_dist = std::abs(dist);
        idx = i;
      }
    }

    rot_vel_imu.push_back(vio_dataset->get_gyro_data()[idx].data);
  }

  // WHY: with no usable pose pair the matrix inverted below is zero and a
  // NaN rotation reached Sophus, which aborts. Three pairs are the minimum
  // for a 3x3 fit.
  constexpr size_t MIN_ROT_VEL_PAIRS = 3;
  if (rot_vel_cam.size() < MIN_ROT_VEL_PAIRS) {
    std::cerr << "ERROR: only " << rot_vel_cam.size()
              << " consecutive frame pair(s) have a usable initial pose; "
                 "camera-IMU rotation not initialised"
              << std::endl;
    return;
  }

  BASALT_ASSERT_STREAM(rot_vel_cam.size() == rot_vel_imu.size(),
                       "rot_vel_cam.size() " << rot_vel_cam.size()
                                             << " rot_vel_imu.size() "
                                             << rot_vel_imu.size());

  //  R_i_c * rot_vel_cam = rot_vel_imu
  //  R_i_c * rot_vel_cam * rot_vel_cam.T = rot_vel_imu * rot_vel_cam.T
  //  R_i_c  = rot_vel_imu * rot_vel_cam.T * (rot_vel_cam * rot_vel_cam.T)^-1;

  Eigen::Matrix<double, 3, Eigen::Dynamic> rot_vel_cam_m(3, rot_vel_cam.size()),
      rot_vel_imu_m(3, rot_vel_imu.size());

  for (size_t i = 0; i < rot_vel_cam.size(); i++) {
    rot_vel_cam_m.col(i) = rot_vel_cam[i];
    rot_vel_imu_m.col(i) = rot_vel_imu[i];
  }

  Eigen::Matrix3d R_i_c0 =
      rot_vel_imu_m * rot_vel_cam_m.transpose() *
      (rot_vel_cam_m * rot_vel_cam_m.transpose()).inverse();

  // std::cout << "raw R_i_c0\n" << R_i_c0 << std::endl;

  Eigen::AngleAxisd aa(R_i_c0);  // RotationMatrix to AxisAngle
  R_i_c0 = aa.toRotationMatrix();

  // std::cout << "R_i_c0\n" << R_i_c0 << std::endl;

  Sophus::SE3d T_i_c0(R_i_c0, Eigen::Vector3d::Zero());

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

void CamImuCalib::initOptimization() {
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

  calib_opt->setAprilgridCorners3d(april_grid.aprilgrid_corner_pos_3d);

  // Clear previous measurements to avoid doubling on re-initialization
  calib_opt->resetMeasurements();

  for (size_t i = 0; i < vio_dataset->get_accel_data().size(); i++) {
    const basalt::AccelData &ad = vio_dataset->get_accel_data()[i];
    const basalt::GyroData &gd = vio_dataset->get_gyro_data()[i];

    calib_opt->addAccelMeasurement(ad.timestamp_ns, ad.data);
    calib_opt->addGyroMeasurement(gd.timestamp_ns, gd.data);
  }

  std::set<uint64_t> invalid_timestamps;
  for (const auto &kv : calib_corners) {
    if (kv.second.corner_ids.size() < MIN_CORNERS)
      invalid_timestamps.insert(kv.first.frame_id);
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

  bool g_initialized = false;
  Eigen::Vector3d g_a_init;

  for (size_t j = 0; j < vio_dataset->get_image_timestamps().size(); ++j) {
    int64_t timestamp_ns = vio_dataset->get_image_timestamps()[j];

    TimeCamId tcid(timestamp_ns, 0);
    const auto cp_it = calib_init_poses.find(tcid);

    // WHY: a failed or weak pose init is stored with a low num_inliers and
    // an identity or poor pose. Only presence was checked, so it entered the
    // spline as a real pose measurement and could set the gravity
    // initialisation.
    if (cp_it != calib_init_poses.end() &&
        cp_it->second.num_inliers >= MIN_CORNERS) {
      Sophus::SE3d T_a_i =
          cp_it->second.T_a_c * calib_opt->getCamT_i_c(0).inverse();

      calib_opt->addPoseMeasurement(timestamp_ns, T_a_i);

      if (!g_initialized) {
        for (size_t i = 0;
             i < vio_dataset->get_accel_data().size() && !g_initialized; i++) {
          const basalt::AccelData &ad = vio_dataset->get_accel_data()[i];
          if (std::abs(ad.timestamp_ns - timestamp_ns) < 3000000) {
            g_a_init = T_a_i.so3() * ad.data;
            g_initialized = true;
            std::cout << "g_a initialized with " << g_a_init.transpose()
                      << std::endl;
          }
        }
      }
    }
  }

  std::cout << "IMU dt: " << 1.0 / imu_rate_hz << " freq: " << imu_rate_hz
            << std::endl;

  calib_opt->calib->imu_update_rate = imu_rate_hz;

  // WHY: with no usable initial pose nothing was added above, the spline
  // read the front of an empty pose list and gravity was never set.
  if (!g_initialized) {
    std::cerr << "ERROR: no frame has a usable initial pose, or gravity could "
                 "not be initialised; optimisation not set up"
              << std::endl;
    return;
  }

  if (calib_opt->knotsNeeded() > calib_opt->MAX_KNOTS) {
    std::cerr << "ERROR: the image and IMU timestamps span "
              << 1e-9 * static_cast<double>(calib_opt->getMaxTimeNs() -
                                            calib_opt->getMinTimeNs())
              << " s, too long for the spline; a message may have a wrong "
                 "timestamp. Optimisation not set up"
              << std::endl;
    return;
  }

  calib_opt->setG(g_a_init);
  calib_opt->init();
  computeProjections();
  recomputeDataLog();

  std::cout << "Initialized optimization." << std::endl;
  action_ok_ = true;
}

void CamImuCalib::initMocap() {
  if (!calib_opt.get() || !calib_opt->calibInitialized()) {
    std::cerr << "Initalize optimization first!" << std::endl;
    return;
  }
  if (!datasetReady()) return;

  if (vio_dataset->get_gt_timestamps().empty()) {
    std::cerr << "The dataset contains no Mocap data!" << std::endl;
    return;
  }
  // WHY: with fewer than two gyro samples the nearest-sample search below
  // found none and read get_gyro_data()[-1], before the buffer.
  if (usableImuRateHz(*vio_dataset, "init_mocap") <= 0) return;

  {
    std::vector<int64_t> timestamps_cam;
    Eigen::aligned_vector<Eigen::Vector3d> rot_vel_mocap;
    Eigen::aligned_vector<Eigen::Vector3d> rot_vel_imu;

    Sophus::SO3d R_i_mark_init = calib_opt->mocap_calib->T_i_mark.so3();

    for (size_t i = 1; i < vio_dataset->get_gt_timestamps().size(); i++) {
      int64_t timestamp0_ns = vio_dataset->get_gt_timestamps()[i - 1];
      int64_t timestamp1_ns = vio_dataset->get_gt_timestamps()[i];

      Sophus::SE3d T_a_mark0 = vio_dataset->get_gt_pose_data()[i - 1];
      Sophus::SE3d T_a_mark1 = vio_dataset->get_gt_pose_data()[i];

      double dt = (timestamp1_ns - timestamp0_ns) * 1e-9;

      Eigen::Vector3d rot_vel_c0 =
          R_i_mark_init * (T_a_mark0.so3().inverse() * T_a_mark1.so3()).log() /
          dt;

      timestamps_cam.push_back(timestamp0_ns);
      rot_vel_mocap.push_back(rot_vel_c0);
    }

    for (size_t j = 0; j < timestamps_cam.size(); j++) {
      int idx = -1;
      int64_t min_dist = std::numeric_limits<int64_t>::max();

      for (size_t i = 1; i < vio_dataset->get_gyro_data().size(); i++) {
        int64_t dist =
            vio_dataset->get_gyro_data()[i].timestamp_ns - timestamps_cam[j];
        if (std::abs(dist) < min_dist) {
          min_dist = std::abs(dist);
          idx = i;
        }
      }

      rot_vel_imu.push_back(vio_dataset->get_gyro_data()[idx].data);
    }

    BASALT_ASSERT_STREAM(rot_vel_mocap.size() == rot_vel_imu.size(),
                         "rot_vel_cam.size() " << rot_vel_mocap.size()
                                               << " rot_vel_imu.size() "
                                               << rot_vel_imu.size());

    //  R_i_c * rot_vel_mocap = rot_vel_imu
    //  R_i_c * rot_vel_mocap * rot_vel_mocap.T = rot_vel_imu * rot_vel_mocap.T
    //  R_i_c  = rot_vel_imu * rot_vel_mocap.T * (rot_vel_mocap *
    //  rot_vel_mocap.T)^-1;

    Eigen::Matrix<double, 3, Eigen::Dynamic> rot_vel_mocap_m(
        3, rot_vel_mocap.size()),
        rot_vel_imu_m(3, rot_vel_imu.size());

    for (size_t i = 0; i < rot_vel_mocap.size(); i++) {
      rot_vel_mocap_m.col(i) = rot_vel_mocap[i];
      rot_vel_imu_m.col(i) = rot_vel_imu[i];
    }

    Eigen::Matrix3d R_i_mark =
        rot_vel_imu_m * rot_vel_mocap_m.transpose() *
        (rot_vel_mocap_m * rot_vel_mocap_m.transpose()).inverse();

    // std::cout << "raw R_i_c0\n" << R_i_c0 << std::endl;

    Eigen::AngleAxisd aa(R_i_mark);  // RotationMatrix to AxisAngle
    R_i_mark = aa.toRotationMatrix();

    Sophus::SE3d T_i_mark_new(R_i_mark, Eigen::Vector3d::Zero());
    calib_opt->mocap_calib->T_i_mark =
        T_i_mark_new * calib_opt->mocap_calib->T_i_mark;

    std::cout << "Initialized T_i_mark:\n"
              << calib_opt->mocap_calib->T_i_mark.matrix() << std::endl;
  }

  // Initialize T_w_moc;
  Sophus::SE3d T_w_moc;

  // TODO: check for failure cases..
  for (size_t i = vio_dataset->get_gt_timestamps().size() / 2;
       i < vio_dataset->get_gt_timestamps().size(); i++) {
    int64_t timestamp_ns = vio_dataset->get_gt_timestamps()[i];
    T_w_moc = calib_opt->getT_w_i(timestamp_ns) *
              calib_opt->mocap_calib->T_i_mark *
              vio_dataset->get_gt_pose_data()[i].inverse();

    std::cout << "Initialized T_w_moc:\n" << T_w_moc.matrix() << std::endl;
    break;
  }

  calib_opt->setT_w_moc(T_w_moc);
  calib_opt->mocap_initialized = true;

  recomputeDataLog();
  action_ok_ = true;
}

VioDatasetPtr CamImuCalib::readDataset() const {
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
    size_t num_cams) const {
  std::shared_ptr<SplineOptimization<5, double>> opt(
      new SplineOptimization<5, double>);
  opt->loadCalib(cache_path);
  // WHY: without calibration.json the noise values were written through a
  // null calibration.
  if (!opt->calibInitialized()) return nullptr;

  // WHY: a bag with more cameras than calibration.json (a stereo bag and a
  // one-camera result, --cam-topics left out) read past T_i_c in the solver.
  if (opt->calib->intrinsics.size() != num_cams ||
      opt->calib->T_i_c.size() != num_cams) {
    std::cerr << "ERROR: dataset has " << num_cams << " camera(s) but "
              << cache_path << "calibration.json has "
              << opt->calib->intrinsics.size() << " intrinsics and "
              << opt->calib->T_i_c.size()
              << " extrinsics. Use --cam-topics to choose the cameras of a "
                 "bag."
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
}

void CamImuCalib::loadDataset() {
  // WHY: a refused load kept the caches and the solver of the load before
  // it, so a later click solved or drew them without a dataset. A second
  // load also replaced the calibration under a solver whose spline still
  // pointed at the old one. The dataset, caches and solver of an earlier
  // load go first; plots and images of it stay on screen until the next
  // successful load.
  // Detection reads the dataset and fills the corner maps on its own thread.
  if (processing_thread) {
    processing_thread->join();
    processing_thread.reset();
  }
  vio_dataset.reset();
  calib_opt.reset();
  calib_corners.clear();
  calib_corners_rejected.clear();
  calib_init_poses.clear();
  reprojected_corners.clear();

  const VioDatasetPtr dataset = readDataset();
  if (!dataset) return;
  const std::shared_ptr<SplineOptimization<5, double>> opt =
      loadCalibFor(dataset->get_num_cams());
  if (!opt) return;

  vio_dataset = dataset;
  calib_opt = opt;
  calib_opt->resetMocapCalib();
  setNumCameras(vio_dataset->get_num_cams());
  loadCaches();

  if (show_gui) {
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

bool CamImuCalib::optimizeWithParam(bool print_info,
                                    std::map<std::string, double> *stats) {
  if (!calib_opt.get() || !calib_opt->calibInitialized()) {
    std::cerr << "Initalize optimization first!" << std::endl;
    return true;
  }
  if (!datasetReady()) return true;

  bool converged = true;

  if (calib_opt) {
    // calib_opt->compute_projections();
    double error;
    double reprojection_error;
    int num_points;

    auto start = std::chrono::high_resolution_clock::now();

    converged = calib_opt->optimize(opt_intr, opt_poses, opt_corners,
                                    opt_cam_time_offset, opt_imu_scale,
                                    opt_mocap, huber_thresh, stop_thresh, error,
                                    num_points, reprojection_error);

    auto finish = std::chrono::high_resolution_clock::now();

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

    if (show_gui) {
      computeProjections();
      recomputeDataLog();
      drawPlots();
    }
  }

  return converged;
}

void CamImuCalib::saveCalib() {
  // WHY: before init_opt this saved the camera result back unchanged and
  // reported success; a write that failed still printed "Saved"; and the
  // YAML writer throws, which ended the program from a button.
  if (!calib_opt || !calib_opt->initialized()) {
    std::cerr << "ERROR: nothing to save. Press init_opt and optimize first."
              << std::endl;
    return;
  }
  const std::string json_path = cache_path + "calibration.json";
  if (!calib_opt->saveCalib(cache_path)) {
    std::cerr << "ERROR: cannot write " << json_path << std::endl;
    return;
  }
  std::cout << "Saved calibration in " << json_path << std::endl;

  if (save_yaml_) {
    const std::string yaml_path = cache_path + "calibration.yaml";
    try {
      saveCalibToYAML(yaml_path, *calib_opt->calib);
    } catch (const std::exception &e) {
      std::cerr << "ERROR: " << e.what() << std::endl;
      return;
    }
    std::cout << "Saved calibration in " << yaml_path << std::endl;
  }
  action_ok_ = true;
}

void CamImuCalib::saveMocapCalib() {
  if (datasetReady() && calib_opt) {
    calib_opt->saveMocapCalib(cache_path,
                              vio_dataset->get_mocap_to_imu_offset_ns());

    std::cout << "Saved Mocap calibration in " << cache_path
              << "mocap_calibration.json" << std::endl;
    action_ok_ = true;
  }
}

void CamImuCalib::drawImageOverlay(pangolin::View &v, size_t cam_id) {
  UNUSED(v);

  size_t frame_id = show_frame;

  if (vio_dataset && frame_id < vio_dataset->get_image_timestamps().size()) {
    int64_t timestamp_ns = vio_dataset->get_image_timestamps()[frame_id];
    TimeCamId tcid(timestamp_ns, cam_id);

    if (show_corners) {
      glLineWidth(1.0);
      glColor3f(1.0, 0.0, 0.0);
      glEnable(GL_BLEND);
      glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

      if (calib_corners.find(tcid) != calib_corners.end()) {
        const CalibCornerData &cr = calib_corners.at(tcid);
        const CalibCornerData &cr_rej = calib_corners_rejected.at(tcid);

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

  for (size_t i = 0; i < vio_dataset->get_accel_data().size(); i++) {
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

    if (it != calib_init_poses.end() && calib_opt &&
        calib_opt->calibInitialized())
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

  size_t frame_id = show_frame;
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
