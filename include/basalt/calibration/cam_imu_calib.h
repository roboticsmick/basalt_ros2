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

#include <pangolin/display/image_view.h>
#include <pangolin/gl/gldraw.h>
#include <pangolin/image/image.h>
#include <pangolin/image/image_io.h>
#include <pangolin/image/typed_image.h>
#include <pangolin/pangolin.h>

#include <Eigen/Dense>

#include <atomic>
#include <iostream>
#include <limits>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <basalt/calibration/aprilgrid.h>
#include <basalt/calibration/calibration_helper.h>
#include <basalt/utils/test_utils.h>
#include <basalt/utils/sophus_utils.hpp>

namespace basalt {

template <int N, typename Scalar>
class SplineOptimization;

class CamImuCalib {
 public:
  CamImuCalib(const std::string &dataset_path, const std::string &dataset_type,
              const std::string &aprilgrid_path, const std::string &cache_path,
              const std::string &cache_dataset_name, int skip_images,
              const std::vector<double> &imu_noise, bool show_gui = true,
              bool save_yaml = false);

  ~CamImuCalib();

  void initGui();

  /// Upper bound on optimiser iterations of one scripted optimize press.
  static constexpr int MAX_OPT_ITERATIONS = 200;

  /// @brief Names of the panel buttons, in display order, without "ui.".
  static const std::vector<std::string> &buttonNames();

  /**
   * @brief Run the action of a panel button and wait for it to finish.
   *
   * Used by --gui-press. Every button except load_dataset is refused until
   * a dataset is loaded. optimize is repeated until the solver reports
   * convergence, at most MAX_OPT_ITERATIONS times, with the panel's
   * default options.
   *
   * @param name one of buttonNames().
   * @return 0 when the action did its work, 1 when it could not or the name
   * is unknown, 2 when optimize did not converge.
   */
  int pressButton(const std::string &name);

  void setNumCameras(size_t n);

  void renderingLoop();

  void computeProjections();

  void detectCorners();

  void initCamPoses();

  void initCamImuTransform();

  void initOptimization();

  void initMocap();

  void loadDataset();

  void optimize();

  bool optimizeWithParam(bool print_info,
                         std::map<std::string, double> *stats = nullptr);

  /// @brief Write calibration.json, and calibration.yaml when asked, into
  /// the result folder. Refused before init_opt; reports a failed write.
  void saveCalib();

  void saveMocapCalib();

  void drawImageOverlay(pangolin::View &v, size_t cam_id);

  void recomputeDataLog();

  void drawPlots();

  bool hasCorners() const;

  void setOptIntrinsics(bool opt) { opt_intr = opt; }

  /**
   * @brief Choose the image topics of a ROS 2 bag to calibrate.
   *
   * Call before the dataset is loaded, with the list the camera
   * calibration in the result folder was made with.
   *
   * @param topics image topics, camera ids in this order; empty reads every
   * image topic in alphabetical order.
   */
  void setCamTopics(const std::vector<std::string> &topics) {
    cam_topics_ = topics;
  }

 private:
  static constexpr int UI_WIDTH = 300;

  /// @brief Whether a dataset is loaded; prints an error when it is not.
  bool datasetReady() const;

  /// @brief Read the dataset for loadDataset, with skip_images applied.
  /// @return the dataset, or null after an error message when it cannot be
  /// read or has no image.
  VioDatasetPtr readDataset() const;

  /// @brief Load calibration.json into a new solver for loadDataset.
  /// @param num_cams cameras in the dataset.
  /// @return the solver, or null after an error message when there is no
  /// calibration or its camera count differs from num_cams.
  std::shared_ptr<SplineOptimization<5, double>> loadCalibFor(
      size_t num_cams) const;

  /// @brief Text that identifies the loaded dataset, the camera topics and
  /// the grid, stored beside the corner and pose caches.
  std::string datasetStamp() const;

  /// @brief Load the corner and pose caches when their stamp is this
  /// dataset's; otherwise leave the maps empty and say so.
  void loadCaches();

  /// A panel button: its name without "ui." and its action; optimize has
  /// none, pressButton runs optimizeToConvergence for it.
  using ButtonAction = void (CamImuCalib::*)();

  /// @brief Every panel button with its action, in display order. The one
  /// list behind buttonNames() and pressButton().
  static const std::vector<std::pair<std::string, ButtonAction>> &buttons();

  /// @brief optimize for pressButton: iterate until converged.
  /// @return 0 converged, 1 optimisation not set up, 2 not converged.
  int optimizeToConvergence();

  /// Set by an action when it reaches its end; pressButton reads it. Atomic
  /// because corner detection sets it from its own thread.
  std::atomic<bool> action_ok_{false};

  VioDatasetPtr vio_dataset;

  CalibCornerMap calib_corners;
  CalibCornerMap calib_corners_rejected;
  CalibInitPoseMap calib_init_poses;

  std::shared_ptr<std::thread> processing_thread;

  std::shared_ptr<SplineOptimization<5, double>> calib_opt;

  std::map<TimeCamId, ProjectedCornerData> reprojected_corners;

  std::string dataset_path;
  std::string dataset_type;

  AprilGrid april_grid;

  std::string cache_path;
  std::string cache_dataset_name;

  int skip_images;
  std::vector<std::string> cam_topics_;  //!< empty = every image topic

  bool show_gui;
  bool save_yaml_;

  const size_t MIN_CORNERS = 15;

  std::vector<double> imu_noise;

  //////////////////////

  pangolin::Var<int> show_frame;

  pangolin::Var<bool> show_corners;
  pangolin::Var<bool> show_corners_rejected;
  pangolin::Var<bool> show_init_reproj;
  pangolin::Var<bool> show_opt;
  pangolin::Var<bool> show_ids;

  pangolin::Var<bool> show_accel;
  pangolin::Var<bool> show_gyro;
  pangolin::Var<bool> show_pos;
  pangolin::Var<bool> show_rot_error;

  pangolin::Var<bool> show_mocap;
  pangolin::Var<bool> show_mocap_rot_error;
  pangolin::Var<bool> show_mocap_rot_vel;

  pangolin::Var<bool> show_spline;
  pangolin::Var<bool> show_data;

  pangolin::Var<bool> opt_intr;
  pangolin::Var<bool> opt_poses;
  pangolin::Var<bool> opt_corners;
  pangolin::Var<bool> opt_cam_time_offset;
  pangolin::Var<bool> opt_imu_scale;

  pangolin::Var<bool> opt_mocap;

  pangolin::Var<double> huber_thresh;

  pangolin::Var<bool> opt_until_convg;
  pangolin::Var<double> stop_thresh;

  pangolin::Plotter *plotter;
  pangolin::View *img_view_display;

  std::vector<std::shared_ptr<pangolin::ImageView>> img_view;

  pangolin::DataLog imu_data_log, pose_data_log, mocap_data_log, vign_data_log;
};

}  // namespace basalt
