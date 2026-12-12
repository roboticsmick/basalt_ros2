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

#include <iostream>
#include <limits>
#include <set>
#include <unordered_set>
#include <vector>
#include <thread>

#include <basalt/calibration/aprilgrid.h>
#include <basalt/calibration/calibration_helper.h>
#include <basalt/image/image.h>
#include <basalt/utils/test_utils.h>
#include <basalt/utils/sophus_utils.hpp>

namespace basalt {

class PosesOptimization;

class CamCalib {
 public:
  CamCalib(const std::string &dataset_path, const std::string &dataset_type,
           const std::string &aprilgrid_path, const std::string &cache_path,
           const std::string &cache_dataset_name, int skip_images,
           const std::vector<std::string> &cam_types, bool show_gui = true,
           bool save_yaml = false);

  ~CamCalib();

  void initGui();

  void computeVign();

  void setNumCameras(size_t n);

  void renderingLoop();

  void computeProjections();

  void detectCorners();

  void initCamIntrinsics();

  void initCamPoses();

  /// @return true when every camera is connected to camera 0 by a shared
  /// frame; false leaves the unconnected cameras at identity.
  bool initCamExtrinsics();

  void initOptimization();

  void loadDataset();

  void optimize();

  bool optimizeWithParam(bool print_info,
                         std::map<std::string, double> *stats = nullptr);

  void saveCalib();

  void drawImageOverlay(pangolin::View &v, size_t cam_id);

  bool hasCorners() const;

  void setOptIntrinsics(bool opt) { opt_intr = opt; }

  /**
   * @brief Keep every n-th frame out of the solve to score the result on it.
   *
   * Held-out frames get no pose and no corners in the optimisation. After
   * the solve their poses are fitted with the calibration fixed and their
   * reprojection error is reported separately. Headless runs only.
   *
   * @param n Hold out frames with index % n == n - 1; 0 disables, else >= 2.
   */
  void setHoldoutEvery(int n) {
    BASALT_ASSERT(n == 0 || n >= 2);
    holdout_every_ = n;
  }

  /**
   * @brief Choose how many pinhole-radtan8 distortion terms are estimated.
   *
   * 8 estimates k1, k2, p1, p2, k3, k4, k5, k6 (the default). 4 estimates
   * k1, k2, p1, p2 and holds k3 to k6 at exactly zero. Headless runs only,
   * and with 4 every camera must be pinhole-radtan8.
   *
   * @param terms 8 or 4.
   */
  void setRadtan8Terms(int terms) {
    BASALT_ASSERT(terms == 8 || terms == 4);
    radtan8_terms_ = terms;
  }

  /**
   * @brief Reject outlier corners after the solve and refit.
   *
   * After the first solve every training corner is scored against the
   * current model. Corners over the threshold are left out, a frame that
   * loses more than half its corners or keeps fewer than MIN_CORNERS is
   * dropped, and the solve is repeated until the rejected set stops
   * changing or 6 passes. Held-out frames are never rejected. Headless
   * runs only.
   *
   * A frame whose timestamp is dropped for every camera is scored with the
   * pose it had when it was dropped; the pose is not refitted, so the frame
   * returns only if the new intrinsics and extrinsics alone bring its
   * corners under the threshold. A run whose rejected set is still changing
   * after the last pass exits with code 2.
   *
   * @param px_at_800 threshold in pixels for an 800 px high image, scaled
   * by image height / 800; 0 disables.
   */
  void setRejectPx(double px_at_800) {
    BASALT_ASSERT(px_at_800 >= 0);
    reject_px_at_800_ = px_at_800;
  }

  /**
   * @brief Run every calibration stage in order without the GUI.
   *
   * Loads the dataset, detects corners (unless cached), initialises
   * intrinsics, poses and extrinsics, optimises until converged or
   * max_iterations is reached, saves the calibration and writes
   * per_image_reprojection.csv to the result path.
   *
   * @param max_iterations Upper bound on optimiser iterations, > 0.
   * @return 0 on a converged calibration, 1 on a failed stage,
   *         2 when the optimiser did not converge or the rejected set did
   *         not settle (results still saved).
   */
  int runHeadless(int max_iterations);

  /**
   * @brief Write per-image reprojection errors as CSV.
   *
   * One row per (timestamp, camera) with detected corners. Errors are the
   * pixel distances between detected and reprojected corners under the
   * current calibration. Also prints the mean and max over the frames used
   * by the optimiser.
   *
   * @param path Output CSV path.
   * @return true when the file was written.
   */
  bool writeReprojectionReport(const std::string &path);

 private:
  /// @brief Load the detected-corner cache if present and drop entries that do
  /// not fit the dataset or grid.
  void loadCachedCorners();

  /// @brief Load the initial-pose cache if present.
  void loadCachedInitPoses();

  /// @brief Text that identifies the loaded dataset, grid and settings; a
  /// cache in --result-path is reused only when its stamp matches.
  std::string datasetStamp() const;

  /// @brief Frames of cam_id that take part in the optimisation.
  size_t countUsedFrames(size_t cam_id) const;

  /// @brief True when the frame at this dataset index is held out.
  bool isHoldoutIndex(size_t frame_index) const {
    return holdout_every_ > 0 &&
           frame_index % static_cast<size_t>(holdout_every_) ==
               static_cast<size_t>(holdout_every_ - 1);
  }

  /// @brief Add the held-out frames and fit their poses with the
  /// calibration fixed. @return true when the pose fit converged.
  bool fitHoldoutPoses(int max_iterations);

  /// @brief Apply the four-term preset to the solver: fix k3 to k6 of every
  /// camera. @return false when a camera is not pinhole-radtan8 or its k3 to
  /// k6 are not zero.
  bool applyRadtan8Preset();

  /// @brief Step the optimiser until it converges or the cap is reached.
  /// @param[out] converged true when the stop test fired.
  /// @return false when the cost is not finite; nothing may be saved then.
  bool solveToConvergence(int max_iterations, bool &converged);

  /// @brief Reprojection error of every corner of every frame in
  /// reject_frames_, against the current model. A dropped frame is scored
  /// with the pose it had when it was dropped.
  std::map<TimeCamId, std::vector<double>> scoreTrainingCorners();

  /// @brief Apply the rejection rule per camera, with the threshold scaled
  /// by that camera's image height.
  CornerRejection selectRejection(
      const std::map<TimeCamId, std::vector<double>> &errors_px) const;

  /// @brief Rebuild the solver's measurements and poses from rejection_.
  void applyRejection();

  /// @brief Score, reject and refit until the rejected set is stable.
  /// @param[in,out] converged result of the last solve.
  /// @return false when a refit fails or leaves a camera too few frames.
  bool rejectAndRefit(int max_iterations, bool &converged);

  /// @brief The "reject" member of run_status.json, with its leading comma.
  std::string rejectStatusJson() const;

 public:

 private:
  static constexpr int UI_WIDTH = 300;

  static constexpr size_t RANSAC_THRESHOLD = 10;

  // typedef Calibration::Ptr CalibrationPtr;

  VioDatasetPtr vio_dataset;
  // CalibrationPtr calib;

  CalibCornerMap calib_corners;
  CalibCornerMap calib_corners_rejected;
  CalibInitPoseMap calib_init_poses;

  std::shared_ptr<std::thread> processing_thread;

  std::shared_ptr<PosesOptimization> calib_opt;

  std::map<TimeCamId, ProjectedCornerData> reprojected_corners;
  std::map<TimeCamId, ProjectedCornerData> reprojected_vignette;
  std::map<TimeCamId, std::vector<double>> reprojected_vignette_error;

  std::string dataset_path;
  std::string dataset_type;

  AprilGrid april_grid;

  std::string cache_path;
  std::string cache_dataset_name;

  int skip_images;

  std::vector<std::string> cam_types;

  bool show_gui;
  bool save_yaml_;

  int holdout_every_ = 0;                        //!< 0 = no held-out frames
  int radtan8_terms_ = 8;  //!< distortion terms estimated, 8 or 4
  /// Timestamps held out. Ordered, so the held-out poses and measurements
  /// are added in the same order on every run.
  std::set<int64_t> holdout_frames_;
  double reject_px_at_800_ = 0.0;  //!< 0 = no rejection
  /// Training frames the rejection scores, in solver order.
  std::vector<TimeCamId> reject_frames_;
  CornerRejection rejection_;  //!< what the current solve leaves out
  /// Last pose of each frame dropped whole, so it can be scored and return.
  Eigen::aligned_map<int64_t, Sophus::SE3d> dropped_poses_;
  int reject_passes_ = 0;       //!< refits done by rejectAndRefit
  bool reject_stable_ = false;  //!< rejected set stopped changing
  std::vector<double> train_errors_px_;    //!< per-corner, filled by report
  std::vector<double> holdout_errors_px_;  //!< per-corner, filled by report

  const size_t MIN_CORNERS = 15;

  //////////////////////

  pangolin::Var<int> show_frame;

  pangolin::Var<bool> show_corners;
  pangolin::Var<bool> show_corners_rejected;
  pangolin::Var<bool> show_init_reproj;
  pangolin::Var<bool> show_opt;
  pangolin::Var<bool> show_vign;
  pangolin::Var<bool> show_ids;

  pangolin::Var<double> huber_thresh;

  pangolin::Var<bool> opt_intr;

  pangolin::Var<bool> opt_until_convg;
  pangolin::Var<double> stop_thresh;

  std::shared_ptr<pangolin::Plotter> vign_plotter;
  std::shared_ptr<pangolin::Plotter> polar_plotter;
  std::shared_ptr<pangolin::Plotter> azimuth_plotter;

  std::vector<pangolin::Colour> cam_colors;

  pangolin::View *img_view_display;

  std::vector<std::shared_ptr<pangolin::ImageView>> img_view;

  pangolin::DataLog vign_data_log;

  std::vector<std::shared_ptr<pangolin::DataLog>> polar_data_log,
      azimuth_data_log;
};

}  // namespace basalt
