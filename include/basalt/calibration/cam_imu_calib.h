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

#include <Eigen/Dense>

#include <atomic>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <basalt/calibration/aprilgrid.h>
#include <basalt/calibration/calibration_helper.h>
#include <basalt/optimization/lm_step_rules.h>
#include <basalt/utils/test_utils.h>
#include <basalt/utils/sophus_utils.hpp>

namespace basalt {

template <int N, typename Scalar>
class SplineOptimization;

class CamImuCalib {
 public:
  /// @brief Read the grid. The dataset and the camera calibration are read
  /// by load_dataset, and the solver is set up there and by init_opt.
  /// @param dataset_path recording to read: folder or bag file.
  /// @param dataset_type reader for it, as --dataset-type.
  /// @param aprilgrid_path grid description JSON.
  /// @param cache_path result folder, also holding the corner caches.
  /// @param cache_dataset_name file name stem of the caches, as --cache-name.
  /// @param skip_images as --skip-images.
  /// @param imu_noise accelerometer noise, gyroscope noise, accelerometer
  /// bias and gyroscope bias standard deviations, in that order.
  /// @param show_gui false for a run with no buttons: corner detection
  /// finishes before its call returns.
  /// @param save_yaml also write calibration.yaml, the format
  /// visual_odometer_node reads.
  CamImuCalib(const std::string &dataset_path, const std::string &dataset_type,
              const std::string &aprilgrid_path, const std::string &cache_path,
              const std::string &cache_dataset_name, int skip_images,
              const std::vector<double> &imu_noise, bool show_gui = true,
              bool save_yaml = false);

  ~CamImuCalib();

  /// Upper bound on optimiser iterations of one pass of a scripted optimize
  /// press; setOptCamTimeOffset() or setOptImuScale() adds a second pass.
  static constexpr int MAX_OPT_ITERATIONS = 200;

  /// Frames closer than this to the first or last IMU sample are not solved.
  static constexpr int64_t IMU_COVER_MARGIN_NS = 100000000;

  /// @brief Names of the buttons, in display order: what --gui-press takes
  /// and, without run_all and the motion capture ones, what "Single steps"
  /// in the app offers.
  static const std::vector<std::string> &buttonNames();

  /**
   * @brief Run the action of a button and wait for it to finish.
   *
   * Used by --gui-press and by "Single steps" in the app. Every button
   * except load_dataset is refused until a dataset is loaded. optimize is
   * repeated until the solver reports
   * convergence, at most MAX_OPT_ITERATIONS times, with the default
   * options. After setOptCamTimeOffset(true) it is then repeated in
   * the same way with the camera time offset free.
   *
   * @param name one of buttonNames().
   * @return 0 when the action did its work, 1 when it could not or the name
   * is unknown, 2 when optimize did not converge.
   */
  int pressButton(const std::string &name);

  /**
   * @brief The guide's camera-IMU steps in one call: load_dataset,
   * detect_corners (skipped when corners for this recording are cached or
   * shared), init_cam_poses, init_cam_imu, init_opt, optimize, then
   * save_calib only when optimize converged.
   *
   * The solver options are set back to their defaults first, so opt_intr is
   * off. optimize is optimizeToConvergence, which also runs the second solve
   * with the camera time offset free after setOptCamTimeOffset(true).
   *
   * @return 0 saved, 1 a step failed, was cancelled or the result folder
   * cannot be written, 2 optimize did not converge (nothing saved).
   */
  int runAll();

  /**
   * @brief Use the recording and corners of the camera step in this process
   * instead of reading and detecting again (one session for both steps).
   *
   * load_dataset then takes this recording, and writes these corners to this
   * step's cache when it has none for the recording. Call with the camera
   * step's own topics and skip_images.
   *
   * @param dataset the camera step's recording, not null.
   * @param corners its detected corners.
   * @param rejected its rejected corners.
   */
  void shareCameraStep(VioDatasetPtr dataset, const CalibCornerMap &corners,
                       const CalibCornerMap &rejected);

  /// @brief Detect the AprilGrid corners on a separate thread and cache them.
  /// Needs a dataset.
  void detectCorners();

  /// @brief Compute one initial camera pose per frame with corners and cache
  /// them. Needs corners and camera intrinsics.
  void initCamPoses();

  /// @brief Initialise the camera-to-IMU rotation from the frame poses and the
  /// gyro. Prints an error and changes nothing when the recording does not
  /// rotate about all three axes or has fewer than three usable frame pairs.
  void initCamImuTransform();

  /// @brief Give the solver the corners, poses and IMU samples. Frames the
  /// IMU data does not cover are left out, and their number is printed.
  /// Prints an error and changes nothing when an input is missing or not
  /// usable, or when no frame is left.
  void initOptimization();

  /// @brief Initialise the motion capture frames. Needs init_opt first;
  /// prints an error and changes nothing when it cannot.
  void initMocap();

  void loadDataset();

  void optimize();

  bool optimizeWithParam(bool print_info,
                         std::map<std::string, double> *stats = nullptr);

  /// @brief Write calibration.json, calibration.yaml when asked, and
  /// run_status_imu.json, in a RunFolder and as copies in the result folder.
  /// Refused before init_opt; reports a failed write.
  void saveCalib();

  /// @brief Write mocap_calibration.json into the result folder. Refused
  /// before init_mocap; reports a failed write.
  void saveMocapCalib();

  bool hasCorners() const;

  /// @brief The recording of the last load, for an image view. Null before a
  /// load and after a refused one.
  VioDatasetPtr dataset() const { return vio_dataset; }

  /// @brief Copy what an image view draws: corners, first guess, and the
  /// grid projected with the solved motion for the frames in the solve.
  /// @pre called on the thread that runs the calibrator, with no detection
  /// running.
  /// @return a copy that no later call changes; empty before a load and
  /// after a refused one. A frame that init_opt left out, or that the camera
  /// time offset moves off the spline, has no solved points. Its motion
  /// plots hold the IMU readings, and the fitted values once a solve exists.
  std::shared_ptr<const CalibOverlay> overlay() const;

  /// @brief Have runAll call back once the corners of its recording are
  /// ready, before it solves, so a view can show them during the solve.
  /// @param observer called on the thread that runs runAll; empty for none.
  // DEVIATION P10-9: a std::function, so the app can pass a lambda that
  // captures its session; it is called from one place in runAll.
  void setCornersReadyObserver(std::function<void()> observer) {
    corners_ready_observer_ = std::move(observer);
  }

  void setOptIntrinsics(bool opt) { solver_opts_.opt_intr = opt; }

  /// @brief Make a scripted optimize press solve twice: with the camera time
  /// offset fixed until converged, then with it free. Off until called;
  /// basalt_calibrate_imu turns it on.
  void setOptCamTimeOffset(bool opt) { free_time_offset_ = opt; }

  /// @brief Make the second solve of a scripted optimize press also estimate
  /// the accelerometer and gyro scale and misalignment. Off until called.
  /// @param opt true to estimate them.
  void setOptImuScale(bool opt) { free_imu_scale_ = opt; }

  /// @brief Refuse a load that needs more than the free RAM, for the browser
  /// app.
  /// @param refuse true to refuse, false to warn only.
  void setRefuseLowRam(bool refuse) { refuse_low_ram_ = refuse; }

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

  /**
   * @brief ROS 2 bags only: the IMU topic to read. Call before
   * load_dataset.
   *
   * @param topic a sensor_msgs/msg/Imu topic of the bag; empty takes the
   * first that is not under /fcu. A topic the bag does not have, or one
   * given for another dataset type, makes the load fail.
   */
  void setImuTopic(const std::string &topic) { imu_topic_ = topic; }

 private:
  /// @brief Print the opt_intr decision when it differs from the last one.
  /// @param rule result of CamImuSolverOptions::applyIntrinsicsRule.
  void reportIntrinsicsRule(IntrinsicsRule rule);

  /// @brief Whether a dataset is loaded; prints an error when it is not.
  bool datasetReady() const;

  /// @brief Read the dataset for loadDataset, with skip_images applied.
  /// @return the dataset, or null after an error message when it cannot be
  /// read or has no image.
  VioDatasetPtr readDataset() const;

  /// @brief Load calibration.json into a new solver for loadDataset.
  /// @param num_cams cameras in the dataset.
  /// @param folder folder of calibration.json, ending in a separator.
  /// @return the solver, or null after an error message when there is no
  /// calibration, its camera count differs from num_cams, or it is already a
  /// camera-IMU result.
  std::shared_ptr<SplineOptimization<5, double>> loadCalibFor(
      size_t num_cams, const std::string &folder) const;

  /// @brief Read into start_files_ what saveCalib will replace, when the
  /// camera calibration comes from the result folder itself.
  /// @return false after printing an error.
  bool rememberStartFiles();

  /// @brief Keep a camera calibration that was loaded from the result folder
  /// as a camera run, because saveCalib is about to replace it. Does nothing
  /// when it was loaded from a kept run.
  /// @return false after printing an error.
  bool keepStartCalibration();

  /// @brief Content of run_status_imu.json, from the last optimize step.
  std::string runStatusJson() const;

  /// @brief Text that identifies the loaded dataset, the camera topics and
  /// the grid, stored beside the corner and pose caches.
  std::string datasetStamp() const;

  /// @brief Load the corner and pose caches when their stamp is this
  /// dataset's; otherwise leave the maps empty and say so.
  void loadCaches();

  /// @brief Wait for a running corner detection to end.
  void waitForDetection();

  /// @brief Body of the detection thread: detect, then write the corner cache
  /// and its stamp. Reports a failure; does not throw.
  /// @param prefix path of the cache files up to "_detected_corners.cereal".
  void detectAndCacheCorners(const std::string &prefix);

  /// @brief Image times the IMU data covers, before and after the camera time
  /// offset, with IMU_COVER_MARGIN_NS to spare at both ends.
  /// @param first_imu_ns time of the first IMU sample.
  /// @param last_imu_ns time of the last IMU sample.
  std::set<int64_t> framesInsideImuTime(int64_t first_imu_ns,
                                        int64_t last_imu_ns) const;

  /// @brief IMU poses of the frames with a good initial pose, and gravity.
  /// @param frames image times to use.
  /// @param[out] poses in frame order.
  /// @param[out] g_a_init gravity in the grid frame, from the accelerometer
  /// sample nearest the first pose that has one within 3 ms.
  /// @return false when no pose has such a sample.
  bool initialPoses(const std::set<int64_t> &frames,
                    Eigen::aligned_vector<PoseData> &poses,
                    Eigen::Vector3d &g_a_init) const;

  /// Action of a button. pressButton runs optimizeToConvergence for
  /// "optimize".
  using ButtonAction = void (CamImuCalib::*)();

  /// @brief Every button with its action, in display order. The one
  /// list behind buttonNames() and pressButton().
  static const std::vector<std::pair<std::string, ButtonAction>> &buttons();

  /// @brief optimize for pressButton: iterate until converged, and once more
  /// with the time offset free after setOptCamTimeOffset(true). The second
  /// pass also ends when the answer stops moving, see SettledAnswer.
  /// @return 0 converged, 1 optimisation not set up or the result folder cannot
  /// be written, 2 not converged.
  int optimizeToConvergence();

  /// @brief Iterate with the options as set, at most MAX_OPT_ITERATIONS
  /// times.
  /// @param stop_when_settled also end, as converged, by SettledAnswer.
  /// @return 0 converged, 1 cost not finite, 2 not converged.
  int iterateUntilConverged(bool stop_when_settled);

  /// Set by an action when it reaches its end; pressButton reads it. Atomic
  /// because corner detection sets it from its own thread.
  std::atomic<bool> action_ok_{false};

  VioDatasetPtr vio_dataset;

  CalibCornerMap calib_corners;
  CalibCornerMap calib_corners_rejected;
  CalibInitPoseMap calib_init_poses;

  std::shared_ptr<std::thread> processing_thread;

  std::shared_ptr<SplineOptimization<5, double>> calib_opt;

  std::string dataset_path;
  std::string dataset_type;

  AprilGrid april_grid;

  std::string cache_path;
  /// Folder of the camera calibration in use, see cameraResultFolder().
  std::string camera_folder_;
  /// Name and content of the files loaded from the result folder; empty when
  /// camera_folder_ is a kept run.
  std::map<std::string, std::string> start_files_;
  std::string cache_dataset_name;

  int skip_images;
  std::vector<std::string> cam_topics_;  //!< empty = every image topic
  std::string imu_topic_;  //!< empty = the reader's choice

  bool show_gui;
  bool save_yaml_;
  bool free_time_offset_ = false;  //!< set by setOptCamTimeOffset()
  bool free_imu_scale_ = false;  //!< set by setOptImuScale()

  bool refuse_low_ram_ = false;  //!< set by setRefuseLowRam()
  VioDatasetPtr shared_dataset_;  //!< from shareCameraStep, else null
  CalibCornerMap shared_corners_;  //!< from shareCameraStep
  CalibCornerMap shared_rejected_;  //!< from shareCameraStep
  std::function<void()> corners_ready_observer_;  //!< may be empty
  /// Image times init_opt gave the solver; empty before it.
  std::set<int64_t> solve_frames_;

  /// @brief Fill the accel and gyro series: the readings, and what the fitted
  /// motion makes the sensors read.
  /// @param solved a solve exists, so the motion has values.
  /// @param[out] plots IMU series empty on entry; filled with at most
  /// MotionPlots::MAX_SAMPLES values each.
  /// @pre vio_dataset is set.
  void fillImuPlots(bool solved, MotionPlots &plots) const;
  /// @brief Fill the position and rotation error series.
  /// @param[out] plots pose series empty on entry; filled with at most
  /// MotionPlots::MAX_SAMPLES values each.
  /// @pre vio_dataset is set and a solve exists.
  void fillPosePlots(MotionPlots &plots) const;

  /// @brief Write the corner maps and the dataset stamp to this step's cache.
  /// @return false, after a message, when either cannot be written.
  bool writeCornerCache(const std::string &prefix);

  /// @brief One button other than run_all: what pressButton does for it.
  /// @param name one of buttonNames().
  /// @return as for pressButton.
  int pressStep(const std::string &name);

  /// @brief run_all as an entry of buttons(); the result goes to action_ok_.
  void runAllButton();

  const size_t MIN_CORNERS = 15;

  std::vector<double> imu_noise;
  /// The last optimize step since init_opt ended with a finite cost.
  bool solved_ = false;

  /// State after the last optimize step, for run_status_imu.json.
  struct LastStep {
    bool converged = false;
    int num_points = 0;
    double mean_px = 0;  //!< mean reprojection error
    /// Test that ended the solve, NONE at the iteration cap.
    LmStopRule stop_rule = LmStopRule::NONE;
    double stop_lambda = 0;  //!< damping of the last increment solved
  };
  LastStep last_step_;

  /// Solver options.
  CamImuSolverOptions solver_opts_;
  /// Last opt_intr decision printed by reportIntrinsicsRule.
  IntrinsicsRule last_intrinsics_rule_ = IntrinsicsRule::OFF;
};

}  // namespace basalt
