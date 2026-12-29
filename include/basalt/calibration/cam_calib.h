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
#include <unordered_set>
#include <utility>
#include <vector>
#include <thread>

#include <basalt/calibration/aprilgrid.h>
#include <basalt/calibration/calibration_helper.h>
#include <basalt/optimization/lm_step_rules.h>
#include <basalt/image/image.h>
#include <basalt/utils/test_utils.h>
#include <basalt/utils/sophus_utils.hpp>

namespace basalt {

class PosesOptimization;

class CamCalib {
 public:
  /// @brief Read the grid and create cache_path if missing. The dataset is
  /// read by load_dataset, and the solver is set up by init_opt or run_all.
  /// @param dataset_path recording to read: folder or bag file.
  /// @param dataset_type reader for it, as --dataset-type.
  /// @param aprilgrid_path grid description JSON.
  /// @param cache_path result folder, also holding the corner caches.
  /// @param cache_dataset_name file name stem of the caches, as --cache-name.
  /// @param skip_images as --skip-images.
  /// @param cam_types camera model of each camera, as --cam-types.
  /// @param show_gui false for a run with no buttons: corner detection
  /// finishes before its call returns.
  /// @param save_yaml also write calibration.yaml, the format
  /// visual_odometer_node reads.
  CamCalib(const std::string &dataset_path, const std::string &dataset_type,
           const std::string &aprilgrid_path, const std::string &cache_path,
           const std::string &cache_dataset_name, int skip_images,
           const std::vector<std::string> &cam_types, bool show_gui = true,
           bool save_yaml = false);

  ~CamCalib();

  /// Upper bound on optimiser iterations of one solve in runHeadless and
  /// runAll; the solve normally converges in tens.
  static constexpr int MAX_OPT_ITERATIONS = 200;

  /**
   * @brief Run the whole calibration, as the run_all button.
   *
   * Does what runHeadless does, with the same checks, options and output
   * files, and leaves the result in the solver. The solver options are set back
   * to their defaults first. Blocks until the run ends. Afterwards optimize is
   * refused until init_opt is pressed.
   * After exit code 1 no calibration is left to save. A result path whose
   * cache has no dataset stamp is refused.
   *
   * @return the runHeadless exit code, 0, 1 or 2; also 1 when the cache has
   * no stamp or when a stage throws. When a stage throws, the corners and
   * initial poses are dropped; detect_corners and init_cam_poses make them
   * again.
   */
  int runAll();

  /**
   * @brief Do what one button does.
   *
   * For scripted runs and tests (--gui-press).
   *
   * Waits for corner detection to end before it returns.
   *
   * @param name one of buttonNames().
   * @return 0 when the action did its work, 1 when it could not or the name
   * is unknown, and for run_all the runAll exit code. detect_corners gives 1
   * when no corner was found or the corner cache or the dataset stamp
   * could not be written.
   */
  int pressButton(const std::string &name);

  /// @brief Names of the buttons, in display order: what --gui-press takes
  /// and, without run_all, what "Single steps" in the app offers.
  static const std::vector<std::string> &buttonNames();

  /// @brief Fit the vignette of every camera, keep it in the calibration and
  /// write it as PNG files. Needs a solved calibration.
  /// @return false, after printing an error, when an optical centre is far
  /// outside its image or a file could not be written.
  bool computeVign();

  /// @brief The vignette curves of the last computeVign, for a plot.
  /// @return null before a computeVign that succeeded, and after any step
  /// that projects the grid again.
  std::shared_ptr<const VignettePlot> vignettePlot() const {
    return vignette_plot_;
  }

  void computeProjections();

  void detectCorners();

  void initCamIntrinsics();

  void initCamPoses();

  /// @return true when every camera is connected to camera 0 by a shared
  /// frame; false leaves the unconnected cameras at identity.
  bool initCamExtrinsics();

  void initOptimization();

  /// @brief Read the dataset and its caches, dropping what an earlier load,
  /// solve or detection left. No dataset is left when it is refused.
  void loadDataset();

  void optimize();

  bool optimizeWithParam(bool print_info,
                         std::map<std::string, double> *stats = nullptr);

  bool hasCorners() const;

  void setOptIntrinsics(bool opt) { solver_opts_.opt_intr = opt; }

  /// @brief Refuse a load that needs more than the free RAM, for the browser
  /// app.
  /// @param refuse true to refuse, false to warn only.
  void setRefuseLowRam(bool refuse) { refuse_low_ram_ = refuse; }

  /// @brief The recording of the last load, for the camera-IMU step of the
  /// same app (one session). Null before a load.
  VioDatasetPtr dataset() const { return vio_dataset; }

  /// @brief The detected corners, for the camera-IMU step of the same app.
  const CalibCornerMap &corners() const { return calib_corners; }

  /// @brief The rejected corners, for the camera-IMU step of the same app.
  const CalibCornerMap &rejectedCorners() const {
    return calib_corners_rejected;
  }

  /// @brief Copy what an image view draws: corners, first guess, solved
  /// points and how each frame took part in the solve.
  /// @return a copy that no later call changes; empty before a load.
  /// Call on the thread that runs the calibrator.
  std::shared_ptr<const CalibOverlay> overlay() const;

  /// @brief Have runAll call back once the corners of its recording are
  /// ready, before it solves, so a view can show them during the solve.
  /// @param observer called on the thread that runs runAll; empty for none.
  // DEVIATION P10-9: a std::function, so the app can pass a lambda that
  // captures its session; it is called from one place in runStages.
  void setCornersReadyObserver(std::function<void()> observer) {
    corners_ready_observer_ = std::move(observer);
  }

  /**
   * @brief Keep every n-th frame out of the solve to score the result on it.
   *
   * Held-out frames get no pose and no corners in the optimisation. After
   * the solve their poses are fitted with the calibration fixed and their
   * reprojection error is reported separately. Used by runHeadless and
   * runAll; the init_opt button ignores it.
   *
   * @param n Hold out frames with index % n == n - 1; 0 disables, else >= 2.
   */
  void setHoldoutEvery(int n) {
    BASALT_ASSERT(n == 0 || n >= 2);
    holdout_every_ = n;
  }

  /**
   * @brief Add frames the first guess left out, after the first solve.
   *
   * A frame enters the solve only when a first-guess pose explains
   * MIN_CORNERS of its corners, and the first guess has no distortion. With
   * this on, runHeadless and runAll compute those poses again with the
   * solved lens, add the frames that now qualify and solve again. A camera
   * still needs MIN_USED_FRAMES_PER_CAM frames for the first solve.
   *
   * @param on true to turn it on; off by default.
   */
  void setReadmitFrames(bool on) { readmit_frames_ = on; }

  /**
   * @brief Compute the first-guess poses again with the current lens, for
   * the marks overlay() draws.
   *
   * Only the marks change: the poses the solve and the buttons read, the
   * pose cache file and every saved result stay as the run left them.
   * Nothing happens without a calibration or corners.
   */
  void redrawFirstGuess();

  /**
   * @brief Choose how many pinhole-radtan8 distortion terms are estimated.
   *
   * 8 estimates k1, k2, p1, p2, k3, k4, k5, k6 (the default). 4 estimates
   * k1, k2, p1, p2 and holds k3 to k6 at exactly zero. Used by runHeadless
   * and runAll, and with 4 every camera must be pinhole-radtan8.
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
   * changing or 6 passes. Held-out frames are never rejected. Used by
   * runHeadless and runAll.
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
   * @brief Choose the image topics of a ROS 2 bag to calibrate.
   *
   * Call before the dataset is loaded. The dataset stamp records the list,
   * so a corner cache made for other topics is refused.
   *
   * @param topics image topics, camera ids in this order; empty reads every
   * image topic in alphabetical order. A list given for another dataset
   * type, or naming a topic the bag does not have, makes the load fail.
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

  /**
   * @brief Use a recording that is in memory already for the next load,
   * instead of reading it again.
   *
   * @param dataset the whole recording of dataset_path, read with the topics
   * set here and with no image skipped. Its RAM is reserved already.
   */
  void shareRecording(VioDatasetPtr dataset) {
    BASALT_ASSERT(dataset && skip_images == 1);
    shared_dataset_ = std::move(dataset);
  }

  /**
   * @brief Run every calibration stage in order, without the GUI or from
   * runAll.
   *
   * Loads the dataset, detects corners (unless cached), initialises
   * intrinsics, poses and extrinsics, optimises until converged or
   * max_iterations is reached, saves the calibration and writes
   * per_image_reprojection.csv and run_status.json, in a RunFolder and as
   * copies in the result path. The files of an earlier run stay until then.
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
  /// @brief Every stage of runHeadless, without its message about old files.
  /// @param max_iterations as for runHeadless.
  /// @param[out] saved set to true once the result is kept.
  /// @return the runHeadless exit code.
  int runStages(int max_iterations, bool &saved);

  /// @brief True, after a message, when requestCancel was called.
  bool stoppedByCancel() const;

  /// @brief Last stage of runStages: score the held-out frames and save.
  /// @param max_iterations as for runHeadless.
  /// @param converged whether the solve converged.
  /// @param used_frames frames in the solve, per camera.
  /// @param[out] saved as for runStages.
  /// @return the runHeadless exit code.
  int saveRun(int max_iterations, bool converged,
              const std::vector<size_t> &used_frames, bool &saved);

  /// @brief Content of run_status.json; the parameters are members of it.
  std::string runStatusJson(int exit_code, bool converged,
                            bool holdout_converged,
                            const std::vector<size_t> &used_frames) const;

  /// @brief Write calibration.json, and calibration.yaml when asked.
  /// @param folder folder of an unfinished run, ending in a separator.
  /// @return false, after printing an error, when nothing was saved.
  [[nodiscard]] bool saveCalib(const std::string &folder) const;

  /// @brief Write the --cam-topics in use to CALIB_TOPICS_FILE; nothing when
  /// there are none.
  /// @param folder folder of an unfinished run, ending in a separator.
  /// @return false after printing an error.
  [[nodiscard]] bool recordCamTopics(const std::string &folder) const;

  /// @brief Load the calibration of cameraResultFolder into a new solver. A
  /// file that does not fit the dataset, or was made with other --cam-topics,
  /// is left out with a warning.
  void loadSavedCalib();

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

  /// @brief Frames of cam_id with MIN_CORNERS corners that are not held out,
  /// whether or not they got a first-guess pose.
  size_t countUsableFrames(size_t cam_id) const;

  /// @brief Compute first-guess poses with the current calibration and add
  /// the training frames that have none in the solve but now qualify.
  /// calib_init_poses is replaced in memory; the cache file is left alone.
  /// @return timestamps added; init() has been called when above 0.
  [[nodiscard]] size_t readmitFrames();

  /// @brief The readmit step of runStages: nothing when the option is off.
  /// @param max_iterations as for runHeadless.
  /// @param[in,out] converged result of the second solve when one ran.
  /// @param[in,out] used_frames recounted when frames were added.
  /// @return false when cancelled or the second solve failed.
  [[nodiscard]] bool readmitAndResolve(int max_iterations, bool &converged,
                                       std::vector<size_t> &used_frames);

  /// @brief Add one timestamp to the solve: its pose from the camera with
  /// the most first-guess inliers, and the corners of every camera with
  /// MIN_CORNERS.
  /// @param poses first-guess poses to choose from.
  /// @return false, with nothing added, when no camera has MIN_CORNERS
  /// inliers.
  bool addFrameFromPoses(int64_t t_ns, const CalibInitPoseMap &poses);

  /// @brief Fill frames_usable_, see countUsableFrames.
  /// @param num_cams cameras in the solve.
  void countUsableFramesPerCamera(size_t num_cams);

  /// @brief Whether cam_id has MIN_USED_FRAMES_PER_CAM frames in the
  /// optimisation; prints an error when not.
  bool hasEnoughFrames(size_t cam_id) const;

  /// @brief True when the frame at this dataset index is held out.
  bool isHoldoutIndex(size_t frame_index) const {
    return holdout_every_ > 0 &&
           frame_index % static_cast<size_t>(holdout_every_) ==
               static_cast<size_t>(holdout_every_ - 1);
  }

  /// @brief Add the held-out frames to the solver and fill
  /// holdout_frames_usable_. A frame without a first-guess pose is tried
  /// with the solved calibration.
  /// @return frames added.
  [[nodiscard]] size_t addHoldoutFrames();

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
  [[nodiscard]] bool solveToConvergence(int max_iterations, bool &converged);

  /// What a training solve started from or ended on.
  struct SolveState {
    Calibration<double> calib;
    Eigen::aligned_map<int64_t, Sophus::SE3d> poses;
    LmStopRule stop_rule = LmStopRule::NONE;
    double stop_lambda = 0;
    double cost = 0;    //!< robust cost of the last step, see last_cost_
    double corners = 0; //!< corners in that cost, see last_cost_corners_
    std::pair<double, double> damping{0, 0};  //!< solver damping to go on with
  };

  /// @brief Copy the calibration, the solver's poses and the stop values.
  [[nodiscard]] SolveState solveState() const;

  /// @brief Put a state from solveState back into the solver. The frames in
  /// the problem must be the ones it was taken with.
  void restoreSolveState(const SolveState &state);

  /// @brief Whether the two-stage retry applies: eight terms asked for and
  /// every camera pinhole-radtan8.
  [[nodiscard]] bool solvesEightRadtanTerms() const;

  /// @brief Solve again from the start values with k3 to k6 held, then with
  /// them free, after an eight-term solve that did not converge. The retry is
  /// kept when it ends on a lower cost over no fewer corners; otherwise the
  /// solver gets the first result back.
  /// @param max_iterations cap of each of the two solves, above 0.
  /// @param[in] start state before the first solve.
  /// @param[in,out] converged false on entry; true when the retry is kept
  /// and converged.
  /// @return false when the run was cancelled.
  [[nodiscard]] bool retryRadtan8InTwoStages(int max_iterations,
                                             const SolveState &start,
                                             bool &converged);

  /// @brief The first solve of runStages, with the two-stage retry when it
  /// applies and the solve did not converge.
  /// @param max_iterations as for runHeadless.
  /// @param[out] converged true when the result in the solver converged.
  /// @return false when the cost is not finite or the run was cancelled.
  [[nodiscard]] bool solveWithRadtan8Retry(int max_iterations,
                                           bool &converged);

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
  [[nodiscard]] bool rejectAndRefit(int max_iterations, bool &converged);

  /// @brief The "reject" member of run_status.json, with its leading comma.
  std::string rejectStatusJson() const;

  /// Action of a button: 0, or 1 when it could not do its work.
  using ButtonAction = std::function<int(CamCalib &)>;

  /// @brief Every button with its action, in display order. The one
  /// list behind buttonNames() and pressButton().
  static const std::vector<std::pair<std::string, ButtonAction>> &buttons();

  /// @brief Wait for a running corner detection to end.
  void waitForDetection();

  /// @brief The load_dataset button: loadDataset, then leave out caches whose
  /// stamp is not this dataset's. @return 1 when no dataset was loaded.
  int guiLoadDataset();

  /// @brief The init_cam_intr button. @return 1 when there are no corners, a
  /// camera got no usable intrinsics, or a camera model is unknown.
  int guiInitCamIntrinsics();

  /// @brief Whether the solver holds the model asked for in cam_types for
  /// every camera; prints an error when not.
  bool camTypesAreKnown() const;

  /// @brief The init_opt button: drop the solver's measurements, then
  /// initOptimization with every option that belongs to run_all switched
  /// off. Poses keep their values. @return 0, or 1 when there is no
  /// calibration or no initial pose, or a camera has too few usable frames;
  /// optimize stays refused after 1.
  int guiInitOptimization();

  /// @brief The compute_vign button. @return 1 when there is no
  /// calibration, dataset or vignette projection.
  int guiComputeVign();

  /// @brief Leave the solver consistent with the files after runHeadless.
  /// After exit code 1 the solver and the projections are dropped. After a
  /// held-out fit the solver gets the saved calibration and training poses
  /// back.
  /// @param exit_code what runHeadless returned.
  /// @return exit_code.
  int finishRunAll(int exit_code);

  /// @brief Copy the solver's poses into saved_poses_ before the held-out
  /// fit adds its frames; finishRunAll puts them back.
  void keepTrainPoses();

  /// @brief Body of the detection thread: detect, write the corner cache
  /// and the dataset stamp. Sets detect_failed_ instead of throwing; when
  /// detection or the cache write fails the corners are dropped and an
  /// older cache is left as it was. When the stamp cannot be written the
  /// new cache is removed, so no cache stays beside a stamp that is not its
  /// own; a removal that fails is reported.
  void detectAndCacheCorners();

  /// @brief True when the solver has a calibration object.
  bool hasCalib() const;

  /// @brief True when the solver has a calibration that passes
  /// basalt::calibIsUsable.
  bool calibIsUsable() const;

  /// @brief True when at least one frame has a detected corner.
  bool detectedAnyCorner() const;

  /// @brief The save_calib button. @return 1 when the calibration is not
  /// usable (calibIsUsable) or could not be written.
  int guiSaveCalib();

  /// @brief True when the result path has a corner or pose cache but no
  /// dataset stamp.
  bool cacheHasNoStamp() const;

  /// @brief True when the stamp beside the caches is this dataset's.
  bool cacheStampMatches() const;

  /// @brief Write the dataset stamp next to the caches.
  /// @param report print an error when it cannot be written.
  /// @return true when written.
  bool writeDatasetStamp(bool report) const;

  /// @brief True, after printing why, when init_opt has not been pressed
  /// since the calibration was last loaded, reset, or saved by run_all.
  bool manualSolveIsLocked();

  static constexpr size_t RANSAC_THRESHOLD = 10;

  // typedef Calibration::Ptr CalibrationPtr;

  VioDatasetPtr vio_dataset;
  VioDatasetPtr shared_dataset_;  //!< from shareRecording, until the next load
  // CalibrationPtr calib;

  bool refuse_low_ram_ = false;  //!< set by setRefuseLowRam()

  CalibCornerMap calib_corners;
  CalibCornerMap calib_corners_rejected;
  CalibInitPoseMap calib_init_poses;
  /// First-guess poses with the solved lens, read by overlay() alone; empty
  /// until redrawFirstGuess, and again once calib_init_poses changes.
  CalibInitPoseMap first_guess_view_;

  std::shared_ptr<std::thread> processing_thread;

  std::shared_ptr<PosesOptimization> calib_opt;
  /// What saveRun saved, kept while the held-out fit changes the solver's own.
  std::shared_ptr<Calibration<double>> saved_calib_;
  /// Training poses of the saved result, kept and dropped with saved_calib_.
  Eigen::aligned_map<int64_t, Sophus::SE3d> saved_poses_;

  std::map<TimeCamId, ProjectedCornerData> reprojected_corners;
  std::map<TimeCamId, ProjectedCornerData> reprojected_vignette;
  std::map<TimeCamId, std::vector<double>> reprojected_vignette_error;
  std::shared_ptr<const VignettePlot> vignette_plot_;  //!< see vignettePlot()

  std::string dataset_path;
  std::string dataset_type;

  AprilGrid april_grid;

  std::string cache_path;
  std::string cache_dataset_name;

  int skip_images;

  std::vector<std::string> cam_types;

  bool show_gui;
  bool save_yaml_;

  std::vector<std::string> cam_topics_;  //!< empty = every image topic
  std::string imu_topic_;  //!< empty = the reader's choice
  int holdout_every_ = 0;                        //!< 0 = no held-out frames
  int radtan8_terms_ = 8;  //!< distortion terms estimated, 8 or 4
  /// Timestamps held out. Ordered, so the held-out poses and measurements
  /// are added in the same order on every run.
  std::set<int64_t> holdout_frames_;
  size_t holdout_frames_usable_ = 0;  //!< held out, MIN_CORNERS on any camera
  size_t holdout_frames_fitted_ = 0;  //!< of those, in the held-out error
  double reject_px_at_800_ = 0.0;  //!< 0 = no rejection
  /// Training frames the rejection scores, in solver order.
  std::vector<TimeCamId> reject_frames_;
  CornerRejection rejection_;  //!< what the current solve leaves out
  /// Last pose of each frame dropped whole, so it can be scored and return.
  Eigen::aligned_map<int64_t, Sophus::SE3d> dropped_poses_;
  int reject_passes_ = 0;       //!< refits done by rejectAndRefit
  bool reject_stable_ = false;  //!< rejected set stopped changing
  std::vector<size_t> frames_usable_;  //!< per camera, see countUsableFrames
  bool readmit_frames_ = false;  //!< see setReadmitFrames
  size_t frames_readmitted_ = 0;  //!< timestamps readmitFrames added
  /// Test that ended the last training solve, NONE at the iteration cap.
  LmStopRule stop_rule_ = LmStopRule::NONE;
  double stop_lambda_ = 0;  //!< damping of that solve's last increment
  double last_cost_ = 0;    //!< robust cost at that solve's last step
  double last_cost_corners_ = 0;  //!< corners that cost was summed over
  enum class TwoStage { NOT_TRIED, KEPT, NOT_KEPT };
  TwoStage radtan8_two_stage_ = TwoStage::NOT_TRIED;  //!< of the last run
  std::vector<double> train_errors_px_;    //!< per-corner, filled by report
  std::vector<double> holdout_errors_px_;  //!< per-corner, filled by report
  std::function<void()> corners_ready_observer_;  //!< may be empty
  bool blocking_detect_ = false;  //!< detectCorners waits; set by runAll
  /// The last detection threw or could not write its cache or stamp.
  /// Written on the detection thread.
  std::atomic<bool> detect_failed_{false};
  /// init_opt has run since the calibration was last replaced.
  bool solver_ready_ = false;
  /// The intrinsics started from a calibration.json without a topic record, so
  /// nobody knows its topics. Solving does not clear this: opt_intr may be off.
  bool topics_unknown_ = false;

  const size_t MIN_CORNERS = 15;

  /// A camera needs this many frames in the solve.
  static constexpr size_t MIN_USED_FRAMES_PER_CAM = 3;

  /// Solver options.
  CamSolverOptions solver_opts_;
};

}  // namespace basalt
