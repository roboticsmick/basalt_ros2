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

#include <pangolin/var/var.h>
#include <pangolin/display/image_view.h>
#include <pangolin/gl/gldraw.h>
#include <pangolin/image/image.h>
#include <pangolin/image/image_io.h>
#include <pangolin/image/typed_image.h>
#include <pangolin/pangolin.h>

#include <Eigen/Dense>

#include <atomic>
#include <functional>
#include <iostream>
#include <limits>
#include <set>
#include <string>
#include <unordered_set>
#include <utility>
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
  /// @brief Read the grid, create cache_path if missing and, with a window,
  /// open it. The dataset is read by load_dataset, and the solver is set up
  /// by init_opt or run_all.
  /// @param dataset_path recording to read: folder or bag file.
  /// @param dataset_type reader for it, as --dataset-type.
  /// @param aprilgrid_path grid description JSON.
  /// @param cache_path result folder, also holding the corner caches.
  /// @param cache_dataset_name file name stem of the caches, as --cache-name.
  /// @param skip_images as --skip-images.
  /// @param cam_types camera model of each camera, as --cam-types.
  /// @param show_gui false for a run with no buttons: no window, and corner
  /// detection finishes before its call returns.
  /// @param save_yaml also write calibration.yaml, the format
  /// visual_odometer_node reads.
  /// @param open_window false for --gui-quit: the buttons behave as with
  /// show_gui, but no window or plot is made. Ignored without show_gui.
  CamCalib(const std::string &dataset_path, const std::string &dataset_type,
           const std::string &aprilgrid_path, const std::string &cache_path,
           const std::string &cache_dataset_name, int skip_images,
           const std::vector<std::string> &cam_types, bool show_gui = true,
           bool save_yaml = false, bool open_window = true);

  ~CamCalib();

  void initGui();

  /// Upper bound on optimiser iterations of one solve in runHeadless and
  /// runAll; the solve normally converges in tens.
  static constexpr int MAX_OPT_ITERATIONS = 200;

  /**
   * @brief Run the whole calibration from the GUI, as the run_all button.
   *
   * Does what runHeadless does, with the same checks, options and output
   * files, and leaves the result on screen. The solver sliders are set back
   * to their defaults first. Blocks until the run ends. Afterwards optimize and
   * opt_until_converge are refused until init_opt is pressed.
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
   * @brief Do what a click on one GUI button does, without the click.
   *
   * For scripted runs and tests (--gui-press).
   *
   * Waits for corner detection to end before it returns, which a click
   * does not.
   *
   * @param name one of buttonNames().
   * @return 0 when the action did its work, 1 when it could not or the name
   * is unknown, and for run_all the runAll exit code. detect_corners gives 1
   * when no corner was found or the corner cache or the dataset stamp
   * could not be written.
   */
  int pressButton(const std::string &name);

  /// @brief Names of the panel buttons, in display order, without "ui.".
  static const std::vector<std::string> &buttonNames();

  /// @brief Fit the vignette of every camera, keep it in the calibration and
  /// write it as PNG files. Needs a solved calibration.
  /// @return false, after printing an error, when an optical centre is far
  /// outside its image or a file could not be written.
  bool computeVign();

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

  /// @brief Read the dataset and its caches, dropping what an earlier load,
  /// solve or detection left. No dataset is left when it is refused.
  void loadDataset();

  void optimize();

  bool optimizeWithParam(bool print_info,
                         std::map<std::string, double> *stats = nullptr);

  void drawImageOverlay(pangolin::View &v, size_t cam_id);

  bool hasCorners() const;

  void setOptIntrinsics(bool opt) { solver_opts_.opt_intr = opt; }

  /// @brief Refuse a load that needs more than the free RAM, as a window
  /// does, also without a window (the browser app).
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

  /// @brief Bind a window's solver option widgets to the fields of opts.
  /// @param opts options the widgets read and write; Pangolin keeps a
  /// reference to them until the process ends.
  /// @param prefix widget name prefix, "ui" for the window's panel.
  /// @throws std::runtime_error when a widget of that name exists already.
  /// @note The panel lists widgets in registration order, so call this before
  /// initGui, which adds the buttons after these.
  static void attachSolverOptions(CamSolverOptions &opts,
                                  const std::string &prefix) {
    // WHY: Attach throws when the name exists, and Pangolin keeps a reference
    // to the field until the process ends. Only one calibrator with a window
    // may exist per process, which holds for both executables.
    pangolin::Var<double>::Attach(prefix + ".huber_thresh", opts.huber_thresh,
                                  0.1, 10.0);
    pangolin::Var<bool>::Attach(prefix + ".opt_intr", opts.opt_intr, false,
                                true);
    pangolin::Var<bool>::Attach(prefix + ".opt_until_converge",
                                opts.opt_until_convg, false, true);
    pangolin::Var<double>::Attach(prefix + ".stop_thresh", opts.stop_thresh,
                                  1e-10, 0.01, true);
  }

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

  /// @brief Frame chosen on the slider, put back into its range first.
  size_t shownFrame();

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

  /// @brief Whether cam_id has MIN_USED_FRAMES_PER_CAM frames in the
  /// optimisation; prints an error when not.
  bool hasEnoughFrames(size_t cam_id) const;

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
  [[nodiscard]] bool solveToConvergence(int max_iterations, bool &converged);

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

  /// Action of a panel button: 0, or 1 when it could not do its work.
  using ButtonAction = std::function<int(CamCalib &)>;

  /// @brief Every panel button with its action, in display order. The one
  /// list behind initGui(), buttonNames() and pressButton().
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

  /// @brief Leave the GUI consistent with the files after runHeadless.
  /// After exit code 1 the solver and the projections are dropped. After a
  /// held-out fit the solver gets the saved calibration back.
  /// @param exit_code what runHeadless returned.
  /// @return exit_code.
  int finishRunAll(int exit_code);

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

  /// @brief True, after printing why and unticking opt_until_converge, when
  /// init_opt has not been pressed since the calibration was last loaded,
  /// reset, or saved by run_all.
  bool manualSolveIsLocked();

 public:

 private:
  static constexpr int UI_WIDTH = 300;

  static constexpr size_t RANSAC_THRESHOLD = 10;

  // typedef Calibration::Ptr CalibrationPtr;

  VioDatasetPtr vio_dataset;
  // CalibrationPtr calib;

  bool refuse_low_ram_ = false;  //!< set by setRefuseLowRam()

  CalibCornerMap calib_corners;
  CalibCornerMap calib_corners_rejected;
  CalibInitPoseMap calib_init_poses;

  std::shared_ptr<std::thread> processing_thread;

  std::shared_ptr<PosesOptimization> calib_opt;
  /// What saveRun saved, kept while the held-out fit changes the solver's own.
  std::shared_ptr<Calibration<double>> saved_calib_;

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
  /// The Pangolin window and its plots exist. False with show_gui for
  /// --gui-press with --gui-quit: the buttons behave as in the window, but
  /// nothing is drawn.
  bool window_;
  bool save_yaml_;

  std::vector<std::string> cam_topics_;  //!< empty = every image topic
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
  bool blocking_detect_ = false;  //!< detectCorners waits; set by runAll
  /// The last detection threw or could not write its cache or stamp.
  /// Written on the detection thread.
  std::atomic<bool> detect_failed_{false};
  /// init_opt has run since the calibration was last replaced.
  bool solver_ready_ = false;
  /// The intrinsics started from a calibration.json without a topic record, so
  /// nobody knows its topics. Solving does not clear this: opt_intr may be off.
  bool topics_unknown_ = false;
  /// The detection thread owns the corner maps while this is true.
  std::atomic<bool> detecting_{false};

  const size_t MIN_CORNERS = 15;

  /// A camera needs this many frames in the solve.
  static constexpr size_t MIN_USED_FRAMES_PER_CAM = 3;

  //////////////////////

  pangolin::Var<int> show_frame;

  pangolin::Var<bool> show_corners;
  pangolin::Var<bool> show_corners_rejected;
  pangolin::Var<bool> show_init_reproj;
  pangolin::Var<bool> show_opt;
  pangolin::Var<bool> show_vign;
  pangolin::Var<bool> show_ids;

  /// Solver options. With a window, its sliders and tick boxes edit these.
  CamSolverOptions solver_opts_;

  std::shared_ptr<pangolin::Plotter> vign_plotter;
  std::shared_ptr<pangolin::Plotter> polar_plotter;
  std::shared_ptr<pangolin::Plotter> azimuth_plotter;

  std::vector<pangolin::Colour> cam_colors;

  pangolin::View *img_view_display = nullptr;

  std::vector<std::shared_ptr<pangolin::ImageView>> img_view;

  pangolin::DataLog vign_data_log;

  std::vector<std::shared_ptr<pangolin::DataLog>> polar_data_log,
      azimuth_data_log;
};

}  // namespace basalt
