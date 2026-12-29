/**
 * @file calib_app.h
 * @brief One calibration session for the browser app: the camera step, then
 * the camera-IMU step, run on a worker thread with a progress record.
 */
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <streambuf>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

namespace basalt {

class CamCalib;
class CamImuCalib;
class VioDataset;
struct CalibOverlay;
struct VignettePlot;

/// @brief Smallest reject_px other than 0, for --reject-px and the page.
///
/// WHY: the number is scaled by image height / 800 before use. A subnormal
/// number scales to 0 on a small image and stops the camera step at the
/// assert in selectRejectedCorners; 1e-6 px is far below any real limit.
constexpr double MIN_REJECT_PX = 1e-6;

/// @brief The settings of one session, from the command line or the page.
struct CalibAppConfig {
  std::string dataset_path;    ///< recording: bag file or folder, EuRoC folder
  std::string dataset_type;    ///< as --dataset-type
  std::string aprilgrid_path;  ///< grid description JSON
  std::string result_path;     ///< result folder, ends with '/'
  std::vector<std::string> cam_types;   ///< lens model per camera
  std::vector<std::string> cam_topics;  ///< ROS 2 image topics, may be empty
  std::string imu_topic;  ///< ROS 2 IMU topic, empty = the reader's choice
  std::string cam_cache_name = "calib-cam";      ///< camera step caches
  std::string imu_cache_name = "calib-cam-imu";  ///< camera-IMU step caches
  int skip_images = 1;     ///< as --skip-images
  bool save_yaml = false;  ///< also write calibration.yaml
  int holdout_every = 0;   ///< as --holdout-every, used while holdout_on
  int radtan8_terms = 8;   ///< as --radtan8-terms
  double reject_px = 0.0;  ///< as --reject-px, used while reject_on
  /// The page's tick boxes: when false the run leaves the option out and the
  /// number is only kept for the next time the box is ticked.
  bool holdout_on = false;
  bool reject_on = false;  ///< as holdout_on, for reject_px
  bool readmit_frames = false;  ///< as --readmit-frames
  /// accelerometer noise, gyroscope noise, accelerometer bias and gyroscope
  /// bias standard deviations, the order CamImuCalib takes.
  std::vector<double> imu_noise = {0.02, 0.0005, 0.001, 0.0001};
  bool continue_to_imu = true;  ///< RUN ALL goes on to the camera-IMU step
  bool grid_confirmed = false;  ///< the user ticked "matches the board"
  int start_tab = 1;            ///< 1 cameras, 2 camera + IMU
};

/// @brief Config as JSON for the page.
nlohmann::json configToJson(const CalibAppConfig &config);

/// @brief Read the fields the page may set from JSON.
/// @param j the page's object; missing keys keep the value in config, except
/// that `reject_px` or `holdout_every` sent without `reject_on` or
/// `holdout_on` sets that box to "number above 0".
/// @param[in,out] config updated in place.
/// @param[out] error why a value was refused.
/// @return false, with config unchanged, when a value has the wrong type or
/// range.
bool configFromJson(const nlohmann::json &j, CalibAppConfig &config,
                    std::string &error);

/// @brief Pass and amber limits of the results table, owner 2026-12-17.
struct ResultLimits {
  static constexpr double CAMERA_MEAN_PX = 1.0;   ///< pass below
  static constexpr double CAMERA_IDEAL_PX = 0.5;  ///< ideal below
  static constexpr double CAMERA_RMS_PX = 1.0;    ///< amber above, no gate
  static constexpr double IMU_MEAN_PX = 2.0;      ///< pass below
  static constexpr double IMU_AMBER_PX = 1.0;     ///< amber from here
  static constexpr double GRAVITY = 9.81;         ///< m/s^2
  static constexpr double GRAVITY_TOL = 0.15;     ///< m/s^2
};

/// @brief Grade a step's status file against ResultLimits.
/// @param status run_status.json or run_status_imu.json, parsed.
/// @param imu true for the camera-IMU step.
/// @return {"rows": [...], "pass": bool, "missed": [...]}; each row has name,
/// value, unit, target and grade ("pass", "amber", "fail" or "info"), and
/// the Rejected corners and Held-out error rows can have a note (string);
/// missed lists in words each limit that was not met.
nlohmann::json gradeResult(const nlohmann::json &status, bool imu);

/**
 * @brief The browser app's session: both calibration steps on one recording.
 *
 * One job runs at a time on a worker thread, which owns the calibrators. The
 * server thread reads only the progress record and the log, both under
 * the mutex, and copies of the results once a job ends. While a CalibApp
 * exists, std::cout and std::cerr also go to its log.
 */
class CalibApp {
 public:
  /// @brief Start a session; std::cout and std::cerr also go to its log
  /// from here on. Reads the results already in the result folder.
  /// @param config settings from the command line, possibly empty.
  explicit CalibApp(CalibAppConfig config);
  /// @brief Cancel and wait for a running job, then give the streams back.
  ~CalibApp();
  CalibApp(const CalibApp &) = delete;
  CalibApp &operator=(const CalibApp &) = delete;

  /// @brief The settings, copied.
  CalibAppConfig config() const;

  /// @brief Replace the settings from the page.
  /// @param j fields to change, see configFromJson.
  /// @param[out] error why they were refused.
  /// @return false while a job runs, or when a value is refused.
  bool updateConfig(const nlohmann::json &j, std::string &error);

  /// @brief Start a job.
  /// @param what "camera", "imu" or "all" (camera, then camera-IMU when
  /// continue_to_imu, the recording has IMU data and the camera step passed),
  /// or "save": keep a camera-IMU result that finished without converging.
  /// It is saved marked not converged, so it grades as a missed limit.
  /// Or "press:<step>:<button>": one button of "Single steps", with step
  /// "camera" or "imu" and a button from "single" in state().
  /// Or "preview": load the recording and show its pictures and IMU readings
  /// with no marks. It needs a recording and nothing else, and a camera step
  /// on the same recording then uses it without reading it again.
  /// Or "vignette": fit the vignette of every camera on the camera step of
  /// this session and write its PNG files; no calibration file is written
  /// and no step state changes.
  /// @param[out] error why it did not start.
  /// @return false when a job runs already or the settings are incomplete,
  /// for "save" when the last camera-IMU step did not end
  /// finished_not_saved, or for "vignette" when this session holds no solved
  /// camera step.
  bool start(const std::string &what, std::string &error);

  /// @brief Ask the running job to stop between frames or iterations. It
  /// then saves nothing.
  void cancel();

  /// @brief Wait for the running job, if any, to end.
  void join();

  /// @brief True while a job runs.
  bool running() const { return running_; }

  /// @brief Progress, step states, results and settings for the page, and
  /// "ram": known (the recording's size could be estimated), needed (bytes
  /// the run needs, when known) and available (MemAvailable now).
  nlohmann::json state() const;

  /// @brief Data of a step's plots beyond the solver error.
  /// @param step "camera" or "imu".
  /// @return for "camera", "Error by angle" and "Error by direction": per
  /// camera and plot the bin centres in degrees ("x"), the mean error in px
  /// of each bin ("mean", null for an empty bin) and its corner count ("n");
  /// and after a vignette job "vignette": per camera the brightness against
  /// the distance from the optical centre in px ("value") and the samples
  /// fitted at each distance ("n").
  /// For "imu", readings against the fitted motion: under "imu" the times in
  /// seconds ("t") and "accel" and "gyro", each with "raw" and "fit" as x, y
  /// and z; under "pose" the image times ("t"), "measured" and "fit"
  /// positions in m and "rotation_error_deg". A value that does not exist is
  /// null, so "fit" is all null before a solve. Null when the step has no
  /// such plots: no solve for "camera", no IMU readings for "imu".
  nlohmann::json plots(const std::string &step) const;

  /// @brief Marks of one picture of the image view.
  /// @param step "camera" or "imu".
  /// @param frame frame number, from 0.
  /// @param cam camera number, from 0.
  /// @return corners, first guess, solved points and how the frame took part
  /// in the solve, in full-size image pixels; null when the step has nothing
  /// to show or frame or cam is out of range.
  nlohmann::json frameMarks(const std::string &step, size_t frame,
                            size_t cam) const;

  /// @brief One picture of the recording the image view shows, as JPEG.
  /// @param frame frame number, from 0.
  /// @param cam camera number, from 0.
  /// @param[out] jpeg the picture, at most FRAME_MAX_WIDTH wide.
  /// @param[out] full_width width of the picture in the recording, px.
  /// @param[out] full_height height of the picture in the recording, px.
  /// @return false when no recording is held, frame or cam is out of range
  /// or the picture cannot be read.
  bool frameJpeg(size_t frame, size_t cam, std::string &jpeg, int &full_width,
                 int &full_height) const;

  /// Widest picture frameJpeg sends; larger ones are scaled down.
  static constexpr int FRAME_MAX_WIDTH = 1600;
  /// Encoded pictures kept, so stepping back does not decode again.
  static constexpr size_t FRAME_CACHE_SIZE = 64;

  /// @brief Counts every change to state(), so the event stream sends only
  /// news.
  uint64_t version() const { return version_; }

  /// @brief Log lines after the one numbered from.
  /// @param from the last line number the caller has, 0 for none.
  /// @param[out] last the number of the last line returned.
  /// @return at most MAX_LOG_LINES lines.
  std::vector<std::string> logSince(uint64_t from, uint64_t &last) const;

  /// @brief Record one line of the programs' output; also updates progress.
  /// Called by the stream tee from any thread.
  void addLogLine(const std::string &line);

  /// Lines kept for the page's log drawer and a lost-server report.
  static constexpr size_t MAX_LOG_LINES = 2000;

 private:
  /// @brief Body of the worker thread.
  void runJob(const std::string &what, CalibAppConfig config);

  /// @brief Record how the camera step ended, and why RUN ALL stops there.
  /// @param what the job: "camera" or "all".
  /// @param config the job's settings.
  /// @param code the camera step's exit code.
  /// @param has_imu the recording has IMU data.
  /// @return true when the job goes on to the camera-IMU step.
  bool recordCameraStep(const std::string &what, const CalibAppConfig &config,
                        int code, bool has_imu);

  /// @brief The camera step; also keeps its recording for the IMU step.
  int runCameraStep(const CalibAppConfig &config);

  /// @brief The camera-IMU step, sharing the camera step's recording when
  /// the settings match.
  int runImuStep(const CalibAppConfig &config);

  /// @brief Save the camera-IMU result the last step kept but did not save.
  /// @param config settings of the job, for re-reading the result folder.
  /// @return 0 saved, 1 nothing to save or the save failed.
  /// @brief Whether a "save" or "vignette" job, or a press, fits what the
  /// app holds now; true for every other job.
  /// @param press the press what stands for, null when it is none.
  /// @param[out] error why not.
  /// @pre mutex_ is held.
  bool jobFitsStateLocked(const std::string &what, const nlohmann::json &press,
                          std::string &error) const;
  /// @brief Set progress for a job that starts now.
  /// @param press the press what stands for, null when it is none.
  /// @pre mutex_ is held.
  void markJobStartedLocked(const std::string &what,
                            const nlohmann::json &press);
  /// @brief Name the step the solver's lines belong to and clear its
  /// counters and plot history.
  /// @pre mutex_ is held.
  void resetStepProgressLocked(const std::string &step,
                               const std::string &stage);
  int saveKeptImuResult(const CalibAppConfig &config);
  /// @brief The vignette job: fit the vignette on the camera calibrator of
  /// this session and keep its curves for the plot.
  /// @return 0, or 1 after an error message.
  int runVignette();
  /// @brief A "Single steps" press: one button of the step's calibrator.
  /// load_dataset makes the calibrator first; any other button needs it.
  /// The step then reads not_run and the results are read from the files
  /// again; progress "press" holds what the press did.
  /// @param press "step" and "button", from the job name.
  /// @param config the settings the job started with.
  /// @return the button's exit code: 0, 1 after an error message, or 2 when
  /// the camera-IMU optimize did not converge.
  int runPress(const nlohmann::json &press, const CalibAppConfig &config);
  /// @brief The preview job, see start().
  /// @param config the settings the job started with.
  /// @return 0, or 1 after an error message.
  int runPreview(const CalibAppConfig &config);
  /// @brief The recording on show from a preview, when a run with these
  /// settings would read the same one.
  /// @return null when it would not, or when there is no preview.
  [[nodiscard]] std::shared_ptr<VioDataset> previewedRecording(
      const CalibAppConfig &config) const;
  /// @brief Drop both calibrators and the views, then make the camera
  /// calibrator with the settings of the page. A previewed recording is
  /// handed to it; otherwise nothing is loaded yet.
  /// @param config the settings the job started with.
  void makeCameraCalibrator(const CalibAppConfig &config);
  /// @brief Make the camera-IMU calibrator with the settings of the page; it
  /// shares the camera step's recording and corners when they are those of
  /// this recording. Nothing is loaded yet.
  /// @param config the settings the job started with.
  void makeImuCalibrator(const CalibAppConfig &config);

  /// @brief Re-read the status files of both steps from the result folder.
  void refreshResults(const CalibAppConfig &config);

  /// @brief Estimate the RAM a run of the recording in config needs, for
  /// the page's RAM row. Reads the recording's metadata, so it runs outside
  /// mutex_ and only when the recording or its topics change.
  void refreshRam(const CalibAppConfig &config);

  /// @brief Give the image view a step's marks and the recording they
  /// belong to. Called on the worker thread.
  /// @param imu false for the camera step, true for the camera-IMU step.
  /// @param overlay the marks; never changed afterwards.
  /// @param dataset the recording the pictures come from.
  void publishView(bool imu, std::shared_ptr<const CalibOverlay> overlay,
                   std::shared_ptr<VioDataset> dataset);

  /// @brief Take both steps' marks and the recording away from the image
  /// view.
  // WHY: the view shares the recording with the calibrator; kept across a
  // new load it would hold the old recording in RAM beside the new one.
  void dropViews();

  /// @brief Take the camera-IMU step's marks away and keep the camera
  /// step's and the recording, for a step that runs on the same recording.
  void dropImuView();

  /// @brief Change the progress record under the mutex.
  void setStage(const std::string &step, const std::string &stage);

  /// @brief Parse a line into the progress record. Needs mutex_ held.
  void classifyLine(const std::string &line);

  mutable std::mutex mutex_;  ///< guards everything below it
  CalibAppConfig config_;
  nlohmann::json progress_;   ///< job, step, stage, counts, last error
  nlohmann::json results_;    ///< camera and imu status files, graded
  nlohmann::json ram_;        ///< known, and needed bytes when known
  std::string stall_key_;     ///< stallKey of the step that left finished_not_saved
  std::deque<std::pair<uint64_t, std::string>> log_;
  uint64_t log_count_ = 0;
  /// Marks for the image view, camera step then camera-IMU step; null
  /// when a step has nothing to show.
  std::array<std::shared_ptr<const CalibOverlay>, 2> view_;
  /// The recording the view's pictures come from. Only read after its load.
  std::shared_ptr<VioDataset> view_dataset_;
  /// Frames of view_dataset_ with an image of every camera, when known.
  std::optional<size_t> view_paired_frames_;
  /// recordingKey of the preview on show; empty when a step made the views.
  std::string preview_key_;
  /// Curves of the last vignette job; null before one, after a failed one
  /// and after dropViews.
  std::shared_ptr<const VignettePlot> vignette_;
  uint64_t vignette_id_ = 0;  ///< counts every change of vignette_
  uint64_t view_id_ = 0;  ///< counts every change of the views
  uint64_t view_dataset_id_ = 0;  ///< counts changes of view_dataset_

  mutable std::mutex frame_mutex_;  ///< guards the two below
  /// An encoded picture and its size in the recording.
  struct CachedFrame {
    std::string jpeg;
    int full_width = 0;
    int full_height = 0;
  };
  /// Keyed by frame number and camera.
  mutable std::map<std::pair<size_t, size_t>, CachedFrame> frame_cache_;
  mutable std::deque<std::pair<size_t, size_t>> frame_cache_order_;
  /// view_dataset_id_ of the recording the cache was made from.
  mutable uint64_t frame_cache_view_ = 0;

  std::atomic<bool> running_{false};
  std::atomic<uint64_t> version_{1};
  std::mutex worker_mutex_;  ///< guards worker_ between start and join
  std::thread worker_;

  // Owned by the worker thread while running_; the server never reads them.
  std::unique_ptr<CamCalib> cam_;
  std::unique_ptr<CamImuCalib> imu_;
  std::string cam_session_key_;  ///< settings the camera recording came from
  /// Result folder the camera calibrator was made with; guarded by mutex_.
  std::string cam_result_path_;
  /// Settings each calibrator was made with, empty when there is none or it
  /// was made before the other was replaced; guarded by mutex_.
  std::string cam_made_key_;
  std::string imu_made_key_;

  /// Copies std::cout and std::cerr into addLogLine.
  class Tee;
  std::unique_ptr<Tee> out_tee_;
  std::unique_ptr<Tee> err_tee_;
};

}  // namespace basalt
