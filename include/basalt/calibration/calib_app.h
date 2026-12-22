/**
 * @file calib_app.h
 * @brief One calibration session for the browser app: the camera step, then
 * the camera-IMU step, run on a worker thread with a progress record.
 */
#pragma once

#include <atomic>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <streambuf>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

namespace basalt {

class CamCalib;
class CamImuCalib;

/// @brief The settings of one session, from the command line or the page.
struct CalibAppConfig {
  std::string dataset_path;    ///< recording: bag file or folder, EuRoC folder
  std::string dataset_type;    ///< as --dataset-type
  std::string aprilgrid_path;  ///< grid description JSON
  std::string result_path;     ///< result folder, ends with '/'
  std::vector<std::string> cam_types;   ///< lens model per camera
  std::vector<std::string> cam_topics;  ///< ROS 2 image topics, may be empty
  std::string cam_cache_name = "calib-cam";      ///< camera step caches
  std::string imu_cache_name = "calib-cam-imu";  ///< camera-IMU step caches
  int skip_images = 1;     ///< as --skip-images
  bool save_yaml = false;  ///< also write calibration.yaml
  int holdout_every = 0;   ///< as --holdout-every
  int radtan8_terms = 8;   ///< as --radtan8-terms
  double reject_px = 0.0;  ///< as --reject-px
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
/// @param j the page's object; missing keys keep the value in config.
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
/// @return {"rows": [...], "pass": bool}; each row has name, value, unit,
/// target and grade ("pass", "amber", "fail" or "info").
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
  /// @param[out] error why it did not start.
  /// @return false when a job runs already or the settings are incomplete,
  /// or for "save" when the last camera-IMU step did not end
  /// finished_not_saved.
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

  /// @brief The camera step; also keeps its recording for the IMU step.
  int runCameraStep(const CalibAppConfig &config);

  /// @brief The camera-IMU step, sharing the camera step's recording when
  /// the settings match.
  int runImuStep(const CalibAppConfig &config);

  /// @brief Save the camera-IMU result the last step kept but did not save.
  /// @param config settings of the job, for re-reading the result folder.
  /// @return 0 saved, 1 nothing to save or the save failed.
  int saveKeptImuResult(const CalibAppConfig &config);

  /// @brief Re-read the status files of both steps from the result folder.
  void refreshResults(const CalibAppConfig &config);

  /// @brief Estimate the RAM a run of the recording in config needs, for
  /// the page's RAM row. Reads the recording's metadata, so it runs outside
  /// mutex_ and only when the recording or its topics change.
  void refreshRam(const CalibAppConfig &config);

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

  std::atomic<bool> running_{false};
  std::atomic<uint64_t> version_{1};
  std::mutex worker_mutex_;  ///< guards worker_ between start and join
  std::thread worker_;

  // Owned by the worker thread while running_; the server never reads them.
  std::unique_ptr<CamCalib> cam_;
  std::unique_ptr<CamImuCalib> imu_;
  std::string cam_session_key_;  ///< settings the camera recording came from

  /// Copies std::cout and std::cerr into addLogLine.
  class Tee;
  std::unique_ptr<Tee> out_tee_;
  std::unique_ptr<Tee> err_tee_;
};

}  // namespace basalt
