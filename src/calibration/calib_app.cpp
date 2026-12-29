/**
 * @file calib_app.cpp
 * @brief The browser app's session: settings, jobs on a worker thread,
 * progress parsed from the calibrators' own output, graded results.
 */
#include <basalt/calibration/calib_app.h>

#include <basalt/calibration/calib_browse.h>
#include <basalt/calibration/calibration_helper.h>
#include <basalt/calibration/cam_calib.h>
#include <basalt/calibration/cam_imu_calib.h>
#include <basalt/io/dataset_io.h>
#include <basalt/utils/assert.h>
#include <basalt/utils/filesystem.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iostream>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <sys/stat.h>

namespace basalt {

namespace {

/// Longest line kept in the log; the solver prints matrices on many short
/// lines, so this only bounds a damaged stream.
constexpr size_t MAX_LINE_CHARS = 4000;

/// Lens models the camera step knows, from --cam-types.
const std::vector<std::string> &knownCamTypes() {
  static const std::vector<std::string> types = {
      "pinhole", "pinhole-radtan8", "ds", "kb4", "eucm", "ucm"};
  return types;
}

/// @brief Read a JSON file.
/// @return the object, or null when the file is missing or not JSON.
nlohmann::json readJsonFile(const std::string &path) {
  // Status files are a few hundred bytes; a larger one is not ours.
  constexpr uintmax_t MAX_BYTES = 64 * 1024;
  std::error_code ec;
  if (!fs::is_regular_file(path, ec) || fs::file_size(path, ec) > MAX_BYTES) {
    return nullptr;
  }
  std::ifstream is(path);
  if (!is.good()) return nullptr;
  try {
    return nlohmann::json::parse(is);
  } catch (const std::exception &) {
    return nullptr;
  }
}

/// @brief The number after key in line, e.g. "mean reprojection 0.27".
/// @return NAN when key is not in line.
double numberAfter(const std::string &line, const std::string &key) {
  const size_t at = line.find(key);
  if (at == std::string::npos) return NAN;
  return std::strtod(line.c_str() + at + key.size(), nullptr);
}

/// @brief A number field, NaN when it is missing, null or not a number.
// WHY: a run with no usable corners writes "mean_px": null, and value()
// threw on it, which ended the app at its start.
double num(const nlohmann::json &j, const char *key) {
  if (!j.is_object() || !j.contains(key) || !j[key].is_number()) return NAN;
  return j[key].get<double>();
}

/// @brief A true or false field, fallback when it is missing or not a bool.
bool flag(const nlohmann::json &j, const char *key, bool fallback) {
  if (!j.is_object() || !j.contains(key) || !j[key].is_boolean()) {
    return fallback;
  }
  return j[key].get<bool>();
}

/// @brief A count field as text, "0" when it is missing or not a number.
std::string countText(const nlohmann::json &j, const char *key) {
  const double value = num(j, key);
  // NaN and out-of-range values must not reach the cast.
  if (!(value >= 0 && value < 1e15)) return "0";
  return std::to_string(static_cast<long long>(value));
}

/// @brief A limit as text for a reason, e.g. 1, 0.15 or 9.81.
std::string limitText(double limit) {
  char text[32];
  std::snprintf(text, sizeof(text), "%g", limit);
  return text;
}

/// @brief One row of the results table.
nlohmann::json row(const std::string &name, double value,
                   const std::string &unit, const std::string &target,
                   const std::string &grade) {
  return {{"name", name},     {"value", value}, {"unit", unit},
          {"target", target}, {"grade", grade}};
}

/// @brief Everything that decides what a load of the recording holds.
std::string recordingKey(const CalibAppConfig &c) {
  std::string key = c.dataset_path + '\n' + c.dataset_type + '\n' +
                    std::to_string(c.skip_images);
  for (const std::string &topic : c.cam_topics) key += '\n' + topic;
  key += "\nimu " + c.imu_topic;
  return key;
}

/// @brief Settings that decide which recording and corners the camera step
/// holds, so the IMU step shares them only when they match.
std::string sessionKey(const CalibAppConfig &c) {
  return recordingKey(c) + "\ngrid " + c.aprilgrid_path;
}

/// @brief Modification time of a file in seconds since 1970, 0 when it is
/// missing.
// WHY: fs::last_write_time counts from the file clock's own epoch, which the
// page showed as a date in 1822.
int64_t fileTime(const std::string &path) {
  struct stat st {};
  if (stat(path.c_str(), &st) != 0) return 0;
  return static_cast<int64_t>(st.st_mtime);
}

}  // namespace

nlohmann::json configToJson(const CalibAppConfig &c) {
  return {{"dataset_path", c.dataset_path},
          {"dataset_type", c.dataset_type},
          {"aprilgrid_path", c.aprilgrid_path},
          {"result_path", c.result_path},
          {"cam_types", c.cam_types},
          {"cam_topics", c.cam_topics},
          {"imu_topic", c.imu_topic},
          {"skip_images", c.skip_images},
          {"save_yaml", c.save_yaml},
          {"holdout_every", c.holdout_every},
          {"holdout_on", c.holdout_on},
          {"radtan8_terms", c.radtan8_terms},
          {"reject_px", c.reject_px},
          {"reject_on", c.reject_on},
          {"readmit_frames", c.readmit_frames},
          {"imu_noise", c.imu_noise},
          {"continue_to_imu", c.continue_to_imu},
          {"grid_confirmed", c.grid_confirmed},
          {"start_tab", c.start_tab}};
}

namespace {

/// @brief Copy the string fields the page may set.
bool stringsFromJson(const nlohmann::json &j, CalibAppConfig &c) {
  for (const char *key : {"dataset_path", "dataset_type", "aprilgrid_path",
                          "result_path"}) {
    if (j.contains(key) && !j[key].is_string()) return false;
  }
  for (const char *key : {"dataset_path", "aprilgrid_path", "result_path"}) {
    if (!j.contains(key)) continue;
    const std::string v = j[key];
    // Relative paths would resolve against wherever the program started.
    if (!v.empty() && (v[0] != '/' || v.find('\0') != std::string::npos)) {
      return false;
    }
  }
  if (j.contains("dataset_path")) c.dataset_path = j["dataset_path"];
  if (j.contains("dataset_type")) {
    // WHY: the reader factory aborts on an unknown type, which ended the app
    // at the next run.
    static const std::vector<std::string> types = {
        "euroc", "bag2", "rosbag2", "mcap", "db3", "uzh", "kitti"};
    const std::string t = j["dataset_type"];
    // Empty: nothing chosen yet, the app started with no arguments.
    if (!t.empty() && std::find(types.begin(), types.end(), t) == types.end()) {
      return false;
    }
    c.dataset_type = t;
  }
  if (j.contains("aprilgrid_path") && j["aprilgrid_path"] != c.aprilgrid_path) {
    c.aprilgrid_path = j["aprilgrid_path"];
    // WHY: the wrong grid scales the baseline with no error, so another grid
    // must be confirmed again; the page did this, other clients did not.
    c.grid_confirmed = false;
  }
  if (j.contains("result_path")) {
    c.result_path = j["result_path"];
    if (!c.result_path.empty() && c.result_path.back() != '/') {
      c.result_path += '/';
    }
  }
  return true;
}

/// @brief Copy a list of strings, at most 16.
bool stringListFromJson(const nlohmann::json &j, const char *key,
                        std::vector<std::string> &out) {
  if (!j.contains(key)) return true;
  constexpr size_t MAX_CAMS = 16;
  if (!j[key].is_array() || j[key].size() > MAX_CAMS) return false;
  std::vector<std::string> list;
  for (const auto &item : j[key]) {
    if (!item.is_string()) return false;
    list.push_back(item);
  }
  out = list;
  return true;
}

/// @brief A whole number from j[key] into out; false for a float or another
/// type. WHY: get<int>() truncated 2.7 to 2, and a cast of 1e20 is undefined.
bool intFromJson(const nlohmann::json &j, const char *key, int &out) {
  if (!j.contains(key)) return true;
  const nlohmann::json &v = j.at(key);
  if (!v.is_number_integer() || v.get<int64_t>() < INT32_MIN ||
      v.get<int64_t>() > INT32_MAX) {
    return false;
  }
  out = static_cast<int>(v.get<int64_t>());
  return true;
}

/// @brief The range checks of configFromJson.
bool configInRange(const CalibAppConfig &c, std::string &error) {
  for (const std::string &type : c.cam_types) {
    const auto &known = knownCamTypes();
    if (std::find(known.begin(), known.end(), type) == known.end()) {
      error = "unknown lens model '" + type + "'";
      return false;
    }
  }
  if (c.radtan8_terms != 4 && c.radtan8_terms != 8) {
    error = "radtan8_terms must be 4 or 8";
    return false;
  }
  // Same limits as --reject-px; see MIN_REJECT_PX.
  if (!(c.reject_px >= 0 && c.reject_px <= 1000) ||
      (c.reject_px > 0 && c.reject_px < MIN_REJECT_PX)) {
    error = "reject_px must be 0, or a number from 1e-6 to 1000";
    return false;
  }
  // Same rule as --holdout-every: one frame in one is every frame.
  if (c.holdout_every < 0 || c.holdout_every == 1 || c.holdout_every > 100000) {
    error = "holdout_every must be 0, or 2 to 100000";
    return false;
  }
  // WHY: an option that is on needs a number the run can use; 0 would run
  // without it while the page shows the box ticked.
  if (c.reject_on && !(c.reject_px > 0)) {
    error = "reject_px must be above 0 when reject_on is set";
    return false;
  }
  if (c.holdout_on && c.holdout_every < 2) {
    error = "holdout_every must be 2 or more when holdout_on is set";
    return false;
  }
  if (c.imu_noise.size() != 4) {
    error = "imu_noise needs four values";
    return false;
  }
  for (const double v : c.imu_noise) {
    // Same rule as basalt_calibrate_imu: zero, inf or NaN switch terms off.
    if (!std::isfinite(v) || v <= 0) {
      error = "the IMU noise values must be finite and above 0";
      return false;
    }
  }
  return true;
}

/// @brief Settings that made a camera-IMU result; SAVE keeps it only while
/// they are unchanged.
std::string stallKey(const CalibAppConfig &c) {
  std::string key = sessionKey(c) + '\n' + c.result_path + '\n' +
                    (c.save_yaml ? "yaml" : "json");
  for (const double v : c.imu_noise) key += '\n' + std::to_string(v);
  return key;
}

/// @brief Everything the camera calibrator is made from: a press on one made
/// with other settings would work on, and write into, what the page no
/// longer shows.
std::string cameraKey(const CalibAppConfig &c) {
  std::string key = sessionKey(c) + '\n' + c.result_path + '\n' +
                    (c.save_yaml ? "yaml" : "json") + '\n' +
                    std::to_string(c.radtan8_terms) + '\n' +
                    std::to_string(c.reject_on ? c.reject_px : 0.0) + '\n' +
                    std::to_string(c.holdout_on ? c.holdout_every : 0) + '\n' +
                    (c.readmit_frames ? "readmit" : "");
  for (const std::string &type : c.cam_types) key += '\n' + type;
  return key;
}

/// @brief Whether the settings are complete enough to start a job.
/// @param press pressOf(what).
/// @param[out] error why not.
bool jobIsComplete(const std::string &what, const nlohmann::json &press,
                   const CalibAppConfig &c, std::string &error) {
  // The pictures are looked at before the grid and the folder are settled.
  if (what == "preview") {
    if (!c.dataset_path.empty() && !c.dataset_type.empty()) return true;
    error = "choose a recording first";
    return false;
  }
  if (what != "camera" && what != "imu" && what != "all" && what != "save" &&
      what != "vignette" && press.is_null()) {
    error = "unknown step '" + what + "'";
    return false;
  }
  const bool loads_cameras =
      what == "camera" || what == "all" ||
      (!press.is_null() && press["step"] == "camera" &&
       press["button"] == "load_dataset");
  if (c.dataset_path.empty() || c.dataset_type.empty() ||
      c.aprilgrid_path.empty() || c.result_path.empty()) {
    error = "choose a recording, a grid and a result folder first";
    return false;
  }
  if (loads_cameras && c.cam_types.empty()) {
    error = "choose at least one camera";
    return false;
  }
  // WHY: the camera step fails on this pair only after it has loaded the
  // recording, with an error that names a command line flag.
  if (loads_cameras && c.radtan8_terms == 4 &&
      std::any_of(c.cam_types.begin(), c.cam_types.end(),
                  [](const std::string &t) { return t != "pinhole-radtan8"; })) {
    error = "Lens terms 4 needs the pinhole-radtan8 lens model for every camera";
    return false;
  }
  if (!c.grid_confirmed) {
    error = "confirm that the grid matches the board you filmed";
    return false;
  }
  return true;
}

/// @brief Reads the tick box of an option that also has a number.
/// @param j the request.
/// @param on_key name of the tick box.
/// @param number_key name of the option's number.
/// @param number_set true when the number, after this request, is above 0.
/// @param[in,out] on the tick box; unchanged when j has neither key.
/// @throws nlohmann::json::exception when the tick box is not a boolean.
// WHY: callers that send the number alone (scripts, an older page) have no
// tick box; for them a number above 0 meant "on".
void optionOnFromJson(const nlohmann::json &j, const char *on_key,
                      const char *number_key, bool number_set, bool &on) {
  if (j.contains(on_key)) {
    on = j.at(on_key).get<bool>();
  } else if (j.contains(number_key)) {
    on = number_set;
  }
}

}  // namespace

bool configFromJson(const nlohmann::json &j, CalibAppConfig &config,
                    std::string &error) {
  CalibAppConfig c = config;
  error = "a setting has the wrong type, or a path is not absolute";
  if (!j.is_object() || !stringsFromJson(j, c) ||
      !stringListFromJson(j, "cam_types", c.cam_types) ||
      !stringListFromJson(j, "cam_topics", c.cam_topics)) {
    return false;
  }
  if (j.contains("imu_topic")) {
    constexpr size_t MAX_TOPIC = 256;
    if (!j["imu_topic"].is_string()) return false;
    c.imu_topic = j["imu_topic"].get<std::string>();
    // WHY: the session key separates its parts with line ends, and a ROS 2
    // topic name cannot hold whitespace.
    if (c.imu_topic.size() > MAX_TOPIC ||
        std::any_of(c.imu_topic.begin(), c.imu_topic.end(),
                    [](unsigned char ch) { return std::isspace(ch) != 0; })) {
      return false;
    }
  }
  try {
    if (j.contains("save_yaml")) c.save_yaml = j.at("save_yaml").get<bool>();
    if (j.contains("continue_to_imu"))
      c.continue_to_imu = j.at("continue_to_imu").get<bool>();
    if (j.contains("grid_confirmed"))
      c.grid_confirmed = j.at("grid_confirmed").get<bool>();
    if (j.contains("readmit_frames"))
      c.readmit_frames = j.at("readmit_frames").get<bool>();
    if (!intFromJson(j, "radtan8_terms", c.radtan8_terms) ||
        !intFromJson(j, "holdout_every", c.holdout_every)) {
      return false;
    }
    if (j.contains("reject_px")) c.reject_px = j.at("reject_px").get<double>();
    optionOnFromJson(j, "reject_on", "reject_px", c.reject_px > 0, c.reject_on);
    optionOnFromJson(j, "holdout_on", "holdout_every", c.holdout_every > 0,
                     c.holdout_on);
    if (j.contains("imu_noise"))
      c.imu_noise = j.at("imu_noise").get<std::vector<double>>();
    // A new grid is never confirmed in the request that sets it.
    if (j.contains("aprilgrid_path") && c.aprilgrid_path != config.aprilgrid_path) {
      c.grid_confirmed = false;
    }
  } catch (const std::exception &) {
    return false;
  }
  if (!configInRange(c, error)) return false;
  config = c;
  error.clear();
  return true;
}

namespace {

/// @brief Row for the lowest share of usable frames a camera solved on.
/// Not a gate. No row for a report without well-formed counts.
/// @param status run_status.json, parsed.
/// @param[out] rows gets the row.
void addFramesUsedRow(const nlohmann::json &status, nlohmann::json &rows) {
  if (!status.contains("frames_used") || !status.contains("frames_usable")) {
    return;
  }
  const nlohmann::json &used = status["frames_used"];
  const nlohmann::json &usable = status["frames_usable"];
  if (!used.is_array() || !usable.is_array() || used.size() != usable.size()) {
    return;
  }
  double lowest = 100;
  for (size_t c = 0; c < used.size(); c++) {
    if (!used[c].is_number_unsigned() || !usable[c].is_number_unsigned()) {
      return;
    }
    const size_t n_used = used[c].get<size_t>();
    const size_t n_usable = usable[c].get<size_t>();
    if (n_usable == 0 || n_used > n_usable) return;
    lowest = std::min(lowest, 100.0 * n_used / n_usable);
  }
  if (used.empty()) return;
  nlohmann::json line = row("Frames used", lowest, "%", "not a gate", "info");
  if (num(status, "frames_readmitted") > 0) {
    line["note"] = countText(status, "frames_readmitted") +
                   " frame(s) added on the retry";
  }
  rows.push_back(line);
}

/// @brief The "Frames used", "Rejected corners" and "Held-out error" rows
/// of a camera result, the last two for the options that were on in the run.
/// @param status run_status.json, parsed.
/// @param[out] rows gets the rows.
/// @param[out] missed gets the reason when the rejected set did not settle.
/// @return false when the rejected set did not settle.
bool gradeCameraOptions(const nlohmann::json &status, nlohmann::json &rows,
                        nlohmann::json &missed) {
  addFramesUsedRow(status, rows);
  bool settled = true;
  if (status.contains("reject") && status["reject"].is_object()) {
    const nlohmann::json &r = status["reject"];
    settled = flag(r, "stable", false);
    const std::string refits = countText(r, "refits") + " refit(s)";
    nlohmann::json line =
        row("Rejected corners", num(r, "corners_rejected"), "corners",
            "settles", settled ? "pass" : "fail");
    line["note"] =
        countText(r, "frames_dropped") + " frame(s) dropped, " +
        (settled ? "settled after " : "not settled after ") + refits;
    rows.push_back(line);
    if (!settled) {
      missed.push_back("the rejected corners did not settle in " + refits);
    }
  }
  if (status.contains("holdout") && status["holdout"].is_object()) {
    // NOTE: not a gate. The held-out fit runs after the result is written,
    // so it cannot change the saved calibration or the exit code.
    const bool fitted = flag(status, "holdout_converged", true);
    nlohmann::json line =
        row("Held-out error", num(status["holdout"], "mean_px"), "px",
            "not a gate", fitted ? "info" : "amber");
    const double held = num(status, "holdout_frames");
    const double in_fit = num(status, "holdout_frames_fitted");
    if (!fitted) {
      line["note"] = "the held-out fit did not converge";
    } else if (in_fit >= 0 && in_fit < held) {
      line["note"] = "from " + countText(status, "holdout_frames_fitted") +
                     " of " + countText(status, "holdout_frames") +
                     " held-out frame(s)";
    }
    rows.push_back(line);
  }
  return settled;
}

}  // namespace

nlohmann::json gradeResult(const nlohmann::json &status, bool imu) {
  using L = ResultLimits;
  nlohmann::json rows = nlohmann::json::array();
  nlohmann::json missed = nlohmann::json::array();
  if (!status.is_object()) {
    return {{"rows", rows}, {"pass", false}, {"missed", missed}};
  }
  const nlohmann::json stats =
      imu ? status
          : (status.contains("train") ? status["train"] : nlohmann::json::object());
  const double mean = num(stats, "mean_px");
  bool pass = std::isfinite(mean);
  if (!pass) missed.push_back("the result has no mean error");
  if (imu) {
    const std::string grade = !(mean < L::IMU_MEAN_PX) ? "fail"
                              : mean >= L::IMU_AMBER_PX ? "amber"
                                                        : "pass";
    rows.push_back(row("Mean error", mean, "px", "< 2.0", grade));
    const double g = num(status, "gravity_m_s2");
    const bool g_ok = std::fabs(g - L::GRAVITY) <= L::GRAVITY_TOL;
    rows.push_back(row("Gravity", g, "m/s2", "9.81 +- 0.15", g_ok ? "pass" : "fail"));
    if (pass && grade == "fail") {
      missed.push_back("the mean error is not under " +
                       limitText(L::IMU_MEAN_PX) + " px");
    }
    if (!g_ok) {
      missed.push_back("gravity is not within " + limitText(L::GRAVITY_TOL) +
                       " m/s2 of " + limitText(L::GRAVITY));
    }
    pass = pass && grade != "fail" && g_ok;
  } else {
    const bool mean_ok = mean < L::CAMERA_MEAN_PX;
    rows.push_back(row("Mean error", mean, "px", "< 1.0",
                       mean_ok ? "pass" : "fail"));
    const double rms = num(stats, "rms_px");
    rows.push_back(row("RMS error", rms, "px", "not a gate",
                       rms > L::CAMERA_RMS_PX ? "amber" : "info"));
    if (pass && !mean_ok) {
      missed.push_back("the mean error is not under " +
                       limitText(L::CAMERA_MEAN_PX) + " px");
    }
    // WHY: a rejected set that did not settle saves with exit 2, and every
    // row still read PASS, so nothing on the page said which limit it was.
    const bool settled = gradeCameraOptions(status, rows, missed);
    pass = pass && mean_ok && settled;
  }
  const bool converged = flag(status, "converged", false);
  rows.push_back(row("Converged", converged ? 1 : 0, "", "yes",
                     converged ? "pass" : "fail"));
  if (!converged) missed.push_back("the solve did not converge");
  return {{"rows", rows}, {"pass", pass && converged}, {"missed", missed}};
}

/// Copies one standard stream into CalibApp::addLogLine, line by line, and
/// still writes everything to the terminal.
class CalibApp::Tee : public std::streambuf {
 public:
  Tee(std::ostream &stream, CalibApp &app)
      : stream_(stream), app_(app), original_(stream.rdbuf()) {
    stream_.rdbuf(this);
  }
  ~Tee() override { stream_.rdbuf(original_); }
  Tee(const Tee &) = delete;
  Tee &operator=(const Tee &) = delete;

 protected:
  int overflow(int c) override {
    if (c == traits_type::eof()) return 0;
    const std::lock_guard<std::mutex> lock(mutex_);
    original_->sputc(static_cast<char>(c));
    put(static_cast<char>(c));
    return c;
  }
  std::streamsize xsputn(const char *s, std::streamsize n) override {
    const std::lock_guard<std::mutex> lock(mutex_);
    original_->sputn(s, n);
    for (std::streamsize i = 0; i < n; ++i) put(s[i]);
    return n;
  }
  int sync() override {
    const std::lock_guard<std::mutex> lock(mutex_);
    return original_->pubsync();
  }

 private:
  void put(char c) {
    // "\r" ends the detector's progress lines, which overwrite each other.
    if (c == '\n' || c == '\r') {
      if (!line_.empty()) app_.addLogLine(line_);
      line_.clear();
    } else if (line_.size() < MAX_LINE_CHARS) {
      line_ += c;
    }
  }

  std::ostream &stream_;
  CalibApp &app_;
  std::streambuf *original_;
  std::mutex mutex_;  ///< several threads print at once during detection
  std::string line_;
};

CalibApp::CalibApp(CalibAppConfig config) : config_(std::move(config)) {
  progress_ = {{"job", "idle"},           {"step", ""},
               {"stage", ""},             {"camera_state", "not_run"},
               {"imu_state", "not_run"},  {"exit_code", nullptr},
               {"detect_done", 0},        {"detect_total", 0},
               {"iteration", 0},          {"pass", 1},
               {"mean_px", nullptr},      {"last_error", ""},
               {"stopped_reason", ""},    {"started_at", 0},
               {"has_imu", nullptr},      {"imu_step_skipped", false},
               {"what", ""},              {"vignette_state", "none"},
               {"vignette_error", ""},
               {"press", nullptr},        {"press_error", ""},
               {"history", nlohmann::json::array()}};
  results_ = {{"camera", nullptr}, {"imu", nullptr}};
  ram_ = {{"known", false}, {"needed", 0}, {"available", 0}};
  refreshResults(config_);
  out_tee_ = std::make_unique<Tee>(std::cout, *this);
  err_tee_ = std::make_unique<Tee>(std::cerr, *this);
  refreshRam(config_);
}

CalibApp::~CalibApp() {
  cancel();
  join();
  // The calibrators print while they are destroyed; the tees go last.
  imu_.reset();
  cam_.reset();
  err_tee_.reset();
  out_tee_.reset();
}

CalibAppConfig CalibApp::config() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return config_;
}

bool CalibApp::updateConfig(const nlohmann::json &j, std::string &error) {
  CalibAppConfig changed;
  bool new_folder = false;
  bool new_recording = false;
  // Swapped out under the lock and let go after it, as in publishView.
  std::array<std::shared_ptr<const CalibOverlay>, 2> old_views;
  std::shared_ptr<VioDataset> old_dataset;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (running_) {
      error = "a run is in progress";
      return false;
    }
    const std::string folder = config_.result_path;
    const CalibAppConfig before = config_;
    if (!configFromJson(j, config_, error)) return false;
    new_folder = config_.result_path != folder;
    new_recording = config_.dataset_path != before.dataset_path ||
                    config_.dataset_type != before.dataset_type ||
                    config_.cam_topics != before.cam_topics;
    if (new_folder) {
      // The states belong to the old folder's results.
      progress_["camera_state"] = "not_run";
      progress_["imu_state"] = "not_run";
    }
    // WHY: SAVE after another recording, grid, noise or file format was
    // chosen wrote the earlier step's result as if it were this one's.
    if (progress_["imu_state"] == "finished_not_saved" &&
        stallKey(config_) != stall_key_) {
      progress_["imu_state"] = "not_run";
    }
    if (!preview_key_.empty() && preview_key_ != recordingKey(config_)) {
      // WHY: no later step is sure to follow a preview, so its pictures and
      // its RAM have to go here.
      old_views.swap(view_);
      old_dataset.swap(view_dataset_);
      view_paired_frames_.reset();
      preview_key_.clear();
      ++view_dataset_id_;
      ++view_id_;
      releaseLargeRunLock();
    }
    // The outcome of a preview belongs to the recording it was of.
    if (new_recording && progress_["what"] == "preview") progress_["what"] = "";
    changed = config_;
    ++version_;
  }
  // Freed before the RAM of the new recording is worked out.
  for (std::shared_ptr<const CalibOverlay> &view : old_views) view.reset();
  old_dataset.reset();
  // Outside the lock: reading the folder or the recording may print.
  if (new_folder) refreshResults(changed);
  // The figure leaves detection out when the folder holds saved corners.
  if (new_recording || new_folder) refreshRam(changed);
  return true;
}

void CalibApp::cancel() {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (running_) requestCancel();
}

void CalibApp::join() {
  const std::lock_guard<std::mutex> lock(worker_mutex_);
  if (worker_.joinable()) worker_.join();
}

namespace {

/// @brief Points as [[x, y], ...] with two decimals, which keeps the answer
/// short; a mark is drawn several pixels wide.
nlohmann::json pointsJson(const std::vector<OverlayPoint> &points) {
  nlohmann::json out = nlohmann::json::array();
  for (const OverlayPoint &p : points) {
    out.push_back({std::round(static_cast<double>(p[0]) * 100.0) / 100.0,
                   std::round(static_cast<double>(p[1]) * 100.0) / 100.0});
  }
  return out;
}

/// @brief The buttons "Single steps" offers for a step, in display order.
// NOTE: run_all has its own button on the page; the motion capture buttons
// are not offered.
const std::vector<std::string> &singleButtons(bool imu) {
  static const auto pick = [](const std::vector<std::string> &all) {
    std::vector<std::string> out;
    for (const std::string &name : all) {
      if (name != "run_all" && name != "init_mocap" &&
          name != "save_mocap_calib") {
        out.push_back(name);
      }
    }
    return out;
  };
  static const std::vector<std::string> camera = pick(CamCalib::buttonNames());
  static const std::vector<std::string> both = pick(CamImuCalib::buttonNames());
  return imu ? both : camera;
}

/// @brief The press a job name stands for.
/// @param what "press:<step>:<button>", step "camera" or "imu".
/// @return "step" and "button", or null when what is no press or names a
/// button that "Single steps" does not offer.
nlohmann::json pressOf(const std::string &what) {
  static const std::string prefix = "press:";
  if (what.rfind(prefix, 0) != 0) return nullptr;
  const size_t colon = what.find(':', prefix.size());
  if (colon == std::string::npos) return nullptr;
  const std::string step = what.substr(prefix.size(), colon - prefix.size());
  const std::string button = what.substr(colon + 1);
  if (step != "camera" && step != "imu") return nullptr;
  const std::vector<std::string> &names = singleButtons(step == "imu");
  if (std::find(names.begin(), names.end(), button) == names.end()) {
    return nullptr;
  }
  return {{"step", step}, {"button", button}};
}

/// @brief What the page needs to know about a step's marks.
nlohmann::json viewSummary(const std::shared_ptr<const CalibOverlay> &view) {
  if (!view) return nullptr;
  return {{"frames", view->timestamps.size()},
          {"cams", view->num_cams},
          {"solved", view->solved}};
}

/// @brief A series for the page: NaN becomes null, and values keep six
/// decimals, which is finer than a plot shows and a third of the text.
nlohmann::json seriesJson(const std::vector<double> &values) {
  nlohmann::json out = nlohmann::json::array();
  for (const double v : values) {
    if (std::isfinite(v)) {
      out.push_back(std::round(v * 1e6) / 1e6);
    } else {
      out.push_back(nullptr);
    }
  }
  return out;
}

/// @brief The x, y and z series of one quantity.
nlohmann::json axesJson(const MotionPlots::Axes &axes) {
  return nlohmann::json::array(
      {seriesJson(axes[0]), seriesJson(axes[1]), seriesJson(axes[2])});
}

/// @brief Readings against the fitted motion, see CalibApp::plots.
/// @return null when the recording has no IMU readings.
nlohmann::json motionJson(const MotionPlots &m) {
  if (m.imu_t_s.empty()) return nullptr;
  for (size_t k = 0; k < 3; k++) {
    BASALT_ASSERT(m.accel_raw[k].size() == m.imu_t_s.size() &&
                  m.accel_fit[k].size() == m.imu_t_s.size());
    BASALT_ASSERT(m.gyro_raw[k].size() == m.imu_t_s.size() &&
                  m.gyro_fit[k].size() == m.imu_t_s.size());
    BASALT_ASSERT(m.position_measured[k].size() == m.pose_t_s.size() &&
                  m.position_fit[k].size() == m.pose_t_s.size());
  }
  BASALT_ASSERT(m.rotation_error_deg.size() == m.pose_t_s.size());
  return {{"ok", true},
          {"imu",
           {{"t", seriesJson(m.imu_t_s)},
            {"accel",
             {{"raw", axesJson(m.accel_raw)}, {"fit", axesJson(m.accel_fit)}}},
            {"gyro",
             {{"raw", axesJson(m.gyro_raw)}, {"fit", axesJson(m.gyro_fit)}}}}},
          {"pose",
           {{"t", seriesJson(m.pose_t_s)},
            {"measured", axesJson(m.position_measured)},
            {"fit", axesJson(m.position_fit)},
            {"rotation_error_deg", seriesJson(m.rotation_error_deg)}}}};
}

/// @brief The vignette curves, see CalibApp::plots.
nlohmann::json vignetteJson(const VignettePlot &v) {
  BASALT_ASSERT(v.value.size() == v.samples.size());
  nlohmann::json cams = nlohmann::json::array();
  for (size_t cam = 0; cam < v.value.size(); cam++) {
    BASALT_ASSERT(v.value[cam].size() == v.samples[cam].size());
    cams.push_back({{"value", seriesJson(v.value[cam])}, {"n", v.samples[cam]}});
  }
  return cams;
}

/// @brief One plot's bins as bin centres, means and counts.
/// @param first_deg lower edge of bin 0, degrees.
template <size_t N>
nlohmann::json binsJson(const std::array<double, N> &sum,
                        const std::array<uint32_t, N> &num, double first_deg) {
  BASALT_ASSERT(N <= AngleErrorBins::DIRECTION_BINS);
  nlohmann::json x = nlohmann::json::array();
  nlohmann::json mean = nlohmann::json::array();
  nlohmann::json n = nlohmann::json::array();
  for (size_t i = 0; i < N; i++) {
    x.push_back(AngleErrorBins::centreDeg(i, first_deg));
    n.push_back(num[i]);
    if (num[i] > 0) {
      mean.push_back(sum[i] / static_cast<double>(num[i]));
    } else {
      mean.push_back(nullptr);
    }
  }
  return {{"x", std::move(x)}, {"mean", std::move(mean)}, {"n", std::move(n)}};
}

/// @brief One camera's picture as 8-bit grey JPEG, scaled to max_width.
/// @return false when the picture is empty or cannot be encoded.
bool encodeJpeg(const ManagedImage<uint16_t> &img, int max_width,
                std::string &jpeg) {
  BASALT_ASSERT(max_width > 0);
  if (img.w == 0 || img.h == 0 || img.ptr == nullptr) return false;
  const cv::Mat full(static_cast<int>(img.h), static_cast<int>(img.w), CV_16UC1,
                     img.ptr, img.pitch);
  cv::Mat grey;
  // Dividing by 256 maps the 16-bit range onto 8 bits; 8-bit recordings are
  // held shifted up by 8 bits, so they come back unchanged.
  full.convertTo(grey, CV_8UC1, 1.0 / 256.0);
  if (grey.cols > max_width) {
    const double scale = static_cast<double>(max_width) / grey.cols;
    // WHY: the page stretches the picture over the recording's full size.
    // A size, not a factor, makes the resize use that same stretch; a
    // factor leaves a part row at the bottom and marks there sit off.
    const int height = std::max(1, static_cast<int>(std::lround(grey.rows * scale)));
    cv::resize(grey, grey, cv::Size(max_width, height), 0, 0, cv::INTER_AREA);
  }
  std::vector<uchar> bytes;
  if (!cv::imencode(".jpg", grey, bytes, {cv::IMWRITE_JPEG_QUALITY, 85})) {
    return false;
  }
  jpeg.assign(bytes.begin(), bytes.end());
  return true;
}

}  // namespace

void CalibApp::publishView(bool imu, std::shared_ptr<const CalibOverlay> overlay,
                           std::shared_ptr<VioDataset> dataset) {
  BASALT_ASSERT(overlay != nullptr);
  // A step that loaded nothing has nothing to show.
  if (overlay->timestamps.empty() || dataset == nullptr) return;
  BASALT_ASSERT(overlay->num_cams == dataset->get_num_cams());
  // WHY: /api/frame takes a frame number and no step, so both steps' marks
  // must number the frames of the one recording kept here. Checked outside
  // mutex_: a failed assertion prints through the log copy, which takes it.
  bool one_recording = true;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    const std::shared_ptr<const CalibOverlay> &other = view_[imu ? 0 : 1];
    one_recording = other == nullptr ||
                    (view_dataset_ == dataset &&
                     other->timestamps == overlay->timestamps);
  }
  BASALT_ASSERT(one_recording);
  const std::optional<size_t> paired = dataset->framesWithAllCameras();
  // NOTE: the old marks and recording are let go after the unlock, so a
  // large free never holds up the event stream.
  const std::lock_guard<std::mutex> lock(mutex_);
  view_[imu ? 1 : 0].swap(overlay);
  if (view_dataset_ != dataset) ++view_dataset_id_;
  view_dataset_.swap(dataset);
  view_paired_frames_ = paired;
  ++view_id_;
  ++version_;
}

void CalibApp::dropViews() {
  std::array<std::shared_ptr<const CalibOverlay>, 2> old_views;
  std::shared_ptr<VioDataset> old_dataset;
  std::shared_ptr<const VignettePlot> old_vignette;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    old_views.swap(view_);
    old_vignette.swap(vignette_);
    progress_["vignette_state"] = "none";
    ++vignette_id_;
    old_dataset.swap(view_dataset_);
    view_paired_frames_.reset();
    preview_key_.clear();
    ++view_dataset_id_;
    ++view_id_;
    ++version_;
  }
  const std::lock_guard<std::mutex> lock(frame_mutex_);
  frame_cache_.clear();
  frame_cache_order_.clear();
}

void CalibApp::dropImuView() {
  std::shared_ptr<const CalibOverlay> old_view;
  bool has_recording = true;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (view_[1] == nullptr) return;
    has_recording = view_dataset_ != nullptr;
    old_view.swap(view_[1]);
    ++view_id_;
    ++version_;
  }
  // Marks are only ever published with their recording. Outside mutex_, as
  // in publishView.
  BASALT_ASSERT(has_recording);
}

nlohmann::json CalibApp::plots(const std::string &step) const {
  std::shared_ptr<const CalibOverlay> view;
  std::shared_ptr<const VignettePlot> vignette;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    view = view_[step == "imu" ? 1 : 0];
    vignette = vignette_;
  }
  if (!view) return nullptr;
  if (step == "imu") return motionJson(view->motion);
  if (view->angle_errors.empty()) return nullptr;
  BASALT_ASSERT(view->angle_errors.size() == view->num_cams);
  nlohmann::json cams = nlohmann::json::array();
  for (const AngleErrorBins &b : view->angle_errors) {
    cams.push_back(
        {{"angle",
          binsJson(b.angle_sum, b.angle_num, AngleErrorBins::ANGLE_FIRST_DEG)},
         {"direction", binsJson(b.direction_sum, b.direction_num,
                                AngleErrorBins::DIRECTION_FIRST_DEG)}});
  }
  nlohmann::json out = {{"ok", true},
                        {"bin_deg", AngleErrorBins::BIN_DEG},
                        {"cams", std::move(cams)}};
  if (vignette) out["vignette"] = vignetteJson(*vignette);
  return out;
}

nlohmann::json CalibApp::frameMarks(const std::string &step, size_t frame,
                                    size_t cam) const {
  std::shared_ptr<const CalibOverlay> view;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    view = view_[step == "imu" ? 1 : 0];
  }
  if (!view || frame >= view->timestamps.size() || cam >= view->num_cams) {
    return nullptr;
  }
  const FrameOverlay &f = view->at(frame, cam);
  BASALT_ASSERT(f.corners.size() == f.corner_ids.size());
  BASALT_ASSERT(f.solved.size() == f.solved_ids.size());
  const double mean = frameOverlayMeanPx(f);
  nlohmann::json out = {{"ok", true},
                        {"solved", view->solved},
                        {"has_pose", f.state.has_pose},
                        {"held_out", f.state.held_out},
                        {"dropped", f.state.dropped},
                        {"rejected", f.state.rejected},
                        {"corners", pointsJson(f.corners)},
                        {"ids", f.corner_ids},
                        {"detector_rejected", pointsJson(f.detector_rejected)},
                        {"first_guess", pointsJson(f.first_guess)},
                        {"solved_points", pointsJson(f.solved)},
                        {"solved_ids", f.solved_ids}};
  out["mean_px"] = nullptr;
  if (mean >= 0) out["mean_px"] = mean;
  return out;
}

bool CalibApp::frameJpeg(size_t frame, size_t cam, std::string &jpeg,
                         int &full_width, int &full_height) const {
  std::shared_ptr<VioDataset> dataset;
  uint64_t view_id = 0;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    dataset = view_dataset_;
    view_id = view_dataset_id_;
  }
  if (!dataset) return false;
  const std::pair<size_t, size_t> key(frame, cam);
  {
    const std::lock_guard<std::mutex> lock(frame_mutex_);
    if (frame_cache_view_ != view_id) {
      frame_cache_.clear();
      frame_cache_order_.clear();
      frame_cache_view_ = view_id;
    }
    const auto hit = frame_cache_.find(key);
    if (hit != frame_cache_.end()) {
      jpeg = hit->second.jpeg;
      full_width = hit->second.full_width;
      full_height = hit->second.full_height;
      return true;
    }
  }
  // NOTE: read without a lock on the recording. After its load both readers
  // only read, and corner detection already calls this from many threads.
  const std::vector<int64_t> &times = dataset->get_image_timestamps();
  if (frame >= times.size() || cam >= dataset->get_num_cams()) return false;
  const std::vector<ImageData> images = dataset->get_image_data(times[frame]);
  if (cam >= images.size() || !images[cam].img) return false;
  CachedFrame made;
  made.full_width = static_cast<int>(images[cam].img->w);
  made.full_height = static_cast<int>(images[cam].img->h);
  if (!encodeJpeg(*images[cam].img, FRAME_MAX_WIDTH, made.jpeg)) return false;
  BASALT_ASSERT(made.full_width > 0 && made.full_height > 0);
  jpeg = made.jpeg;
  full_width = made.full_width;
  full_height = made.full_height;

  const std::lock_guard<std::mutex> lock(frame_mutex_);
  // Another recording was published meanwhile: its cache is not this one's.
  if (frame_cache_view_ != view_id) return true;
  if (frame_cache_.emplace(key, std::move(made)).second) {
    frame_cache_order_.push_back(key);
  }
  if (frame_cache_order_.size() > FRAME_CACHE_SIZE) {
    frame_cache_.erase(frame_cache_order_.front());
    frame_cache_order_.pop_front();
  }
  return true;
}

nlohmann::json CalibApp::state() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return {{"progress", progress_},
          {"results", results_},
          {"single", {{"camera", singleButtons(false)},
                      {"imu", singleButtons(true)}}},
          {"view", {{"id", view_id_},
                    {"preview", !preview_key_.empty()},
                    {"paired_frames", view_paired_frames_
                                          ? nlohmann::json(*view_paired_frames_)
                                          : nlohmann::json()},
                    {"vignette_id", vignette_id_},
                    {"camera", viewSummary(view_[0])},
                    {"imu", viewSummary(view_[1])}}},
          {"config", configToJson(config_)},
          {"ram", {{"known", ram_["known"]},
                   {"needed", ram_["needed"]},
                   {"available", availableRamBytes()}}},
          {"running", running_.load()},
          {"version", version_.load()},
          {"log_count", log_count_}};
}

std::vector<std::string> CalibApp::logSince(uint64_t from,
                                            uint64_t &last) const {
  const std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> lines;
  last = from;
  for (const auto &entry : log_) {
    if (entry.first <= from) continue;
    lines.push_back(entry.second);
    last = entry.first;
  }
  return lines;
}

void CalibApp::addLogLine(const std::string &line) {
  // The page's address holds the token; the log drawer and a lost-server
  // report get pasted into bug reports, so it is masked there.
  std::string text = line;
  const size_t t = text.find("?t=");
  if (t != std::string::npos) text = text.substr(0, t) + "?t=(token)";
  const std::lock_guard<std::mutex> lock(mutex_);
  log_.emplace_back(++log_count_, text);
  while (log_.size() > MAX_LOG_LINES) log_.pop_front();
  if (running_) classifyLine(text);
  ++version_;
}

void CalibApp::classifyLine(const std::string &line) {
  nlohmann::json &p = progress_;
  const auto has = [&line](const char *text) {
    return line.find(text) != std::string::npos;
  };
  if (has("Started detecting corners")) {
    p["stage"] = "detect";
    p["detect_done"] = 0;
  } else if (has("Progress: ") && p["stage"] == "detect") {
    const size_t slash = line.find('/');
    if (slash != std::string::npos) {
      p["detect_done"] = std::atoll(line.c_str() + line.find(':') + 1);
      p["detect_total"] = std::atoll(line.c_str() + slash + 1);
    }
  } else if (has("Loaded detected corners") || has("Corners: reused") ||
             has("Corners: shared")) {
    p["corners_reused"] = true;
  } else if (has("Started camera intrinsics initialization") ||
             has("g_a initialized")) {
    p["stage"] = "init";
  } else if (has("Computing initial poses")) {
    // WHY: the marks are redrawn after the solve with the same helper, and
    // its line put the page back at "init" for a step that had finished.
    if (p["stage"] != "solve") p["stage"] = "init";
  } else if (has("Initialized optimization")) {
    p["stage"] = "solve";
    p["iteration"] = 0;
  } else if (line.rfind("Current error:", 0) == 0) {
    p["stage"] = "solve";
    p["iteration"] = p["iteration"].get<int>() + 1;
    const double mean = numberAfter(line, "mean reprojection ");
    if (std::isfinite(mean)) {
      p["mean_px"] = mean;
      // Points for the solver plot; both passes of the IMU step, in order.
      constexpr size_t MAX_HISTORY = 1000;
      if (p["history"].size() < MAX_HISTORY) {
        p["history"].push_back({p["history"].size() + 1, mean, p["pass"]});
      }
    }
  } else if (has("Solving again with the camera time offset free")) {
    p["pass"] = 2;
    p["iteration"] = 0;
  } else if (line.rfind("ERROR", 0) == 0) {
    // WHY: last_error is what a step's banner shows; a failed vignette fit
    // would read there as the cause of a step that failed before it.
    const std::string what = p["what"];
    const bool press = what.rfind("press:", 0) == 0;
    p[what == "vignette" ? "vignette_error"
      : press            ? "press_error"
                         : "last_error"] = line;
    // The vignette plot names the cause of a fit started from the panel too.
    if (what == "press:camera:compute_vign") p["vignette_error"] = line;
  }
}

void CalibApp::setStage(const std::string &step, const std::string &stage) {
  const std::lock_guard<std::mutex> lock(mutex_);
  resetStepProgressLocked(step, stage);
  progress_[step + "_state"] = "running";
  ++version_;
}

void CalibApp::resetStepProgressLocked(const std::string &step,
                                       const std::string &stage) {
  progress_["step"] = step;
  progress_["stage"] = stage;
  progress_["iteration"] = 0;
  progress_["pass"] = 1;
  progress_["mean_px"] = nullptr;
  progress_["detect_done"] = 0;
  progress_["detect_total"] = 0;
  progress_["corners_reused"] = false;
  progress_["history"] = nlohmann::json::array();
}

void CalibApp::markJobStartedLocked(const std::string &what,
                                    const nlohmann::json &press) {
  progress_["job"] = "running";
  progress_["what"] = what;
  progress_["exit_code"] = nullptr;
  progress_["started_at"] = static_cast<int64_t>(std::time(nullptr));
  if (what == "vignette" || what == "press:camera:compute_vign") {
    progress_["vignette_state"] = "running";
    progress_["vignette_error"] = "";
  }
  if (!press.is_null()) {
    // WHY: the solver lines of a press are filed under progress "step". Left
    // at the step that ran last, camera presses drew on tab 2's solver plot.
    const std::string step = press["step"];
    if (progress_["step"] != step || press["button"] == "load_dataset") {
      resetStepProgressLocked(step, "");
    }
    progress_["press"] = press;
    progress_["press"]["state"] = "running";
    progress_["press_error"] = "";
  } else if (what != "vignette") {
    // A step job. The vignette job and a press leave what the page says
    // about the steps as it is.
    progress_["last_error"] = "";
    progress_["stopped_reason"] = "";
    progress_["imu_step_skipped"] = false;
    progress_["press"] = nullptr;
  }
  ++version_;
}

bool CalibApp::jobFitsStateLocked(const std::string &what,
                                  const nlohmann::json &press,
                                  std::string &error) const {
  // WHY: a calibrator keeps the recording, the options and the result folder
  // it was made with. A press after the page's settings changed would solve,
  // or save into, what the page no longer shows.
  if (!press.is_null() && press["button"] != "load_dataset") {
    const bool imu = press["step"] == "imu";
    const std::string &made = imu ? imu_made_key_ : cam_made_key_;
    if (!made.empty() &&
        made != (imu ? stallKey(config_) : cameraKey(config_))) {
      error = "the settings changed; press load_dataset again";
      return false;
    }
  }
  if (what == "save" && progress_["imu_state"] != "finished_not_saved") {
    error = "there is no unsaved camera + IMU result to save";
    return false;
  }
  // WHY: the vignette is fitted on the camera calibrator of this session,
  // and its solved view exists exactly while that calibrator holds a solve.
  // That calibrator writes into the result folder it was made with, so
  // after a change of the folder the PNG files would go to the one before.
  if (what == "vignette" && (!(view_[0] && view_[0]->solved) ||
                             cam_result_path_ != config_.result_path)) {
    error = "run the camera step in this session first";
    return false;
  }
  return true;
}

bool CalibApp::start(const std::string &what, std::string &error) {
  const nlohmann::json press = pressOf(what);
  const CalibAppConfig c = config();
  if (!jobIsComplete(what, press, c, error)) return false;
  {
    // WHY: cleared on the worker thread, a Cancel pressed right after the
    // start could come first and be lost. cancel() takes the same mutex.
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!jobFitsStateLocked(what, press, error)) return false;
    bool expected = false;
    if (!running_.compare_exchange_strong(expected, true)) {
      error = "a run is in progress";
      return false;
    }
    clearCancel();
  }
  join();  // the last job's thread has ended; reap it
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    markJobStartedLocked(what, press);
  }
  {
    // WHY: a job that failed at once could clear running_ before this
    // assignment ended, and a second start then joined worker_ meanwhile.
    const std::lock_guard<std::mutex> lock(worker_mutex_);
    worker_ = std::thread([this, what, c]() { runJob(what, c); });
  }
  return true;
}

namespace {

/// @brief Step state for the header from an exit code and its grade.
/// @param imu true for the camera-IMU step.
/// @param code the step's exit code.
/// @param cancelled Cancel was pressed during the step.
/// @param result the step's graded result, read after it ended.
std::string stepState(bool imu, int code, bool cancelled,
                      const nlohmann::json &result) {
  // NOTE: called under mutex_, so no BASALT_ASSERT here: its message would go
  // through the tee into the same mutex and hang instead of aborting.
  if (code < 0 || code > 2) return "failed";
  // WHY: a Cancel after the last check still saves; only a step that
  // stopped (exit 1) was cancelled.
  if (cancelled && code == 1) return "cancelled";
  if (code == 1) return "failed";
  // The camera step saves before it reports exit 2 (not converged); the
  // camera-IMU step saves nothing then.
  if (code == 2) return imu ? "finished_not_saved" : "saved_missed_limit";
  const bool pass = result.is_object() && result["grade"].value("pass", false);
  return pass ? "saved" : "saved_missed_limit";
}

/// @brief Why a camera step did not pass, for the stop reason.
/// @param state the step's state, from stepState.
/// @param result the step's graded result, possibly null.
/// @return the reasons joined by "; ", or a general line when the result
/// lists none.
std::string missedText(const std::string &state,
                       const nlohmann::json &result) {
  // NOTE: called under mutex_, so nothing is printed here.
  std::string text;
  if (state == "saved_missed_limit" && result.is_object() &&
      result.contains("grade") && result["grade"].contains("missed")) {
    for (const nlohmann::json &reason : result["grade"]["missed"]) {
      if (!reason.is_string()) continue;
      text += (text.empty() ? "" : "; ") + reason.get<std::string>();
    }
  }
  if (!text.empty()) return text;
  return state == "saved_missed_limit" ? "a limit was missed; see the results"
         : state == "cancelled"        ? "it was cancelled"
                                       : "it failed";
}

}  // namespace

bool CalibApp::recordCameraStep(const std::string &what,
                                const CalibAppConfig &c, int code,
                                bool has_imu) {
  const std::lock_guard<std::mutex> lock(mutex_);
  const std::string state =
      stepState(false, code, cancelRequested(), results_["camera"]);
  progress_["camera_state"] = state;
  const bool passed = state == "saved";
  const bool imu_due = what == "all" && c.continue_to_imu && has_imu;
  // WHY: the page names the IMU step only from these two; a fixed text told
  // runs on stills that RUN ALL stopped before the IMU step.
  progress_["has_imu"] = has_imu;
  progress_["imu_step_skipped"] = imu_due && !passed;
  if (what == "all" && !(imu_due && passed)) {
    progress_["stopped_reason"] =
        !passed ? "the camera step did not pass: " +
                      missedText(state, results_["camera"])
        : !c.continue_to_imu ? "Continue to the IMU step is off"
                             : "the recording has no IMU data";
  }
  return imu_due && passed;
}

void CalibApp::runJob(const std::string &what, CalibAppConfig c) {
  const nlohmann::json press = pressOf(what);
  int code = 0;
  bool do_imu = (what == "imu");
  // WHY: an exception that leaves a thread ends the program, and the page
  // with it.
  try {
    if (what == "save") {
      code = saveKeptImuResult(c);
    } else if (what == "preview") {
      code = runPreview(c);
    } else if (what == "vignette") {
      code = runVignette();
    } else if (!press.is_null()) {
      code = runPress(press, c);
    } else if (what != "imu") {
      code = runCameraStep(c);
      refreshResults(c);
      // NOTE: outside the lock: anything printed goes through the tee,
      // which takes mutex_ too.
      const bool has_imu = recordingHasImu(c.dataset_path, c.dataset_type);
      do_imu = recordCameraStep(what, c, code, has_imu);
    }
    if (do_imu && cancelRequested()) {
      const std::lock_guard<std::mutex> lock(mutex_);
      progress_["stopped_reason"] = "Cancel was pressed before the IMU step";
      code = 1;
    } else if (do_imu) {
      code = runImuStep(c);
      refreshResults(c);
      const std::lock_guard<std::mutex> lock(mutex_);
      progress_["imu_state"] =
          stepState(true, code, cancelRequested(), results_["imu"]);
      if (progress_["imu_state"] == "finished_not_saved") stall_key_ = stallKey(c);
    }
  } catch (const std::exception &e) {
    std::cerr << "ERROR: the run stopped: " << e.what() << std::endl;
    code = 1;
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  progress_["job"] = (cancelRequested() && code == 1) ? "cancelled"
                     : code == 0                        ? "done"
                                                        : "failed";
  progress_["exit_code"] = code;
  progress_["stage"] = "";
  // An exception left the vignette job or a press before it set its state.
  if (progress_["vignette_state"] == "running") {
    progress_["vignette_state"] = "failed";
  }
  if (progress_["press"].is_object() && progress_["press"]["state"] == "running") {
    progress_["press"]["state"] = "failed";
  }
  for (const char *key : {"camera_state", "imu_state"}) {
    if (progress_[key] == "running") progress_[key] = cancelRequested() ? "cancelled" : "failed";
  }
  running_ = false;
  ++version_;
}

int CalibApp::runVignette() {
  // NOTE: start() lets this job through only while the camera view is
  // solved, and only the worker drops that view or the calibrator.
  if (!cam_) {
    std::cerr << "ERROR: no camera step is kept; run it again" << std::endl;
    return 1;
  }
  const int code = cam_->pressButton("compute_vign");
  std::shared_ptr<const VignettePlot> plot = cam_->vignettePlot();
  if (code != 0) plot.reset();
  const std::lock_guard<std::mutex> lock(mutex_);
  vignette_.swap(plot);
  // WHY: set with the curves. Set later, the page could draw the new state
  // of the plot while it still read "running".
  progress_["vignette_state"] = code == 0 ? "done" : "failed";
  ++vignette_id_;
  ++version_;
  return code;
}

namespace {

/// @brief Read a recording for the preview, all its images, with the RAM
/// check of a run on it.
/// @return null after an error message.
std::shared_ptr<VioDataset> readRecording(const CalibAppConfig &c) {
  // WHY: the run takes this reservation over, and the result folder can still
  // change to one without saved corners, so detection is always counted.
  if (!reserveMemoryForRun(c.dataset_type, c.dataset_path, c.cam_topics,
                           /*refuse_low_ram=*/true, /*corners_cached=*/false)) {
    return nullptr;
  }
  const DatasetIoInterfacePtr io = DatasetIoFactory::getDatasetIo(
      c.dataset_type, false, c.cam_topics, c.imu_topic);
  if (!io) return nullptr;
  io->read(c.dataset_path);
  std::shared_ptr<VioDataset> dataset = io->get_data();
  if (!dataset || dataset->get_image_timestamps().empty()) {
    std::cerr << "ERROR: the recording could not be read or has no images"
              << std::endl;
    return nullptr;
  }
  return dataset;
}

/// @brief Add the IMU readings to the plots, with no fitted motion.
void addImuReadings(const VioDataset &dataset, MotionPlots &plots) {
  BASALT_ASSERT(plots.imu_t_s.empty());
  const auto &accel = dataset.get_accel_data();
  const auto &gyro = dataset.get_gyro_data();
  const size_t num_imu = std::min(accel.size(), gyro.size());
  // NaN is a gap in the plot.
  const Eigen::Vector3d no_fit =
      Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
  for (size_t i = 0; i < num_imu; i += MotionPlots::stride(num_imu)) {
    const double t_s = static_cast<double>(accel[i].timestamp_ns -
                                           accel[0].timestamp_ns) * 1e-9;
    plots.addImu(t_s, accel[i].data, no_fit, gyro[i].data, no_fit);
  }
}

}  // namespace

std::shared_ptr<VioDataset> CalibApp::previewedRecording(
    const CalibAppConfig &c) const {
  const std::lock_guard<std::mutex> lock(mutex_);
  const bool same = !preview_key_.empty() && preview_key_ == recordingKey(c);
  return same && c.skip_images == 1 ? view_dataset_ : nullptr;
}

int CalibApp::runPreview(const CalibAppConfig &c) {
  BASALT_ASSERT(!c.dataset_path.empty() && !c.dataset_type.empty());
  const std::string key = recordingKey(c);
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    // A step's pictures of this recording are kept with their marks, and so
    // is a camera-IMU result that SAVE still offers.
    if (progress_["imu_state"] == "finished_not_saved" ||
        (view_[0] &&
         (preview_key_ == key || cam_session_key_ == sessionKey(c)))) {
      return 0;
    }
    resetStepProgressLocked("camera", "load");
    progress_["camera_state"] = "not_run";
    progress_["imu_state"] = "not_run";
    cam_made_key_.clear();
    imu_made_key_.clear();
    ++version_;
  }
  dropViews();
  imu_.reset();
  cam_.reset();
  releaseLargeRunLock();
  cam_session_key_.clear();

  LargeRunLockGuard lock_guard;
  const std::shared_ptr<VioDataset> dataset = readRecording(c);
  if (!dataset) return 1;
  auto overlay = std::make_shared<CalibOverlay>();
  overlay->timestamps = dataset->get_image_timestamps();
  overlay->num_cams = dataset->get_num_cams();
  addImuReadings(*dataset, overlay->motion);
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    preview_key_ = key;
  }
  publishView(false, overlay, dataset);
  publishView(true, overlay, dataset);
  lock_guard.keep();
  return 0;
}

void CalibApp::makeCameraCalibrator(const CalibAppConfig &c) {
  {
    // A new camera result removes the copy of the IMU step's status file.
    const std::lock_guard<std::mutex> lock(mutex_);
    progress_["imu_state"] = "not_run";
    cam_result_path_ = c.result_path;
    cam_made_key_ = cameraKey(c);
    imu_made_key_.clear();
  }
  // Kept only when a previewed recording is handed over with its lock.
  LargeRunLockGuard lock_guard;
  std::shared_ptr<VioDataset> previewed = previewedRecording(c);
  // The recording of an earlier step is released before this one loads.
  dropViews();
  imu_.reset();
  cam_.reset();
  cam_session_key_.clear();
  cam_ = std::make_unique<CamCalib>(
      c.dataset_path, c.dataset_type, c.aprilgrid_path, c.result_path,
      c.cam_cache_name, c.skip_images, c.cam_types, /*show_gui=*/true,
      c.save_yaml);
  cam_->setHoldoutEvery(c.holdout_on ? c.holdout_every : 0);
  cam_->setRadtan8Terms(c.radtan8_terms);
  cam_->setRejectPx(c.reject_on ? c.reject_px : 0.0);
  cam_->setReadmitFrames(c.readmit_frames);
  cam_->setCamTopics(c.cam_topics);
  cam_->setImuTopic(c.imu_topic);
  cam_->setRefuseLowRam(true);
  if (previewed) {
    cam_->shareRecording(std::move(previewed));
    lock_guard.keep();
  }
  cam_->setCornersReadyObserver(
      [this]() { publishView(false, cam_->overlay(), cam_->dataset()); });
}

int CalibApp::runPress(const nlohmann::json &press, const CalibAppConfig &c) {
  BASALT_ASSERT(press.is_object());
  BASALT_ASSERT(press["step"] == "camera" || press["step"] == "imu");
  const bool imu = press["step"] == "imu";
  const std::string button = press["button"];
  {
    // WHY: a press grades nothing, and what the calibrator holds from here
    // on is no longer the result a step reported. not_run makes the page
    // show what is on disk and withdraws the SAVE offer of an earlier
    // camera-IMU step. Set first, so a press that throws leaves it so.
    const std::lock_guard<std::mutex> lock(mutex_);
    progress_[imu ? "imu_state" : "camera_state"] = "not_run";
    if (!imu && button == "save_calib") progress_["imu_state"] = "not_run";
    ++version_;
  }
  if (button == "load_dataset") {
    if (imu) {
      makeImuCalibrator(c);
    } else {
      makeCameraCalibrator(c);
    }
  }
  int code = 1;
  if (imu ? !imu_ : !cam_) {
    std::cerr << "ERROR: press load_dataset first" << std::endl;
  } else if (!imu && button == "compute_vign") {
    code = runVignette();
  } else {
    code = imu ? imu_->pressButton(button) : cam_->pressButton(button);
  }
  // As after a step: a press that failed publishes nothing more.
  if (code != 1 && imu && imu_ && imu_->dataset()) {
    publishView(true, imu_->overlay(), imu_->dataset());
  } else if (code != 1 && !imu && cam_ && cam_->dataset()) {
    publishView(false, cam_->overlay(), cam_->dataset());
  }
  // save_calib changes the files the results are read from.
  refreshResults(c);
  const bool cancelled = cancelRequested() && code == 1;
  const std::lock_guard<std::mutex> lock(mutex_);
  progress_["press"]["state"] = code == 0   ? "done"
                                : code == 2 ? "not_converged"
                                : cancelled ? "cancelled"
                                            : "failed";
  ++version_;
  return code;
}

int CalibApp::runCameraStep(const CalibAppConfig &c) {
  setStage("camera", "load");
  makeCameraCalibrator(c);
  const int code = cam_->pressButton("run_all");
  // WHY: a failed step can leave corners of another recording (a refused
  // cache) or points of a solve that stopped part way, and the view drew
  // them on this recording's pictures. The corners published when they were
  // ready stay.
  if (code != 1) {
    // WHY: the first guess has no distortion, so on a wide lens its marks sat
    // far from the corners of a good result and read as a failure.
    cam_->redrawFirstGuess();
    publishView(false, cam_->overlay(), cam_->dataset());
  }
  // WHY: after a failed step the maps may hold corners of another
  // recording (a refused cache); sharing them would stamp them as this one's.
  if (code != 1) cam_session_key_ = sessionKey(c);
  return code;
}

void CalibApp::makeImuCalibrator(const CalibAppConfig &c) {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    imu_made_key_ = stallKey(c);
  }
  const bool share = cam_ && cam_->dataset() && c.skip_images == 1 &&
                     cam_session_key_ == sessionKey(c);
  // WHY: the view holds the recording. Dropped after imu_.reset() or not at
  // all, the old recording stays in RAM beside the new load; and on a shared
  // recording the solved points of the IMU run before would show until this
  // one ends.
  if (share) {
    dropImuView();
  } else {
    dropViews();
  }
  imu_.reset();
  if (!share) {
    // Another recording, or a preview: the first is released before the
    // second loads.
    cam_.reset();
    releaseLargeRunLock();
  }
  imu_ = std::make_unique<CamImuCalib>(
      c.dataset_path, c.dataset_type, c.aprilgrid_path, c.result_path,
      c.imu_cache_name, c.skip_images, c.imu_noise, /*show_gui=*/true,
      c.save_yaml);
  imu_->setCamTopics(c.cam_topics);
  imu_->setImuTopic(c.imu_topic);
  // The guide's camera-IMU steps include the second solve that frees the
  // camera time offset; opt_intr stays off (runAll resets it).
  imu_->setOptCamTimeOffset(true);
  imu_->setRefuseLowRam(true);
  if (share) {
    imu_->shareCameraStep(cam_->dataset(), cam_->corners(),
                          cam_->rejectedCorners());
  }
  imu_->setCornersReadyObserver(
      [this]() { publishView(true, imu_->overlay(), imu_->dataset()); });
}

int CalibApp::runImuStep(const CalibAppConfig &c) {
  setStage("imu", "load");
  makeImuCalibrator(c);
  const int code = imu_->runAll();
  // WHY: as in runCameraStep, a failed or cancelled step can leave a solve
  // that stopped part way. Exit 2 is published: it is the result SAVE keeps.
  if (code != 1) publishView(true, imu_->overlay(), imu_->dataset());
  return code;
}

int CalibApp::saveKeptImuResult(const CalibAppConfig &c) {
  // NOTE: start() offers this only while imu_state is finished_not_saved,
  // which only the camera-IMU step's exit 2 sets. A camera run, or any
  // change of the settings in stallKey, resets that state, so imu_ is the
  // step that ended so, with the settings shown.
  if (!imu_) {
    std::cerr << "ERROR: no camera + IMU result is kept; run the step again"
              << std::endl;
    return 1;
  }
  std::cout << "Saving the camera + IMU result that did not converge; "
               "run_status_imu.json marks it not converged"
            << std::endl;
  {
    // Not setStage: the solver history of the step stays on the plot.
    const std::lock_guard<std::mutex> lock(mutex_);
    progress_["stage"] = "save";
    ++version_;
  }
  const int code = imu_->pressButton("save_calib");
  refreshResults(c);
  const std::lock_guard<std::mutex> lock(mutex_);
  progress_["imu_state"] =
      code == 0 ? stepState(true, 0, false, results_["imu"])
                : "finished_not_saved";
  return code;
}

void CalibApp::refreshRam(const CalibAppConfig &c) {
  nlohmann::json ram = {{"known", false}, {"needed", 0}};
  std::string error;
  // WHY: the estimate opened any path sent to /api/config; a FIFO named
  // metadata.yaml blocked the server thread. inspectRecording accepts only a
  // recording the folder browser would offer.
  if (!c.dataset_path.empty() && !c.dataset_type.empty() &&
      !inspectRecording(c.dataset_path, error).is_null()) {
    // The same estimate the run makes before it reads the recording.
    try {
      const ImageMemoryEstimate images = DatasetIoFactory::estimateImageMemory(
          c.dataset_type, c.dataset_path, c.cam_topics);
      if (images.known) {
        std::error_code cache_error;
        const bool corners_cached =
            fs::exists(c.result_path + c.cam_cache_name +
                           "_detected_corners.cereal",
                       cache_error);
        unsigned threads = 0;
        ram["known"] = true;
        ram["needed"] = fittedRunMemoryBytes(images, availableRamBytes(),
                                             corners_cached, threads);
      }
    } catch (const std::exception &) {
      // Unknown: the row says it cannot estimate.
    }
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  // WHY: requests run on a thread pool; a slow estimate of an earlier
  // recording that ends last would show that recording's figure.
  if (config_.dataset_path != c.dataset_path ||
      config_.dataset_type != c.dataset_type ||
      config_.cam_topics != c.cam_topics ||
      config_.result_path != c.result_path) {
    return;
  }
  ram_ = ram;
  ++version_;
}

void CalibApp::refreshResults(const CalibAppConfig &c) {
  nlohmann::json camera = nullptr;
  nlohmann::json imu = nullptr;
  // A damaged status file must not end the app; the step then shows no
  // result.
  try {
  if (!c.result_path.empty()) {
    const nlohmann::json cam_status = readJsonFile(c.result_path + CAMERA_STATUS_FILE);
    if (!cam_status.is_null()) {
      std::string folder = c.result_path;
      if (!cameraResultFolder(c.result_path, folder)) folder = c.result_path;
      camera = {{"status", cam_status},
                {"grade", gradeResult(cam_status, false)},
                {"calibration", summarizeCalibration(folder + "calibration.json")},
                {"per_camera", summarizeReport(c.result_path + REPORT_FILE)},
                {"topics", summarizeTopics(folder + CALIB_TOPICS_FILE)},
                {"folder", c.result_path},
                {"time", fileTime(c.result_path + CAMERA_STATUS_FILE)}};
    }
    const nlohmann::json imu_status = readJsonFile(c.result_path + IMU_STATUS_FILE);
    if (!imu_status.is_null()) {
      imu = {{"status", imu_status},
             {"grade", gradeResult(imu_status, true)},
             {"calibration", summarizeCalibration(c.result_path + "calibration.json")},
             {"folder", c.result_path},
             {"time", fileTime(c.result_path + IMU_STATUS_FILE)}};
    }
  }
  } catch (const std::exception &) {
    camera = nullptr;
    imu = nullptr;
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  // WHY: as in refreshRam, a slow read of an earlier result folder that
  // ends last would show that folder's result for the one chosen since.
  if (config_.result_path != c.result_path) return;
  results_["camera"] = camera;
  results_["imu"] = imu;
  ++version_;
}

}  // namespace basalt
