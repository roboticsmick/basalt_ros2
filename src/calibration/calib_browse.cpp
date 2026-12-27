/**
 * @file calib_browse.cpp
 * @brief Folder listing, recording and grid inspection, result summaries.
 */
#include <basalt/calibration/calib_browse.h>

#include <basalt/calibration/calibration_helper.h>
#include <basalt/io/dataset_io_rosbag2.h>
#include <basalt/io/rosbag2_storage_detector.h>
#include <basalt/utils/filesystem.h>

#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <rosbag2_storage/storage_options.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <vector>

#include <Eigen/Geometry>

namespace basalt {

namespace {

constexpr const char *IMAGE_TYPE = "sensor_msgs/msg/Image";
constexpr const char *COMPRESSED_TYPE = "sensor_msgs/msg/CompressedImage";
constexpr const char *IMU_TYPE = "sensor_msgs/msg/Imu";
/// Bounds the EuRoC camera folders and the lines counted in its IMU file.
constexpr size_t MAX_EUROC_CAMS = 16;
constexpr size_t MAX_EUROC_LINES = 100000000;
/// Grid files are a few lines; anything larger is not one.
constexpr uintmax_t MAX_GRID_BYTES = 64 * 1024;

bool hasSuffix(const std::string &text, const std::string &suffix) {
  return text.size() >= suffix.size() &&
         text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0;
}

bool isDir(const fs::path &p) {
  std::error_code ec;
  return fs::is_directory(p, ec);
}

bool isFile(const fs::path &p) {
  std::error_code ec;
  return fs::is_regular_file(p, ec);
}

/// @brief Kind of one folder entry for the browser.
std::string entryKind(const fs::path &p, bool dir) {
  const std::string name = p.filename().string();
  if (dir) {
    if (isFile(p / "metadata.yaml")) return "bag";
    if (isDir(p / "mav0")) return "euroc";
    return "dir";
  }
  if (hasSuffix(name, ".mcap")) return "mcap";
  if (hasSuffix(name, ".db3")) return "db3";
  if (name.rfind("aprilgrid", 0) == 0 && hasSuffix(name, ".json")) {
    return "grid";
  }
  return "file";
}

/// @brief Files in a folder, counted up to a bound.
size_t countFiles(const fs::path &folder) {
  std::error_code ec;
  size_t n = 0;
  for (fs::directory_iterator it(folder, ec), end;
       !ec && it != end && n < MAX_LIST_ENTRIES * 1000; it.increment(ec)) {
    if (it->is_regular_file(ec)) ++n;
  }
  return n;
}

/// @brief Describe a EuRoC folder: one camera per mav0/camN/data.
nlohmann::json inspectEuroc(const fs::path &root) {
  nlohmann::json topics = nlohmann::json::array();
  for (size_t cam = 0; cam < MAX_EUROC_CAMS; ++cam) {
    const fs::path data = root / "mav0" / ("cam" + std::to_string(cam)) / "data";
    if (!isDir(data)) break;
    topics.push_back({{"name", "cam" + std::to_string(cam)},
                      {"type", "EuRoC images"},
                      {"count", countFiles(data)},
                      {"usable", true},
                      {"why", ""}});
  }
  size_t imu_count = 0;
  const fs::path imu_file = root / "mav0" / "imu0" / "data.csv";
  // A FIFO here would block the request for ever.
  std::ifstream imu(isFile(imu_file) ? imu_file.string() : std::string());
  std::string line;
  while (imu_count < MAX_EUROC_LINES && std::getline(imu, line)) {
    if (!line.empty() && line[0] != '#') ++imu_count;
  }
  return {{"dataset_type", "euroc"}, {"kind", "euroc"},
          {"image_topics", topics},  {"imu_topic", imu_count ? "imu0" : ""},
          {"imu_count", imu_count},  {"has_imu", imu_count > 0},
          {"duration_s", nullptr}};
}

/// @brief One image topic row.
nlohmann::json imageTopic(const std::string &name, const std::string &type,
                          uint64_t count) {
  const bool compressed = type == COMPRESSED_TYPE;
  return {{"name", name},
          {"type", type},
          {"count", count},
          {"usable", !compressed},
          {"why", compressed ? "compressed images cannot be decoded by the "
                               "calibration reader"
                             : ""}};
}

/// @brief Describe a ROS 2 bag from its metadata, without reading messages.
nlohmann::json inspectBag(const std::string &path, std::string &error) {
  const Rosbag2Info info = Rosbag2Detector::detectBagFormat(path);
  if (info.format == Rosbag2StorageFormat::UNKNOWN) {
    error = "not a ROS 2 bag";
    return nullptr;
  }
  rosbag2_storage::StorageOptions storage;
  storage.uri = info.bag_path;
  storage.storage_id = info.storage_id;
  rosbag2_cpp::readers::SequentialReader reader;
  reader.open(storage, {"cdr", "cdr"});
  const auto &meta = reader.get_metadata();
  nlohmann::json topics = nlohmann::json::array();
  nlohmann::json imu_topics = nlohmann::json::array();
  std::vector<std::string> imu_names;
  for (const auto &t : meta.topics_with_message_count) {
    const std::string &type = t.topic_metadata.type;
    if (type == IMAGE_TYPE || type == COMPRESSED_TYPE) {
      topics.push_back(imageTopic(t.topic_metadata.name, type, t.message_count));
    } else if (type == IMU_TYPE) {
      imu_names.push_back(t.topic_metadata.name);
      imu_topics.push_back(
          {{"name", t.topic_metadata.name}, {"count", t.message_count}});
    }
  }
  // WHY: the page must name the IMU the reader takes when none is chosen,
  // so both ask the same rule.
  std::string imu_topic;
  (void)Rosbag2IO::selectImuTopic(imu_names, "", imu_topic);
  uint64_t imu_count = 0;
  for (const auto &t : imu_topics) {
    if (t["name"] == imu_topic) imu_count = t["count"].get<uint64_t>();
  }
  std::sort(topics.begin(), topics.end(),
            [](const auto &a, const auto &b) { return a["name"] < b["name"]; });
  const std::string type = hasSuffix(path, ".mcap") ? "mcap"
                           : hasSuffix(path, ".db3") ? "db3"
                                                     : "bag2";
  return {{"dataset_type", type},
          {"kind", type == "bag2" ? "bag" : type},
          {"image_topics", topics},
          {"imu_topic", imu_topic},
          {"imu_topics", imu_topics},
          {"imu_count", imu_count},
          // A topic without a message count may still hold samples.
          {"has_imu", !imu_topic.empty()},
          {"duration_s", std::chrono::duration<double>(meta.duration).count()}};
}

/// @brief Bytes on disk of a file, or of the files in a folder and below
/// it, counting at most a bounded number of entries.
uint64_t sizeOnDisk(const fs::path &p) {
  constexpr size_t MAX_ENTRIES = 1000000;
  std::error_code ec;
  if (isFile(p)) return fs::file_size(p, ec);
  uint64_t total = 0;
  size_t seen = 0;
  for (fs::recursive_directory_iterator it(p, ec), end;
       !ec && it != end && seen < MAX_ENTRIES; it.increment(ec), ++seen) {
    std::error_code item_ec;
    if (it->is_regular_file(item_ec)) total += it->file_size(item_ec);
  }
  return total;
}

}  // namespace

nlohmann::json listFolder(const std::string &path, std::string &error) {
  std::error_code ec;
  const fs::path folder = fs::canonical(path.empty() ? "/" : path, ec);
  if (ec || !isDir(folder)) {
    error = "cannot open " + path + (ec ? ": " + ec.message() : "");
    return nullptr;
  }
  nlohmann::json entries = nlohmann::json::array();
  bool truncated = false;
  for (fs::directory_iterator it(folder, ec), end; !ec && it != end;
       it.increment(ec)) {
    const std::string name = it->path().filename().string();
    if (name.empty() || name[0] == '.') continue;  // hidden
    if (entries.size() >= MAX_LIST_ENTRIES) {
      truncated = true;
      break;
    }
    std::error_code item_ec;
    const bool dir = it->is_directory(item_ec);
    const uint64_t size = dir ? 0 : it->file_size(item_ec);
    entries.push_back({{"name", name},
                       {"kind", entryKind(it->path(), dir)},
                       {"size", item_ec ? 0 : size}});
  }
  if (ec) {
    error = "cannot list " + folder.string() + ": " + ec.message();
    return nullptr;
  }
  std::sort(entries.begin(), entries.end(), [](const auto &a, const auto &b) {
    return a["name"].template get<std::string>() <
           b["name"].template get<std::string>();
  });
  return {{"path", folder.string()},
          {"parent", folder.parent_path().string()},
          {"entries", entries},
          {"truncated", truncated}};
}

nlohmann::json inspectRecording(const std::string &path, std::string &error) {
  std::error_code ec;
  const fs::path p = fs::canonical(path, ec);
  if (ec) {
    error = "cannot open " + path + ": " + ec.message();
    return nullptr;
  }
  nlohmann::json info;
  try {
    if (isDir(p) && isDir(p / "mav0")) {
      info = inspectEuroc(p);
    } else if (isFile(p) || isFile(p / "metadata.yaml")) {
      info = inspectBag(p.string(), error);
    } else {
      error = "not a recording: pick a .mcap or .db3 file, a bag folder or a "
              "EuRoC folder";
    }
  } catch (const std::exception &) {
    // The reader's message may quote the file, so it is not passed on.
    error = "cannot read the recording " + path;
    info = nullptr;
  }
  if (info.is_null()) return nullptr;
  info["path"] = p.string();
  info["size_bytes"] = sizeOnDisk(p);
  return info;
}

bool recordingHasImu(const std::string &path, const std::string &dataset_type) {
  (void)dataset_type;  // the path decides; the type is checked by the reader
  std::string error;
  const nlohmann::json info = inspectRecording(path, error);
  return info.is_object() && info.value("has_imu", false);
}

nlohmann::json readGridInfo(const std::string &path, std::string &error) {
  std::error_code ec;
  const fs::path p = fs::canonical(path, ec);
  if (ec || !isFile(p) || fs::file_size(p, ec) > MAX_GRID_BYTES) {
    error = "not a grid file: " + path;
    return nullptr;
  }
  try {
    std::ifstream is(p.string());
    const nlohmann::json j = nlohmann::json::parse(is);
    const double size = j.at("tagSize").get<double>();
    if (!(size > 0)) throw std::runtime_error("tagSize must be above 0");
    return {{"path", p.string()},
            {"tag_cols", j.at("tagCols").get<int>()},
            {"tag_rows", j.at("tagRows").get<int>()},
            {"tag_size_mm", size * 1000.0},
            {"tag_spacing", j.at("tagSpacing").get<double>()}};
  } catch (const std::exception &) {
    // WHY: the parser's message quotes the text it read, which returned part
    // of any file to the page.
    error = "not a grid file: " + path;
    return nullptr;
  }
}

namespace {
/// @brief Column of a report header by name.
/// @return header.size() when it has none.
size_t reportColumn(const std::vector<std::string> &header, const char *name) {
  return static_cast<size_t>(std::find(header.begin(), header.end(), name) -
                             header.begin());
}

/// @brief Split one line of a report at its commas.
std::vector<std::string> reportFields(const std::string &line) {
  constexpr size_t MAX_FIELDS = 16;
  std::vector<std::string> fields;
  std::stringstream ss(line);
  std::string item;
  while (fields.size() < MAX_FIELDS && std::getline(ss, item, ',')) {
    fields.push_back(item);
  }
  return fields;
}

/// @brief Read a whole field as a count.
/// @return false unless the field is digits only and at most max.
bool reportCount(const std::string &field, unsigned long max,
                 unsigned long &out) {
  if (field.empty() || field.size() > 9 ||
      !std::all_of(field.begin(), field.end(),
                   [](unsigned char c) { return std::isdigit(c) != 0; })) {
    return false;
  }
  out = std::strtoul(field.c_str(), nullptr, 10);
  return out <= max;
}

/// @brief Read a whole field as an error in px.
/// @return false unless the field is one finite number, at least 0.
bool reportError(const std::string &field, double &out) {
  if (field.empty() || std::isspace(static_cast<unsigned char>(field[0]))) {
    return false;
  }
  char *end = nullptr;
  out = std::strtod(field.c_str(), &end);
  return end == field.c_str() + field.size() && std::isfinite(out) && out >= 0;
}
}  // namespace

nlohmann::json summarizeReport(const std::string &path) {
  // WHY: the file is whatever lies in the result folder under the report's
  // name. Every size and number is bounded before it is used, so a damaged
  // or planted file costs little memory and cannot leave a count's range.
  constexpr uintmax_t MAX_BYTES = 32u << 20;  // a row is about 70 bytes
  constexpr size_t MAX_ROWS = 200000;
  constexpr unsigned long MAX_CAMS = 16;
  constexpr unsigned long MAX_CORNERS_A_ROW = 100000;
  constexpr size_t MAX_LINE = 1024;
  std::error_code ec;
  if (!isFile(path) || fs::file_size(path, ec) > MAX_BYTES || ec) {
    return nullptr;
  }
  std::ifstream is(path);
  std::string line;
  if (!std::getline(is, line) || line.size() > MAX_LINE) return nullptr;
  const std::vector<std::string> header = reportFields(line);
  const size_t cam = reportColumn(header, "cam_id");
  const size_t projected = reportColumn(header, "num_projected");
  const size_t used = reportColumn(header, "used");
  const size_t mean = reportColumn(header, "mean_px");
  const size_t none = header.size();
  if (cam == none || projected == none || used == none || mean == none) {
    return nullptr;
  }
  std::vector<size_t> frames;
  std::vector<uint64_t> corners;
  std::vector<double> sum;
  for (size_t n = 0; n < MAX_ROWS && std::getline(is, line); ++n) {
    if (line.size() > MAX_LINE) continue;
    const std::vector<std::string> f = reportFields(line);
    unsigned long id = 0;
    unsigned long count = 0;
    double mean_px = 0;
    if (f.size() < header.size() || !reportCount(f[cam], MAX_CAMS - 1, id)) {
      continue;
    }
    if (id >= frames.size()) {
      frames.resize(id + 1, 0);
      corners.resize(id + 1, 0);
      sum.resize(id + 1, 0.0);
    }
    // WHY: the same rows as train.mean_px in the status file; "used" is 0
    // for held-out and dropped frames, and num_projected already leaves out
    // the corners "Drop corners above" rejected.
    if (f[used] != "1" ||
        !reportCount(f[projected], MAX_CORNERS_A_ROW, count) || count == 0 ||
        !reportError(f[mean], mean_px)) {
      continue;
    }
    frames[id]++;
    corners[id] += count;
    sum[id] += mean_px * static_cast<double>(count);
  }
  nlohmann::json out = nlohmann::json::array();
  for (size_t i = 0; i < frames.size(); ++i) {
    nlohmann::json mean_px = nullptr;
    if (corners[i] > 0) mean_px = sum[i] / static_cast<double>(corners[i]);
    out.push_back(
        {{"frames", frames[i]}, {"corners", corners[i]}, {"mean_px", mean_px}});
  }
  return out;
}

nlohmann::json summarizeTopics(const std::string &path) {
  constexpr size_t MAX_TOPICS = 16;
  constexpr size_t MAX_NAME = 256;
  constexpr uintmax_t MAX_BYTES = 1 << 16;
  nlohmann::json out = nlohmann::json::array();
  std::error_code ec;
  if (!isFile(path) || fs::file_size(path, ec) > MAX_BYTES || ec) return out;
  std::ifstream is(path);
  std::string line;
  while (out.size() < MAX_TOPICS && std::getline(is, line)) {
    if (!line.empty() && line.size() <= MAX_NAME) out.push_back(line);
  }
  return out;
}

nlohmann::json summarizeCalibration(const std::string &path) {
  constexpr uintmax_t MAX_BYTES = 1 << 20;  // results are a few kB
  std::error_code ec;
  if (!isFile(path) || fs::file_size(path, ec) > MAX_BYTES) return nullptr;
  std::ifstream is(path);
  if (!is.good()) return nullptr;
  try {
    const nlohmann::json v = nlohmann::json::parse(is).at("value0");
    nlohmann::json cams = nlohmann::json::array();
    nlohmann::json t_mm = nlohmann::json::array();
    const auto &intr = v.at("intrinsics");
    for (size_t i = 0; i < intr.size(); ++i) {
      cams.push_back({{"type", intr[i].value("camera_type", "")},
                      {"intrinsics", intr[i].at("intrinsics")},
                      {"resolution", v.at("resolution").at(i)}});
      const auto &t = v.at("T_imu_cam").at(i);
      const Eigen::Vector3d p(1000.0 * t.at("px").get<double>(),
                              1000.0 * t.at("py").get<double>(),
                              1000.0 * t.at("pz").get<double>());
      // WHY: a number too large for a double is written to the page as
      // null, and the page's arithmetic on it emptied the results table.
      if (!p.allFinite()) return nullptr;
      t_mm.push_back({p[0], p[1], p[2]});
    }
    // Where each camera sits, in the frame of camera 0.
    nlohmann::json from_cam0 = nlohmann::json::array();
    if (!t_mm.empty()) {
      const auto &t0 = v.at("T_imu_cam").at(0);
      const Eigen::Quaterniond world_to_cam0 =
          Eigen::Quaterniond(t0.at("qw").get<double>(), t0.at("qx").get<double>(),
                             t0.at("qy").get<double>(), t0.at("qz").get<double>())
              .normalized()
              .conjugate();
      for (size_t i = 0; i < t_mm.size(); ++i) {
        Eigen::Vector3d d;
        for (int k = 0; k < 3; ++k) {
          d[k] = t_mm[i][k].get<double>() - t_mm[0][k].get<double>();
        }
        d = world_to_cam0 * d;
        if (!d.allFinite()) return nullptr;
        from_cam0.push_back({d[0], d[1], d[2]});
      }
    }
    nlohmann::json baseline = nullptr;
    if (t_mm.size() >= 2) {
      double sq = 0;
      for (int k = 0; k < 3; ++k) {
        const double d = t_mm[1][k].get<double>() - t_mm[0][k].get<double>();
        sq += d * d;
      }
      baseline = std::sqrt(sq);
    }
    return {{"cameras", cams},
            {"baseline_mm", baseline},
            {"from_cam0_mm", from_cam0},
            {"T_imu_cam_mm", t_mm},
            {"cam_time_offset_ns", v.value("cam_time_offset_ns", 0)}};
  } catch (const std::exception &) {
    return nullptr;
  }
}

bool resultFolderUsable(const std::string &path, std::string &error) {
  if (path.empty()) {
    error = "choose a result folder";
    return false;
  }
  std::error_code ec;
  fs::create_directories(path, ec);
  if (ec || !isDir(path)) {
    error = "cannot make the result folder " + path +
            (ec ? ": " + ec.message() : "");
    return false;
  }
  if (!resultFolderIsWritable(path)) {
    error = "cannot write in " + path;
    return false;
  }
  return true;
}

}  // namespace basalt
