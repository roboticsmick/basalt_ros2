/**
 * @file calib_browse.cpp
 * @brief Folder listing, recording and grid inspection, result summaries.
 */
#include <basalt/calibration/calib_browse.h>

#include <basalt/calibration/calibration_helper.h>
#include <basalt/io/rosbag2_storage_detector.h>
#include <basalt/utils/filesystem.h>

#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <rosbag2_storage/storage_options.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>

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
  std::string imu_topic;
  uint64_t imu_count = 0;
  for (const auto &t : meta.topics_with_message_count) {
    const std::string &type = t.topic_metadata.type;
    if (type == IMAGE_TYPE || type == COMPRESSED_TYPE) {
      topics.push_back(imageTopic(t.topic_metadata.name, type, t.message_count));
    } else if (type == IMU_TYPE && t.message_count >= imu_count) {
      imu_topic = t.topic_metadata.name;
      imu_count = t.message_count;
    }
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
      t_mm.push_back({1000.0 * t.at("px").get<double>(),
                      1000.0 * t.at("py").get<double>(),
                      1000.0 * t.at("pz").get<double>()});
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
