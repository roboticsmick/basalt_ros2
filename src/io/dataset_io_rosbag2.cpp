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

#include <basalt/io/dataset_io_rosbag2.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <set>

#include <rmw/types.h>

namespace basalt {

// Helper function to convert rcutils_uint8_array_t to rclcpp::SerializedMessage
static rclcpp::SerializedMessage createSerializedMessage(
    const std::shared_ptr<rcutils_uint8_array_t>& uint8_array) {
  rcl_serialized_message_t rcl_msg = rmw_get_zero_initialized_serialized_message();
  rcl_msg.buffer_capacity = uint8_array->buffer_capacity;
  rcl_msg.buffer_length = uint8_array->buffer_length;
  rcl_msg.buffer = uint8_array->buffer;
  rcl_msg.allocator = uint8_array->allocator;

  return rclcpp::SerializedMessage(rcl_msg);
}

namespace {

/// @brief Warn about every MCAP file of a bag that does not end as one.
/// @param path a .mcap file, or a bag folder.
// WHY: the reader stops without an error where a cut-off file ends. The count
// in metadata.yaml shows it for a bag folder, but for a single file the count
// comes from the damaged file itself.
void warnAboutCutShortMcap(const std::string& path) {
  constexpr std::array<char, 8> MCAP_MAGIC = {'\x89', 'M', 'C',  'A',
                                              'P',    '0', '\r', '\n'};
  std::vector<fs::path> files;
  std::error_code ec;
  if (fs::is_directory(path, ec)) {
    for (const auto& entry : fs::directory_iterator(path, ec)) {
      files.push_back(entry.path());
    }
  } else {
    files.emplace_back(path);
  }
  for (const fs::path& file : files) {
    if (file.extension() != ".mcap") continue;
    std::array<char, 8> end{};
    std::ifstream is(file, std::ios::binary);
    is.seekg(-static_cast<std::streamoff>(end.size()), std::ios::end);
    is.read(end.data(), end.size());
    if (is && end == MCAP_MAGIC) continue;
    std::cerr << "WARNING: " << file.string()
              << " is cut short or was not closed; only the part before that "
                 "is used"
              << std::endl;
  }
}

/// @brief Bytes per pixel of an encoding storeGrey converts, else 0.
size_t bytesPerPixel(const std::string& encoding) {
  if (encoding == "mono8") return 1;
  if (encoding == "mono16") return 2;
  if (encoding == "bgr8" || encoding == "rgb8") return 3;
  if (encoding == "bgra8" || encoding == "rgba8") return 4;
  return 0;
}

/// @brief True when every row of the image lies inside its data buffer.
/// @param img decoded message; width, height and step come from the bag.
/// @param bpp bytes per pixel of its encoding, above 0.
bool imageFitsData(const sensor_msgs::msg::Image& img, size_t bpp) {
  const size_t row_bytes = static_cast<size_t>(img.width) * bpp;
  if (img.width == 0 || img.height == 0 || img.step < row_bytes) return false;
  const size_t needed =
      static_cast<size_t>(img.height - 1) * img.step + row_bytes;
  return img.data.size() >= needed;
}

/// @brief Exposure in seconds from a frame_id that starts with a count of
/// nanoseconds, else -1.
double exposureFromFrameId(const std::string& frame_id) {
  if (frame_id.empty() ||
      !std::isdigit(static_cast<unsigned char>(frame_id[0]))) {
    return -1;
  }
  errno = 0;
  const long long ns = std::strtoll(frame_id.c_str(), nullptr, 10);
  // WHY: std::stol threw on a digit string past the range of long, and the
  // exception ended the detection thread and the program.
  if (errno == ERANGE) return -1;
  return static_cast<double>(ns) * 1e-9;
}

/// @brief Grey copy of an image message whose size was checked.
/// @param m message that imageFitsData accepted.
/// @param bpp bytes per pixel of its encoding, above 0.
/// @param[out] out pixels, size and exposure; mono16 keeps 16 bits.
void storeGrey(const sensor_msgs::msg::Image& m, size_t bpp,
               StoredGreyImage& out) {
  BASALT_ASSERT(bpp > 0 && imageFitsData(m, bpp));
  const uint32_t width = m.width;
  const uint32_t height = m.height;
  out.width = width;
  out.height = height;
  out.sixteen_bit = bpp == 2;
  out.exposure = exposureFromFrameId(m.header.frame_id);
  const size_t row_out = size_t(width) * (out.sixteen_bit ? 2 : 1);
  out.pixels.resize(row_out * height);

  const bool is_bgr = m.encoding[0] == 'b';  // for bpp 3 and 4
  for (uint32_t row = 0; row < height; row++) {
    const uint8_t* in = m.data.data() + size_t(row) * m.step;
    uint8_t* dst = out.pixels.data() + size_t(row) * row_out;
    if (bpp <= 2) {  // mono8 or mono16: the row as it is
      std::memcpy(dst, in, row_out);
      continue;
    }
    // bgr8, rgb8, bgra8, rgba8; alpha is ignored.
    for (uint32_t col = 0; col < width; col++) {
      const uint8_t* px = in + size_t(col) * bpp;
      const uint8_t b = px[is_bgr ? 0 : 2];
      const uint8_t g = px[1];
      const uint8_t r = px[is_bgr ? 2 : 0];
      // WHY: this float expression, truncated and compiled with the
      // package's flags (which fuse it into FMA instructions), is what every
      // result so far was computed from. A rounded or integer version, or
      // -ffp-contract=off, changes some greys and moves corners; the
      // self-test bag_images_keep_their_pixels pins such colours.
      const int gray = static_cast<int>(0.299f * r + 0.587f * g + 0.114f * b);
      dst[col] = static_cast<uint8_t>(gray);
    }
  }
}

/// @brief Checked grey copy of one camera message, empty when it is unusable.
/// @param m decoded message; width, height and step come from the bag.
/// @param cam camera id, for the error message.
/// @param t_ns synchronised timestamp, for the error message.
/// @param reported_encoding cameras already reported for their encoding.
/// @param reported_frames stamp and camera of frames already reported short.
StoredGreyImage keepImage(
    const sensor_msgs::msg::Image& m, size_t cam, int64_t t_ns,
    std::set<size_t>& reported_encoding,
    std::set<std::pair<int64_t, size_t>>& reported_frames) {
  StoredGreyImage out;  // left empty: frame skipped
  const size_t bpp = bytesPerPixel(m.encoding);
  if (bpp == 0) {
    // WHY: allocating from the unchecked width and height of a format like
    // yuv422 aborted the program.
    if (reported_encoding.insert(cam).second) {
      std::cerr << "ERROR: camera " << cam << " has encoding '" << m.encoding
                << "', which is not supported; its frames are skipped. "
                   "Supported: mono8, mono16, bgr8, rgb8, bgra8, rgba8"
                << std::endl;
    }
    return out;
  }
  if (!imageFitsData(m, bpp)) {
    // WHY: width, height and step come from the bag unchecked, so a message
    // with less data than they claim was read past its end.
    if (reported_frames.emplace(t_ns, cam).second) {
      std::cerr << "ERROR: image of camera " << cam << " at " << t_ns
                << " ns has " << m.data.size() << " bytes, too few for "
                << m.width << " x " << m.height << ", step " << m.step << ", "
                << m.encoding << "; frame skipped" << std::endl;
    }
    return out;
  }
  storeGrey(m, bpp, out);
  return out;
}

/// @brief Middle value, the upper one of an even count.
/// @param values at least one; reordered.
int64_t medianOf(std::vector<int64_t>& values) {
  BASALT_ASSERT(!values.empty());
  const auto mid = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), mid, values.end());
  return *mid;
}

}  // namespace

void Rosbag2IO::read(const std::string& path) {
  // WHY: a read that failed part way left the dataset of this or an earlier
  // call in place, which callers took for a bag that had been read.
  data.reset();
  if (!fs::exists(path)) {
    std::cerr << "No dataset found in " << path << std::endl;
    return;
  }

  // Detect bag format (MCAP, SQLite3, directory, single file)
  Rosbag2Info bag_info = Rosbag2Detector::detectBagFormat(path);

  if (bag_info.format == Rosbag2StorageFormat::UNKNOWN) {
    std::cerr << "Unknown ROS2 bag format at " << path << std::endl;
    std::cerr << "Supported formats: MCAP (.mcap), SQLite3 (.db3), or "
                 "directory with metadata.yaml"
              << std::endl;
    return;
  }

  std::cout << "Detected ROS2 bag format: "
            << Rosbag2Detector::getFormatName(bag_info.format) << " ("
            << bag_info.storage_id << ")" << std::endl;
  std::cout << "Storage files: " << bag_info.storage_files.size() << std::endl;

  warnAboutCutShortMcap(path);

  // Initialize dataset
  data.reset(new Rosbag2VioDataset);

  // Configure storage options
  rosbag2_storage::StorageOptions storage_options =
      createStorageOptions(bag_info);
  rosbag2_cpp::ConverterOptions converter_options = createConverterOptions();

  // Open bag with sequential reader
  rosbag2_cpp::readers::SequentialReader reader;
  try {
    reader.open(storage_options, converter_options);
  } catch (const std::exception& e) {
    std::cerr << "Failed to open ROS2 bag: " << e.what() << std::endl;
    data.reset();
    return;
  }

  // Discover topics
  std::set<std::string> found_cam_topics;
  std::vector<std::string> found_imu_topics;
  std::string imu_topic, mocap_topic, point_topic;
  discoverTopics(reader, found_cam_topics, found_imu_topics, mocap_topic,
                 point_topic);

  std::vector<std::string> cam_topics;
  if (!selectCamTopics(found_cam_topics, wanted_cam_topics_, cam_topics) ||
      !selectImuTopic(found_imu_topics, wanted_imu_topic_, imu_topic)) {
    // WHY: callers detect a failed read by a null dataset; an empty one
    // would pass as a bag with no cameras.
    data.reset();
    return;
  }

  data->imu_topic = imu_topic;
  std::cout << "imu_topic: " << imu_topic << std::endl;
  if (wanted_imu_topic_.empty() && found_imu_topics.size() > 1) {
    std::cout << "NOTE: this bag has " << found_imu_topics.size()
              << " IMU topics:";
    for (const std::string& t : found_imu_topics) std::cout << ' ' << t;
    std::cout << ". Choose another with --imu-topic, or on Open recording "
                 "in the app."
              << std::endl;
  }
  std::cout << "mocap_topic: " << mocap_topic << std::endl;
  std::cout << "cam_topics: ";
  for (const std::string& s : cam_topics) std::cout << s << " ";
  std::cout << std::endl;

  data->num_cams = cam_topics.size();

  // Index all messages (single pass through bag)
  // WHY: the storage reader throws on a truncated or damaged bag, and
  // rclcpp::Time on a stamp before 1970; either ended the program.
  try {
    indexMessages(reader, cam_topics, imu_topic, mocap_topic, point_topic);
  } catch (const std::exception& e) {
    std::cerr << "ERROR: the bag " << path << " is damaged or holds a message "
              << "with a bad timestamp: " << e.what() << std::endl;
    data.reset();
    return;
  }

  std::cout << "Total images indexed: " << data->image_data_idx.size()
            << std::endl;
  std::cout << "Total IMU samples: " << data->accel_data.size() << std::endl;
  std::cout << "Total mocap poses: " << data->gt_timestamps.size()
            << std::endl;
}

ImageMemoryEstimate Rosbag2IO::estimateImageMemory(const std::string& path) {
  // Bounds the search for the first image of each topic.
  constexpr size_t MAX_MESSAGES = 100000;
  ImageMemoryEstimate estimate;
  std::error_code exists_error;
  if (!fs::exists(path, exists_error)) return estimate;
  try {
    // The detector's filesystem calls throw on an unreadable folder.
    const Rosbag2Info bag_info = Rosbag2Detector::detectBagFormat(path);
    if (bag_info.format == Rosbag2StorageFormat::UNKNOWN) return estimate;
    rosbag2_cpp::readers::SequentialReader reader;
    reader.open(createStorageOptions(bag_info), createConverterOptions());
    std::set<std::string> found;
    std::vector<std::string> imu_topics;
    std::string mocap_topic, point_topic;
    discoverTopics(reader, found, imu_topics, mocap_topic, point_topic);
    std::vector<std::string> topics;
    if (!selectCamTopics(found, wanted_cam_topics_, topics)) return estimate;

    std::map<std::string, uint64_t> counts;
    for (const auto& t : reader.get_metadata().topics_with_message_count) {
      counts[t.topic_metadata.name] = t.message_count;
    }
    std::set<std::string> sized;
    for (const std::string& topic : topics) {
      // WHY: a stale metadata.yaml, or an MCAP without a Statistics record,
      // gives a count of 0, and the topic was sized at 0 bytes.
      if (counts.count(topic) == 0 || counts[topic] == 0) return estimate;
    }
    rosbag2_storage::StorageFilter filter;
    filter.topics = topics;
    reader.set_filter(filter);
    for (size_t i = 0; i < MAX_MESSAGES && sized.size() < topics.size() &&
                       reader.has_next();
         ++i) {
      const auto bag_message = reader.read_next();
      const std::string& topic = bag_message->topic_name;
      if (sized.count(topic) != 0) continue;
      const auto serialized = createSerializedMessage(bag_message->serialized_data);
      const auto img = deserializeMessage<sensor_msgs::msg::Image>(serialized);
      if (!img) continue;
      const size_t bpp = bytesPerPixel(img->encoding);
      // An encoding the reader cannot convert makes the size unknown; a
      // damaged frame says nothing about the topic's size.
      if (bpp == 0) return ImageMemoryEstimate{};
      if (!imageFitsData(*img, bpp)) continue;
      const uint64_t pixels = static_cast<uint64_t>(img->width) * img->height;
      if (pixels > MAX_ESTIMATE_FRAME_PIXELS) return ImageMemoryEstimate{};
      sized.insert(topic);
      const uint64_t kept_bytes = (bpp == 2) ? 2 : 1;  // mono16 keeps 16 bits
      estimate.stored_bytes = saturatingAdd(
          estimate.stored_bytes,
          saturatingMul(counts[topic], saturatingMul(pixels, kept_bytes)));
      estimate.frames = saturatingAdd(estimate.frames, counts[topic]);
      estimate.largest_frame_pixels =
          std::max(estimate.largest_frame_pixels, pixels);
    }
    estimate.known = sized.size() == topics.size();
  } catch (const std::exception&) {
    // The read that follows reports a bag it cannot open.
    return ImageMemoryEstimate{};
  }
  return estimate;
}

bool Rosbag2IO::selectCamTopics(const std::set<std::string>& found,
                                const std::vector<std::string>& wanted,
                                std::vector<std::string>& selected) {
  selected.clear();
  if (wanted.empty()) {
    selected.assign(found.begin(), found.end());
    return true;
  }
  for (const std::string& topic : wanted) {
    // WHY: the dataset stamp lists the topics separated by spaces, so a
    // name with whitespace could give two topic lists one stamp. ROS 2
    // topic names cannot hold whitespace.
    if (std::any_of(topic.begin(), topic.end(),
                    [](unsigned char c) { return std::isspace(c) != 0; })) {
      std::cerr << "ERROR: --cam-topics: '" << topic
                << "' holds whitespace, which a ROS 2 topic name cannot"
                << std::endl;
      return false;
    }
    if (found.count(topic) == 0) {
      std::cerr << "ERROR: --cam-topics: '" << topic
                << "' is not an image topic of this bag. Image topics:";
      for (const std::string& f : found) std::cerr << ' ' << f;
      std::cerr << std::endl;
      return false;
    }
    if (std::find(selected.begin(), selected.end(), topic) != selected.end()) {
      std::cerr << "ERROR: --cam-topics: '" << topic << "' is given twice"
                << std::endl;
      return false;
    }
    selected.push_back(topic);
  }
  return true;
}

bool Rosbag2IO::selectImuTopic(const std::vector<std::string>& found,
                               const std::string& wanted,
                               std::string& selected) {
  selected.clear();
  if (!wanted.empty()) {
    if (std::find(found.begin(), found.end(), wanted) == found.end()) {
      std::cerr << "ERROR: --imu-topic: '" << wanted
                << "' is not an IMU topic of this bag. IMU topics:";
      for (const std::string& f : found) std::cerr << ' ' << f;
      std::cerr << std::endl;
      return false;
    }
    selected = wanted;
    return true;
  }
  // WHY: a flight controller's IMU is not the one on the camera rig, so
  // it is taken only when the bag has no other.
  for (const std::string& topic : found) {
    if (topic.rfind("/fcu", 0) != 0) {
      selected = topic;
      return true;
    }
  }
  if (!found.empty()) selected = found.front();
  return true;
}

rosbag2_storage::StorageOptions Rosbag2IO::createStorageOptions(
    const Rosbag2Info& bag_info) {
  rosbag2_storage::StorageOptions storage_options;

  // Set URI (path to bag)
  storage_options.uri = bag_info.bag_path;

  // Set storage plugin ID
  storage_options.storage_id = bag_info.storage_id;

  // Performance tuning
  storage_options.max_bagfile_size = 0;  // No split limit for reading
  storage_options.max_cache_size = 100 * 1024 * 1024;  // 100 MB cache

  return storage_options;
}

rosbag2_cpp::ConverterOptions Rosbag2IO::createConverterOptions() {
  rosbag2_cpp::ConverterOptions converter_options;

  // Use CDR (default ROS2 serialization)
  converter_options.input_serialization_format = "cdr";
  converter_options.output_serialization_format = "cdr";

  return converter_options;
}

void Rosbag2IO::discoverTopics(rosbag2_cpp::readers::SequentialReader& reader,
                               std::set<std::string>& cam_topics,
                               std::vector<std::string>& imu_topics,
                               std::string& mocap_topic,
                               std::string& point_topic) {
  auto topics_and_types = reader.get_all_topics_and_types();

  for (const auto& topic_metadata : topics_and_types) {
    const std::string& topic = topic_metadata.name;
    const std::string& type = topic_metadata.type;

    // Camera topics
    if (type == "sensor_msgs/msg/Image") {
      cam_topics.insert(topic);
    }
    else if (type == "sensor_msgs/msg/Imu") {
      imu_topics.push_back(topic);
    }
    // Mocap/Ground truth topics
    else if (type == "geometry_msgs/msg/TransformStamped" ||
             type == "geometry_msgs/msg/PoseStamped") {
      if (mocap_topic.empty()) {
        mocap_topic = topic;
      }
    }
    // Point tracking
    else if (type == "geometry_msgs/msg/PointStamped") {
      if (point_topic.empty()) {
        point_topic = topic;
      }
    }
  }
}

void Rosbag2IO::indexMessages(rosbag2_cpp::readers::SequentialReader& reader,
                              const std::vector<std::string>& cam_topics,
                              const std::string& imu_topic,
                              const std::string& mocap_topic,
                              const std::string& point_topic) {
  // Create topic to camera ID mapping
  std::map<std::string, int> topic_to_id;
  int idx = 0;
  std::cout << "\n=== Camera Topic Mapping ===" << std::endl;
  for (const std::string& topic : cam_topics) {
    topic_to_id[topic] = idx;
    std::cout << "  Camera " << idx << ": " << topic << std::endl;
    idx++;
  }
  std::cout << "===========================\n" << std::endl;

  int64_t min_time = std::numeric_limits<int64_t>::max();
  int64_t max_time = std::numeric_limits<int64_t>::min();

  std::vector<geometry_msgs::msg::TransformStamped::SharedPtr> mocap_msgs;
  std::vector<geometry_msgs::msg::PointStamped::SharedPtr> point_msgs;

  std::vector<int64_t> system_to_imu_offset_vec;
  std::vector<int64_t> system_to_mocap_offset_vec;

  std::set<int64_t> image_timestamps_set;
  std::set<size_t> reported_encoding;
  std::set<std::pair<int64_t, size_t>> reported_frames;

  // Timestamp synchronization tolerance (5ms = 5,000,000 ns)
  // Images within this tolerance will be grouped together
  const int64_t SYNC_TOLERANCE_NS = 5000000;

  // Helper to find or create synchronized timestamp
  auto findSyncTimestamp = [&](int64_t timestamp_ns) -> int64_t {
    // Look for an existing timestamp within tolerance
    auto it = image_timestamps_set.lower_bound(timestamp_ns - SYNC_TOLERANCE_NS);
    if (it != image_timestamps_set.end() &&
        std::abs(*it - timestamp_ns) <= SYNC_TOLERANCE_NS) {
      return *it;  // Use existing synchronized timestamp
    }
    // No existing timestamp found, this becomes a new sync point
    return timestamp_ns;
  };

  uint64_t num_msgs = 0;
  ImageSyncStats sync_stats;

  // Iterate through all messages
  while (reader.has_next()) {
    auto bag_message = reader.read_next();
    const std::string& topic = bag_message->topic_name;

    if (topic_to_id.count(topic) != 0) {
      // Deserialize header to get timestamp
      auto serialized_msg = createSerializedMessage(bag_message->serialized_data);
      auto img_msg =
          deserializeMessage<sensor_msgs::msg::Image>(serialized_msg);

      if (img_msg) {
        int64_t raw_timestamp_ns =
            rclcpp::Time(img_msg->header.stamp).nanoseconds();

        // Find or create synchronized timestamp (group images within tolerance)
        int64_t sync_timestamp_ns = findSyncTimestamp(raw_timestamp_ns);

        auto& img_vec = data->image_data_idx[sync_timestamp_ns];
        if (img_vec.size() == 0) {
          img_vec.resize(data->num_cams);
        }

        const size_t cam = static_cast<size_t>(topic_to_id.at(topic));
        sync_stats.add(raw_timestamp_ns, sync_timestamp_ns,
                       img_vec[cam].has_value());
        img_vec[cam] = keepImage(*img_msg, cam, sync_timestamp_ns,
                                 reported_encoding, reported_frames);

        image_timestamps_set.insert(sync_timestamp_ns);
        min_time = std::min(min_time, raw_timestamp_ns);
        max_time = std::max(max_time, raw_timestamp_ns);
      }
    }

    // Process IMU data (extract immediately)
    else if (topic == imu_topic) {
      auto serialized_msg = createSerializedMessage(bag_message->serialized_data);
      auto imu_msg = deserializeMessage<sensor_msgs::msg::Imu>(serialized_msg);

      if (imu_msg) {
        int64_t time = rclcpp::Time(imu_msg->header.stamp).nanoseconds();

        data->accel_data.emplace_back();
        data->accel_data.back().timestamp_ns = time;
        data->accel_data.back().data =
            Eigen::Vector3d(imu_msg->linear_acceleration.x,
                            imu_msg->linear_acceleration.y,
                            imu_msg->linear_acceleration.z);

        data->gyro_data.emplace_back();
        data->gyro_data.back().timestamp_ns = time;
        data->gyro_data.back().data = Eigen::Vector3d(
            imu_msg->angular_velocity.x, imu_msg->angular_velocity.y,
            imu_msg->angular_velocity.z);

        min_time = std::min(min_time, time);
        max_time = std::max(max_time, time);

        // Track time offset
        int64_t msg_arrival_time = bag_message->recv_timestamp;
        system_to_imu_offset_vec.push_back(time - msg_arrival_time);
      }
    }

    // Process mocap data
    else if (topic == mocap_topic) {
      auto serialized_msg = createSerializedMessage(bag_message->serialized_data);
      // Try TransformStamped first
      auto transform_msg =
          deserializeMessage<geometry_msgs::msg::TransformStamped>(serialized_msg);

      if (transform_msg) {
        mocap_msgs.push_back(transform_msg);
        int64_t time =
            rclcpp::Time(transform_msg->header.stamp).nanoseconds();
        int64_t msg_arrival_time = bag_message->recv_timestamp;
        system_to_mocap_offset_vec.push_back(time - msg_arrival_time);
      } else {
        // Try PoseStamped
        auto pose_msg = deserializeMessage<geometry_msgs::msg::PoseStamped>(serialized_msg);

        if (pose_msg) {
          // Convert PoseStamped to TransformStamped
          auto transform_msg =
              std::make_shared<geometry_msgs::msg::TransformStamped>();
          transform_msg->header = pose_msg->header;
          transform_msg->transform.rotation = pose_msg->pose.orientation;
          transform_msg->transform.translation.x = pose_msg->pose.position.x;
          transform_msg->transform.translation.y = pose_msg->pose.position.y;
          transform_msg->transform.translation.z = pose_msg->pose.position.z;

          mocap_msgs.push_back(transform_msg);
          int64_t time = rclcpp::Time(pose_msg->header.stamp).nanoseconds();
          int64_t msg_arrival_time = bag_message->recv_timestamp;
          system_to_mocap_offset_vec.push_back(time - msg_arrival_time);
        }
      }
    }

    // Process point data
    else if (topic == point_topic) {
      auto serialized_msg = createSerializedMessage(bag_message->serialized_data);
      auto point_msg = deserializeMessage<geometry_msgs::msg::PointStamped>(serialized_msg);

      if (point_msg) {
        point_msgs.push_back(point_msg);
        int64_t time = rclcpp::Time(point_msg->header.stamp).nanoseconds();
        int64_t msg_arrival_time = bag_message->recv_timestamp;
        system_to_mocap_offset_vec.push_back(time - msg_arrival_time);
      }
    }

    num_msgs++;
  }

  // Convert image timestamps set to vector
  data->image_timestamps.assign(image_timestamps_set.begin(),
                                image_timestamps_set.end());

  // Count how many frames have all cameras synchronized
  const size_t fully_synced_frames = data->framesWithAllCameras().value_or(0);
  std::cout << "Synchronized frames (all " << data->num_cams << " cameras): "
            << fully_synced_frames << "/" << data->image_timestamps.size()
            << " (tolerance: " << SYNC_TOLERANCE_NS / 1000000.0 << "ms)" << std::endl;
  std::cout << "Largest stamp difference inside a frame: "
            << sync_stats.maxSpreadNs() / 1e6 << " ms" << std::endl;
  // WHY: images within the tolerance become one frame with one stamp, and a
  // second image of a camera in a frame replaced the first. Neither was
  // reported, so cameras out of step were solved as simultaneous and a fast
  // camera lost frames in silence.
  if (sync_stats.maxSpreadNs() > ImageSyncStats::WARN_SPREAD_NS) {
    std::cerr << "WARNING: images up to " << sync_stats.maxSpreadNs() / 1e6
              << " ms apart are treated as taken at the same time. Cameras "
                 "that are not triggered together give a wrong transform "
                 "between them." << std::endl;
  }
  if (sync_stats.replaced() > 0) {
    std::cerr << "WARNING: " << sync_stats.replaced()
              << " image(s) were replaced by a later image of the same camera "
                 "within " << SYNC_TOLERANCE_NS / 1e6
              << " ms. The camera is faster than the reader can group, or its "
                 "stamps repeat." << std::endl;
  }

  // Calculate mocap-to-IMU offset (median)
  if (!system_to_mocap_offset_vec.empty() &&
      !system_to_imu_offset_vec.empty()) {
    // WHY: the middle element of the unsorted list was taken for the median,
    // so one delayed message could set the clock offset.
    const int64_t system_to_imu_offset = medianOf(system_to_imu_offset_vec);
    const int64_t system_to_mocap_offset = medianOf(system_to_mocap_offset_vec);
    data->mocap_to_imu_offset_ns =
        system_to_imu_offset - system_to_mocap_offset;
  }

  // Process mocap poses
  data->gt_pose_data.clear();
  data->gt_timestamps.clear();

  size_t bad_poses = 0;
  if (!mocap_msgs.empty()) {
    for (size_t i = 0; i < mocap_msgs.size() - 1; i++) {
      auto mocap_msg = mocap_msgs[i];

      int64_t time = rclcpp::Time(mocap_msg->header.stamp).nanoseconds();

      Eigen::Quaterniond q(mocap_msg->transform.rotation.w,
                          mocap_msg->transform.rotation.x,
                          mocap_msg->transform.rotation.y,
                          mocap_msg->transform.rotation.z);

      Eigen::Vector3d t(mocap_msg->transform.translation.x,
                       mocap_msg->transform.translation.y,
                       mocap_msg->transform.translation.z);

      if (!isRecordedPose(q, t)) {
        bad_poses++;
        continue;
      }

      int64_t timestamp_ns = time + data->mocap_to_imu_offset_ns;
      data->gt_timestamps.emplace_back(timestamp_ns);
      data->gt_pose_data.emplace_back(q, t);
    }
  }

  // Process point data
  if (!point_msgs.empty()) {
    for (size_t i = 0; i < point_msgs.size() - 1; i++) {
      auto point_msg = point_msgs[i];

      int64_t time = rclcpp::Time(point_msg->header.stamp).nanoseconds();

      Eigen::Vector3d t(point_msg->point.x, point_msg->point.y,
                       point_msg->point.z);
      if (!t.allFinite()) {
        bad_poses++;
        continue;
      }

      int64_t timestamp_ns = time;  // No offset for point data
      data->gt_timestamps.emplace_back(timestamp_ns);
      data->gt_pose_data.emplace_back(Sophus::SO3d(), t);
    }
  }

  if (bad_poses > 0) {
    std::cerr << "WARNING: ignored " << bad_poses
              << " mocap pose(s) that are not finite or have no rotation"
              << std::endl;
  }

  // WHY: the MCAP reader stops or skips without an error at damaged data, so a
  // bag cut short gave a calibration from what was left of it, unannounced.
  const uint64_t listed = reader.get_metadata().message_count;
  if (listed > num_msgs) {
    std::cerr << "WARNING: the bag lists " << listed << " messages but only "
              << num_msgs << " could be read; it may be damaged" << std::endl;
  }

  std::cout << "Total messages processed: " << num_msgs << std::endl;
  std::cout << "Time range: " << min_time << " to " << max_time << std::endl;
  std::cout << "Mocap-to-IMU offset: " << data->mocap_to_imu_offset_ns << " ns"
            << std::endl;
}

template <typename T>
typename T::SharedPtr Rosbag2IO::deserializeMessage(
    const rclcpp::SerializedMessage& serialized_msg) {
  rclcpp::Serialization<T> serializer;
  auto msg = std::make_shared<T>();

  try {
    serializer.deserialize_message(&serialized_msg, msg.get());
  } catch (const std::exception& e) {
    std::cerr << "Failed to deserialize message: " << e.what() << std::endl;
    return nullptr;
  }

  return msg;
}

std::optional<size_t> Rosbag2VioDataset::framesWithAllCameras() const {
  // The stamps are the frames in use: a caller may have thinned them.
  return static_cast<size_t>(std::count_if(
      image_timestamps.begin(), image_timestamps.end(), [this](int64_t t_ns) {
        const auto frame = image_data_idx.find(t_ns);
        return frame != image_data_idx.end() &&
               std::all_of(frame->second.begin(), frame->second.end(),
                           [](const auto& image) { return image.has_value(); });
      }));
}

std::vector<ImageData> Rosbag2VioDataset::get_image_data(int64_t t_ns) {
  std::vector<ImageData> res(num_cams);

  const auto it = image_data_idx.find(t_ns);
  if (it == image_data_idx.end()) {
    return res;
  }

  for (size_t i = 0; i < num_cams; i++) {
    const std::optional<StoredGreyImage>& stored = it->second[i];
    if (!stored.has_value() || stored->pixels.empty()) continue;

    const size_t count = size_t(stored->width) * stored->height;
    BASALT_ASSERT(stored->pixels.size() ==
                  count * (stored->sixteen_bit ? 2 : 1));
    ImageData& id = res[i];
    id.img.reset(new ManagedImage<uint16_t>(stored->width, stored->height));
    id.exposure = stored->exposure;

    uint16_t* out = id.img->ptr;
    if (stored->sixteen_bit) {
      std::memcpy(out, stored->pixels.data(), count * sizeof(uint16_t));
    } else {
      for (size_t k = 0; k < count; k++) {
        out[k] = static_cast<uint16_t>(stored->pixels[k] << 8);
      }
    }
  }

  return res;
}

}  // namespace basalt
