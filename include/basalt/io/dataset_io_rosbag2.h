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

#ifndef DATASET_IO_ROSBAG2_H
#define DATASET_IO_ROSBAG2_H

#include <algorithm>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <basalt/io/dataset_io.h>
#include <basalt/io/rosbag2_storage_detector.h>
#include <basalt/utils/filesystem.h>

#include <rosbag2_cpp/converter_options.hpp>
#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/time.hpp>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace basalt {

/// @brief One camera image of a bag as kept after reading: grey, one byte a
/// pixel, or two for mono16, rows packed.
struct StoredGreyImage {
  std::vector<uint8_t> pixels;  //!< empty: the message could not be used
  uint32_t width = 0;
  uint32_t height = 0;
  bool sixteen_bit = false;  //!< mono16, kept at full depth
  double exposure = -1;      //!< seconds, -1 when the frame_id holds none
};

class Rosbag2VioDataset : public VioDataset {
  size_t num_cams = 0;
  std::string imu_topic;  //!< the topic the IMU samples came from

  std::vector<int64_t> image_timestamps;

  // Images of every timestamp, one slot per camera; an empty slot is a
  // camera without a message at that time.
  // WHY: a grey copy, made once when the bag is read, is what keeps a long
  // colour recording in RAM: it is a third the size of a bgr8 message.
  std::unordered_map<int64_t, std::vector<std::optional<StoredGreyImage>>>
      image_data_idx;

  Eigen::aligned_vector<AccelData> accel_data;
  Eigen::aligned_vector<GyroData> gyro_data;

  std::vector<int64_t> gt_timestamps;  // ordered gt timestamps
  Eigen::aligned_vector<Sophus::SE3d> gt_pose_data;

  int64_t mocap_to_imu_offset_ns = 0;

 public:
  ~Rosbag2VioDataset() {}

  size_t get_num_cams() const { return num_cams; }

  [[nodiscard]] std::string imuTopic() const override { return imu_topic; }

  [[nodiscard]] std::optional<size_t> framesWithAllCameras() const override;

  std::vector<int64_t>& get_image_timestamps() { return image_timestamps; }

  const Eigen::aligned_vector<AccelData>& get_accel_data() const {
    return accel_data;
  }

  const Eigen::aligned_vector<GyroData>& get_gyro_data() const {
    return gyro_data;
  }

  const std::vector<int64_t>& get_gt_timestamps() const {
    return gt_timestamps;
  }

  const Eigen::aligned_vector<Sophus::SE3d>& get_gt_pose_data() const {
    return gt_pose_data;
  }

  int64_t get_mocap_to_imu_offset_ns() const { return mocap_to_imu_offset_ns; }

  /// @brief The images of one timestamp, one entry per camera: 8-bit grey
  /// scaled to 16 bits, mono16 as it was read.
  ///
  /// A camera without a message at t_ns, with an unsupported encoding or with
  /// less data than its size claims has a null image; the last two were
  /// reported when the bag was read. Safe to call from several threads once
  /// Rosbag2IO::read has returned.
  std::vector<ImageData> get_image_data(int64_t t_ns);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  friend class Rosbag2IO;
};

/// @brief What grouping images by stamp did to a bag's images.
class ImageSyncStats {
 public:
  /// Stamp difference inside a frame above which the reader warns.
  static constexpr int64_t WARN_SPREAD_NS = 1000000;

  /// @brief Record one image.
  /// @param raw_ns its own header stamp.
  /// @param group_ns stamp of the frame it joined.
  /// @param slot_taken its camera already had an image in that frame.
  void add(int64_t raw_ns, int64_t group_ns, bool slot_taken) {
    if (slot_taken) replaced_++;
    auto range = ranges_.try_emplace(group_ns, raw_ns, raw_ns).first;
    range->second.first = std::min(range->second.first, raw_ns);
    range->second.second = std::max(range->second.second, raw_ns);
    max_spread_ns_ = std::max(max_spread_ns_,
                              range->second.second - range->second.first);
  }

  /// @brief Images lost to a later image of their camera in the same frame.
  size_t replaced() const { return replaced_; }

  /// @brief Largest difference between two image stamps of one frame.
  int64_t maxSpreadNs() const { return max_spread_ns_; }

 private:
  size_t replaced_ = 0;
  int64_t max_spread_ns_ = 0;
  std::map<int64_t, std::pair<int64_t, int64_t>> ranges_;  //!< per frame
};

class Rosbag2IO : public DatasetIoInterface {
 public:
  /// @brief Reader for a ROS 2 bag.
  /// @param cam_topics image topics to read, camera ids in this order;
  /// empty reads every image topic in alphabetical order.
  /// @param imu_topic IMU topic to read; empty takes the one
  /// selectImuTopic gives.
  explicit Rosbag2IO(const std::vector<std::string>& cam_topics = {},
                     const std::string& imu_topic = "")
      : wanted_cam_topics_(cam_topics), wanted_imu_topic_(imu_topic) {}

  /// @brief Choose the IMU topic to read from those found in a bag.
  /// @param found sensor_msgs/msg/Imu topics of the bag, in the bag's order.
  /// @param wanted topic asked for; empty takes the first of found that is
  /// not under /fcu, or the first of found when all are.
  /// @param[out] selected the topic to read, empty when the bag has none.
  /// @return false, after an error message, when wanted is not in found.
  static bool selectImuTopic(const std::vector<std::string>& found,
                             const std::string& wanted, std::string& selected);

  /// @brief Choose the image topics to read from those found in a bag.
  /// @param found image topics in the bag.
  /// @param wanted topics asked for, in camera order; empty takes all of
  /// found in alphabetical order.
  /// @param[out] selected the topics to read, index = camera id.
  /// @return false, after an error message, when a wanted topic is not an
  /// image topic of the bag or is given twice.
  static bool selectCamTopics(const std::set<std::string>& found,
                              const std::vector<std::string>& wanted,
                              std::vector<std::string>& selected);

  /// @brief Read the bag; get_data() is null afterwards when it failed.

  void read(const std::string& path);

  /// @brief Image memory of the bag at path, from the message count of each
  /// selected image topic and the size of its first image.
  /// @param path a .mcap or .db3 file, or a bag folder.
  /// @return known is false when the bag cannot be opened or a topic cannot
  /// be sized.
  [[nodiscard]] ImageMemoryEstimate estimateImageMemory(const std::string& path);

  void reset() { data.reset(); }

  VioDatasetPtr get_data() { return data; }

 private:
  std::shared_ptr<Rosbag2VioDataset> data;
  std::vector<std::string> wanted_cam_topics_;  //!< empty = every image topic
  std::string wanted_imu_topic_;  //!< empty = selectImuTopic's choice

  // Helper methods
  rosbag2_storage::StorageOptions createStorageOptions(
      const Rosbag2Info& bag_info);

  rosbag2_cpp::ConverterOptions createConverterOptions();

  void discoverTopics(rosbag2_cpp::readers::SequentialReader& reader,
                      std::set<std::string>& cam_topics,
                      std::vector<std::string>& imu_topics,
                      std::string& mocap_topic, std::string& point_topic);

  void indexMessages(rosbag2_cpp::readers::SequentialReader& reader,
                     const std::vector<std::string>& cam_topics,
                     const std::string& imu_topic,
                     const std::string& mocap_topic,
                     const std::string& point_topic);

  // Template helper for deserializing ROS2 messages
  template <typename T>
  typename T::SharedPtr deserializeMessage(
      const rclcpp::SerializedMessage& serialized_msg);
};

}  // namespace basalt

#endif  // DATASET_IO_ROSBAG2_H
