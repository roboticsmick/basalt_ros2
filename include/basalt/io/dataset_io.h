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

#include <array>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <cereal/archives/binary.hpp>
#include <cereal/archives/json.hpp>
#include <cereal/types/bitset.hpp>
#include <cereal/types/deque.hpp>
#include <cereal/types/map.hpp>
#include <cereal/types/memory.hpp>
#include <cereal/types/polymorphic.hpp>
#include <cereal/types/set.hpp>
#include <cereal/types/string.hpp>
#include <cereal/types/unordered_map.hpp>
#include <cereal/types/utility.hpp>
#include <cereal/types/vector.hpp>

#include <Eigen/Dense>
#include <basalt/utils/sophus_utils.hpp>

#include <basalt/image/image.h>
#include <basalt/utils/assert.h>

#include <basalt/camera/generic_camera.hpp>
#include <basalt/camera/stereographic_param.hpp>

namespace basalt {

struct ImageData {
  ImageData() : exposure(0) {}

  ManagedImage<uint16_t>::Ptr img;
  double exposure;
};

struct Observations {
  Eigen::aligned_vector<Eigen::Vector2d> pos;
  std::vector<int> id;
};

struct GyroData {
  int64_t timestamp_ns;
  Eigen::Vector3d data;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct AccelData {
  int64_t timestamp_ns;
  Eigen::Vector3d data;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

/// @brief Whether a recorded pose can be used: finite, with a quaternion long
/// enough to normalise.
/// @param q recorded rotation, of any length.
/// @param t recorded position.
/// @return false for a pose that has to be left out.
// WHY: Sophus aborts on a quaternion of length 0, which a tracker that lost its
// target may send, and a NaN pose would reach the solver.
inline bool isRecordedPose(const Eigen::Quaterniond &q,
                           const Eigen::Vector3d &t) {
  constexpr double MIN_QUATERNION_NORM = 1e-3;
  return q.coeffs().allFinite() && t.allFinite() &&
         q.norm() > MIN_QUATERNION_NORM;
}

struct PoseData {
  int64_t timestamp_ns;
  Sophus::SE3d data;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct MocapPoseData {
  int64_t timestamp_ns;
  Sophus::SE3d data;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct AprilgridCornersData {
  int64_t timestamp_ns;
  int cam_id;

  Eigen::aligned_vector<Eigen::Vector2d> corner_pos;
  std::vector<int> corner_id;
};

class VioDataset {
 public:
  virtual ~VioDataset(){};

  virtual size_t get_num_cams() const = 0;

  /// @brief The topic the IMU samples were read from.
  /// @return empty for a recording that has no topics or no IMU.
  [[nodiscard]] virtual std::string imuTopic() const { return std::string(); }

  /// @brief Frames that hold an image of every camera.
  /// @return empty for a reader that does not group images by their stamps.
  [[nodiscard]] virtual std::optional<size_t> framesWithAllCameras() const {
    return std::nullopt;
  }

  virtual std::vector<int64_t> &get_image_timestamps() = 0;

  virtual const Eigen::aligned_vector<AccelData> &get_accel_data() const = 0;
  virtual const Eigen::aligned_vector<GyroData> &get_gyro_data() const = 0;
  virtual const std::vector<int64_t> &get_gt_timestamps() const = 0;
  virtual const Eigen::aligned_vector<Sophus::SE3d> &get_gt_pose_data()
      const = 0;
  virtual int64_t get_mocap_to_imu_offset_ns() const = 0;
  virtual std::vector<ImageData> get_image_data(int64_t t_ns) = 0;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

typedef std::shared_ptr<VioDataset> VioDatasetPtr;

class DatasetIoInterface {
 public:
  virtual void read(const std::string &path) = 0;
  virtual void reset() = 0;
  virtual VioDatasetPtr get_data() = 0;

  virtual ~DatasetIoInterface(){};
};

typedef std::shared_ptr<DatasetIoInterface> DatasetIoInterfacePtr;

/// @brief RAM the images of a recording take in a reader, found before they
/// are read.
struct ImageMemoryEstimate {
  bool known = false;                 ///< false when the reader cannot tell
  uint64_t stored_bytes = 0;          ///< images kept for the whole run
  uint64_t largest_frame_pixels = 0;  ///< pixels of the largest image
  uint64_t frames = 0;                ///< images of every camera
};

/// @brief a + b, or the largest uint64_t when that overflows.
inline uint64_t saturatingAdd(uint64_t a, uint64_t b) {
  return (a > UINT64_MAX - b) ? UINT64_MAX : a + b;
}

/// @brief a * b, or the largest uint64_t when that overflows.
inline uint64_t saturatingMul(uint64_t a, uint64_t b) {
  if (a == 0 || b == 0) return 0;
  return (a > UINT64_MAX / b) ? UINT64_MAX : a * b;
}

/// Pixels above this in one image make an estimate unknown: 1 Gpx is past any
/// camera here, so such a header is damaged.
inline constexpr uint64_t MAX_ESTIMATE_FRAME_PIXELS = 1ULL << 30;

class DatasetIoFactory {
 public:
  /// @brief Estimate the image memory of a recording without reading its
  /// images: a ROS 2 bag from its message counts and one image per topic, a
  /// EuRoC folder from its file lists and first frame.
  /// @param dataset_type as for getDatasetIo.
  /// @param path the recording.
  /// @param cam_topics rosbag2 only, as for getDatasetIo.
  /// @return known is false for other types and for a recording that cannot
  /// be read; the read itself then reports why.
  [[nodiscard]] static ImageMemoryEstimate estimateImageMemory(
      const std::string &dataset_type, const std::string &path,
      const std::vector<std::string> &cam_topics = {});

  /// @brief Create the reader for a dataset type.
  /// @param dataset_type euroc, bag, bag2 (also rosbag2, mcap, db3), uzh or
  /// kitti; an unknown type aborts when cam_topics is empty.
  /// @param load_mocap_as_gt EuRoC only: use the mocap poses as ground truth.
  /// @param cam_topics rosbag2 only: image topics to read, camera ids in
  /// this order; empty reads every image topic in alphabetical order.
  /// @param imu_topic rosbag2 only: IMU topic to read; empty takes the
  /// first IMU topic of the bag that is not under /fcu, or the first when
  /// all are.
  /// @return the reader, or nullptr when cam_topics or imu_topic is given
  /// for a dataset type that has no topics.
  static DatasetIoInterfacePtr getDatasetIo(
      const std::string &dataset_type, bool load_mocap_as_gt = false,
      const std::vector<std::string> &cam_topics = {},
      const std::string &imu_topic = "");
};

}  // namespace basalt

namespace cereal {

template <class Archive>
void serialize(Archive &archive, basalt::ManagedImage<uint8_t> &m) {
  archive(m.w);
  archive(m.h);

  m.Reinitialise(m.w, m.h);

  archive(binary_data(m.ptr, m.size()));
}

template <class Archive>
void serialize(Archive &ar, basalt::GyroData &c) {
  ar(c.timestamp_ns, c.data);
}

template <class Archive>
void serialize(Archive &ar, basalt::AccelData &c) {
  ar(c.timestamp_ns, c.data);
}

}  // namespace cereal
