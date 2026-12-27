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

#include <basalt/io/dataset_io.h>

#include <algorithm>

#include <basalt/io/dataset_io_euroc.h>
#include <basalt/io/dataset_io_kitti.h>
#include <basalt/io/dataset_io_uzh.h>

#ifdef BASALT_USE_ROS1
#include <basalt/io/dataset_io_rosbag.h>
#endif

#ifdef BASALT_USE_ROS2
#include <basalt/io/dataset_io_rosbag2.h>
#include <basalt/io/rosbag2_storage_detector.h>
#endif

namespace basalt {

ImageMemoryEstimate DatasetIoFactory::estimateImageMemory(
    const std::string &dataset_type, const std::string &path,
    const std::vector<std::string> &cam_topics) {
#ifdef BASALT_USE_ROS2
  if (dataset_type == "bag2" || dataset_type == "rosbag2" ||
      dataset_type == "mcap" || dataset_type == "db3") {
    return Rosbag2IO(cam_topics).estimateImageMemory(path);
  }
#endif
  ImageMemoryEstimate estimate;
  if (dataset_type != "euroc" || !cam_topics.empty()) return estimate;
  // Bounds the cameras, the files listed per camera and the unreadable files
  // tried before giving up.
  constexpr size_t MAX_CAMS = 16;
  constexpr size_t MAX_FILES = 1000000;
  constexpr size_t MAX_TRIES = 100;
  // NOTE: EuRoC images are decoded from disk each time they are used, so none
  // stay stored. The files are listed here instead of through EurocIO, whose
  // warnings about unusable files would then print twice.
  try {
    for (size_t cam = 0; cam < MAX_CAMS; ++cam) {
      const fs::path data =
          fs::path(path) / "mav0" / ("cam" + std::to_string(cam)) / "data";
      std::error_code error;
      if (!fs::is_directory(data, error)) break;
      std::vector<fs::path> files;
      for (fs::directory_iterator it(data, error), end;
           !error && it != end && files.size() < MAX_FILES;
           it.increment(error)) {
        if (it->is_regular_file(error)) files.push_back(it->path());
      }
      // The read that follows reports a folder it cannot list.
      if (error || files.size() >= MAX_FILES) return ImageMemoryEstimate{};
      std::sort(files.begin(), files.end());
      estimate.frames += files.size();
      for (size_t i = 0; i < files.size() && i < MAX_TRIES; ++i) {
        const cv::Mat img = cv::imread(files[i].string(), cv::IMREAD_UNCHANGED);
        if (img.empty()) continue;
        const uint64_t pixels = static_cast<uint64_t>(img.total());
        if (pixels > MAX_ESTIMATE_FRAME_PIXELS) return ImageMemoryEstimate{};
        estimate.largest_frame_pixels =
            std::max(estimate.largest_frame_pixels, pixels);
        break;
      }
    }
  } catch (const std::exception &) {
    // cv::Exception and filesystem errors: the read that follows reports them.
    return ImageMemoryEstimate{};
  }
  estimate.known = estimate.largest_frame_pixels > 0;
  return estimate;
}

DatasetIoInterfacePtr DatasetIoFactory::getDatasetIo(
    const std::string &dataset_type, bool load_mocap_as_gt,
    const std::vector<std::string> &cam_topics, const std::string &imu_topic) {
#ifdef BASALT_USE_ROS2
  if (dataset_type == "bag2" || dataset_type == "rosbag2" ||
      dataset_type == "mcap" || dataset_type == "db3") {
    return DatasetIoInterfacePtr(new Rosbag2IO(cam_topics, imu_topic));
  }
#endif
  if (!imu_topic.empty()) {
    std::cerr << "ERROR: --imu-topic needs a ROS 2 bag (--dataset-type bag2, "
                 "rosbag2, mcap or db3), not "
              << dataset_type << std::endl;
    return nullptr;
  }
  // WHY: the other readers have no topics, and ignoring the list would
  // calibrate every camera while the caller believes it chose one.
  if (!cam_topics.empty()) {
    std::cerr << "ERROR: --cam-topics needs a ROS 2 bag (--dataset-type bag2, "
                 "rosbag2, mcap or db3), not "
              << dataset_type << std::endl;
    return nullptr;
  }
  if (dataset_type == "euroc") {
    return DatasetIoInterfacePtr(new EurocIO(load_mocap_as_gt));
  }
#ifdef BASALT_USE_ROS1
  else if (dataset_type == "bag" || dataset_type == "rosbag") {
    return DatasetIoInterfacePtr(new RosbagIO);
  }
#endif
  else if (dataset_type == "uzh") {
    return DatasetIoInterfacePtr(new UzhIO);
  } else if (dataset_type == "kitti") {
    return DatasetIoInterfacePtr(new KittiIO);
  } else {
    std::cerr << "Dataset type " << dataset_type << " is not supported"
              << std::endl;
    std::cerr << "Supported types: euroc, ";
#ifdef BASALT_USE_ROS1
    std::cerr << "bag/rosbag (ROS1), ";
#endif
#ifdef BASALT_USE_ROS2
    std::cerr << "bag2/rosbag2/mcap/db3 (ROS2), ";
#endif
    std::cerr << "uzh, kitti" << std::endl;
    std::abort();
  }
}

}  // namespace basalt
