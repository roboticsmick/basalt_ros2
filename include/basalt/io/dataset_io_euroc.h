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
#ifndef DATASET_IO_EUROC_H
#define DATASET_IO_EUROC_H

#include <basalt/io/dataset_io.h>
#include <basalt/utils/filesystem.h>

#include <mutex>
#include <set>
#include <string>

#include <opencv2/highgui/highgui.hpp>

namespace basalt {

class EurocVioDataset : public VioDataset {
  size_t num_cams;

  std::string path;

  std::vector<int64_t> image_timestamps;
  std::unordered_map<int64_t, std::string> image_path;

  // vector of images for every timestamp
  // assumes vectors size is num_cams for every timestamp with null pointers for
  // missing frames
  // std::unordered_map<int64_t, std::vector<ImageData>> image_data;

  Eigen::aligned_vector<AccelData> accel_data;
  Eigen::aligned_vector<GyroData> gyro_data;

  std::vector<int64_t> gt_timestamps;  // ordered gt timestamps
  Eigen::aligned_vector<Sophus::SE3d>
      gt_pose_data;  // TODO: change to eigen aligned

  int64_t mocap_to_imu_offset_ns = 0;

  std::vector<std::unordered_map<int64_t, double>> exposure_times;

 public:
  ~EurocVioDataset(){};

  size_t get_num_cams() const { return num_cams; }

  std::vector<int64_t> &get_image_timestamps() { return image_timestamps; }

  const Eigen::aligned_vector<AccelData> &get_accel_data() const {
    return accel_data;
  }
  const Eigen::aligned_vector<GyroData> &get_gyro_data() const {
    return gyro_data;
  }
  const std::vector<int64_t> &get_gt_timestamps() const {
    return gt_timestamps;
  }
  const Eigen::aligned_vector<Sophus::SE3d> &get_gt_pose_data() const {
    return gt_pose_data;
  }

  int64_t get_mocap_to_imu_offset_ns() const { return mocap_to_imu_offset_ns; }

  std::vector<ImageData> get_image_data(int64_t t_ns) {
    std::vector<ImageData> res(num_cams);

    for (size_t i = 0; i < num_cams; i++) {
      std::string full_image_path = path + "/mav0/cam" + std::to_string(i) +
                                    "/data/" + image_path[t_ns];

      if (fs::exists(full_image_path)) {
        cv::Mat img = cv::imread(full_image_path, cv::IMREAD_UNCHANGED);
        // WHY: an image that cannot be decoded has the type of an 8 bit grey
        // one and gave an image of 0 x 0; any other type ended the program.
        const int type = img.type();
        if (img.empty() ||
            (type != CV_8UC1 && type != CV_8UC3 && type != CV_16UC1)) {
          reportBadImage(full_image_path);
          continue;
        }

        if (img.type() == CV_8UC1) {
          res[i].img.reset(new ManagedImage<uint16_t>(img.cols, img.rows));

          const uint8_t *data_in = img.ptr();
          uint16_t *data_out = res[i].img->ptr;

          size_t full_size = img.cols * img.rows;
          for (size_t i = 0; i < full_size; i++) {
            int val = data_in[i];
            val = val << 8;
            data_out[i] = val;
          }
        } else if (img.type() == CV_8UC3) {
          res[i].img.reset(new ManagedImage<uint16_t>(img.cols, img.rows));

          const uint8_t *data_in = img.ptr();
          uint16_t *data_out = res[i].img->ptr;

          size_t full_size = img.cols * img.rows;
          for (size_t i = 0; i < full_size; i++) {
            int val = data_in[i * 3];
            val = val << 8;
            data_out[i] = val;
          }
        } else {
          res[i].img.reset(new ManagedImage<uint16_t>(img.cols, img.rows));
          std::memcpy(res[i].img->ptr, img.ptr(),
                      img.cols * img.rows * sizeof(uint16_t));
        }

        auto exp_it = exposure_times[i].find(t_ns);
        if (exp_it != exposure_times[i].end()) {
          res[i].exposure = exp_it->second;
        }
      }
    }

    return res;
  }

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

 private:
  /// @brief Report an image once; every calibration stage reads it again.
  void reportBadImage(const std::string &file) {
    const std::lock_guard<std::mutex> lock(report_mutex_);
    if (!reported_.insert(file).second) return;
    std::cerr << "ERROR: " << file
              << " cannot be read, or is not an 8 bit grey, 8 bit colour or 16 "
                 "bit grey image; frame skipped"
              << std::endl;
  }

  std::mutex report_mutex_;
  std::set<std::string> reported_;  //!< guarded by report_mutex_

  friend class EurocIO;
};

class EurocIO : public DatasetIoInterface {
 public:
  EurocIO(bool load_mocap_as_gt) : load_mocap_as_gt(load_mocap_as_gt) {}

  void read(const std::string &path) {
    if (!fs::exists(path))
      std::cerr << "No dataset found in " << path << std::endl;

    data.reset(new EurocVioDataset);

    // WHY: num_cams was hard-coded to 2, so a single-camera dataset needed
    // two --cam-types, camera 1 never initialised and calibration stopped.
    // Count the consecutive mav0/camN/ folders that hold a data.csv instead.
    constexpr size_t MAX_EUROC_CAMS = 16;
    size_t num_cams = 0;
    while (num_cams < MAX_EUROC_CAMS &&
           fs::exists(path + "/mav0/cam" + std::to_string(num_cams) +
                      "/data.csv")) {
      num_cams++;
    }
    if (num_cams == 0) {
      std::cerr << "No mav0/cam0/data.csv in " << path << std::endl;
    }
    const std::string next_dir =
        path + "/mav0/cam" + std::to_string(num_cams + 1) + "/data.csv";
    if (num_cams > 0 && (num_cams == MAX_EUROC_CAMS || fs::exists(next_dir))) {
      std::cerr << "WARNING: using cam0 to cam" << num_cams - 1
                << " only; camera folders must be numbered without gaps, at "
                   "most "
                << MAX_EUROC_CAMS << std::endl;
    }
    data->num_cams = num_cams;
    data->path = path;

    read_image_timestamps(path + "/mav0/cam0/");

    read_imu_data(path + "/mav0/imu0/");

    if (!load_mocap_as_gt &&
        fs::exists(path + "/mav0/state_groundtruth_estimate0/data.csv")) {
      read_gt_data_state(path + "/mav0/state_groundtruth_estimate0/");
    } else if (!load_mocap_as_gt && fs::exists(path + "/mav0/gt/data.csv")) {
      read_gt_data_pose(path + "/mav0/gt/");
    } else if (fs::exists(path + "/mav0/mocap0/data.csv")) {
      read_gt_data_pose(path + "/mav0/mocap0/");
    }

    data->exposure_times.resize(data->num_cams);
    for (size_t i = 0; i < data->num_cams; i++) {
      const std::string cam_dir = path + "/mav0/cam" + std::to_string(i) + "/";
      if (fs::exists(cam_dir + "exposure.csv")) {
        std::cout << "Loading exposure times for cam" << i << std::endl;
        read_exposure(cam_dir, data->exposure_times[i]);
      }
    }
  }

  void reset() { data.reset(); }

  VioDatasetPtr get_data() { return data; }

 private:
  /// @brief Read the next line that is not empty and not a comment.
  // WHY: a blank line, common at the end of a file edited by hand, was read as
  // a sample with unset values.
  static bool nextDataLine(std::istream &is, std::string &line) {
    while (std::getline(is, line)) {
      if (line.find_first_not_of(" \t\r") != std::string::npos &&
          line[0] != '#') {
        return true;
      }
    }
    return false;
  }

  /// @brief Say how many lines of a file were left out, if any.
  static void reportBadLines(const std::string &file, size_t count) {
    if (count == 0) return;
    std::cerr << "WARNING: ignored " << count << " line(s) of " << file
              << " that could not be used" << std::endl;
  }

  void read_exposure(const std::string &path,
                     std::unordered_map<int64_t, double> &exposure_data) {
    exposure_data.clear();

    std::ifstream f(path + "exposure.csv");
    std::string line;
    size_t bad_lines = 0;
    while (nextDataLine(f, line)) {
      std::stringstream ss(line);

      char tmp;
      int64_t timestamp, exposure_int;

      // WHY: a half-written last line stored an exposure that was never set.
      if (!(ss >> timestamp >> tmp >> exposure_int) || exposure_int < 0) {
        bad_lines++;
        continue;
      }

      exposure_data[timestamp] = exposure_int * 1e-9;
    }
    reportBadLines(path + "exposure.csv", bad_lines);
  }

  void read_image_timestamps(const std::string &path) {
    std::ifstream f(path + "data.csv");
    std::string line;
    size_t bad_lines = 0;
    while (nextDataLine(f, line)) {
      std::stringstream ss(line);
      char tmp;
      int64_t t_ns;
      std::string image;
      if (!(ss >> t_ns >> tmp >> image) || t_ns < 0) {
        bad_lines++;
        continue;
      }

      data->image_timestamps.emplace_back(t_ns);
      data->image_path[t_ns] = image;
    }
    reportBadLines(path + "data.csv", bad_lines);
  }

  void read_imu_data(const std::string &path) {
    data->accel_data.clear();
    data->gyro_data.clear();

    std::ifstream f(path + "data.csv");
    std::string line;
    size_t bad_lines = 0;
    while (nextDataLine(f, line)) {
      std::stringstream ss(line);

      char tmp;
      // WHY: read as unsigned and stored as signed, a stamp past the signed
      // range turned negative, and the time span it gave overflowed past the
      // limit on spline knots.
      int64_t timestamp;
      Eigen::Vector3d gyro, accel;

      ss >> timestamp >> tmp >> gyro[0] >> tmp >> gyro[1] >> tmp >> gyro[2] >>
          tmp >> accel[0] >> tmp >> accel[1] >> tmp >> accel[2];
      if (!ss || timestamp < 0) {
        bad_lines++;
        continue;
      }

      data->accel_data.emplace_back();
      data->accel_data.back().timestamp_ns = timestamp;
      data->accel_data.back().data = accel;

      data->gyro_data.emplace_back();
      data->gyro_data.back().timestamp_ns = timestamp;
      data->gyro_data.back().data = gyro;
    }
    reportBadLines(path + "data.csv", bad_lines);
  }

  void read_gt_data_state(const std::string &path) {
    data->gt_timestamps.clear();
    data->gt_pose_data.clear();

    std::ifstream f(path + "data.csv");
    std::string line;
    size_t bad_lines = 0;
    while (nextDataLine(f, line)) {
      std::stringstream ss(line);

      char tmp;
      int64_t timestamp;
      Eigen::Quaterniond q;
      Eigen::Vector3d pos, vel, accel_bias, gyro_bias;

      ss >> timestamp >> tmp >> pos[0] >> tmp >> pos[1] >> tmp >> pos[2] >>
          tmp >> q.w() >> tmp >> q.x() >> tmp >> q.y() >> tmp >> q.z() >> tmp >>
          vel[0] >> tmp >> vel[1] >> tmp >> vel[2] >> tmp >> accel_bias[0] >>
          tmp >> accel_bias[1] >> tmp >> accel_bias[2] >> tmp >> gyro_bias[0] >>
          tmp >> gyro_bias[1] >> tmp >> gyro_bias[2];

      if (!ss || timestamp < 0 || !isRecordedPose(q, pos)) {
        bad_lines++;
        continue;
      }
      data->gt_timestamps.emplace_back(timestamp);
      data->gt_pose_data.emplace_back(q, pos);
    }
    reportBadLines(path + "data.csv", bad_lines);
  }

  void read_gt_data_pose(const std::string &path) {
    data->gt_timestamps.clear();
    data->gt_pose_data.clear();

    std::ifstream f(path + "data.csv");
    std::string line;
    size_t bad_lines = 0;
    while (nextDataLine(f, line)) {
      std::stringstream ss(line);

      char tmp;
      int64_t timestamp;
      Eigen::Quaterniond q;
      Eigen::Vector3d pos;

      ss >> timestamp >> tmp >> pos[0] >> tmp >> pos[1] >> tmp >> pos[2] >>
          tmp >> q.w() >> tmp >> q.x() >> tmp >> q.y() >> tmp >> q.z();

      if (!ss || timestamp < 0 || !isRecordedPose(q, pos)) {
        bad_lines++;
        continue;
      }
      data->gt_timestamps.emplace_back(timestamp);
      data->gt_pose_data.emplace_back(q, pos);
    }
    reportBadLines(path + "data.csv", bad_lines);
  }

  std::shared_ptr<EurocVioDataset> data;
  bool load_mocap_as_gt;
};  // namespace basalt

}  // namespace basalt

#endif  // DATASET_IO_H
