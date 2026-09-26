/**
 * @file calibration_publisher_node.cpp
 * @brief Loads camera calibration from JSON and publishes ROS2 CameraInfo messages.
 *
 * @author Michael Venz
 * @date 2026
 *
 * @copyright BSD 3-Clause License
 *
 * Copyright (c) 2026, Michael Venz. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright notice,
 *   this list of conditions and the following disclaimer.
 *
 * * Redistributions in binary form must reproduce the above copyright notice,
 *   this list of conditions and the following disclaimer in the documentation
 *   and/or other materials provided with the distribution.
 *
 * * Neither the name of the copyright holder nor the names of its contributors
 *   may be used to endorse or promote products derived from this software
 *   without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <basalt/node/calibration_publisher_node.h>
#include <basalt/camera/generic_camera.hpp>
#include <basalt/camera/pinhole_camera.hpp>
#include <basalt/camera/pinhole_radtan8_camera.hpp>
#include <basalt/serialization/headers_serialization.h>
#include <cereal/archives/json.hpp>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <rclcpp/rclcpp.hpp>

namespace basalt
{
  namespace
  {

    // Load calibration from JSON using cereal — reads complete Calibration<> struct in one call.
    Calibration<double> loadCalibrationFromJSON(const std::string &calib_path)
    {
      Calibration<double> calib;
      std::ifstream file(calib_path, std::ios::binary);
      if (!file.is_open())
        throw std::runtime_error("Cannot open calibration file: " + calib_path);
      try {
        cereal::JSONInputArchive archive(file);
        archive(calib);
      } catch (const std::exception &e) {
        throw std::runtime_error(std::string("Failed to parse calibration JSON: ") + e.what());
      }
      return calib;
    }

    // Helper: Load calibration from YAML file
    Calibration<double> loadCalibrationFromYAML(const std::string &calib_path)
    {
      Calibration<double> calib;

      try
      {
        YAML::Node root = YAML::LoadFile(calib_path);

        if (!root["T_imu_cam"])
        {
          throw std::runtime_error("Missing 'T_imu_cam' in calibration YAML");
        }

        for (const auto &tf : root["T_imu_cam"])
        {
          Eigen::Vector3d translation(tf["px"].as<double>(),
                                      tf["py"].as<double>(),
                                      tf["pz"].as<double>());
          Eigen::Quaterniond quat(tf["qw"].as<double>(),
                                  tf["qx"].as<double>(),
                                  tf["qy"].as<double>(),
                                  tf["qz"].as<double>());
          Sophus::SE3d T_imu_cam = Sophus::SE3d(quat, translation);
          calib.T_i_c.emplace_back(T_imu_cam);
        }

        if (!root["intrinsics"])
        {
          throw std::runtime_error("Missing 'intrinsics' in calibration YAML");
        }

        for (const auto &cam_node : root["intrinsics"])
        {
          std::string cam_type = cam_node["camera_type"].as<std::string>();
          const auto &intr_params = cam_node["intrinsics"];
          double fx = intr_params["fx"].as<double>();
          double fy = intr_params["fy"].as<double>();
          double cx = intr_params["cx"].as<double>();
          double cy = intr_params["cy"].as<double>();

          GenericCamera<double> cam;

          if (cam_type == "pinhole-radtan8")
          {
            Eigen::Matrix<double, 12, 1> radtan8_params;
            radtan8_params << fx, fy, cx, cy,
                intr_params["k1"].as<double>(),
                intr_params["k2"].as<double>(),
                intr_params["p1"].as<double>(),
                intr_params["p2"].as<double>(),
                intr_params["k3"].as<double>(),
                intr_params["k4"].as<double>(),
                intr_params["k5"].as<double>(),
                intr_params["k6"].as<double>();
            PinholeRadtan8Camera<double> radtan8_cam(radtan8_params);
            cam.variant = radtan8_cam;
          }
          else if (cam_type == "pinhole")
          {
            Eigen::Matrix<double, 4, 1> pinhole_params;
            pinhole_params << fx, fy, cx, cy;
            PinholeCamera<double> pinhole_cam(pinhole_params);
            cam.variant = pinhole_cam;
          }
          else
          {
            throw std::runtime_error("Unsupported camera type: " + cam_type);
          }
          calib.intrinsics.emplace_back(cam);
        }

        if (root["resolution"] && root["resolution"].IsSequence())
        {
          for (const auto &res : root["resolution"])
          {
            if (res.IsSequence() && res.size() >= 2)
            {
              calib.resolution.emplace_back(res[0].as<int>(), res[1].as<int>());
            }
          }
        }

        // Warn on missing IMU params so users don't run with silent bad defaults
        const auto calib_log = rclcpp::get_logger("basalt_calibration");
        if (root["imu_update_rate"])
          calib.imu_update_rate = root["imu_update_rate"].as<double>();
        else
          RCLCPP_WARN(calib_log,
                      "imu_update_rate missing from calibration YAML — defaulting to %.0f Hz. "
                      "This scales IMU noise weighting (sigma_d = sigma_c * sqrt(rate)). "
                      "Add imu_update_rate to your calibration file.",
                      calib.imu_update_rate);

        auto load_vec3 = [&](const char *key, Eigen::Vector3d &out)
        {
          if (root[key] && root[key].IsSequence() && root[key].size() == 3)
            out = Eigen::Vector3d(root[key][0].as<double>(), root[key][1].as<double>(), root[key][2].as<double>());
          else
            RCLCPP_WARN(calib_log, "'%s' missing from calibration YAML — using default values.", key);
        };
        load_vec3("accel_noise_std", calib.accel_noise_std);
        load_vec3("gyro_noise_std", calib.gyro_noise_std);
        load_vec3("accel_bias_std", calib.accel_bias_std);
        load_vec3("gyro_bias_std", calib.gyro_bias_std);

        if (root["calib_accel_bias"] && root["calib_accel_bias"].IsSequence() && root["calib_accel_bias"].size() == 9)
        {
          for (int i = 0; i < 9; ++i)
            calib.calib_accel_bias.getParam()(i) = root["calib_accel_bias"][i].as<double>();
        }
        else
        {
          RCLCPP_WARN(calib_log,
                      "calib_accel_bias missing or wrong size in calibration YAML — "
                      "using zero bias. VIO will estimate accelerometer bias online from scratch.");
        }

        if (root["calib_gyro_bias"] && root["calib_gyro_bias"].IsSequence() && root["calib_gyro_bias"].size() == 12)
        {
          for (int i = 0; i < 12; ++i)
            calib.calib_gyro_bias.getParam()(i) = root["calib_gyro_bias"][i].as<double>();
        }
        else
        {
          RCLCPP_WARN(calib_log,
                      "calib_gyro_bias missing or wrong size in calibration YAML — "
                      "using zero bias. VIO will estimate gyroscope bias online from scratch.");
        }

        if (root["cam_time_offset_ns"])
          calib.cam_time_offset_ns = root["cam_time_offset_ns"].as<int64_t>();

        return calib;
      }
      catch (const std::exception &e)
      {
        throw std::runtime_error(std::string("Failed to load calibration YAML: ") + e.what());
      }
    }

  } // anonymous namespace

  CalibrationPublisherNode::CalibrationPublisherNode(const rclcpp::NodeOptions &options)
      : rclcpp::Node("calibration_publisher_node", options)
  {
    RCLCPP_INFO(get_logger(), "Creating calibration_publisher_node...");

    // Declare parameters
    declare_parameter<std::string>("calib_path", "");
    declare_parameter<std::string>("depthai_config_path", "");
    declare_parameter<std::string>("left_camera_info_topic", "/basalt/left/camera_info");
    declare_parameter<std::string>("right_camera_info_topic", "/basalt/right/camera_info");
    declare_parameter<std::string>("rgb_camera_info_topic", "/basalt/rgb/camera_info");
    declare_parameter<int>("publish_interval_hz", 10);

    // Schedule async initialization
    init_timer_ = create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&CalibrationPublisherNode::initializeAsync, this));

    RCLCPP_INFO(get_logger(), "Constructor complete - async initialization scheduled");
  }

  CalibrationPublisherNode::~CalibrationPublisherNode()
  {
    if (init_timer_)
      init_timer_.reset();
    if (publish_timer_)
      publish_timer_.reset();
  }

  void CalibrationPublisherNode::initializeAsync()
  {
    if (is_initialized_)
    {
      return;
    }
    is_initialized_ = true;
    init_timer_.reset();

    RCLCPP_INFO(get_logger(), "Starting async initialization...");

    try
    {
      std::string calib_path = get_parameter("calib_path").as_string();
      std::string depthai_cfg_path = get_parameter("depthai_config_path").as_string();
      std::string left_topic = get_parameter("left_camera_info_topic").as_string();
      std::string right_topic = get_parameter("right_camera_info_topic").as_string();
      std::string rgb_topic = get_parameter("rgb_camera_info_topic").as_string();
      int hz = get_parameter("publish_interval_hz").as_int();

      // WHY: the clamp used to sit on the result of 1000 / hz, so it caught a negative
      // rate but not a zero one. Integer division by zero is a SIGFPE, which no catch
      // block can recover (finding M9). Clamp the divisor, not the quotient.
      if (hz < 1)
      {
        RCLCPP_WARN(get_logger(), "publish_interval_hz = %d is below 1 — clamped to 1", hz);
        hz = 1;
      }

      if (calib_path.empty())
      {
        throw std::runtime_error("calib_path parameter is empty");
      }

      // Load calibration
      auto ends_with = [](const std::string &s, const std::string &sfx)
      {
        return s.size() >= sfx.size() &&
               s.compare(s.size() - sfx.size(), sfx.size(), sfx) == 0;
      };
      const bool is_yaml = ends_with(calib_path, ".yaml") || ends_with(calib_path, ".yml");
      calib_ = is_yaml ? loadCalibrationFromYAML(calib_path)
                       : loadCalibrationFromJSON(calib_path);

      RCLCPP_INFO(get_logger(), "Successfully loaded calibration from: %s", calib_path.c_str());

      // Resolutions the DepthAI driver is actually configured to emit.
      // Left zero-initialised when no config is given, which disables scaling below.
      cv::Size left_op_size, right_op_size, rgb_op_size;
      if (!depthai_cfg_path.empty())
      {
        try
        {
          YAML::Node dcfg = YAML::LoadFile(depthai_cfg_path);
          auto oak = dcfg["/oak"]["ros__parameters"];
          auto get_size = [&](const char *cam) -> cv::Size
          {
            auto n = oak[cam];
            return cv::Size(n["i_width"].as<int>(), n["i_height"].as<int>());
          };
          left_op_size = get_size("left");
          right_op_size = get_size("right");
          rgb_op_size = get_size("rgb");
          RCLCPP_INFO(get_logger(),
                      "DepthAI config loaded: left=%dx%d right=%dx%d rgb=%dx%d",
                      left_op_size.width, left_op_size.height,
                      right_op_size.width, right_op_size.height,
                      rgb_op_size.width, rgb_op_size.height);
        }
        catch (const std::exception &e)
        {
          RCLCPP_WARN(get_logger(),
                      "Failed to load depthai config '%s': %s — using calibration file resolution",
                      depthai_cfg_path.c_str(), e.what());
        }
      }

      // WHY: calibration is captured at the sensor's native resolution, but the DepthAI
      // driver may publish downscaled images. Intrinsics are resolution-dependent, so
      // publishing native fx/fy/cx/cy against a smaller image leaves rectification and
      // every 3D reprojection wrong by exactly the scale factor.
      auto scaleIntrinsics = [](cv::Mat &K, cv::Size &img_size, const cv::Size &op_size)
      {
        if (op_size.width == 0 || op_size.width == img_size.width)
          return;
        const double sx = static_cast<double>(op_size.width) / img_size.width;
        const double sy = static_cast<double>(op_size.height) / img_size.height;
        K.at<double>(0, 0) *= sx; // fx
        K.at<double>(1, 1) *= sy; // fy
        K.at<double>(0, 2) *= sx; // cx
        K.at<double>(1, 2) *= sy; // cy
        img_size = op_size;
      };

      if (calib_.intrinsics.size() < 2)
      {
        throw std::runtime_error("Calibration must contain at least 2 cameras");
      }
      if (calib_.T_i_c.size() < 2)
      {
        throw std::runtime_error("Calibration must contain at least 2 IMU-camera transforms");
      }

      // Extract camera parameters
      cv::Mat K_left, D_left, K_right, D_right;
      cv::Size image_size;

      if (!calib_.resolution.empty())
      {
        // calib_.resolution is vector of Eigen::Matrix<int, 2, 1> (width, height)
        image_size = cv::Size(calib_.resolution[0](0), calib_.resolution[0](1));
      }
      else
      {
        // Default fallback
        image_size = cv::Size(640, 400);
      }

      cameraToKD(calib_.intrinsics[0], K_left, D_left, image_size);
      cameraToKD(calib_.intrinsics[1], K_right, D_right, image_size);

      scaleIntrinsics(K_left, image_size, left_op_size);

      // WHY: right camera_info previously reported the left camera's image_size, which is
      // wrong the moment the two sensors differ in resolution. Read cam1's own entry.
      cv::Size right_size = (calib_.resolution.size() > 1)
                                ? cv::Size(calib_.resolution[1](0), calib_.resolution[1](1))
                                : cv::Size(640, 400);
      scaleIntrinsics(K_right, right_size, right_op_size);

      // Compute relative pose: right camera in left camera frame
      // T_left_imu = inv(T_imu_left), T_right_imu = T_imu_right
      // T_left_right = T_left_imu * T_imu_right
      Sophus::SE3d T_imu_left = calib_.T_i_c[0];
      Sophus::SE3d T_imu_right = calib_.T_i_c[1];
      Sophus::SE3d T_left_imu = T_imu_left.inverse();
      Sophus::SE3d T_left_right = T_left_imu * T_imu_right;

      // Extract R and t for cv::stereoRectify
      Eigen::Matrix3d R_mat = T_left_right.rotationMatrix();
      Eigen::Vector3d t_vec = T_left_right.translation();

      cv::Mat R(3, 3, CV_64F);
      cv::Mat t(3, 1, CV_64F);
      for (int i = 0; i < 3; ++i)
      {
        for (int j = 0; j < 3; ++j)
        {
          R.at<double>(i, j) = R_mat(i, j);
        }
        t.at<double>(i, 0) = t_vec(i);
      }

      // Compute rectification transforms
      cv::Mat R1, R2, P1, P2, Q;
      cv::stereoRectify(K_left, D_left, K_right, D_right, image_size,
                        R, t, R1, R2, P1, P2, Q,
                        cv::CALIB_ZERO_DISPARITY, 0);

      RCLCPP_INFO(get_logger(), "Computed stereo rectification matrices");

      // Build CameraInfo messages
      left_info_msg_.header.frame_id = "oak_left_camera_optical_frame";
      left_info_msg_.height = image_size.height;
      left_info_msg_.width = image_size.width;
      // WHY: cameraToKD emits 8 coefficients (k1,k2,p1,p2,k3,k4,k5,k6) from Basalt's
      // pinhole-radtan8 model. "plumb_bob" is a 5-coefficient model, so consumers such as
      // image_proc silently dropped k4..k6 and mis-rectified the image edges.
      left_info_msg_.distortion_model = "rational_polynomial";
      left_info_msg_.d.assign(D_left.ptr<double>(), D_left.ptr<double>() + D_left.total());

      // K matrix
      std::copy(K_left.ptr<double>(), K_left.ptr<double>() + 9, left_info_msg_.k.begin());
      // R matrix (rectification rotation)
      std::copy(R1.ptr<double>(), R1.ptr<double>() + 9, left_info_msg_.r.begin());
      // P matrix (projection after rectification)
      std::copy(P1.ptr<double>(), P1.ptr<double>() + 12, left_info_msg_.p.begin());

      right_info_msg_.header.frame_id = "oak_right_camera_optical_frame";
      right_info_msg_.height = right_size.height;
      right_info_msg_.width = right_size.width;
      right_info_msg_.distortion_model = "rational_polynomial";
      right_info_msg_.d.assign(D_right.ptr<double>(), D_right.ptr<double>() + D_right.total());

      std::copy(K_right.ptr<double>(), K_right.ptr<double>() + 9, right_info_msg_.k.begin());
      std::copy(R2.ptr<double>(), R2.ptr<double>() + 9, right_info_msg_.r.begin());
      std::copy(P2.ptr<double>(), P2.ptr<double>() + 12, right_info_msg_.p.begin());

      // Create publishers with SystemDefaultsQoS (RELIABLE+VOLATILE) for compatibility
      // with image_proc::RectifyNode (which subscribes with default VOLATILE durability)
      auto qos = rclcpp::SystemDefaultsQoS();

      // Optional third (RGB) camera — only published when the calibration carries cam2.
      if (calib_.intrinsics.size() >= 3 && calib_.resolution.size() >= 3)
      {
        cv::Mat K_rgb, D_rgb;
        cv::Size rgb_size(calib_.resolution[2](0), calib_.resolution[2](1));
        cameraToKD(calib_.intrinsics[2], K_rgb, D_rgb, rgb_size);
        scaleIntrinsics(K_rgb, rgb_size, rgb_op_size);

        rgb_info_msg_.header.frame_id = "oak_rgb_camera_optical_frame";
        rgb_info_msg_.height = rgb_size.height;
        rgb_info_msg_.width = rgb_size.width;
        rgb_info_msg_.distortion_model = "rational_polynomial";
        rgb_info_msg_.d.assign(D_rgb.ptr<double>(), D_rgb.ptr<double>() + D_rgb.total());
        std::copy(K_rgb.ptr<double>(), K_rgb.ptr<double>() + 9, rgb_info_msg_.k.begin());

        // Monocular camera: identity rectification, P = [K | 0]
        rgb_info_msg_.r[0] = 1.0;
        rgb_info_msg_.r[4] = 1.0;
        rgb_info_msg_.r[8] = 1.0;
        rgb_info_msg_.p[0] = K_rgb.at<double>(0, 0);  // fx
        rgb_info_msg_.p[2] = K_rgb.at<double>(0, 2);  // cx
        rgb_info_msg_.p[5] = K_rgb.at<double>(1, 1);  // fy
        rgb_info_msg_.p[6] = K_rgb.at<double>(1, 2);  // cy
        rgb_info_msg_.p[10] = 1.0;

        rgb_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(rgb_topic, qos);
        RCLCPP_INFO(get_logger(), "RGB publisher created: %s (%dx%d)",
                    rgb_topic.c_str(), rgb_size.width, rgb_size.height);
      }
      else
      {
        RCLCPP_INFO(get_logger(), "No cam2 in calibration — RGB camera_info not published");
      }

      left_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(left_topic, qos);
      right_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(right_topic, qos);

      RCLCPP_INFO(get_logger(), "Publishers created: %s, %s", left_topic.c_str(), right_topic.c_str());

      // Create publishing timer
      const int period_ms = std::max(1, 1000 / hz);
      publish_timer_ = create_wall_timer(
          std::chrono::milliseconds(period_ms),
          std::bind(&CalibrationPublisherNode::publishCameraInfo, this));

      RCLCPP_INFO(get_logger(), "Initialization complete - publishing CameraInfo at %d Hz", hz);
    }
    catch (const std::exception &e)
    {
      RCLCPP_FATAL(get_logger(), "Initialization failed: %s", e.what());
      rclcpp::shutdown();
    }
  }

  void CalibrationPublisherNode::publishCameraInfo()
  {
    auto now = get_clock()->now();
    left_info_msg_.header.stamp = now;
    right_info_msg_.header.stamp = now;
    left_info_pub_->publish(left_info_msg_);
    right_info_pub_->publish(right_info_msg_);
    if (rgb_info_pub_)
    {
      rgb_info_msg_.header.stamp = now;
      rgb_info_pub_->publish(rgb_info_msg_);
    }
  }

  void CalibrationPublisherNode::cameraToKD(const GenericCamera<double> &cam,
                                            cv::Mat &K,
                                            cv::Mat &D,
                                            const cv::Size & /* image_size */)
  {
    K = cv::Mat::eye(3, 3, CV_64F);
    D = cv::Mat::zeros(1, 8, CV_64F);

    // Use std::visit to extract parameters from the variant
    std::visit(
        [&](const auto &camera_model)
        {
          using CamType = std::decay_t<decltype(camera_model)>;

          if constexpr (std::is_same_v<CamType, PinholeRadtan8Camera<double>>)
          {
            // PinholeRadtan8Camera stores: [fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, k5, k6]
            const auto &params = camera_model.getParam();
            K.at<double>(0, 0) = params[0]; // fx
            K.at<double>(1, 1) = params[1]; // fy
            K.at<double>(0, 2) = params[2]; // cx
            K.at<double>(1, 2) = params[3]; // cy

            // Distortion: k1, k2, p1, p2, k3, k4, k5, k6
            D.at<double>(0, 0) = params[4];  // k1
            D.at<double>(0, 1) = params[5];  // k2
            D.at<double>(0, 2) = params[6];  // p1
            D.at<double>(0, 3) = params[7];  // p2
            D.at<double>(0, 4) = params[8];  // k3
            D.at<double>(0, 5) = params[9];  // k4
            D.at<double>(0, 6) = params[10]; // k5
            D.at<double>(0, 7) = params[11]; // k6
          }
          else if constexpr (std::is_same_v<CamType, PinholeCamera<double>>)
          {
            // PinholeCamera stores: [fx, fy, cx, cy]
            const auto &params = camera_model.getParam();
            K.at<double>(0, 0) = params[0]; // fx
            K.at<double>(1, 1) = params[1]; // fy
            K.at<double>(0, 2) = params[2]; // cx
            K.at<double>(1, 2) = params[3]; // cy
            // D stays zero (no distortion)
          }
        },
        cam.variant);
  }

} // namespace basalt
