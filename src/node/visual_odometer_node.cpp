/**
 * @file visual_odometer_node.cpp
 * @brief ROS2 node that runs basalt visual odometry and publishes results as ROS2 messages.
 *
 * Original ROS1 implementation by Matthew Tavatgis (2025).
 * Ported to ROS2 Jazzy by Michael Venz (2026).
 *
 * @copyright BSD 3-Clause License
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

#include <basalt/node/visual_odometer_node.h>
#include <basalt/device/ros_camera.h>
#include <basalt/device/ros_imu.h>
#include <basalt/vi_estimator/vio_estimator.h>
#include <basalt/optical_flow/optical_flow.h>
#include <basalt/calibration/calibration.hpp>
#include <basalt/camera/generic_camera.hpp>
#include <basalt/camera/pinhole_camera.hpp>
#include <basalt/camera/pinhole_radtan8_camera.hpp>
#include <basalt/io/dataset_io.h>
#include <basalt/serialization/headers_serialization.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <cereal/archives/json.hpp>
#include <cereal/cereal.hpp>
#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgproc.hpp>
#include <std_msgs/msg/header.hpp>

namespace basalt
{

  // Load calibration from JSON using cereal — reads complete Calibration<> struct in one call,
  // so no field can be silently skipped. Throws clearly if file is missing or malformed.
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

  // Helper function to load calibration from YAML file
  Calibration<double> loadCalibrationFromYAML(const std::string &calib_path)
  {
    Calibration<double> calib;

    try
    {
      YAML::Node root = YAML::LoadFile(calib_path);

      // Load T_imu_cam transforms (IMU to camera extrinsics)
      if (!root["T_imu_cam"])
      {
        throw std::runtime_error("Missing 'T_imu_cam' in calibration YAML");
      }

      for (const auto &tf : root["T_imu_cam"])
      {
        // Extract translation
        Eigen::Vector3d translation(
            tf["px"].as<double>(),
            tf["py"].as<double>(),
            tf["pz"].as<double>());

        // Extract quaternion (xyzw order)
        Eigen::Quaterniond quat(
            tf["qw"].as<double>(),  // w
            tf["qx"].as<double>(),  // x
            tf["qy"].as<double>(),  // y
            tf["qz"].as<double>()); // z

        Sophus::SE3d T_imu_cam = Sophus::SE3d(quat, translation);
        calib.T_i_c.emplace_back(T_imu_cam);
      }

      // Load camera intrinsics
      if (!root["intrinsics"])
      {
        throw std::runtime_error("Missing 'intrinsics' in calibration YAML");
      }

      for (const auto &cam_node : root["intrinsics"])
      {
        std::string cam_type = cam_node["camera_type"].as<std::string>();

        // Extract intrinsic parameters
        const auto &intr_params = cam_node["intrinsics"];
        double fx = intr_params["fx"].as<double>();
        double fy = intr_params["fy"].as<double>();
        double cx = intr_params["cx"].as<double>();
        double cy = intr_params["cy"].as<double>();

        GenericCamera<double> cam;

        if (cam_type == "pinhole-radtan8")
        {
          // Pinhole with radtan8 distortion (12 parameters)
          // Order: fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, k5, k6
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
          // Standard pinhole model (4 parameters): fx, fy, cx, cy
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

      // Load resolution if available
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

      // Load IMU parameters — warn on missing fields so users don't run with silent bad defaults
      const auto calib_log = rclcpp::get_logger("basalt_calibration");

      if (root["imu_update_rate"])
      {
        calib.imu_update_rate = root["imu_update_rate"].as<double>();
      }
      else
      {
        RCLCPP_WARN(calib_log,
                    "imu_update_rate missing from calibration YAML — defaulting to %.0f Hz. "
                    "This scales IMU noise weighting (sigma_d = sigma_c * sqrt(rate)). "
                    "Add imu_update_rate to your calibration file.",
                    calib.imu_update_rate);
      }

      auto load_vec3 = [&](const char *key, Eigen::Vector3d &out)
      {
        if (root[key] && root[key].IsSequence() && root[key].size() == 3)
          out = Eigen::Vector3d(root[key][0].as<double>(),
                                root[key][1].as<double>(),
                                root[key][2].as<double>());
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

  VisualOdometerNode::VisualOdometerNode(const rclcpp::NodeOptions &options)
      : rclcpp::Node("basalt_vio_node", options), is_initialized_(false)
  {
    RCLCPP_INFO(get_logger(), "Creating basalt_vio_node...");

    // Declare parameters (must be declared before getting them)
    declare_parameter<std::string>("calib_path", "");
    declare_parameter<std::string>("config_path", "");
    declare_parameter<std::string>("left_image_topic", "/oak/stereo/left/image");
    declare_parameter<std::string>("right_image_topic", "/oak/stereo/right/image");
    declare_parameter<std::string>("imu_topic", "");
    declare_parameter<std::string>("odom_frame", "odom");
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<int>("thread_limit", 0);
    declare_parameter<bool>("publish_cloud", true);
    declare_parameter<bool>("publish_images", true);
    declare_parameter<bool>("publish_transform", true);
    declare_parameter<int>("odom_watchdog_timeout_ms", 5000);

    // Schedule async initialization after node is fully constructed
    init_timer_ = create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&VisualOdometerNode::initializeAsync, this));

    RCLCPP_INFO(get_logger(), "Constructor complete - async initialization scheduled");
  }

  namespace
  {
    /// @brief Uniform scalar lookup over the two on-disk forms of the node-level config block.
    ///
    /// Non-owning. The YAML::Node or nlohmann::json handed to the constructor must
    /// outlive the source. A default-constructed source holds nothing, so every key
    /// falls back to its table default.
    class NodeConfigSource
    {
    public:
      NodeConfigSource() = default;
      explicit NodeConfigSource(const YAML::Node &yaml) : yaml_(&yaml) {}
      explicit NodeConfigSource(const nlohmann::json &json) : json_(&json) {}

      // Binding a temporary would dangle silently, so make it a compile error.
      explicit NodeConfigSource(YAML::Node &&) = delete;
      explicit NodeConfigSource(nlohmann::json &&) = delete;

      bool has(const char *key) const
      {
        if (yaml_ != nullptr)
          return static_cast<bool>((*yaml_)[key]);
        if (json_ != nullptr)
          return json_->contains(key);
        return false;
      }

      /// @brief Read one scalar. Only call after has() has returned true for @p key.
      /// @param[in] key Config key to read.
      /// @throws YAML::Exception or nlohmann::json::exception if the value will not convert.
      template <typename T>
      T get(const char *key) const
      {
        if (yaml_ != nullptr)
          return (*yaml_)[key].template as<T>();
        assert(json_ != nullptr);
        return json_->at(key).template get<T>();
      }

    private:
      const YAML::Node *yaml_{nullptr};       ///< non-owning, may be null
      const nlohmann::json *json_{nullptr};   ///< non-owning, may be null
    };

    /// One row per node-level key: name, target, default, and inclusive valid range.
    struct IntKey
    {
      const char *name;
      int *target;
      int def;
      int min;
      int max;
    };

    struct DoubleKey
    {
      const char *name;
      double *target;
      double def;
      double min;
      double max;
    };

    struct BoolKey
    {
      const char *name;
      bool *target;
      bool def;
    };

    /// Apply defaults, then override from the source and clamp to the declared range.
    /// A key that fails to parse keeps its default and warns; the remaining keys still load.
    template <typename Key, std::size_t N>
    void readRangedKeys(const NodeConfigSource &src, const Key (&keys)[N],
                        const rclcpp::Logger &log)
    {
      for (std::size_t i = 0; i < N; ++i)
      {
        const Key &k = keys[i];
        assert(k.target != nullptr);
        assert(k.min <= k.max);
        *k.target = k.def;
        if (!src.has(k.name))
          continue;
        try
        {
          using Value = std::remove_reference_t<decltype(*k.target)>;
          const Value raw = src.template get<Value>(k.name);

          // WHY: std::min and std::max both return NaN when either operand is NaN, so
          // a clamp is not a filter. yaml-cpp decodes `.nan` to a real NaN, and a NaN
          // health threshold makes every comparison in OdometerHealthTrack false,
          // which disables the failsafe silently rather than loudly.
          if constexpr (std::is_floating_point_v<Value>)
          {
            if (!std::isfinite(raw))
            {
              RCLCPP_WARN(log, "%s is not a finite number — using default %s",
                          k.name, std::to_string(k.def).c_str());
              continue;
            }
          }

          const Value clamped = std::min(std::max(raw, k.min), k.max);
          if (clamped != raw)
          {
            RCLCPP_WARN(log, "%s = %s is outside [%s, %s] — clamped to %s",
                        k.name, std::to_string(raw).c_str(),
                        std::to_string(k.min).c_str(), std::to_string(k.max).c_str(),
                        std::to_string(clamped).c_str());
          }
          *k.target = clamped;
        }
        catch (const std::exception &e)
        {
          RCLCPP_WARN(log, "Could not read %s: %s — using default %s",
                      k.name, e.what(), std::to_string(k.def).c_str());
        }
      }
    }

    /// Bool keys have no range, so they get their own loop rather than a dummy one.
    template <std::size_t N>
    void readBoolKeys(const NodeConfigSource &src, const BoolKey (&keys)[N],
                      const rclcpp::Logger &log)
    {
      for (std::size_t i = 0; i < N; ++i)
      {
        const BoolKey &k = keys[i];
        assert(k.target != nullptr);
        *k.target = k.def;
        if (!src.has(k.name))
          continue;
        try
        {
          *k.target = src.get<bool>(k.name);
        }
        catch (const std::exception &e)
        {
          RCLCPP_WARN(log, "Could not read %s: %s — using default", k.name, e.what());
        }
      }
    }

    bool isYamlPath(const std::string &path)
    {
      const auto ends_with = [&path](const std::string &sfx)
      {
        return path.size() >= sfx.size() &&
               path.compare(path.size() - sfx.size(), sfx.size(), sfx) == 0;
      };
      return ends_with(".yaml") || ends_with(".yml");
    }
  } // namespace

  // WHY: the node-level keys used to be read by two hand-written branches, one for YAML
  // and one for JSON, so every new key had to be added twice and the two copies drifted
  // (finding M14). Declaring each key once in a table makes drift impossible and gives
  // every key a range, which is what stops optical_flow_skip_frames-style zeros reaching
  // arithmetic. These keys are ignored by VioConfig::load() and read here instead.
  void VisualOdometerNode::loadNodeConfig(const std::string &config_path)
  {
    const IntKey int_keys[] = {
        {"vio_health_min_keypoints", &min_keypoints_, 1, 0, 100000},
        {"vio_restart_min_features", &restart_min_features_, 0, 0, 100000},
    };
    const DoubleKey double_keys[] = {
        {"vio_health_max_velocity", &max_velocity_, 1.5, 0.0, 1000.0},
        {"vio_health_max_acceleration", &max_acceleration_, 2.0, 0.0, 1000.0},
        {"vio_health_startup_duration", &health_startup_duration_, 0.3, 0.0, 3600.0},
        {"vio_health_keypoint_timeout", &health_keypoint_timeout_, 1.0, 0.0, 3600.0},
        {"vio_restart_feature_timeout", &restart_feature_timeout_, 0.0, 0.0, 3600.0},
        {"vio_stats_log_period", &stats_log_period_, 0.0, 0.0, 3600.0},
        {"init_imu_window_reset", &init_imu_window_reset_, -1.0, -1.0, 3600.0},
    };
    const BoolKey bool_keys[] = {
        {"vio_node_debug", &node_debug_, false},
        {"vio_publish_invalid_odometry", &publish_invalid_odometry_, true},
    };

    YAML::Node yaml_root;
    nlohmann::json json_root;
    NodeConfigSource src;

    if (!config_path.empty())
    {
      try
      {
        if (isYamlPath(config_path))
        {
          yaml_root = YAML::LoadFile(config_path);
          src = NodeConfigSource(yaml_root);
        }
        else
        {
          std::ifstream f(config_path);
          f >> json_root;
          // JSON keeps the node-level keys inside "value0", beside the VioConfig members.
          src = NodeConfigSource(json_root.contains("value0") ? json_root["value0"] : json_root);
        }
      }
      catch (const std::exception &e)
      {
        RCLCPP_WARN(get_logger(), "Could not parse node config from %s: %s — using defaults",
                    config_path.c_str(), e.what());
        src = NodeConfigSource();
      }
    }

    readRangedKeys(src, int_keys, get_logger());
    readRangedKeys(src, double_keys, get_logger());
    readBoolKeys(src, bool_keys, get_logger());

    RCLCPP_INFO(get_logger(),
                "Health params: min_kp=%d, max_v=%.2f m/s, max_a=%.2f m/s^2, startup=%.2fs, kp_timeout=%.2fs",
                min_keypoints_, max_velocity_, max_acceleration_,
                health_startup_duration_, health_keypoint_timeout_);
    RCLCPP_INFO(get_logger(),
                "Recovery params: restart_min_features=%d, restart_feature_timeout=%.2fs, "
                "publish_invalid_odometry=%s, stats_log_period=%.2fs, init_imu_window_reset=%.2fs",
                restart_min_features_, restart_feature_timeout_,
                publish_invalid_odometry_ ? "true" : "false",
                stats_log_period_, init_imu_window_reset_);
  }

  void VisualOdometerNode::initializeAsync()
  {
    // Fire only once
    if (is_initialized_)
    {
      return;
    }
    is_initialized_ = true;
    init_timer_.reset();

    RCLCPP_INFO(get_logger(), "Starting async initialization...");

    try
    {
      // Get parameters
      std::string calib_path = get_parameter("calib_path").as_string();
      std::string config_path = get_parameter("config_path").as_string();
      std::string left_topic = get_parameter("left_image_topic").as_string();
      std::string right_topic = get_parameter("right_image_topic").as_string();
      std::string imu_topic = get_parameter("imu_topic").as_string();
      odom_frame_ = get_parameter("odom_frame").as_string();
      base_frame_ = get_parameter("base_frame").as_string();
      thread_limit_ = get_parameter("thread_limit").as_int();
      publish_cloud_ = get_parameter("publish_cloud").as_bool();
      publish_images_ = get_parameter("publish_images").as_bool();
      publish_transform_ = get_parameter("publish_transform").as_bool();
      // WHY: this is the failsafe's own threshold. A zero or negative value makes the
      // age comparison true on every tick, so the watchdog forces a permanent reset
      // loop and the node never produces odometry. Reading as_int() into an int32_t
      // member also narrows, so bound the value before the assignment.
      {
        const int64_t requested = get_parameter("odom_watchdog_timeout_ms").as_int();
        const int64_t clamped = std::min<int64_t>(60000, std::max<int64_t>(100, requested));
        if (clamped != requested)
        {
          RCLCPP_WARN(get_logger(),
                      "odom_watchdog_timeout_ms = %ld is outside [100, 60000] — clamped to %ld",
                      requested, clamped);
        }
        odom_watchdog_timeout_ms_ = static_cast<int32_t>(clamped);
      }
      use_imu_ = !imu_topic.empty();

      // Initialize TF2 (now safe to call shared_from_this())
      tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(shared_from_this());

      // Create publishers
      odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odometry", rclcpp::SystemDefaultsQoS());
      status_pub_ = create_publisher<std_msgs::msg::Bool>("basalt_vio/status", rclcpp::SystemDefaultsQoS());
      keypoint_ratio_pub_ = create_publisher<std_msgs::msg::Float32>(
          "basalt_vio/keypoint_ratio", rclcpp::SystemDefaultsQoS());
      keypoint_stats_pub_ = create_publisher<basalt_ros2::msg::KeypointStats>(
          "basalt_vio/keypoint_stats", rclcpp::SystemDefaultsQoS());
      if (publish_cloud_)
      {
        pcl_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("keypoints", rclcpp::SystemDefaultsQoS());
      }
      if (publish_images_)
      {
        image_transport::ImageTransport it(shared_from_this());
        left_img_pub_ = it.advertise("basalt_vio/left/image_annotated", 1);
        right_img_pub_ = it.advertise("basalt_vio/right/image_annotated", 1);
        RCLCPP_INFO(get_logger(), "Image annotation publishers created");
      }

      // Odometry freeze watchdog
      watchdog_timer_ = create_wall_timer(std::chrono::seconds(1), [this]()
                                          { checkOdometryWatchdog(); });

      // Initialize camera
      RCLCPP_INFO(get_logger(), "Initializing camera from topics: %s, %s",
                  left_topic.c_str(), right_topic.c_str());
      camera_ = std::make_shared<RosCameraDevice>(shared_from_this(), left_topic, right_topic);
      camera_->start();

      // Initialize IMU
      if (use_imu_)
      {
        RCLCPP_INFO(get_logger(), "Initializing IMU from topic: %s", imu_topic.c_str());
        imu_ = std::make_shared<RosImuDevice>(shared_from_this(), imu_topic);
        imu_->start();
      }

      // WHY: both calibration failure paths used to fall back to
      // RosCameraDevice::exportCalibration(), which returns a default-constructed
      // Calibration with empty intrinsics, T_i_c and resolution. The node then logged
      // "Calibration ready" and the optical-flow thread crashed on the first frame
      // indexing calib_.intrinsics[0] (finding B2). A calibration the node cannot
      // parse is a fatal configuration error, not something to paper over.
      if (calib_path.empty())
      {
        throw std::runtime_error(
            "calib_path is empty — a stereo calibration file is required");
      }

      {
        auto ends_with = [](const std::string &s, const std::string &sfx)
        {
          return s.size() >= sfx.size() &&
                 s.compare(s.size() - sfx.size(), sfx.size(), sfx) == 0;
        };
        const bool is_yaml = ends_with(calib_path, ".yaml") || ends_with(calib_path, ".yml");
        calib_ = is_yaml ? loadCalibrationFromYAML(calib_path)
                         : loadCalibrationFromJSON(calib_path);

        // Stereo VIO uses cam0+cam1 only — trim extra cameras from combined calibrations.
        // WHY: this used to be a blind resize(2) of all three vectors, which grew a
        // short vector with default-constructed entries instead of rejecting it
        // (finding D9). Trim only, never grow, and validate the arity first.
        if (calib_.intrinsics.size() < 2 || calib_.T_i_c.size() < 2 ||
            calib_.resolution.size() < 2)
        {
          throw std::runtime_error(
              "Calibration " + calib_path + " must describe at least 2 cameras: got " +
              std::to_string(calib_.intrinsics.size()) + " intrinsics, " +
              std::to_string(calib_.T_i_c.size()) + " IMU-camera transforms, " +
              std::to_string(calib_.resolution.size()) + " resolutions");
        }
        if (calib_.intrinsics.size() > 2)
        {
          calib_.intrinsics.resize(2);
          calib_.T_i_c.resize(2);
          calib_.resolution.resize(2);
        }

        // WHY: a zero or negative resolution divides by zero in the calibration
        // publisher's rescale path and makes every size-derived bound meaningless,
        // including the detection grid clamp below. Reject it here, once.
        for (size_t i = 0; i < calib_.resolution.size(); ++i)
        {
          if (calib_.resolution[i].x() <= 0 || calib_.resolution[i].y() <= 0)
          {
            throw std::runtime_error(
                "Calibration " + calib_path + " camera " + std::to_string(i) +
                " has a non-positive resolution: " +
                std::to_string(calib_.resolution[i].x()) + "x" +
                std::to_string(calib_.resolution[i].y()));
          }
        }

        RCLCPP_INFO(get_logger(), "Loaded calibration from: %s (%zu cameras, %zu transforms)",
                    calib_path.c_str(), calib_.intrinsics.size(), calib_.T_i_c.size());
      }

      RCLCPP_INFO(get_logger(), "Calibration ready");

      // Get sensor frame ID
      RCLCPP_INFO(get_logger(), "Waiting for frame_id from camera...");
      sensor_frame_ = camera_->getFrameId();
      if (sensor_frame_.empty())
      {
        RCLCPP_WARN(get_logger(), "No frame_id from sensor, assuming '%s'", base_frame_.c_str());
        sensor_frame_ = base_frame_;
      }
      else
      {
        RCLCPP_INFO(get_logger(), "Sensor frame: %s", sensor_frame_.c_str());
      }

      // Load VIO config (stored as member for re-use across resets)
      if (!config_path.empty())
      {
        try
        {
          // WHY: VioConfig::load() writes members as it walks the file, so a throw part
          // way through left vio_config_ as a hybrid of the user's file and stock
          // defaults while the log claimed "using defaults". Load into a fresh local and
          // commit only on success, so the fallback really is the fallback.
          VioConfig candidate;
          candidate.load(config_path);
          vio_config_ = candidate;
          RCLCPP_INFO(get_logger(), "Loaded VIO config from %s", config_path.c_str());
        }
        catch (const std::exception &e)
        {
          RCLCPP_WARN(get_logger(), "Failed to load VIO config: %s — using defaults", e.what());
        }
      }

      // WHY: optical_flow_levels is passed to ManagedImagePyr::setFromImage as a size_t
      // level count, so a negative value converts to about 1.8e19 and the pyramid build
      // loop never terminates, while lvl(i) shifts by more than 63 bits. A large
      // positive value costs the same. Six levels is a 64x reduction, past any use here.
      if (vio_config_.optical_flow_levels < 1 || vio_config_.optical_flow_levels > 6)
      {
        const int clamped = std::min(6, std::max(1, vio_config_.optical_flow_levels));
        RCLCPP_WARN(get_logger(),
                    "optical_flow_levels = %d is outside [1, 6] — clamped to %d",
                    vio_config_.optical_flow_levels, clamped);
        vio_config_.optical_flow_levels = clamped;
      }

      // WHY: optical_flow_skip_frames reaches an integer modulo in every optical-flow
      // implementation (frame_to_frame_optical_flow.h:174, patch_optical_flow.h:170,
      // multiscale_frame_to_frame_optical_flow.h:184), so a 0 raises #DE on the first
      // frame. That is a SIGFPE, not a catchable exception (finding B1).
      if (vio_config_.optical_flow_skip_frames < 1)
      {
        RCLCPP_WARN(get_logger(), "optical_flow_skip_frames = %d is below 1 — clamped to 1",
                    vio_config_.optical_flow_skip_frames);
        vio_config_.optical_flow_skip_frames = 1;
      }

      // WHY: detection_grid_size is a divisor in detectKeypoints(), so 0 divides by
      // zero and anything larger than a dimension wraps size_t and walks the cell loop
      // off the buffer (finding B1). detectKeypoints() now refuses those cases at the
      // fault site, which is what makes the code safe; this clamp exists so a bad value
      // is reported at startup instead of silently detecting nothing.
      //
      // The bound is the SMALLEST image the detector actually sees, not the full frame.
      // The multiscale tracker detects on pyramid levels 0 to optical_flow_levels - 2
      // (multiscale_frame_to_frame_optical_flow.h:357,374), so level 0 of the pyramid
      // is the calibrated resolution and the deepest level is that shifted right by
      // optical_flow_levels - 1. Height matters as much as width: keypoints.cpp wraps
      // on either axis.
      if (vio_config_.optical_flow_detection_grid_size < 1)
      {
        RCLCPP_WARN(get_logger(), "optical_flow_detection_grid_size = %d is below 1 — clamped to 1",
                    vio_config_.optical_flow_detection_grid_size);
        vio_config_.optical_flow_detection_grid_size = 1;
      }
      if (!calib_.resolution.empty())
      {
        // Resolutions are known strictly positive by the check above, and
        // optical_flow_levels is known to be in [1, 6], so the shift is safe.
        const int smallest_side = std::min(calib_.resolution[0].x(), calib_.resolution[0].y());
        const int shift = vio_config_.optical_flow_levels - 1;
        const int max_grid = std::max(1, smallest_side >> shift);
        if (vio_config_.optical_flow_detection_grid_size > max_grid)
        {
          RCLCPP_WARN(get_logger(),
                      "optical_flow_detection_grid_size = %d exceeds %d, the smallest "
                      "pyramid level the detector sees (%d px shrunk by %d levels) — clamped",
                      vio_config_.optical_flow_detection_grid_size, max_grid,
                      smallest_side, shift);
          vio_config_.optical_flow_detection_grid_size = max_grid;
        }
      }

      // Node-level keys (health tracking and recovery) are ignored by VioConfig::load()
      // and read from the same file by the table-driven reader above.
      loadNodeConfig(config_path);

      // Create health trackers
      keypoint_health_ = std::make_unique<OdometerHealthTrack>(health_keypoint_timeout_, health_startup_duration_);
      velocity_health_ = std::make_unique<OdometerHealthTrack>(0.0, health_startup_duration_);
      acceleration_health_ = std::make_unique<OdometerHealthTrack>(0.0, health_startup_duration_);

      // Initialize optical flow — stays running across VIO resets
      optical_flow_ = OpticalFlowFactory::getOpticalFlow(vio_config_, calib_);
      optical_flow_->input_queue.set_capacity(10); // Q1 - bound optical flow input queue
      RCLCPP_INFO(get_logger(),
                  "Optical flow initialized (type=%s, grid=%d, skip=%d, stereo_seed=%.1f px)",
                  vio_config_.optical_flow_type.c_str(),
                  vio_config_.optical_flow_detection_grid_size,
                  vio_config_.optical_flow_skip_frames,
                  vio_config_.optical_flow_stereo_seed_disparity);

      // Initialize bounded output queues (Q2 - 30 = 3 sec at 10 Hz)
      out_state_queue_.set_capacity(30);
      out_vis_queue_.set_capacity(30);

      // Start processing threads.
      // runtimeThread manages the VIO lifecycle (init → run → reset → repeat).
      // statusThread always runs for health monitoring regardless of vis flags.
      camera_processing_thread_ = std::thread(&VisualOdometerNode::cameraProcessingThread, this);
      processing_thread_ = std::thread(&VisualOdometerNode::runtimeThread, this);
      status_thread_ = std::thread(&VisualOdometerNode::statusThread, this);

      RCLCPP_INFO(get_logger(), "Async initialization complete, node started!");
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(get_logger(), "Initialization failed: %s", e.what());
      is_initialized_ = false;
    }
  }

  VisualOdometerNode::~VisualOdometerNode()
  {
    RCLCPP_INFO(get_logger(), "Shutting down node...");
    should_stop_ = true;

    if (imu_)
      imu_->stop();
    if (camera_)
      camera_->stop();

    if (camera_processing_thread_.joinable())
      camera_processing_thread_.join();
    if (processing_thread_.joinable())
      processing_thread_.join();
    if (status_thread_.joinable())
      status_thread_.join();

    // WHY: D4. OpticalFlowBase::processingLoop() exits only on a null input and
    // ~FrameToFrameOpticalFlow joins its thread unconditionally, but nothing in
    // the package ever pushed that null, so that join would wait for ever.
    //
    // This line is INERT TODAY and that is not an accident worth forgetting:
    // D2, the shared_ptr cycle between this node and its device objects, means
    // this destructor never runs at all. Verified 2026-09-27: neither this
    // function's entry nor its exit log line appears on a SIGINT shutdown, and
    // the process exits in 0.2 s with or without this push. D2 is currently
    // masking D4. The moment stage 3.3a breaks that cycle this destructor
    // starts running and this line is the only thing standing between it and a
    // permanent hang, which is why the plan says never to split 3.3a from 3.3b.
    //
    // Safe here: the camera thread is joined above so no producer remains, and
    // teardownEstimator() has already detached the consumer queue.
    if (optical_flow_)
      optical_flow_->input_queue.push(nullptr);

    RCLCPP_INFO(get_logger(), "Terminated, cleaning up.");
  }

  // =============================================================================
  // Camera Processing Thread — always running
  // Feeds frames into optical flow and forwards IMU data to VIO.
  // =============================================================================
  void VisualOdometerNode::cameraProcessingThread()
  {
    uint64_t t_ns;
    std::vector<ManagedImage<uint16_t>> images;
    uint32_t frame_count = 0;
    uint32_t consecutive_misses = 0;

    RCLCPP_INFO(get_logger(), "Camera processing thread started");

    while (rclcpp::ok() && !should_stop_)
    {
      // Poll camera for images
      if (camera_->poll(t_ns, images))
      {
        frame_count++;
        consecutive_misses = 0;
        if (node_debug_)
        {
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000, "frames=%u", frame_count);
        }

        // Create OpticalFlowInput and push to pipeline
        auto opt_flow_input = std::make_shared<OpticalFlowInput>();
        opt_flow_input->t_ns = t_ns;
        for (auto &img : images)
        {
          ImageData img_data;
          auto managed_img = std::make_shared<ManagedImage<uint16_t>>();
          *managed_img = std::move(img);
          img_data.img = managed_img;
          img_data.exposure = 0.0;
          opt_flow_input->img_data.push_back(img_data);
        }
        images.clear();

        // Non-blocking push — drop frame rather than stall camera thread
        if (!optical_flow_->input_queue.try_push(opt_flow_input))
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                               "Optical flow input queue full — dropping frame at t=%lu ns", t_ns);
        }
      }
      else
      {
        consecutive_misses++;
        if (consecutive_misses >= 1000)
        {
          RCLCPP_WARN(get_logger(),
                      "Camera: no frame for %u consecutive polls (~%u ms) — driver running?",
                      consecutive_misses, consecutive_misses);
          consecutive_misses = 0;
        }
      }

      // Forward IMU data to VIO — guarded by vio_mutex_ to prevent access during reset
      if (imu_)
      {
        uint64_t t_imu;
        Eigen::Vector3d accel, gyro;
        while (imu_->poll(t_imu, accel, gyro))
        {
          std::lock_guard<std::mutex> lock(vio_mutex_);
          if (!vio_estimator_)
            break; // VIO is mid-reset
          auto imu_data = std::make_shared<ImuData<double>>();
          imu_data->t_ns = static_cast<int64_t>(t_imu);
          imu_data->accel = accel;
          imu_data->gyro = gyro;
          vio_estimator_->addIMUToQueue(imu_data);
        }
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    RCLCPP_INFO(get_logger(), "Camera processing thread exited (%u total frames)", frame_count);
  }

  // =============================================================================
  // Reset request path, R3
  //
  // WHY: R3. Eight independent sites used to set should_reset_ directly, so by
  // the time runtimeThread acted on it the reason was gone and only a log line
  // recorded it. Warm restart (stage 5.3) has to know whether the state was
  // still trustworthy when the reset fired, which is a property of the cause.
  // =============================================================================
  int64_t VisualOdometerNode::steadyNowNs()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  const char *VisualOdometerNode::resetCauseName(ResetCause cause)
  {
    switch (cause)
    {
    case ResetCause::kNone:              return "none";
    case ResetCause::kKeypointLoss:      return "keypoint loss";
    case ResetCause::kOdometryFreeze:    return "odometry freeze";
    case ResetCause::kStartupTimeout:    return "startup timeout";
    case ResetCause::kVelocityBound:     return "velocity bound exceeded";
    case ResetCause::kAccelerationBound: return "acceleration bound exceeded";
    case ResetCause::kNonFiniteState:    return "non-finite state";
    case ResetCause::kSolverFailure:     return "solver numerical failure";
    }
    return "unknown";
  }

  void VisualOdometerNode::requestReset(ResetCause cause)
  {
    assert(cause != ResetCause::kNone && "a reset must name a cause");
    assert(static_cast<int>(cause) > 0 && "ResetCause is ordered by severity");

    if (should_stop_)
      return;

    // WHY: R3. The cause is the synchronising variable, not should_reset_.
    // Storing it after the flag let runtimeThread observe a pending reset with
    // no cause recorded yet, and first-cause-wins let a keypoint-loss reset
    // mask a non-finite-state reset raised microseconds later. Stage 5.3 picks
    // its restart strategy from exactly this value, so the more severe cause
    // has to win. ResetCause is declared in increasing order of severity, so
    // the comparison is simply the enum order.
    const int incoming = static_cast<int>(cause);
    int pending = reset_cause_.load(std::memory_order_acquire);
    bool recorded = false;
    while (incoming > pending)
    {
      if (reset_cause_.compare_exchange_weak(pending, incoming,
                                             std::memory_order_acq_rel,
                                             std::memory_order_acquire))
      {
        recorded = true;
        break;
      }
    }

    const bool first = !should_reset_.exchange(true);
    startup_success_ = false;

    if (first || recorded)
    {
      RCLCPP_WARN(get_logger(), "VIO reset requested: %s", resetCauseName(cause));
    }
  }

  // =============================================================================
  // Estimator teardown helpers
  // =============================================================================

  /// Pops at most this many items per queue per drain call, so the drain loop
  /// stays bounded even while a producer is still pushing.
  static constexpr int kDrainBurst = 256;

  /// Interval between drain passes while the estimator shuts down.
  static constexpr int kEstimatorDrainPollMs = 2;

  /// Drain passes before the teardown starts saying it is taking a while. The
  /// drain itself never gives up: stopping is exactly what deadlocks the join.
  static constexpr int kEstimatorDrainWarnPolls = 1000; // 2000 ms

  /// Upper bound in milliseconds on handing the shutdown terminators over.
  static constexpr int kTerminatorAttempts = 5000;

  // =============================================================================
  // Velocity and acceleration health for one VIO state.
  //
  // WHY: M5. The acceleration term was (v_b - v_b_prev).norm(), a velocity
  // delta in m/s compared against a threshold documented in m/s^2, so the same
  // config meant different things on a 6 Hz stream and a 20 Hz one. The stage 2
  // review panel found two more defects in the first fix: the delta was taken
  // between two vectors expressed in different body frames, so a brisk yaw read
  // as several g and tripped the bound on any sharp turn, and the previous
  // velocity started at zero, so the first state of every cycle reported the
  // whole current speed as one step while the platform was simply already
  // moving. Difference the world-frame velocity, divide by the real timestep,
  // and let the first state seed rather than be compared.
  // =============================================================================
  void VisualOdometerNode::updateMotionHealth(const Eigen::Vector3d &v_w, int64_t t_ns,
                                              std::chrono::steady_clock::time_point now_tp,
                                              MotionHealthState &state)
  {
    // A norm is frame-invariant, so the speed bound does not care which frame
    // this velocity arrived in.
    const double speed = v_w.norm();
    last_speed_.store(static_cast<float>(speed), std::memory_order_relaxed);
    velocity_health_->update(speed <= max_velocity_, now_tp);

    if (state.have_prev)
    {
      const double dt_s = static_cast<double>(t_ns - state.t_ns_prev) * 1e-9;

      // A duplicate, backwards or implausibly close pair of stamps turns
      // ordinary velocity noise into an enormous acceleration, which would drop
      // navigation's odometry for a sensor artefact. Skip it, but say so:
      // skipping silently disables the bound on a stream with frozen stamps.
      if (dt_s < kMinHealthDtSeconds)
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "Acceleration health skipped: timestep %.6f s is below %.3f s",
                             dt_s, kMinHealthDtSeconds);
      }
      else
      {
        const double accel = (v_w - state.v_w_prev).norm() / dt_s;
        acceleration_health_->update(accel <= max_acceleration_, now_tp);
        if (node_debug_)
        {
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                               "health: speed=%.3f m/s, accel=%.3f m/s^2, dt=%.4f s",
                               speed, accel, dt_s);
        }
      }
    }

    state.v_w_prev = v_w;
    state.t_ns_prev = t_ns;
    state.have_prev = true;
  }

  // =============================================================================
  // Odometry freeze watchdog, one tick.
  //
  // WHY: M2. Two defects, both of which made this useless on a real stream.
  // last_odom_ns_ carried the sensor stamp and was compared against the node
  // clock, so a bag played without --clock reported an age of decades and
  // forced a reset every tick. And `last_ns == 0` returned early, so a VIO
  // that never produced a first fix was indistinguishable from a healthy one.
  // =============================================================================
  void VisualOdometerNode::checkOdometryWatchdog()
  {
    assert(odom_watchdog_timeout_ms_ >= 100 && "the timeout is clamped at load time");

    // WHY: M2. Every timestamp here is steady_clock, the base the health
    // trackers and the wall timer already use. get_clock() reads zero until the
    // first /clock message under use_sim_time, and a paused or step-corrected
    // clock stops the age growing, either of which silently disables the
    // failsafe rather than tripping it.
    const int64_t now_ns = steadyNowNs();
    const int64_t cycle_start_ns = vio_cycle_start_ns_.load(std::memory_order_relaxed);

    // Zero means no VIO cycle is running: either not initialised yet, or
    // mid-teardown. Nothing to watch.
    if (cycle_start_ns == 0)
      return;

    // WHY: M2. Before startup succeeds the deadline runs from the start of the
    // cycle, not from the last publish. Keying it off "has anything been
    // published" was defeated by the pre-startup identity publish: the first
    // state stamps last_odom_ns_, so a VIO that emitted states but never met
    // the startup criteria looked like one with a healthy fix and streamed an
    // identity pose to navigation for ever.
    if (!startup_success_)
    {
      const int64_t startup_age_ms = (now_ns - cycle_start_ns) / 1'000'000;
      if (startup_age_ms > odom_watchdog_timeout_ms_)
      {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                              "VIO STARTUP TIMEOUT: no valid fix after %ld ms, triggering reset",
                              startup_age_ms);
        requestReset(ResetCause::kStartupTimeout);
      }
      return;
    }

    const int64_t last_ns = last_odom_ns_.load(std::memory_order_relaxed);
    if (last_ns == 0)
      return;

    const int64_t age_ms = (now_ns - last_ns) / 1'000'000;
    if (age_ms > odom_watchdog_timeout_ms_)
    {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "VIO FREEZE DETECTED: no odometry for %ld ms, triggering reset",
                            age_ms);
      requestReset(ResetCause::kOdometryFreeze);
    }
  }

  // =============================================================================
  // Empty the estimator output queues, bounded.
  // =============================================================================
  void VisualOdometerNode::drainOutputQueues()
  {
    PoseVelBiasState<double>::Ptr state;
    for (int i = 0; i < kDrainBurst && out_state_queue_.try_pop(state); ++i)
    {
    }

    VioVisualizationData::Ptr vis;
    for (int i = 0; i < kDrainBurst && out_vis_queue_.try_pop(vis); ++i)
    {
    }
  }

  // =============================================================================
  // Tear down the current VIO estimator without racing the optical-flow thread
  // and without deadlocking on a full output queue.
  //
  // WHY: B4 and D3. The optical-flow thread outlives every estimator, so it
  // used to test a bare output_queue pointer and then push through it after
  // the estimator behind it had been destroyed. Separately, the estimator's
  // processing thread pushes into out_state_queue_ with a blocking push, and
  // by teardown time odometerThread has already exited, so nothing pops and
  // the join inside the destructor waited on a thread that could never return.
  // =============================================================================
  void VisualOdometerNode::teardownEstimator()
  {
    assert(optical_flow_ && "teardownEstimator() runs only after initialisation");

    RCLCPP_INFO(get_logger(), "Tearing down VIO estimator...");

    // Silence the watchdog for the duration of the teardown.
    vio_cycle_start_ns_.store(0, std::memory_order_relaxed);
    last_odom_ns_.store(0, std::memory_order_relaxed);

    // B4: detach the consumer first. This returns only once any in-flight
    // push has returned, so nothing can touch vision_data_queue after it.
    optical_flow_->setOutputQueue(nullptr);

    // Take sole ownership. Clearing vio_estimator_ under the mutex stops the
    // camera thread forwarding IMU samples, and lets the join below happen
    // outside vio_mutex_ so a slow shutdown cannot block the camera path.
    VioEstimatorBase::Ptr estimator;
    {
      std::lock_guard<std::mutex> lock(vio_mutex_);
      estimator = vio_estimator_;
      vio_estimator_.reset();
    }

    if (!estimator)
      return;

    assert(estimator->out_marg_queue == nullptr &&
           "a wired marg queue would have to be drained here too");

    // WHY: D3. From here until the join returns, this node is the only thing
    // that can pop out_state_queue_, and the estimator publishes into it with
    // a blocking push. Drain on a helper thread so the estimator can always
    // make progress. A drain loop on this thread stops popping at the exact
    // moment the join starts waiting, which is the deadlock D3 names: the
    // first version of this fix drained for a bounded 2000 ms, warned "joining
    // anyway", and then joined a thread that could never return.
    std::atomic<bool> join_done{false};
    std::thread drainer([this, &join_done]()
                        {
      int polls = 0;
      while (!join_done.load(std::memory_order_acquire))
      {
        drainOutputQueues();
        ++polls;
        if (polls == kEstimatorDrainWarnPolls)
        {
          RCLCPP_WARN(get_logger(),
                      "VIO estimator still shutting down after %d ms, still draining",
                      kEstimatorDrainWarnPolls * kEstimatorDrainPollMs);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(kEstimatorDrainPollMs));
      }
      drainOutputQueues(); });

    pushEstimatorTerminators(*estimator);

    estimator->maybe_join();
    join_done.store(true, std::memory_order_release);
    drainer.join();

    // WHY: D3. drain_input_queues() belongs here and nowhere earlier. Even now
    // that it uses a bounded try_pop, it is only meaningful once the
    // estimator's thread is joined and this is the sole consumer; called
    // before the join its old blocking pop() could lose the race for the last
    // item and wait for ever with no producer left to wake it.
    estimator->drain_input_queues();
    estimator.reset();

    // Anything the estimator pushed on its way out.
    drainOutputQueues();
  }

  // =============================================================================
  // Hand the shutdown terminators to an estimator without blocking.
  //
  // WHY: D3. A blocking push wedges if the target queue is at capacity and the
  // estimator is not consuming, and the two terminators have to be attempted
  // together: pushing the vision terminator first and blocking on it means the
  // IMU terminator that would have freed the estimator never gets pushed.
  // =============================================================================
  void VisualOdometerNode::pushEstimatorTerminators(VioEstimatorBase &estimator)
  {
    bool vision_done = false;
    bool imu_done = !use_imu_;

    for (int attempt = 0; attempt < kTerminatorAttempts; ++attempt)
    {
      if (!vision_done)
        vision_done = estimator.vision_data_queue.try_push(nullptr);

      // WHY: B3. This used to push a default-constructed ImuData. Its t_ns is
      // 0 and its accel and gyro are zero, so it passed every `if (!data)`
      // guard in the estimator and was integrated as a real measurement.
      // IntegratedImuMeasurement::propagateState then asserted on
      // data.t_ns > curr_state.t_ns and aborted the process, on every teardown
      // with IMU enabled. nullptr is the terminator the vision queue already
      // uses and is the one value no producer can emit.
      if (!imu_done)
        imu_done = estimator.imu_data_queue.try_push(nullptr);

      if (vision_done && imu_done)
        return;

      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    RCLCPP_ERROR(get_logger(),
                 "Could not hand the shutdown terminators to the VIO estimator in %d ms "
                 "(vision=%s, imu=%s); the join that follows may block",
                 kTerminatorAttempts, vision_done ? "sent" : "stuck",
                 imu_done ? "sent" : "stuck");
  }

  // =============================================================================
  // Runtime Thread — always running (outer loop = VIO lifecycle)
  // Initialises VIO, spawns odometerThread, waits for reset signal,
  // tears down VIO, drains queues, and repeats.
  // Optical flow is NOT reset — it keeps running across VIO resets for
  // faster recovery (same design as basalt_ros).
  // =============================================================================
  void VisualOdometerNode::runtimeThread()
  {
    RCLCPP_INFO(get_logger(), "Runtime (VIO lifecycle) thread started");

    while (rclcpp::ok() && !should_stop_)
    {

      // --- Initialise VIO ---
      RCLCPP_INFO(get_logger(), "Initialising VIO estimator...");
      {
        std::lock_guard<std::mutex> lock(vio_mutex_);
        vio_estimator_ = VioEstimatorFactory::getVioEstimator(
            vio_config_, calib_, constants::g, use_imu_, false);  // float scalar (faster on ARM NEON)
        // Wire the output queues BEFORE initialize(), which starts the
        // estimator's processing thread. They are plain raw pointers that the
        // thread reads with no synchronisation, so assigning them afterwards is
        // a data race and can silently drop the first state of the cycle.
        vio_estimator_->out_state_queue = &out_state_queue_;
        // Always connect vis queue — statusThread needs it for keypoint health tracking
        vio_estimator_->out_vis_queue = &out_vis_queue_;

        vio_estimator_->initialize(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

        // Connect optical flow output to VIO vision input.
        // WHY: B4. The bare pointer let the optical-flow thread test it and
        // then push through it after this estimator had been destroyed.
        optical_flow_->setOutputQueue(&vio_estimator_->vision_data_queue);
      }
      // Watchdog reference for this cycle. Until the first fix lands, "no
      // odometry for N ms" is measured from here, not from an absent stamp.
      last_odom_ns_.store(0, std::memory_order_relaxed);
      vio_cycle_start_ns_.store(steadyNowNs(), std::memory_order_relaxed);

      RCLCPP_INFO(get_logger(), "VIO estimator ready");

      // Spawn odometerThread for this VIO lifecycle
      std::thread odometer_t(&VisualOdometerNode::odometerThread, this);

      // --- Wait for reset signal (from statusThread) or shutdown ---
      while (rclcpp::ok() && !should_stop_ && !should_reset_)
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }

      // WHY: D3. odometerThread exits on either flag, so join it before the
      // teardown rather than after. Once it is gone nothing else pops
      // out_state_queue_, and teardownEstimator() has to be the drainer while
      // the estimator's own thread finishes.
      if (odometer_t.joinable())
        odometer_t.join();

      const ResetCause cause =
          static_cast<ResetCause>(reset_cause_.load(std::memory_order_relaxed));
      if (should_reset_)
      {
        RCLCPP_INFO(get_logger(), "Resetting VIO, cause: %s", resetCauseName(cause));
      }

      teardownEstimator();

      if (should_stop_)
        break;

      // Flush stale device buffers so new VIO starts with fresh data
      camera_->flushBuffers();
      if (imu_) imu_->flushBuffers();

      // Reset health state and flags for the new VIO cycle
      keypoint_health_->reset();
      velocity_health_->reset();
      acceleration_health_->reset();
      startup_success_ = false;

      // Clear the flag first, then clear the cause only if it is still the one
      // consumed above. A request landing in between keeps its own cause,
      // because the compare-exchange then fails. Clearing the cause first would
      // let such a request record a cause that this store immediately wiped.
      should_reset_ = false;
      int consumed = static_cast<int>(cause);
      reset_cause_.compare_exchange_strong(consumed, static_cast<int>(ResetCause::kNone),
                                           std::memory_order_acq_rel,
                                           std::memory_order_acquire);

      RCLCPP_INFO(get_logger(), "VIO reset complete (%s), reinitialising...",
                  resetCauseName(cause));
    }

    RCLCPP_INFO(get_logger(), "Runtime thread exited");
  }

  // =============================================================================
  // Odometer Thread — one per VIO lifecycle, spawned by runtimeThread
  // Processes VIO state estimates, publishes odometry, and tracks
  // velocity/acceleration health. Exits when should_reset_ or should_stop_.
  // Publishes identity/zero pose before startup_success_ to prevent
  // bad data reaching downstream navigation.
  // =============================================================================
  void VisualOdometerNode::odometerThread()
  {
    basalt::PoseVelBiasState<double>::Ptr data_ptr;

    geometry_msgs::msg::TransformStamped odom_tf;
    odom_tf.header.frame_id = odom_frame_;
    odom_tf.child_frame_id = base_frame_;

    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.frame_id = odom_frame_;
    odom_msg.child_frame_id = base_frame_;

    // Set TBB thread limit for VIO solver
    std::unique_ptr<tbb::global_control> tbb_global_control;
    if (thread_limit_ > 0)
    {
      tbb_global_control = std::make_unique<tbb::global_control>(
          tbb::global_control::max_allowed_parallelism, thread_limit_);
    }

    // Previous world-frame velocity and its sensor stamp, for acceleration
    // health. One per VIO lifecycle, so a reset starts from a clean seed.
    MotionHealthState motion_health;

    RCLCPP_INFO(get_logger(), "Odometer thread started");

    while (rclcpp::ok() && !should_stop_ && !should_reset_)
    {
      if (!out_state_queue_.try_pop(data_ptr))
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
      if (!data_ptr) {
        // nullptr is either: (a) normal VIO shutdown — should_reset_ / should_stop_
        // already set, while-condition exits cleanly; or (b) numerical failure sentinel
        // pushed by optimize() — trigger reset now.
        requestReset(ResetCause::kSolverFailure);
        continue;
      }

      // Validate state (check for NaN/Inf before publishing)
      if (!data_ptr->T_w_i.translation().allFinite() ||
          !data_ptr->T_w_i.unit_quaternion().coeffs().allFinite() ||
          !data_ptr->vel_w_i.allFinite())
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "Non-finite VIO state at t=%ld ns — triggering reset", data_ptr->t_ns);
        requestReset(ResetCause::kNonFiniteState);
        continue;
      }

      rclcpp::Time time_stamp(data_ptr->t_ns);
      auto now_tp = std::chrono::steady_clock::now();
      const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 now_tp.time_since_epoch())
                                 .count();

      // Convert IMU pose to left camera pose using the extrinsic loaded from calib_path.
      // calib_.T_i_c[0] is the cam→IMU transform: p_imu = T_i_c * p_cam.
      // T_w_cam0 = T_w_i * T_i_c[0]  →  cam→imu→world  →  left camera pose in world frame.
      Sophus::SE3d T_w_b = data_ptr->T_w_i * calib_.T_i_c[0];

      // Rotate world-frame IMU velocity into base frame (REP-105: twist must be in child_frame_id)
      Eigen::Vector3d v_b = T_w_b.unit_quaternion().inverse() * data_ptr->vel_w_i;

      Eigen::Vector3d trans_wb = T_w_b.translation();
      Eigen::Quaterniond quat_wb = T_w_b.unit_quaternion();

      odom_tf.header.stamp = time_stamp;
      odom_tf.transform.translation.x = trans_wb.x();
      odom_tf.transform.translation.y = trans_wb.y();
      odom_tf.transform.translation.z = trans_wb.z();
      odom_tf.transform.rotation.x = quat_wb.x();
      odom_tf.transform.rotation.y = quat_wb.y();
      odom_tf.transform.rotation.z = quat_wb.z();
      odom_tf.transform.rotation.w = quat_wb.w();

      odom_msg.header = odom_tf.header;
      odom_msg.twist.twist.linear.x = v_b(0);
      odom_msg.twist.twist.linear.y = v_b(1);
      odom_msg.twist.twist.linear.z = v_b(2);
      odom_msg.pose.pose.orientation = odom_tf.transform.rotation;
      odom_msg.pose.pose.position.x = trans_wb.x();
      odom_msg.pose.pose.position.y = trans_wb.y();
      odom_msg.pose.pose.position.z = trans_wb.z();

      if (!startup_success_)
      {
        // Publish identity pose + zero twist — prevents garbage data reaching AUV nav stack
        odom_msg.pose = geometry_msgs::msg::PoseWithCovariance();
        odom_msg.pose.pose.orientation.w = 1.0; // valid unit quaternion
        odom_msg.twist = geometry_msgs::msg::TwistWithCovariance();
        // Do NOT broadcast TF until startup is confirmed
      }
      else
      {
        if (publish_transform_)
        {
          tf_broadcaster_->sendTransform(odom_tf);
        }
      }

      odom_pub_->publish(odom_msg);
      // WHY: M2. The watchdog measures the age of this stamp, so it has to come
      // from the watchdog's own clock. data_ptr->t_ns is the sensor stamp and
      // belongs to a different timeline entirely.
      last_odom_ns_.store(now_ns, std::memory_order_relaxed);

      updateMotionHealth(data_ptr->vel_w_i, data_ptr->t_ns, now_tp, motion_health);
    }

    RCLCPP_INFO(get_logger(), "Odometer thread exited");
  }

  // =============================================================================
  // Status Thread — always running
  // Processes VIO visualisation data, publishes point cloud and annotated images,
  // tracks keypoint health, and monitors all three health trackers at 10 Hz.
  // Sets should_reset_ when runtime health fails; sets startup_success_ when
  // all startup criteria are met.
  // =============================================================================
  void VisualOdometerNode::statusThread()
  {
    basalt::VioVisualizationData::Ptr data_ptr;

    // Setup PointCloud2 message fields
    sensor_msgs::msg::PointCloud2 pcl_msg;
    pcl_msg.fields.resize(3);
    pcl_msg.fields[0].name = "x";
    pcl_msg.fields[0].offset = 0;
    pcl_msg.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pcl_msg.fields[0].count = 1;
    pcl_msg.fields[1].name = "y";
    pcl_msg.fields[1].offset = 4;
    pcl_msg.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pcl_msg.fields[1].count = 1;
    pcl_msg.fields[2].name = "z";
    pcl_msg.fields[2].offset = 8;
    pcl_msg.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pcl_msg.fields[2].count = 1;
    pcl_msg.header.frame_id = sensor_frame_;
    pcl_msg.height = 1;
    pcl_msg.point_step = 12;
    pcl_msg.is_dense = true;

    // Pre-allocate reusable buffers (O1)
    std::vector<Eigen::Vector3d> valid_points;
    valid_points.reserve(1000);
    cv::Mat gray16, gray8, bgr;

    auto last_health_check = std::chrono::steady_clock::now();

    RCLCPP_INFO(get_logger(), "Status thread started");

    while (rclcpp::ok() && !should_stop_)
    {

      auto now_tp = std::chrono::steady_clock::now();

      // --- Health monitoring at 10 Hz (independent of vis data availability) ---
      if (std::chrono::duration_cast<std::chrono::milliseconds>(
              now_tp - last_health_check)
              .count() >= 100)
      {
        last_health_check = now_tp;

        if (startup_success_)
        {
          // Runtime: trigger VIO reset if any tracker fails
          if (!keypoint_health_->runtime_healthy())
          {
            requestReset(ResetCause::kKeypointLoss);
          }
          else if (!velocity_health_->runtime_healthy())
          {
            requestReset(ResetCause::kVelocityBound);
          }
          else if (!acceleration_health_->runtime_healthy())
          {
            requestReset(ResetCause::kAccelerationBound);
          }
        }
        else
        {
          // Startup: declare success when all three trackers are healthy
          if (!should_reset_ &&
              keypoint_health_->startup_healthy() &&
              velocity_health_->startup_healthy() &&
              acceleration_health_->startup_healthy())
          {
            RCLCPP_INFO(get_logger(), "VIO startup criteria met — publishing odometry");
            startup_success_ = true;
          }
          // Velocity and acceleration are physical safety bounds — fire even before startup
          else if (!should_reset_ &&
                   velocity_health_->is_initialised() &&
                   !velocity_health_->runtime_healthy())
          {
            requestReset(ResetCause::kVelocityBound);
          }
          else if (!should_reset_ &&
                   acceleration_health_->is_initialised() &&
                   !acceleration_health_->runtime_healthy())
          {
            requestReset(ResetCause::kAccelerationBound);
          }
        }

        // WHY: panel. pushOutput() drops a tracked frame when the estimator is
        // behind, which degrades the estimate exactly when the machine is
        // already overloaded. The input side of the same pipeline has warned on
        // a drop since stage 1; this side was silent.
        const uint64_t dropped = optical_flow_->droppedOutputCount();
        if (dropped > last_dropped_output_count_)
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                               "Optical flow dropped %lu frames: the VIO estimator is behind",
                               static_cast<unsigned long>(dropped));
          last_dropped_output_count_ = dropped;
        }

        // Publish estimate_valid status
        std_msgs::msg::Bool status_msg;
        status_msg.data = startup_success_.load();
        status_pub_->publish(status_msg);
      }

      // --- Process visualisation data ---
      if (!out_vis_queue_.try_pop(data_ptr))
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      if (!data_ptr)
        continue;

      rclcpp::Time time_stamp(data_ptr->t_ns);

      // Get current pose transform for world-space point projection
      Sophus::SE3d T_w_i;
      if (!data_ptr->states.empty())
      {
        T_w_i = data_ptr->states.back();
      }
      else if (!data_ptr->frames.empty())
      {
        T_w_i = data_ptr->frames.back();
      }
      else
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Pointcloud unavailable!");
        continue;
      }

      // data_ptr->points are in world frame — transform to left camera frame
      // so pcl_msg frame_id = sensor_frame_ is correct.
      const Sophus::SE3d T_cam_w = (T_w_i * calib_.T_i_c[0]).inverse();
      valid_points.clear();
      for (const Eigen::Vector3d &point : data_ptr->points)
      {
        valid_points.push_back(T_cam_w * point);
      }

      // Update keypoint health (uses count of VIO-tracked 3D points)
      keypoint_health_->update(
          valid_points.size() >= static_cast<size_t>(min_keypoints_),
          std::chrono::steady_clock::now());

      // Publish point cloud
      if (publish_cloud_)
      {
        pcl_msg.header.stamp = time_stamp;
        pcl_msg.width = valid_points.size();
        pcl_msg.row_step = pcl_msg.point_step * pcl_msg.width;
        pcl_msg.data.resize(pcl_msg.row_step);
        for (size_t i = 0; i < valid_points.size(); ++i)
        {
          float x = static_cast<float>(valid_points[i].x());
          float y = static_cast<float>(valid_points[i].y());
          float z = static_cast<float>(valid_points[i].z());
          std::memcpy(&pcl_msg.data[i * 12 + 0], &x, sizeof(float));
          std::memcpy(&pcl_msg.data[i * 12 + 4], &y, sizeof(float));
          std::memcpy(&pcl_msg.data[i * 12 + 8], &z, sizeof(float));
        }
        pcl_pub_->publish(pcl_msg);
      }

      // Publish annotated images with keypoint overlays
      if (publish_images_ && data_ptr->opt_flow_res)
      {
        for (int cam = 0; cam < 2; cam++)
        {
          auto &img_data = data_ptr->opt_flow_res->input_images->img_data[cam];
          if (!img_data.img)
            continue;

          auto &raw = img_data.img;
          cv::Mat gray16_local(raw->h, raw->w, CV_16UC1, raw->ptr);
          gray16_local.convertTo(gray8, CV_8UC1, 1.0 / 256.0);
          cv::cvtColor(gray8, bgr, cv::COLOR_GRAY2BGR);

          // Layer 1: optical-flow tracked keypoints (pink rings)
          if (cam < static_cast<int>(data_ptr->opt_flow_res->observations.size()))
          {
            for (const auto &[kp_id, transform] : data_ptr->opt_flow_res->observations[cam])
            {
              Eigen::Vector2f px = transform.translation();
              cv::circle(bgr, cv::Point(static_cast<int>(px.x()), static_cast<int>(px.y())),
                         3, cv::Scalar(196, 0, 138), 1);
            }
          }

          // Layer 2: VIO-confirmed 3D landmark reprojections (purple filled dots)
          if (cam < static_cast<int>(data_ptr->projections.size()))
          {
            for (const Eigen::Vector4d &proj : data_ptr->projections[cam])
            {
              cv::circle(bgr,
                         cv::Point(static_cast<int>(proj[0]), static_cast<int>(proj[1])),
                         4, cv::Scalar(131, 0, 255), -1);
            }
          }

          auto img_msg = cv_bridge::CvImage(
                             std_msgs::msg::Header(), "bgr8", bgr)
                             .toImageMsg();
          img_msg->header.stamp = time_stamp;
          img_msg->header.frame_id = (cam == 0) ? "oak_left_camera_optical_frame"
                                                : "oak_right_camera_optical_frame";
          if (cam == 0)
            left_img_pub_.publish(*img_msg);
          else
            right_img_pub_.publish(*img_msg);
        }
      }

      // Keypoint quality ratio (VIO-confirmed 3D landmarks / optically-tracked features)
      if (data_ptr->opt_flow_res && !data_ptr->opt_flow_res->observations.empty())
      {
        const auto &obs = data_ptr->opt_flow_res->observations;
        size_t tracked_l = obs[0].size();
        size_t tracked_r = obs.size() > 1 ? obs[1].size() : 0;
        size_t confirmed_l = data_ptr->projections.empty() ? 0 : data_ptr->projections[0].size();
        size_t confirmed_r = data_ptr->projections.size() > 1 ? data_ptr->projections[1].size() : 0;

        if (tracked_l > 0)
        {
          float ratio = static_cast<float>(confirmed_l) / static_cast<float>(tracked_l);

          std_msgs::msg::Float32 ratio_msg;
          ratio_msg.data = ratio;
          keypoint_ratio_pub_->publish(ratio_msg);

          basalt_ros2::msg::KeypointStats stats_msg;
          stats_msg.ratio          = ratio;
          stats_msg.tracked_left   = static_cast<uint32_t>(tracked_l);
          stats_msg.tracked_right  = static_cast<uint32_t>(tracked_r);
          stats_msg.confirmed_left = static_cast<uint32_t>(confirmed_l);
          stats_msg.confirmed_right = static_cast<uint32_t>(confirmed_r);
          keypoint_stats_pub_->publish(stats_msg);

          if (ratio < 0.2f)
          {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Low keypoint quality: %.2f (%zu/%zu confirmed/tracked)",
                                 ratio, confirmed_l, tracked_l);
          }

          if (node_debug_)
          {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
                                 "kp=%.2f (%zu/%zu L | %zu/%zu R) | speed=%.3fm/s"
                                 " | health: kp=%s vel=%s accel=%s",
                                 ratio,
                                 confirmed_l, tracked_l,
                                 confirmed_r, tracked_r,
                                 last_speed_.load(std::memory_order_relaxed),
                                 keypoint_health_->runtime_healthy() ? "OK" : "FAIL",
                                 velocity_health_->runtime_healthy() ? "OK" : "FAIL",
                                 acceleration_health_->runtime_healthy() ? "OK" : "FAIL");
          }
        }
      }
    }

    RCLCPP_INFO(get_logger(), "Status thread exited");
  }

  geometry_msgs::msg::TransformStamped VisualOdometerNode::lookupTransform(
      const std::string &target,
      const std::string &source,
      const rclcpp::Time &time_stamp)
  {
    try
    {
      auto ns = time_stamp.nanoseconds();
      auto time_point = std::chrono::system_clock::time_point(std::chrono::nanoseconds(ns));
      return tf_buffer_->lookupTransform(target, source, time_point, std::chrono::milliseconds(100));
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(get_logger(), "Transform lookup failed: %s", e.what());
      throw;
    }
  }

} // namespace basalt

// Executable entry point for standalone node
int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<basalt::VisualOdometerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
