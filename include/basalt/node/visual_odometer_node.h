#pragma once

#include <atomic>
#include <cassert>
#include <chrono>
#include <memory>
#include <mutex>
#include <thread>
#include <tbb/global_control.h>
#include <tbb/concurrent_queue.h>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <basalt_ros2/msg/keypoint_stats.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <image_transport/image_transport.hpp>

#include <basalt/vi_estimator/vio_estimator.h>
#include <basalt/optical_flow/optical_flow.h>
#include <basalt/calibration/calibration.hpp>
#include <basalt/device/ros_camera.h>
#include <basalt/device/ros_imu.h>
#include "basalt/node/odometer_health_track.hpp"

namespace basalt {

/// VisualOdometerNode — main ROS2 node for VIO odometry
class VisualOdometerNode : public rclcpp::Node {
 public:
  explicit VisualOdometerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  virtual ~VisualOdometerNode();

 private:
  // Parameters
  int thread_limit_;
  bool publish_cloud_;
  bool publish_images_;
  bool publish_transform_{true};
  std::string odom_frame_;
  std::string base_frame_;
  std::string sensor_frame_;

  // VIO health parameters (loaded from vio_config, defaults match basalt_ros).
  // Authoritative defaults and valid ranges live in the tables in loadNodeConfig();
  // these initialisers only cover the no-config-file path.
  int    min_keypoints_{1};
  double max_velocity_{1.5};
  double max_acceleration_{2.0};   // m/s^2, see M5 note in odometerThread
  double health_startup_duration_{0.3};
  double health_keypoint_timeout_{1.0};

  // Recovery keys (stage 5). Every default reproduces pre-recovery behaviour.
  int    restart_min_features_{0};        // 0 = feature gate disabled
  double restart_feature_timeout_{0.0};   // 0 = wait indefinitely
  bool   publish_invalid_odometry_{true}; // true = publish regardless of startup success
  double stats_log_period_{0.0};          // 0 = statistics logging off
  double init_imu_window_reset_{-1.0};    // negative = same window as a cold start

  // Publishers
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pcl_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr status_pub_;
  rclcpp::Publisher<basalt_ros2::msg::KeypointStats>::SharedPtr keypoint_stats_pub_;
  image_transport::Publisher left_img_pub_;
  image_transport::Publisher right_img_pub_;

  // TF2
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // Stored for VIO re-initialisation across resets
  Calibration<double> calib_;
  VioConfig vio_config_;
  bool use_imu_{false};

  // VIO components
  std::shared_ptr<RosCameraDevice> camera_;
  std::shared_ptr<RosImuDevice> imu_;
  std::shared_ptr<OpticalFlowBase> optical_flow_;
  std::shared_ptr<VioEstimatorBase> vio_estimator_;

  // Mutex protecting vio_estimator_ during reset (camera thread reads, runtime thread writes).
  //
  // Lock order, if both are ever needed at once: vio_mutex_ before
  // OpticalFlowBase::output_queue_mutex_, never the reverse. runtimeThread
  // already nests them that way when it attaches the output queue; every other
  // site takes them one at a time. A pushOutput() that needed vio_mutex_ would
  // create an ABBA deadlock, so it must not acquire it.
  std::mutex vio_mutex_;

  // Threading and control
  std::thread camera_processing_thread_;
  std::thread processing_thread_;
  std::thread status_thread_;

  // Data queues
  tbb::concurrent_bounded_queue<basalt::PoseVelBiasState<double>::Ptr> out_state_queue_;
  tbb::concurrent_bounded_queue<basalt::VioVisualizationData::Ptr> out_vis_queue_;

  // Odometry freeze watchdog.
  // WHY: M2. Both fields hold monotonic steady_clock nanoseconds, via
  // steadyNowNs(). last_odom_ns_ used to carry the sensor stamp while the
  // watchdog compared it against the node clock, so any stream whose
  // timestamps sat away from wall time reported a nonsense age and forced a
  // reset on every tick. The ROS clock is wrong here too: it reads zero until
  // the first /clock message under use_sim_time, and a paused or
  // step-corrected clock stops the age growing, which disables the failsafe.
  std::atomic<int64_t> last_odom_ns_{0};       // monotonic, at the last odometry publish
  std::atomic<int64_t> vio_cycle_start_ns_{0}; // monotonic, when the current VIO cycle began
  int32_t odom_watchdog_timeout_ms_{5000};
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr keypoint_ratio_pub_;

  /// Last dropped-frame count reported, so statusThread warns on growth only.
  /// Read and written by statusThread alone.
  uint64_t last_dropped_output_count_{0};

  // VIO health trackers
  std::unique_ptr<OdometerHealthTrack> keypoint_health_;
  std::unique_ptr<OdometerHealthTrack> velocity_health_;
  std::unique_ptr<OdometerHealthTrack> acceleration_health_;

  /// @brief Why the pending reset was requested.
  ///
  /// The split that matters for warm restart (stage 5.3) is "the world went
  /// away" (kKeypointLoss, kOdometryFreeze, kStartupTimeout), where the state
  /// was fine and the input stopped, versus "the state went bad"
  /// (kVelocityBound, kAccelerationBound, kNonFiniteState, kSolverFailure).
  /// Only the first group leaves estimator-derived quantities trustworthy.
  enum class ResetCause : int
  {
    kNone = 0,           ///< No reset pending.
    kKeypointLoss,       ///< Too few tracked keypoints for too long.
    kOdometryFreeze,     ///< Watchdog: odometry stopped after a good first fix.
    kStartupTimeout,     ///< Watchdog: no first fix within the timeout.
    kVelocityBound,      ///< Estimated speed exceeded vio_health_max_velocity.
    kAccelerationBound,  ///< Estimated acceleration exceeded vio_health_max_acceleration.
    kNonFiniteState,     ///< NaN or Inf in the published pose or velocity.
    kSolverFailure,      ///< Estimator reported numerical failure.
  };

  /// @brief Human-readable name for a reset cause, for logs and status.
  /// @param[in] cause Cause to name.
  /// @return Static string, never null, "unknown" for an out-of-range value.
  static const char *resetCauseName(ResetCause cause);

  /// @brief Monotonic nanoseconds, the time base for every watchdog deadline.
  static int64_t steadyNowNs();

  /// @brief Request a VIO reset, recording why.
  ///
  /// The first caller to win the flag sets the cause; later callers are
  /// ignored until runtimeThread has consumed the reset. Safe to call from any
  /// thread and safe to call when a reset or a shutdown is already pending.
  ///
  /// @param[in] cause Why the reset is needed.
  void requestReset(ResetCause cause);

  // Runtime state flags
  std::atomic<bool> should_reset_{false};    // set by requestReset(), cleared by runtimeThread
  std::atomic<int> reset_cause_{0};          // ResetCause for the pending reset
  std::atomic<bool> startup_success_{false}; // set by statusThread, cleared on reset
  std::atomic<float> last_speed_{0.0f};      // updated by odometerThread, read by statusThread
  bool node_debug_{false};                   // enable verbose throttled health logging

  // Thread functions
  void cameraProcessingThread();  // always running — feeds optical flow + IMU
  void runtimeThread();           // always running — VIO lifecycle orchestrator
  void odometerThread();          // per VIO lifecycle — publishes odometry, tracks health
  void statusThread();            // always running — vis output, health monitoring, status pub
  void initializeAsync();

  /// Per-cycle state for the velocity and acceleration health trackers.
  /// World-frame, because differencing body-frame velocities across a rotation
  /// reads yaw as acceleration.
  struct MotionHealthState
  {
    Eigen::Vector3d v_w_prev{Eigen::Vector3d::Zero()};
    int64_t t_ns_prev{0};
    bool have_prev{false};
  };

  /// Timesteps shorter than this are not trusted to divide a velocity delta.
  static constexpr double kMinHealthDtSeconds = 0.005;

  /// @brief Update the velocity and acceleration health trackers for one state.
  /// @param[in]     v_w     World-frame velocity of this state.
  /// @param[in]     t_ns    Sensor timestamp of this state, nanoseconds.
  /// @param[in]     now_tp  Monotonic time to stamp the health trackers with.
  /// @param[in,out] state   Previous-sample state, seeded by the first call.
  /// @post state.have_prev is true.
  void updateMotionHealth(const Eigen::Vector3d &v_w, int64_t t_ns,
                          std::chrono::steady_clock::time_point now_tp,
                          MotionHealthState &state);

  /// @brief Hand the shutdown terminators to an estimator without blocking.
  /// @param[in,out] estimator Estimator being torn down.
  void pushEstimatorTerminators(VioEstimatorBase &estimator);

  /// @brief Destroy the current VIO estimator safely.
  ///
  /// Detaches the optical-flow consumer queue before the estimator that owns
  /// it is destroyed, then drains the estimator output queues while its
  /// processing thread winds down, so the join cannot block on a full queue.
  /// Safe to call with no estimator built. Call only from runtimeThread, and
  /// only once odometerThread has been joined.
  void teardownEstimator();

  /// @brief Pop everything currently queued in out_state_queue_ and
  ///        out_vis_queue_, up to a bounded burst per queue.
  /// @post Both queues are empty unless a producer refilled them during the call.
  void drainOutputQueues();

  /// @brief One tick of the odometry freeze watchdog.
  ///
  /// Fires a reset when no odometry has been published for longer than
  /// odom_watchdog_timeout_ms_. Before the first fix of a cycle the age is
  /// measured from the cycle start, so a VIO that never converges is caught by
  /// the same timeout instead of looking healthy forever.
  void checkOdometryWatchdog();

  /// @brief Load the node-level config keys from a YAML or JSON config file.
  /// @param[in] config_path Path to the config file, or empty for defaults only.
  ///
  /// Applies the table defaults first, then any values present in the file, clamped
  /// to the declared range and rejected if not finite. Never throws: an unreadable
  /// or malformed file leaves every key at its default and logs a warning.
  void loadNodeConfig(const std::string& config_path);

  geometry_msgs::msg::TransformStamped lookupTransform(
      const std::string& target,
      const std::string& source,
      const rclcpp::Time& time_stamp);

  // Initialization timer
  rclcpp::TimerBase::SharedPtr init_timer_;
  bool is_initialized_ = false;

  // Thread shutdown control
  std::atomic<bool> should_stop_{false};
};

}  // namespace basalt
