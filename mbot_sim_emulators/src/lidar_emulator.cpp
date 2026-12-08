// Emulates the RPLidar driver (node sllidar_node) by ray casting the
// ground-truth occupancy grid along the ground-truth trajectory.
// See docs/DESIGN.md sections 4.4 and 8.2.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

#include "mbot_sim_emulators/geometry.hpp"
#include "mbot_sim_emulators/occupancy_grid.hpp"
#include "mbot_sim_emulators/pose_buffer.hpp"
#include "mbot_sim_emulators/raycast.hpp"
#include "mbot_sim_emulators/scan_model.hpp"

namespace mbot_sim_emulators
{
namespace
{

constexpr int64_t kPoseWindowNs = 2'000'000'000;     // ground-truth history
constexpr int64_t kMaxPoseGapNs = 500'000'000;       // larger gaps restart the history
constexpr int64_t kMaxStampSkewNs = 1'000'000'000;   // larger skew means a non wall-clock stamp
constexpr double kMountTimeout = 5.0;                // [s] before the fallback mount is used
const Pose2D kFallbackMount{0.0, 0.0, 3.14};          // base_footprint -> lidar_link (URDF)

int64_t toNanoseconds(double seconds)
{
  return static_cast<int64_t>(std::llround(seconds * 1e9));
}

}  // namespace

class LidarEmulator : public rclcpp::Node
{
public:
  LidarEmulator()
  : Node("sllidar_node"), poses_(kPoseWindowNs)
  {
    const std::string map_yaml = declare_parameter<std::string>("map_yaml", "");
    frame_id_ = declare_parameter<std::string>("frame_id", "lidar_link");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    num_beams_ = static_cast<int>(declare_parameter<int64_t>("num_beams", 1080));
    scan_period_ = declare_parameter<double>("scan_period", 0.0975);
    range_min_ = declare_parameter<double>("range_min", 0.05);
    range_max_ = declare_parameter<double>("range_max", 12.0);
    range_model_.min_valid_range = declare_parameter<double>("min_valid_range", 0.15);
    range_model_.max_valid_range = declare_parameter<double>("max_valid_range", 6.0);
    range_model_.noise_std = declare_parameter<double>("range_noise_std", 0.004);
    range_model_.noise_rel = declare_parameter<double>("range_noise_rel", 0.002);
    range_model_.dropout_prob = declare_parameter<double>("dropout_prob", 0.03);
    range_model_.grazing_dropout_deg = declare_parameter<double>("grazing_dropout_deg", 70.0);
    distortion_ = declare_parameter<bool>("distortion", true);
    const std::string order = declare_parameter<std::string>("beam_time_order", "reverse");
    const int64_t seed = declare_parameter<int64_t>("seed", 0);
    ground_truth_is_relative_ = declare_parameter<bool>("ground_truth_is_relative", false);
    spawn_.x = declare_parameter<double>("spawn_x", 0.0);
    spawn_.y = declare_parameter<double>("spawn_y", 0.0);
    spawn_.yaw = declare_parameter<double>("spawn_yaw", 0.0);
    intensity_ = declare_parameter<double>("intensity", 47.0);

    if (map_yaml.empty()) {
      throw std::invalid_argument("parameter map_yaml is required");
    }
    if (num_beams_ < 2 || scan_period_ <= 0.0) {
      throw std::invalid_argument("num_beams must be at least 2 and scan_period positive");
    }
    const auto parsed_order = parseBeamTimeOrder(order);
    if (!parsed_order) {
      throw std::invalid_argument(
              "beam_time_order must be 'reverse' or 'forward', got '" + order + "'");
    }
    order_ = *parsed_order;
    grid_ = loadMap(map_yaml);
    rng_.seed(static_cast<uint64_t>(seed));

    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::QoS(10));
    ground_truth_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "sim/ground_truth", rclcpp::SensorDataQoS(),
      [this](const nav_msgs::msg::Odometry & msg) {onGroundTruth(msg);});
    lidar_power_sub_ = create_subscription<std_msgs::msg::Bool>(
      "sim/lidar_power", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::Bool & msg) {onLidarPower(msg);});

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    started_ = std::chrono::steady_clock::now();
    mount_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {lookupMount();});

    RCLCPP_INFO(
      get_logger(), "Lidar emulator: map %s (%d x %d cells, %.3f m), %d beams every %.4f s, "
      "beam_time_order %s, distortion %s", map_yaml.c_str(), grid_.width, grid_.height,
      grid_.resolution, num_beams_, scan_period_, order.c_str(), distortion_ ? "on" : "off");
  }

private:
  // Reads base_frame -> frame_id from TF. Uses the URDF value after a timeout but
  // keeps trying, so a late robot_state_publisher still takes effect.
  void lookupMount()
  {
    // Passing an error string keeps tf2 from printing a warning on every retry.
    std::string error;
    if (tf_buffer_->canTransform(base_frame_, frame_id_, tf2::TimePointZero, &error)) {
      try {
        const auto tf = tf_buffer_->lookupTransform(base_frame_, frame_id_, tf2::TimePointZero);
        mount_ = Pose2D{tf.transform.translation.x, tf.transform.translation.y,
          tf2::getYaw(tf.transform.rotation)};
        mount_timer_->cancel();
        RCLCPP_INFO(
          get_logger(), "Lidar mount from TF %s -> %s: x %.4f y %.4f yaw %.4f",
          base_frame_.c_str(), frame_id_.c_str(), mount_->x, mount_->y, mount_->yaw);
        return;
      } catch (const tf2::TransformException & e) {
        error = e.what();
      }
    }
    RCLCPP_DEBUG(get_logger(), "Lidar mount not in TF yet: %s", error.c_str());
    const double waited =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count();
    if (!mount_ && waited > kMountTimeout) {
      mount_ = kFallbackMount;
      RCLCPP_WARN(
        get_logger(), "No TF %s -> %s after %.0f s, using the URDF mount (yaw %.2f)",
        base_frame_.c_str(), frame_id_.c_str(), kMountTimeout, kFallbackMount.yaw);
    }
  }

  void onLidarPower(const std_msgs::msg::Bool & msg)
  {
    if (msg.data != powered_) {
      RCLCPP_INFO(get_logger(), "LiDAR power %s", msg.data ? "ON" : "OFF");
    }
    powered_ = msg.data;
    next_scan_start_ns_.reset();  // a powered-up lidar starts a fresh sweep
  }

  void onGroundTruth(const nav_msgs::msg::Odometry & msg)
  {
    const int64_t now_ns = now().nanoseconds();
    int64_t stamp_ns = rclcpp::Time(msg.header.stamp).nanoseconds();
    if (std::llabs(stamp_ns - now_ns) > kMaxStampSkewNs) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "sim/ground_truth stamps are not wall clock, using the receive time instead");
      stamp_ns = now_ns;
    }
    const auto & q = msg.pose.pose.orientation;
    const Pose2D pose{msg.pose.pose.position.x, msg.pose.pose.position.y,
      yawFromQuaternion(q.w, q.x, q.y, q.z)};

    if (!poses_.empty() && stamp_ns - poses_.newestStamp() > kMaxPoseGapNs) {
      poses_.clear();
      next_scan_start_ns_.reset();
    }
    poses_.add(stamp_ns, ground_truth_is_relative_ ? compose(spawn_, pose) : pose);
    publishDueScans(now_ns);
  }

  // Publishes every scan whose sweep has ended and is covered by ground truth.
  void publishDueScans(int64_t now_ns)
  {
    if (!powered_ || !mount_ || poses_.empty()) {
      return;
    }
    const int64_t period_ns = toNanoseconds(scan_period_);
    const int64_t sweep_ns = distortion_ ? period_ns : 0;
    if (!next_scan_start_ns_) {
      next_scan_start_ns_ = poses_.newestStamp();
    }
    int64_t & start = *next_scan_start_ns_;
    if (start < poses_.oldestStamp()) {
      // History no longer reaches the scheduled start: skip whole periods.
      start += (poses_.oldestStamp() - start + period_ns - 1) / period_ns * period_ns;
    }
    while (start + sweep_ns <= now_ns && poses_.covers(start, start + sweep_ns)) {
      publishScan(start, sweep_ns);
      start += period_ns;
    }
  }

  void publishScan(int64_t start_ns, int64_t sweep_ns)
  {
    const double scan_time = 1e-9 * static_cast<double>(sweep_ns);
    sensor_msgs::msg::LaserScan scan;
    scan.header.stamp = rclcpp::Time(start_ns);
    scan.header.frame_id = frame_id_;
    scan.angle_min = static_cast<float>(-kPi);
    scan.angle_max = static_cast<float>(kPi);
    scan.angle_increment = static_cast<float>(kTwoPi / (num_beams_ - 1));
    scan.time_increment = static_cast<float>(scan_time / (num_beams_ - 1));
    scan.scan_time = static_cast<float>(scan_time);
    scan.range_min = static_cast<float>(range_min_);
    scan.range_max = static_cast<float>(range_max_);
    scan.ranges.resize(num_beams_);
    scan.intensities.resize(num_beams_);

    for (int i = 0; i < num_beams_; ++i) {
      const int64_t t = std::min(
        start_ns + toNanoseconds(beamTimeOffset(i, num_beams_, scan_time, order_)),
        start_ns + sweep_ns);
      const Pose2D lidar = compose(poses_.at(t).value(), *mount_);
      const auto hit = castRay(grid_, lidar.x, lidar.y, lidar.yaw + beamAngle(i, num_beams_),
          range_max_);
      const double range = range_model_.measure(hit, rng_);
      scan.ranges[i] = static_cast<float>(range);
      scan.intensities[i] = std::isfinite(range) ? static_cast<float>(intensity_) : 0.0f;
    }
    scan_pub_->publish(scan);
  }

  // Parameters.
  std::string frame_id_;
  std::string base_frame_;
  int num_beams_{1080};
  double scan_period_{0.0975};
  double range_min_{0.05};
  double range_max_{12.0};
  double intensity_{47.0};
  bool distortion_{true};
  bool ground_truth_is_relative_{false};
  Pose2D spawn_;
  BeamTimeOrder order_{BeamTimeOrder::kReverse};
  RangeModel range_model_;

  OccupancyGrid grid_;
  PoseBuffer poses_;
  std::optional<Pose2D> mount_;
  std::optional<int64_t> next_scan_start_ns_;
  bool powered_{true};
  std::mt19937_64 rng_;
  std::chrono::steady_clock::time_point started_;

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ground_truth_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr lidar_power_sub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr mount_timer_;
};

}  // namespace mbot_sim_emulators

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<mbot_sim_emulators::LidarEmulator>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("sllidar_node"), "%s", e.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
