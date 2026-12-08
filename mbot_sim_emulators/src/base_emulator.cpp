// Emulates the MBot Pico firmware (node mbot_control_node) on top of Gazebo.
// See docs/DESIGN.md sections 4 and 8.1.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "mbot_interfaces/msg/battery_adc.hpp"
#include "mbot_interfaces/msg/encoders.hpp"
#include "mbot_interfaces/msg/motor_pwm.hpp"
#include "mbot_interfaces/msg/motor_velocity.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

#include "mbot_sim_emulators/geometry.hpp"
#include "mbot_sim_emulators/kinematics.hpp"

namespace mbot_sim_emulators
{
namespace
{

using SteadyClock = std::chrono::steady_clock;

constexpr char kLeftWheelJoint[] = "left_wheel_joint";
constexpr char kRightWheelJoint[] = "right_wheel_joint";
constexpr double kGravity = 9.81;               // [m/s^2]
constexpr double kBatteryRate = 5.0;            // [Hz]
constexpr double kBatteryVolts = 12.0;          // [V]
constexpr double kAdcVoltsPerCount = 3.0 / 4096.0;  // firmware adc_conversion_factor
constexpr double kBatteryDivider = 5.0;         // firmware scales ADC channel 3 by 5
constexpr double kImuYawNoiseStd = 0.002;       // [rad]
constexpr double kMaxOdomStampAge = 0.02;      // [s] newest joint sample usable as odom stamp
constexpr double kInputTimeout = 0.5;           // [s] after which a /sim input counts as missing

double secondsSince(SteadyClock::time_point t)
{
  return std::chrono::duration<double>(SteadyClock::now() - t).count();
}

geometry_msgs::msg::Quaternion yawToQuaternion(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.w = std::cos(0.5 * yaw);
  q.z = std::sin(0.5 * yaw);
  return q;
}

}  // namespace

class BaseEmulator : public rclcpp::Node
{
public:
  BaseEmulator()
  : Node("mbot_control_node")
  {
    geometry_.wheel_radius = declare_parameter<double>("wheel_radius", 0.04183);
    geometry_.base_radius = declare_parameter<double>("base_radius", 0.085);
    ticks_per_rev_ = static_cast<int>(declare_parameter<int64_t>("ticks_per_rev", 3744));
    loop_rate_ = declare_parameter<double>("loop_rate", 100.0);
    const double odom_rate = declare_parameter<double>("odom_rate", 25.0);
    const double imu_rate = declare_parameter<double>("imu_rate", 100.0);
    const double encoders_rate = declare_parameter<double>("encoders_rate", 50.0);
    const double motor_vel_rate = declare_parameter<double>("motor_vel_rate", 100.0);
    cmd_timeout_ = declare_parameter<double>("cmd_timeout", 1.0);
    wheel_time_constant_ = declare_parameter<double>("wheel_time_constant", 0.10);
    max_wheel_speed_ = declare_parameter<double>("max_wheel_speed", 30.0);
    gyro_noise_std_ = declare_parameter<double>("gyro_noise_std", 0.005);
    const double gyro_bias_std = declare_parameter<double>("gyro_bias_std", 0.004);
    accel_noise_std_ = declare_parameter<double>("accel_noise_std", 0.15);
    const int64_t seed = declare_parameter<int64_t>("seed", 0);
    ground_truth_is_relative_ = declare_parameter<bool>("ground_truth_is_relative", false);
    spawn_.x = declare_parameter<double>("spawn_x", 0.0);
    spawn_.y = declare_parameter<double>("spawn_y", 0.0);
    spawn_.yaw = declare_parameter<double>("spawn_yaw", 0.0);

    if (geometry_.wheel_radius <= 0.0 || geometry_.base_radius <= 0.0 || ticks_per_rev_ <= 0 ||
      loop_rate_ <= 0.0)
    {
      throw std::invalid_argument(
              "wheel_radius, base_radius, ticks_per_rev and loop_rate must be positive");
    }

    odom_divider_ = RateDivider(odom_rate, loop_rate_);
    imu_divider_ = RateDivider(imu_rate, loop_rate_);
    encoders_divider_ = RateDivider(encoders_rate, loop_rate_);
    motor_vel_divider_ = RateDivider(motor_vel_rate, loop_rate_);
    battery_divider_ = RateDivider(kBatteryRate, loop_rate_);

    // Per-seed IMU imperfections.
    rng_.seed(static_cast<uint64_t>(seed));
    std::normal_distribution<double> bias(0.0, 1.0);
    for (double & b : gyro_bias_) {
      b = gyro_bias_std * bias(rng_);
    }
    imu_yaw_offset_ = std::uniform_real_distribution<double>(-kPi, kPi)(rng_);

    // Robot-facing interface, QoS as on the real robot.
    const auto reliable = rclcpp::QoS(10);
    const auto best_effort = rclcpp::QoS(10).best_effort();
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", reliable);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu", best_effort);
    encoders_pub_ = create_publisher<mbot_interfaces::msg::Encoders>("encoders", best_effort);
    motor_vel_pub_ = create_publisher<mbot_interfaces::msg::MotorVelocity>(
      "motor_vel", best_effort);
    battery_pub_ = create_publisher<mbot_interfaces::msg::BatteryADC>("battery_adc", best_effort);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // Sim-internal topics. Best effort subscriptions match any bridge QoS.
    cmd_vel_applied_pub_ = create_publisher<geometry_msgs::msg::Twist>(
      "sim/cmd_vel_applied", reliable);
    lidar_power_pub_ = create_publisher<std_msgs::msg::Bool>(
      "sim/lidar_power", rclcpp::QoS(1).transient_local());
    joint_states_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "sim/joint_states", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::JointState & msg) {onJointStates(msg);});
    ground_truth_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "sim/ground_truth", rclcpp::SensorDataQoS(),
      [this](const nav_msgs::msg::Odometry & msg) {onGroundTruth(msg);});
    sim_imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "sim/imu", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Imu & msg) {
        sim_imu_ = msg;
        sim_imu_received_ = SteadyClock::now();
      });

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", reliable, [this](const geometry_msgs::msg::Twist & msg) {
        setCommand(inverseKinematics({msg.linear.x, msg.angular.z}, geometry_));
      });
    motor_vel_cmd_sub_ = create_subscription<mbot_interfaces::msg::MotorVelocity>(
      "motor_vel_cmd", reliable, [this](const mbot_interfaces::msg::MotorVelocity & msg) {
        setCommand({msg.velocity[0], msg.velocity[1]});
      });
    motor_pwm_cmd_sub_ = create_subscription<mbot_interfaces::msg::MotorPWM>(
      "motor_pwm_cmd", reliable, [this](const mbot_interfaces::msg::MotorPWM & msg) {
        setCommand({
          std::clamp<double>(msg.pwm[0], -1.0, 1.0) * max_wheel_speed_,
          std::clamp<double>(msg.pwm[1], -1.0, 1.0) * max_wheel_speed_});
      });

    reset_odometry_srv_ = create_service<std_srvs::srv::Trigger>(
      "reset_odometry",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        odom_.reset();
        response->success = true;
        response->message = "Odometry reset to (0, 0, 0)";
        RCLCPP_INFO(get_logger(), "Odometry reset to origin");
      });
    lidar_power_srv_ = create_service<std_srvs::srv::SetBool>(
      "lidar_power",
      [this](
        const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
        std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
        std_msgs::msg::Bool power;
        power.data = request->data;
        lidar_power_pub_->publish(power);
        response->success = true;
        response->message = request->data ? "LiDAR power ON (duty: 100%)" :
        "LiDAR power OFF (duty: 0%)";
        RCLCPP_INFO(get_logger(), "LiDAR power %s", request->data ? "ON" : "OFF");
      });

    last_step_ = SteadyClock::now();
    loop_timer_ = create_wall_timer(
      std::chrono::nanoseconds(static_cast<int64_t>(1e9 / loop_rate_)), [this]() {step();});

    RCLCPP_INFO(
      get_logger(), "Base emulator running at %.0f Hz (R %.5f m, B %.4f m, %d ticks/rev)",
      loop_rate_, geometry_.wheel_radius, geometry_.base_radius, ticks_per_rev_);
  }

private:
  struct JointSample
  {
    double left;
    double right;
    int64_t stamp_ns;
    SteadyClock::time_point received;
  };

  // The most recently received command type wins, as on the firmware.
  void setCommand(const WheelSpeeds & target)
  {
    command_ = target;
    command_received_ = SteadyClock::now();
  }

  void onJointStates(const sensor_msgs::msg::JointState & msg)
  {
    std::optional<double> left;
    std::optional<double> right;
    for (std::size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
      if (msg.name[i] == kLeftWheelJoint) {
        left = msg.position[i];
      } else if (msg.name[i] == kRightWheelJoint) {
        right = msg.position[i];
      }
    }
    if (!left || !right) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "sim/joint_states lacks %s or %s positions",
        kLeftWheelJoint, kRightWheelJoint);
      return;
    }
    joints_ = JointSample{*left, *right, rclcpp::Time(msg.header.stamp).nanoseconds(),
      SteadyClock::now()};
    joints_updated_ = true;
  }

  void onGroundTruth(const nav_msgs::msg::Odometry & msg)
  {
    const auto & q = msg.pose.pose.orientation;
    Pose2D pose{msg.pose.pose.position.x, msg.pose.pose.position.y,
      yawFromQuaternion(q.w, q.x, q.y, q.z)};
    ground_truth_pose_ = ground_truth_is_relative_ ? compose(spawn_, pose) : pose;
    ground_truth_wz_ = msg.twist.twist.angular.z;
    ground_truth_received_ = SteadyClock::now();
  }

  void step()
  {
    const auto now_steady = SteadyClock::now();
    const double dt = std::clamp(
      std::chrono::duration<double>(now_steady - last_step_).count(), 0.0, 0.1);
    last_step_ = now_steady;

    // 1. Active command, zero once stale.
    WheelSpeeds target;
    if (command_received_ && secondsSince(*command_received_) <= cmd_timeout_) {
      target = command_;
    }

    // 2. First-order lag, clamp, nominal forward kinematics to Gazebo.
    const auto track = [this, dt](double state, double goal) {
        return std::clamp(
          firstOrderLag(state, goal, dt, wheel_time_constant_), -max_wheel_speed_,
          max_wheel_speed_);
      };
    applied_ = {track(applied_.left, target.left), track(applied_.right, target.right)};
    const BodyTwist applied_twist = forwardKinematics(applied_, geometry_);
    geometry_msgs::msg::Twist twist;
    twist.linear.x = applied_twist.vx;
    twist.angular.z = applied_twist.wz;
    cmd_vel_applied_pub_->publish(twist);

    // 3. Encoders and dead reckoning.
    updateOdometry();

    // 4. Outputs, all stamped with the wall clock.
    const rclcpp::Time stamp = now();
    if (odom_divider_.tick()) {
      publishOdometry(odometryStamp(stamp));
    }
    if (imu_divider_.tick()) {
      publishImu(stamp);
    }
    if (encoders_divider_.tick()) {
      publishEncoders(stamp);
    }
    if (motor_vel_divider_.tick()) {
      publishMotorVel();
    }
    if (battery_divider_.tick()) {
      publishBattery(stamp);
    }
  }

  void updateOdometry()
  {
    if (!joints_) {
      return;
    }
    if (secondsSince(joints_->received) > kInputTimeout) {
      measured_ = {};
      measured_twist_ = {};
      delta_ticks_ = {};
      return;
    }
    if (!joints_updated_) {
      return;
    }
    joints_updated_ = false;

    const EncoderTicks ticks =
      encoderTicksFromJoints(joints_->left, joints_->right, ticks_per_rev_);
    if (!ticks_) {
      ticks_ = ticks;
      ticks_stamp_ns_ = joints_->stamp_ns;
      return;
    }
    delta_ticks_ = {ticks.left - ticks_->left, ticks.right - ticks_->right};
    // Wheel speeds use the joint sample interval, so they do not alias with the loop.
    double dt = 1e-9 * static_cast<double>(joints_->stamp_ns - ticks_stamp_ns_);
    if (dt <= 0.0) {
      dt = 1.0 / loop_rate_;
    }
    ticks_ = ticks;
    ticks_stamp_ns_ = joints_->stamp_ns;
    delta_time_ = dt;

    measured_ = wheelSpeedsFromTicks(delta_ticks_, dt, ticks_per_rev_);
    measured_twist_ = forwardKinematics(measured_, geometry_);
    odom_.integrate(measured_twist_, dt);
  }

  // The firmware stamps odometry when it reads the encoders. Use the time of the
  // joint sample behind the current pose when it is a recent wall-clock stamp,
  // so /odom and the TF do not lag scans stamped from ground truth.
  rclcpp::Time odometryStamp(const rclcpp::Time & now_stamp)
  {
    rclcpp::Time stamp = now_stamp;
    if (ticks_) {
      const rclcpp::Time sample(ticks_stamp_ns_, RCL_ROS_TIME);
      const double age = (now_stamp - sample).seconds();
      if (age >= 0.0 && age <= kMaxOdomStampAge) {
        stamp = sample;
      }
    }
    if (last_odom_stamp_ && stamp <= *last_odom_stamp_) {
      stamp = now_stamp;
    }
    last_odom_stamp_ = stamp;
    return stamp;
  }

  void publishOdometry(const rclcpp::Time & stamp)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.position.x = odom_.x;
    odom.pose.pose.position.y = odom_.y;
    odom.pose.pose.orientation = yawToQuaternion(odom_.theta);
    odom.twist.twist.linear.x = measured_twist_.vx;
    odom.twist.twist.angular.z = measured_twist_.wz;
    odom_pub_->publish(odom);

    geometry_msgs::msg::TransformStamped tf;
    tf.header = odom.header;
    tf.child_frame_id = odom.child_frame_id;
    tf.transform.translation.x = odom_.x;
    tf.transform.translation.y = odom_.y;
    tf.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf);
  }

  void publishImu(const rclcpp::Time & stamp)
  {
    std::array<double, 3> gyro{0.0, 0.0, 0.0};
    std::array<double, 3> accel{0.0, 0.0, -kGravity};
    if (sim_imu_ && secondsSince(sim_imu_received_) <= kInputTimeout) {
      gyro = {sim_imu_->angular_velocity.x, sim_imu_->angular_velocity.y,
        sim_imu_->angular_velocity.z};
      // The MBot IMU reports the negated specific force on every axis: gravity
      // reads as negative z, and forward acceleration as negative x (maze1 bag).
      accel = {-sim_imu_->linear_acceleration.x, -sim_imu_->linear_acceleration.y,
        -sim_imu_->linear_acceleration.z};
    } else if (ground_truth_received_ && secondsSince(*ground_truth_received_) <= kInputTimeout) {
      gyro[2] = ground_truth_wz_;
    }

    sensor_msgs::msg::Imu imu;
    imu.header.stamp = stamp;
    imu.header.frame_id = "base_link";
    imu.angular_velocity.x = gyro[0] + gyro_bias_[0] + gyro_noise_std_ * noise();
    imu.angular_velocity.y = gyro[1] + gyro_bias_[1] + gyro_noise_std_ * noise();
    imu.angular_velocity.z = gyro[2] + gyro_bias_[2] + gyro_noise_std_ * noise();
    imu.linear_acceleration.x = accel[0] + accel_noise_std_ * noise();
    imu.linear_acceleration.y = accel[1] + accel_noise_std_ * noise();
    imu.linear_acceleration.z = accel[2] + accel_noise_std_ * noise();
    imu.orientation = yawToQuaternion(
      wrapAngle(ground_truth_pose_.yaw + imu_yaw_offset_ + kImuYawNoiseStd * noise()));
    imu_pub_->publish(imu);
  }

  void publishEncoders(const rclcpp::Time & stamp)
  {
    mbot_interfaces::msg::Encoders encoders;
    encoders.stamp = stamp;
    if (ticks_) {
      encoders.ticks = {ticks_->left, ticks_->right, 0};
    }
    encoders.delta_ticks = {static_cast<int32_t>(delta_ticks_.left),
      static_cast<int32_t>(delta_ticks_.right), 0};
    encoders.delta_time = static_cast<int32_t>(std::lround(delta_time_ * 1e6));
    encoders_pub_->publish(encoders);
  }

  void publishMotorVel()
  {
    mbot_interfaces::msg::MotorVelocity motor_vel;
    motor_vel.velocity = {static_cast<float>(measured_.left), static_cast<float>(measured_.right),
      0.0f};
    motor_vel_pub_->publish(motor_vel);
  }

  void publishBattery(const rclcpp::Time & stamp)
  {
    // Channel 3 carries the battery through a 1:5 divider, as on the firmware.
    const auto raw = static_cast<int16_t>(
      std::lround(kBatteryVolts / (kBatteryDivider * kAdcVoltsPerCount)));
    mbot_interfaces::msg::BatteryADC battery;
    battery.stamp = stamp;
    battery.raw[3] = raw;
    battery.volts[3] = static_cast<float>(kBatteryDivider * kAdcVoltsPerCount * raw);
    battery_pub_->publish(battery);
  }

  double noise() {return standard_normal_(rng_);}

  // Parameters.
  DiffDriveGeometry geometry_;
  int ticks_per_rev_{3744};
  double loop_rate_{100.0};
  double cmd_timeout_{1.0};
  double wheel_time_constant_{0.1};
  double max_wheel_speed_{30.0};
  double gyro_noise_std_{0.005};
  double accel_noise_std_{0.15};
  bool ground_truth_is_relative_{false};
  Pose2D spawn_;

  // Command path.
  WheelSpeeds command_;
  std::optional<SteadyClock::time_point> command_received_;
  WheelSpeeds applied_;
  SteadyClock::time_point last_step_;

  // Encoders and odometry.
  std::optional<JointSample> joints_;
  bool joints_updated_{false};
  std::optional<EncoderTicks> ticks_;
  int64_t ticks_stamp_ns_{0};
  std::optional<rclcpp::Time> last_odom_stamp_;
  EncoderTicks delta_ticks_;
  double delta_time_{0.0};
  WheelSpeeds measured_;
  BodyTwist measured_twist_;
  Odometry2D odom_;

  // IMU and ground truth.
  std::optional<sensor_msgs::msg::Imu> sim_imu_;
  SteadyClock::time_point sim_imu_received_;
  Pose2D ground_truth_pose_;
  double ground_truth_wz_{0.0};
  std::optional<SteadyClock::time_point> ground_truth_received_;
  std::mt19937_64 rng_;
  std::normal_distribution<double> standard_normal_{0.0, 1.0};
  std::array<double, 3> gyro_bias_{};
  double imu_yaw_offset_{0.0};

  RateDivider odom_divider_;
  RateDivider imu_divider_;
  RateDivider encoders_divider_;
  RateDivider motor_vel_divider_;
  RateDivider battery_divider_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<mbot_interfaces::msg::Encoders>::SharedPtr encoders_pub_;
  rclcpp::Publisher<mbot_interfaces::msg::MotorVelocity>::SharedPtr motor_vel_pub_;
  rclcpp::Publisher<mbot_interfaces::msg::BatteryADC>::SharedPtr battery_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_applied_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr lidar_power_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<mbot_interfaces::msg::MotorVelocity>::SharedPtr motor_vel_cmd_sub_;
  rclcpp::Subscription<mbot_interfaces::msg::MotorPWM>::SharedPtr motor_pwm_cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ground_truth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sim_imu_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_odometry_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr lidar_power_srv_;
  rclcpp::TimerBase::SharedPtr loop_timer_;
};

}  // namespace mbot_sim_emulators

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<mbot_sim_emulators::BaseEmulator>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("mbot_control_node"), "%s", e.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
