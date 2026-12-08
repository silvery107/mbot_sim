// camera_relay: republishes the Gazebo camera as the robot's camera_ros does.
//
// The bridge stamps each message with the wall clock when it arrives, so an
// image and its camera_info get different stamps and the exact-time
// synchronisation in image_proc and apriltag_ros never fires. This node
// forwards every image to /camera/image_raw and publishes the latest
// camera_info on /camera/camera_info with the image's header (DESIGN.md 8.3).

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace
{

class CameraRelay : public rclcpp::Node
{
public:
  CameraRelay()
  : Node("camera")
  {
    frame_id_ = declare_parameter<std::string>("frame_id", "camera");
    const auto qos = rclcpp::SensorDataQoS();
    image_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/image_raw", 10);
    info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("/camera/camera_info", 10);
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/sim/camera/camera_info", qos,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {info_ = msg;});
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/sim/camera/image_raw", qos,
      [this](sensor_msgs::msg::Image::UniquePtr msg) {onImage(std::move(msg));});
  }

private:
  void onImage(sensor_msgs::msg::Image::UniquePtr image)
  {
    if (!info_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "waiting for /sim/camera/camera_info");
      return;
    }
    image->header.frame_id = frame_id_;
    auto info = std::make_unique<sensor_msgs::msg::CameraInfo>(*info_);
    info->header = image->header;
    image_pub_->publish(std::move(image));
    info_pub_->publish(std::move(info));
  }

  std::string frame_id_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraRelay>());
  rclcpp::shutdown();
  return 0;
}
