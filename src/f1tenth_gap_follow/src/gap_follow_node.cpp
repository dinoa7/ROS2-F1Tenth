// Follow-the-gap node: LaserScan in, AckermannDriveStamped out.
#include <functional>
#include <memory>
#include <string>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "f1tenth_gap_follow/gap_follow.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace f1tenth_gap_follow
{

class GapFollowNode : public rclcpp::Node
{
public:
  GapFollowNode()
  : Node("gap_follow_node")
  {
    config_.fov = declare_parameter("fov_deg", 180.0) * M_PI / 180.0;
    config_.max_range = declare_parameter("max_range", config_.max_range);
    config_.smoothing_window = declare_parameter("smoothing_window", config_.smoothing_window);
    config_.bubble_radius = declare_parameter("bubble_radius", config_.bubble_radius);
    config_.car_half_width = declare_parameter("car_half_width", config_.car_half_width);
    config_.disparity_threshold =
      declare_parameter("disparity_threshold", config_.disparity_threshold);
    config_.free_threshold = declare_parameter("free_threshold", config_.free_threshold);
    config_.plateau_ratio = declare_parameter("plateau_ratio", config_.plateau_ratio);
    config_.max_steering = declare_parameter("max_steering_deg", 24.0) * M_PI / 180.0;
    config_.steering_gain = declare_parameter("steering_gain", config_.steering_gain);
    config_.side_clearance = declare_parameter("side_clearance", config_.side_clearance);
    config_.max_speed = declare_parameter("max_speed", config_.max_speed);
    config_.min_speed = declare_parameter("min_speed", config_.min_speed);
    config_.slow_distance = declare_parameter("slow_distance", config_.slow_distance);
    config_.fast_distance = declare_parameter("fast_distance", config_.fast_distance);

    const auto scan_topic = declare_parameter("scan_topic", std::string("/scan"));
    const auto drive_topic = declare_parameter("drive_topic", std::string("/drive"));

    drive_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(drive_topic, 10);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(),
      std::bind(&GapFollowNode::on_scan, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "follow the gap: %.1f to %.1f m/s", config_.min_speed, config_.max_speed);
  }

private:
  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
  {
    const DriveCommand command =
      follow_the_gap(scan->ranges, scan->angle_min, scan->angle_increment, config_);
    if (!command.valid) {
      return;
    }
    if (command.blocked) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "no gap found, stopping");
    }

    ackermann_msgs::msg::AckermannDriveStamped drive;
    drive.header.stamp = now();
    drive.header.frame_id = scan->header.frame_id;
    drive.drive.steering_angle = static_cast<float>(command.steering_angle);
    drive.drive.speed = static_cast<float>(command.speed);
    drive_pub_->publish(drive);
  }

  GapFollowConfig config_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

}  // namespace f1tenth_gap_follow

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<f1tenth_gap_follow::GapFollowNode>());
  rclcpp::shutdown();
  return 0;
}
