// Wall following node: LaserScan in, AckermannDriveStamped out.
#include <functional>
#include <memory>
#include <string>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "f1tenth_wall_follow/wall_follow.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace f1tenth_wall_follow
{

class WallFollowNode : public rclcpp::Node
{
public:
  WallFollowNode()
  : Node("wall_follow_node")
  {
    WallFollowConfig config;
    const auto side = declare_parameter("side", std::string("left"));
    if (side != "left" && side != "right") {
      throw std::invalid_argument("parameter 'side' must be 'left' or 'right', got '" + side + "'");
    }
    config.follow_left = side == "left";
    config.desired_distance = declare_parameter("desired_distance", config.desired_distance);
    config.lookahead = declare_parameter("lookahead", config.lookahead);
    config.theta = declare_parameter("theta_deg", 50.0) * M_PI / 180.0;
    config.max_steering = declare_parameter("max_steering_deg", 24.0) * M_PI / 180.0;
    config.kp = declare_parameter("kp", config.kp);
    config.ki = declare_parameter("ki", config.ki);
    config.kd = declare_parameter("kd", config.kd);
    config.derivative_time_constant =
      declare_parameter("derivative_time_constant", config.derivative_time_constant);
    config.max_error = declare_parameter("max_error", config.max_error);
    config.front_clearance = declare_parameter("front_clearance", config.front_clearance);
    config.front_half_angle = declare_parameter("front_half_angle_deg", 20.0) * M_PI / 180.0;
    config.speeds.straight_speed =
      declare_parameter("straight_speed", config.speeds.straight_speed);
    config.speeds.gentle_speed = declare_parameter("gentle_speed", config.speeds.gentle_speed);
    config.speeds.sharp_speed = declare_parameter("sharp_speed", config.speeds.sharp_speed);
    follower_ = std::make_unique<WallFollower>(config);

    const auto scan_topic = declare_parameter("scan_topic", std::string("/scan"));
    const auto drive_topic = declare_parameter("drive_topic", std::string("/drive"));

    drive_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(drive_topic, 10);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(),
      std::bind(&WallFollowNode::on_scan, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "following the %s wall at %.2f m", side.c_str(), config.desired_distance);
  }

private:
  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
  {
    const rclcpp::Time stamp = now();
    const double dt = has_stamp_ ? (stamp - last_stamp_).seconds() : 0.0;
    last_stamp_ = stamp;
    has_stamp_ = true;

    const DriveCommand command =
      follower_->update(scan->ranges, scan->angle_min, scan->angle_increment, dt);
    if (!command.valid) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "no valid wall beams in scan, holding last command");
      return;
    }

    ackermann_msgs::msg::AckermannDriveStamped drive;
    drive.header.stamp = stamp;
    drive.header.frame_id = scan->header.frame_id;
    drive.drive.steering_angle = static_cast<float>(command.steering_angle);
    drive.drive.speed = static_cast<float>(command.speed);
    drive_pub_->publish(drive);
  }

  std::unique_ptr<WallFollower> follower_;
  rclcpp::Time last_stamp_;
  bool has_stamp_{false};
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

}  // namespace f1tenth_wall_follow

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<f1tenth_wall_follow::WallFollowNode>());
  rclcpp::shutdown();
  return 0;
}
