// Drives a racing line produced by `generate_raceline` (CSV of x, y, speed).
#include <functional>
#include <memory>
#include <string>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "f1tenth_raceline/raceline_tracker.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace f1tenth_raceline
{

class RacelineFollowerNode : public rclcpp::Node
{
public:
  RacelineFollowerNode()
  : Node("raceline_follower_node")
  {
    TrackerConfig config;
    config.wheelbase = declare_parameter("wheelbase", config.wheelbase);
    config.min_lookahead = declare_parameter("min_lookahead", config.min_lookahead);
    config.max_lookahead = declare_parameter("max_lookahead", config.max_lookahead);
    config.lookahead_gain = declare_parameter("lookahead_gain", config.lookahead_gain);
    config.max_steering = declare_parameter("max_steering", config.max_steering);
    config.understeer_gradient =
      declare_parameter("understeer_gradient", config.understeer_gradient);
    config.speed_scale = declare_parameter("speed_scale", config.speed_scale);
    config.speed_preview = declare_parameter("speed_preview", config.speed_preview);
    config.min_speed = declare_parameter("min_speed", config.min_speed);
    config.max_speed_lead = declare_parameter("max_speed_lead", config.max_speed_lead);
    config.rejoin_distance = declare_parameter("rejoin_distance", config.rejoin_distance);
    config.rejoin_speed = declare_parameter("rejoin_speed", config.rejoin_speed);
    const auto raceline_path = declare_parameter("raceline_path", std::string(""));
    const auto odom_topic = declare_parameter("odom_topic", std::string("/ego_racecar/odom"));
    const auto drive_topic = declare_parameter("drive_topic", std::string("/drive"));

    tracker_ = std::make_unique<RacelineTracker>(config, load_line(raceline_path));
    RCLCPP_INFO(
      get_logger(), "following %zu points from %s",
      tracker_->line().size(), raceline_path.c_str());

    drive_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(drive_topic, 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 10, std::bind(&RacelineFollowerNode::on_odom, this, std::placeholders::_1));
  }

private:
  void on_odom(nav_msgs::msg::Odometry::ConstSharedPtr odom)
  {
    const auto & pose = odom->pose.pose;
    const auto & q = pose.orientation;
    const Command command = tracker_->update(
      pose.position.x, pose.position.y, yaw_from_quaternion(q.x, q.y, q.z, q.w),
      odom->twist.twist.linear.x);

    ackermann_msgs::msg::AckermannDriveStamped drive;
    drive.header.stamp = odom->header.stamp;
    drive.drive.speed = static_cast<float>(command.speed);
    drive.drive.steering_angle = static_cast<float>(command.steering_angle);
    drive_pub_->publish(drive);
  }

  std::unique_ptr<RacelineTracker> tracker_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

}  // namespace f1tenth_raceline

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<f1tenth_raceline::RacelineFollowerNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("raceline_follower_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
