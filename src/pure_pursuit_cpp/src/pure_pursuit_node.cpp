// Pure pursuit node, C++ port of the Python pure_pursuit package.
// Same parameters, same topics, so it is a drop-in replacement.
#include <functional>
#include <memory>
#include <string>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pure_pursuit_cpp/pure_pursuit_core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace pure_pursuit_cpp
{

class PurePursuitNode : public rclcpp::Node
{
public:
  PurePursuitNode()
  : Node("pure_pursuit_node")
  {
    debug_ = declare_parameter("DEBUG", 0) != 0;
    show_wp_ = declare_parameter("show_wp", 0) != 0;
    Params params;
    params.min_speed = declare_parameter("min_speed", 1.0);
    params.max_speed = declare_parameter("max_speed", 1.0);
    params.min_look_ahead = declare_parameter("min_look_ahead", 1.0);
    params.max_look_ahead = declare_parameter("max_look_ahead", 1.0);
    params.wp_per_meter = declare_parameter("wp_per_meter", 10);
    params.max_turn_deg = declare_parameter("max_turn_deg", 20.0);
    const auto waypoints_path = declare_parameter("waypoints_path", std::string(""));
    const auto odom_topic = declare_parameter("odom_topic", std::string("/pf/pose/odom"));

    core_ = std::make_unique<PurePursuitCore>(params, load_csv(waypoints_path));
    RCLCPP_INFO(
      get_logger(), "loaded %zu interpolated waypoints from %s",
      core_->waypoints().size(), waypoints_path.c_str());

    drive_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("drive", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("current_way_point", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 10, std::bind(&PurePursuitNode::on_odom, this, std::placeholders::_1));
  }

private:
  void on_odom(nav_msgs::msg::Odometry::ConstSharedPtr odom)
  {
    const auto & pose = odom->pose.pose;
    const Command command =
      core_->update(pose.position.x, pose.position.y, pose.orientation.z, pose.orientation.w);

    if (debug_) {
      RCLCPP_INFO(
        get_logger(), "steer: %.2f deg  speed: %.2f  wp: %zu",
        to_degrees(command.steering_angle), command.speed, command.waypoint_index);
    }
    if (show_wp_) {
      publish_marker(command.waypoint_index);
    }

    ackermann_msgs::msg::AckermannDriveStamped drive;
    drive.drive.speed = static_cast<float>(command.speed);
    drive.drive.steering_angle = static_cast<float>(command.steering_angle);
    drive_pub_->publish(drive);
  }

  void publish_marker(std::size_t index)
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = 0.15;
    marker.scale.y = 0.15;
    marker.scale.z = 0.15;
    marker.color.r = 1.0;
    marker.color.a = 1.0;
    marker.id = 0;
    // Waypoints are stored (map y, map x), see pure_pursuit_core.hpp.
    marker.pose.position.x = core_->waypoints()[index][1];
    marker.pose.position.y = core_->waypoints()[index][0];
    marker_pub_->publish(marker);
  }

  bool debug_{false};
  bool show_wp_{false};
  std::unique_ptr<PurePursuitCore> core_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

}  // namespace pure_pursuit_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<pure_pursuit_cpp::PurePursuitNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("pure_pursuit_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
