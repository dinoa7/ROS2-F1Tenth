// Automatic emergency braking node.
//
// Sits between a controller and the motor driver:
//
//   controller --(drive_in_topic)--> [aeb_node] --(drive_topic)--> car / sim
//
// While the scan says a collision is closer than `ttc_threshold` seconds the
// controller's commands are dropped and zero-speed commands go out instead.
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "f1tenth_aeb/ttc.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace f1tenth_aeb
{

using ackermann_msgs::msg::AckermannDriveStamped;

class AebNode : public rclcpp::Node
{
public:
  AebNode()
  : Node("aeb_node")
  {
    BrakeDecision::Config config;
    config.ttc_threshold = declare_parameter("ttc_threshold", config.ttc_threshold);
    config.release_threshold = declare_parameter("release_threshold", config.release_threshold);
    config.trigger_count = declare_parameter("trigger_count", config.trigger_count);
    config.latch = declare_parameter("latch", config.latch);
    decision_ = BrakeDecision(config);

    range_offset_ = declare_parameter("range_offset", 0.1);
    const auto scan_topic = declare_parameter("scan_topic", std::string("/scan"));
    const auto odom_topic = declare_parameter("odom_topic", std::string("/ego_racecar/odom"));
    const auto drive_in_topic = declare_parameter("drive_in_topic", std::string("/drive_raw"));
    const auto drive_topic = declare_parameter("drive_topic", std::string("/drive"));

    drive_pub_ = create_publisher<AckermannDriveStamped>(drive_topic, 10);
    active_pub_ = create_publisher<std_msgs::msg::Bool>("~/active", 10);
    ttc_pub_ = create_publisher<std_msgs::msg::Float32>("~/ttc", 10);

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(),
      std::bind(&AebNode::on_scan, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 10,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        speed_ = msg->twist.twist.linear.x;
      });
    drive_sub_ = create_subscription<AckermannDriveStamped>(
      drive_in_topic, 10,
      [this](AckermannDriveStamped::ConstSharedPtr msg) {
        if (!decision_.braking()) {
          drive_pub_->publish(*msg);
        }
      });

    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/reset",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        decision_.reset();
        response->success = true;
        response->message = "brake released";
        RCLCPP_INFO(get_logger(), "AEB reset");
      });

    RCLCPP_INFO(
      get_logger(), "AEB armed: brake below %.2f s TTC (%s)",
      config.ttc_threshold, config.latch ? "latched" : "auto release");
  }

private:
  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
  {
    const double ttc = min_time_to_collision(
      scan->ranges, scan->angle_min, scan->angle_increment, speed_,
      scan->range_min, scan->range_max, range_offset_);

    const bool was_braking = decision_.braking();
    const bool braking = decision_.update(ttc);
    if (braking && !was_braking) {
      RCLCPP_WARN(get_logger(), "BRAKE: time to collision %.2f s at %.2f m/s", ttc, speed_);
    } else if (!braking && was_braking) {
      RCLCPP_INFO(get_logger(), "brake released");
    }

    if (braking) {
      AckermannDriveStamped stop;
      stop.header.stamp = now();
      stop.drive.speed = 0.0;
      drive_pub_->publish(stop);
    }

    std_msgs::msg::Bool active;
    active.data = braking;
    active_pub_->publish(active);

    std_msgs::msg::Float32 ttc_msg;
    ttc_msg.data = static_cast<float>(ttc);
    ttc_pub_->publish(ttc_msg);
  }

  BrakeDecision decision_;
  double range_offset_{0.1};
  double speed_{0.0};

  rclcpp::Publisher<AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr active_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ttc_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<AckermannDriveStamped>::SharedPtr drive_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
};

}  // namespace f1tenth_aeb

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<f1tenth_aeb::AebNode>());
  rclcpp::shutdown();
  return 0;
}
