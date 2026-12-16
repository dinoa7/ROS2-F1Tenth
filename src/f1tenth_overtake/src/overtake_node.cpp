// Races a racing line and overtakes one other car. See overtake_planner.hpp.
#include <functional>
#include <memory>
#include <string>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "f1tenth_overtake/overtake_planner.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace f1tenth_overtake
{

class OvertakeNode : public rclcpp::Node
{
public:
  OvertakeNode()
  : Node("overtake_node")
  {
    f1tenth_raceline::TrackerConfig tracker;
    tracker.min_lookahead = declare_parameter("min_lookahead", tracker.min_lookahead);
    tracker.max_lookahead = declare_parameter("max_lookahead", tracker.max_lookahead);
    tracker.lookahead_gain = declare_parameter("lookahead_gain", tracker.lookahead_gain);
    tracker.understeer_gradient =
      declare_parameter("understeer_gradient", tracker.understeer_gradient);
    tracker.speed_scale = declare_parameter("speed_scale", tracker.speed_scale);
    tracker.speed_preview = declare_parameter("speed_preview", tracker.speed_preview);
    tracker.max_speed_lead = declare_parameter("max_speed_lead", tracker.max_speed_lead);
    tracker.rejoin_distance = declare_parameter("rejoin_distance", tracker.rejoin_distance);
    tracker.rejoin_speed = declare_parameter("rejoin_speed", tracker.rejoin_speed);

    OvertakeConfig config;
    config.detect_distance = declare_parameter("detect_distance", config.detect_distance);
    config.follow_gap = declare_parameter("follow_gap", config.follow_gap);
    config.follow_gain = declare_parameter("follow_gain", config.follow_gain);
    config.side_gap = declare_parameter("side_gap", config.side_gap);
    config.wall_margin = declare_parameter("wall_margin", config.wall_margin);
    config.clear_ahead = declare_parameter("clear_ahead", config.clear_ahead);
    config.pass_start_speed = declare_parameter("pass_start_speed", config.pass_start_speed);
    config.min_closing_speed = declare_parameter("min_closing_speed", config.min_closing_speed);
    config.straight_safety = declare_parameter("straight_safety", config.straight_safety);
    config.offset_rate = declare_parameter("offset_rate", config.offset_rate);
    config.pass_speed_scale = declare_parameter("pass_speed_scale", config.pass_speed_scale);

    const auto raceline_path = declare_parameter("raceline_path", std::string(""));
    const auto odom_topic = declare_parameter("odom_topic", std::string("/ego_racecar/odom"));
    const auto opponent_topic =
      declare_parameter("opponent_odom_topic", std::string("/opp_racecar/odom"));
    const auto drive_topic = declare_parameter("drive_topic", std::string("/drive"));

    planner_ = std::make_unique<OvertakePlanner>(config, tracker, load_track(raceline_path));
    RCLCPP_INFO(get_logger(), "racing %s", raceline_path.c_str());

    drive_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(drive_topic, 10);
    mode_pub_ = create_publisher<std_msgs::msg::String>("~/mode", 10);
    opponent_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      opponent_topic, 10,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {opponent_ = msg;});
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 10, std::bind(&OvertakeNode::on_odom, this, std::placeholders::_1));
  }

private:
  void on_odom(nav_msgs::msg::Odometry::ConstSharedPtr odom)
  {
    const rclcpp::Time stamp(odom->header.stamp);
    const double dt = have_stamp_ ? std::clamp((stamp - last_stamp_).seconds(), 0.0, 0.1) : 0.0;
    last_stamp_ = stamp;
    have_stamp_ = true;

    const auto & pose = odom->pose.pose;
    const auto & q = pose.orientation;
    const double yaw = f1tenth_raceline::yaw_from_quaternion(q.x, q.y, q.z, q.w);
    const double speed = odom->twist.twist.linear.x;

    ackermann_msgs::msg::AckermannDriveStamped drive;
    drive.header.stamp = odom->header.stamp;
    Mode mode = Mode::Racing;
    if (opponent_) {
      const auto & other = opponent_->pose.pose.position;
      const Decision decision = planner_->update(
        pose.position.x, pose.position.y, yaw, speed,
        other.x, other.y, opponent_->twist.twist.linear.x, dt);
      drive.drive.speed = static_cast<float>(decision.command.speed);
      drive.drive.steering_angle = static_cast<float>(decision.command.steering_angle);
      mode = decision.mode;
    } else {
      // No other car heard from yet: put it far away, which means plain racing.
      const Decision decision = planner_->update(
        pose.position.x, pose.position.y, yaw, speed, 1e9, 1e9, 0.0, dt);
      drive.drive.speed = static_cast<float>(decision.command.speed);
      drive.drive.steering_angle = static_cast<float>(decision.command.steering_angle);
    }
    drive_pub_->publish(drive);

    if (mode != last_mode_ || !mode_published_) {
      std_msgs::msg::String text;
      text.data = to_string(mode);
      mode_pub_->publish(text);
      RCLCPP_INFO(get_logger(), "mode: %s", text.data.c_str());
      last_mode_ = mode;
      mode_published_ = true;
    }
  }

  std::unique_ptr<OvertakePlanner> planner_;
  nav_msgs::msg::Odometry::ConstSharedPtr opponent_;
  rclcpp::Time last_stamp_;
  bool have_stamp_{false};
  Mode last_mode_{Mode::Racing};
  bool mode_published_{false};
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr opponent_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

}  // namespace f1tenth_overtake

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<f1tenth_overtake::OvertakeNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("overtake_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
