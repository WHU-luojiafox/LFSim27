// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <interfaces/msg/robo_cmd.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

namespace gz_base {
// Native controller input arbitration; physical actuation remains in gz_module.
class CommandMux {
public:
  explicit CommandMux(rclcpp::Node::SharedPtr node);
private:
  bool fresh(const geometry_msgs::msg::TwistStamped & message) const;
  bool navigation_ready() const;
  void select(const std::string & mode, const std::string & reason="manual_request");
  void update();
  rclcpp::Node::SharedPtr node_;
  std::string mode_{"manual"}, mode_reason_{"startup_manual"}, frame_;
  bool ready_{false}, have_ready_{false}, have_manual_{false}, have_navigation_{false};
  double timeout_, readiness_timeout_, max_linear_, max_angular_;
  rclcpp::Time ready_stamp_{0,0,RCL_ROS_TIME}, last_time_{0,0,RCL_ROS_TIME};
  geometry_msgs::msg::TwistStamped manual_, navigation_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_pub_;
  rclcpp::Publisher<interfaces::msg::RoboCmd>::SharedPtr shape_pub_;
  rclcpp::Publisher<geometry_msgs::msg::QuaternionStamped>::SharedPtr heading_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr heading_enabled_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr manual_sub_, navigation_sub_;
  rclcpp::Subscription<interfaces::msg::RoboCmd>::SharedPtr manual_shape_sub_, navigation_shape_sub_;
  rclcpp::Subscription<geometry_msgs::msg::QuaternionStamped>::SharedPtr heading_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
