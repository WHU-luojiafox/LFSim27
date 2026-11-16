// Copyright 2021 RoboMaster-OSS
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "gz_base/hardware_interface.hpp"
#include <geometry_msgs/msg/twist_stamped.hpp>
namespace gz_base {
class ChassisController {
public:
  ChassisController(rclcpp::Node::SharedPtr node,
    Actuator<geometry_msgs::msg::Twist>::SharedPtr actuator, std::function<bool()> permitted);
  void reset();
private:
  void update();
  void command(const geometry_msgs::msg::TwistStamped & msg);
  rclcpp::Node::SharedPtr node_;
  Actuator<geometry_msgs::msg::Twist>::SharedPtr actuator_;
  std::function<bool()> permitted_;
  geometry_msgs::msg::Twist target_;
  rclcpp::Time stamp_{0,0,RCL_ROS_TIME};
  double timeout_;
  std::string frame_;
  bool valid_{false};
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
