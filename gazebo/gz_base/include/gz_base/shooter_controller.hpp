// Copyright 2021 RoboMaster-OSS
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "gz_base/hardware_interface.hpp"
#include "gz_base/actuator_data.hpp"
#include <interfaces/msg/shoot_cmd.hpp>
namespace gz_base {
class ShooterController {
public:
  ShooterController(rclcpp::Node::SharedPtr node, Actuator<ShootRequest>::SharedPtr actuator,
    std::function<bool()> permitted);
private:
  rclcpp::Node::SharedPtr node_;
  Actuator<ShootRequest>::SharedPtr actuator_;
  std::function<bool()> permitted_;
  double speed_, rate_, timeout_;
  uint8_t mode_{0};
  bool single_pending_{false};
  rclcpp::Time command_time_{0,0,RCL_ROS_TIME}, shot_time_{0,0,RCL_ROS_TIME};
  rclcpp::Subscription<interfaces::msg::ShootCmd>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
