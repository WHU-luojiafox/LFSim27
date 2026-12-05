// Copyright 2021 RoboMaster-OSS
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "gz_base/hardware_interface.hpp"
#include "gz_base/actuator_data.hpp"
#include "gz_base/pid.hpp"
#include <interfaces/msg/joint_state.hpp>
#include <interfaces/msg/shoot_cmd.hpp>
namespace gz_base {
class GimbalController {
public:
  GimbalController(rclcpp::Node::SharedPtr node, Actuator<GimbalVelocity>::SharedPtr actuator,
    Sensor<interfaces::msg::JointState>::SharedPtr imu,
    Sensor<interfaces::msg::JointState>::SharedPtr encoder);
  void reset();
private:
  void update();
  rclcpp::Node::SharedPtr node_;
  Actuator<GimbalVelocity>::SharedPtr actuator_;
  ignition::math::PID pitch_pid_, yaw_pid_;
  interfaces::msg::JointState position_, joints_;
  double target_pitch_{0}, target_yaw_{0}, timeout_, roll_limit_;
  bool commanded_{false}, sensed_{false}, encoded_{false};
  rclcpp::Time command_stamp_{0,0,RCL_ROS_TIME}, sensor_stamp_{0,0,RCL_ROS_TIME}, encoder_stamp_{0,0,RCL_ROS_TIME}, last_{0,0,RCL_ROS_TIME};
  rclcpp::Subscription<interfaces::msg::ShootCmd>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
