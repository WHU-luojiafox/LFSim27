// Copyright 2021 RoboMaster-OSS
// SPDX-License-Identifier: Apache-2.0
#include "gz_base/chassis_controller.hpp"
#include <cmath>
namespace gz_base {
ChassisController::ChassisController(rclcpp::Node::SharedPtr node,
  Actuator<geometry_msgs::msg::Twist>::SharedPtr actuator, std::function<bool()> permitted)
: node_(node), actuator_(actuator), permitted_(permitted) {
  frame_ = node_->declare_parameter<std::string>("chassis_controller.frame", "chassis_link");
  timeout_ = node_->declare_parameter("chassis_controller.command_timeout", .5);
  if (!std::isfinite(timeout_) || timeout_ <= 0) throw std::invalid_argument("Invalid command_timeout");
  auto topic = node_->declare_parameter<std::string>("chassis_controller.command_topic", "/nav_executor_omni/cmd_vel");
  subscription_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(topic, 1,
    [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {command(*msg);});
  timer_ = node_->create_wall_timer(std::chrono::milliseconds(10), [this] {update();});
}
void ChassisController::command(const geometry_msgs::msg::TwistStamped & msg) {
  const double age = (node_->now() - rclcpp::Time(msg.header.stamp, RCL_ROS_TIME)).seconds();
  valid_ = permitted_() && msg.header.frame_id == frame_ && age >= -.05 && age <= timeout_
    && std::isfinite(msg.twist.linear.x) && std::isfinite(msg.twist.linear.y) && std::isfinite(msg.twist.angular.z);
  if (!valid_) {reset(); return;}
  target_ = geometry_msgs::msg::Twist();
  target_.linear.x = msg.twist.linear.x; target_.linear.y = msg.twist.linear.y;
  target_.angular.z = msg.twist.angular.z; stamp_ = rclcpp::Time(msg.header.stamp, RCL_ROS_TIME);
}
void ChassisController::reset() {valid_ = false; target_ = geometry_msgs::msg::Twist(); actuator_->set(target_);}
void ChassisController::update() {
  const double age = (node_->now() - stamp_).seconds();
  if (!permitted_() || !valid_ || age < -.05 || age > timeout_) {reset(); return;}
  actuator_->set(target_);
}
}
