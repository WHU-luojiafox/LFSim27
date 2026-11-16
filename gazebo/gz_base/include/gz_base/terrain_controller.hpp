// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "gz_base/hardware_interface.hpp"
#include <interfaces/msg/joint_state.hpp>
#include <interfaces/msg/nav_status.hpp>
#include <interfaces/msg/robo_cmd.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
namespace gz_base {
class TerrainController {
public:
  TerrainController(rclcpp::Node::SharedPtr node,
    Sensor<interfaces::msg::JointState>::SharedPtr encoder,
    Sensor<nav_msgs::msg::Odometry>::SharedPtr odometry,
    Actuator<double>::SharedPtr roll, Actuator<double>::SharedPtr big_yaw);
  bool ready() const {return powered_ && state_ == 4;}
  void set_power(bool enabled) {powered_ = enabled;}
private:
  void update();
  void publish_status();
  void mode(const interfaces::msg::RoboCmd & msg);
  rclcpp::Node::SharedPtr node_;
  Actuator<double>::SharedPtr roll_, big_yaw_;
  interfaces::msg::JointState joints_;
  nav_msgs::msg::Odometry odom_;
  rclcpp::Time joint_stamp_{0,0,RCL_ROS_TIME}, odom_stamp_{0,0,RCL_ROS_TIME}, transition_{0,0,RCL_ROS_TIME}, last_time_{0,0,RCL_ROS_TIME};
  bool have_joints_{false}, have_odom_{false}, active_{false}, fault_{false}, powered_{true};
  uint8_t state_{0}, shape_{4}, target_{4};
  double roll_down_, roll_up_, tolerance_, feedback_timeout_, transform_timeout_, heading_{0};
  bool have_heading_{false};
  int supercap_, buffercap_, power_limit_;
  rclcpp::Publisher<interfaces::msg::NavStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<interfaces::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Subscription<interfaces::msg::RoboCmd>::SharedPtr mode_sub_;
  rclcpp::Subscription<geometry_msgs::msg::QuaternionStamped>::SharedPtr heading_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
