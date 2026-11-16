// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "gz_base/hardware_interface.hpp"
#include "gz_base/stopped_pose_window.hpp"
#include <interfaces/msg/joint_state.hpp>
#include <interfaces/msg/nav_status.hpp>
#include <interfaces/msg/robo_cmd.hpp>
#include <interfaces/msg/shoot_cmd.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vector>

namespace gz_base {
// One owner per actual mechanism joint; supports shared-yaw and independent-yaw
// imports. Confirmed simulation poses use the existing deformation handshake.
class ImportedPoseController {
public:
  ImportedPoseController(rclcpp::Node::SharedPtr node,
    Sensor<interfaces::msg::JointState>::SharedPtr encoder,
    Sensor<interfaces::msg::JointState>::SharedPtr velocity,
    Sensor<nav_msgs::msg::Odometry>::SharedPtr odometry,
    const std::vector<Actuator<double>::SharedPtr> & actuators);
  bool can_drive() const;
  void set_power(bool enabled);
private:
  bool fresh(const rclcpp::Time & stamp) const;
  std::string feedback_block_reason(const rclcpp::Time & now) const;
  std::string drive_block_reason(const rclcpp::Time & now) const;
  std::vector<double> positions(const interfaces::msg::JointState & data) const;
  std::vector<double> current_positions() const {return positions(joints_);}
  void mode(uint8_t target);
  void update();
  void update_heading();
  rclcpp::Node::SharedPtr node_;
  std::vector<Actuator<double>::SharedPtr> actuators_;
  std::vector<double> command_signs_, held_, commanded_, folded_, restored_, speeds_;
  std::vector<std::string> roles_;
  std::string profile_;
  bool yaw_shared_{false};
  bool lidar_enabled_{false};
  bool lidar_imu_enabled_{false};
  bool navigation_enabled_{false}, heading_enabled_{false}, heading_active_{false};
  double heading_yaw_{0.}, big_axis_sign_{1.}, heading_timeout_{.5};
  rclcpp::Time heading_stamp_{0,0,RCL_ROS_TIME};
  std::shared_ptr<tf2_ros::Buffer> heading_tf_;
  std::shared_ptr<tf2_ros::TransformListener> heading_listener_;
  rclcpp::Subscription<geometry_msgs::msg::QuaternionStamped>::SharedPtr heading_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr heading_enabled_sub_;
  interfaces::msg::JointState joints_, velocities_;
  nav_msgs::msg::Odometry odom_;
  rclcpp::Time joint_stamp_{0,0,RCL_ROS_TIME}, odom_stamp_{0,0,RCL_ROS_TIME}, last_time_{0,0,RCL_ROS_TIME};
  rclcpp::Time velocity_stamp_{0,0,RCL_ROS_TIME}, transition_{0,0,RCL_ROS_TIME},
    settled_since_{0,0,RCL_ROS_TIME};
  StoppedPoseWindow stop_window_;
  bool have_joints_{false}, have_odom_{false}, holding_{false}, powered_{true};
  bool have_velocity_{false}, folding_enabled_{false}, active_{false}, stopping_{false},
    settled_{false}, fault_{false};
  uint8_t target_{4}, shape_{0};
  double feedback_timeout_, future_tolerance_, tolerance_;
  double transform_timeout_{10.}, settle_time_{.2}, velocity_tolerance_{.08},
    stop_linear_{.02}, stop_yaw_{.03};
  std::string calibration_json_;
  rclcpp::Publisher<interfaces::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<interfaces::msg::NavStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr model_status_pub_;
  rclcpp::Subscription<interfaces::msg::RoboCmd>::SharedPtr mode_sub_;
  rclcpp::Subscription<interfaces::msg::ShootCmd>::SharedPtr aim_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
