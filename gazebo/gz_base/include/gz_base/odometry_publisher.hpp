// Copyright 2021 RoboMaster-OSS
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "gz_base/hardware_interface.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
namespace gz_base {
class OdometryPublisher {
public:
  OdometryPublisher(rclcpp::Node::SharedPtr node, Sensor<nav_msgs::msg::Odometry>::SharedPtr sensor);
private:
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr motion_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
};
}
