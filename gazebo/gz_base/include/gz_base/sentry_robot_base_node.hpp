// Copyright 2021 RoboMaster-OSS
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "gz_base/gz_chassis_actuator.hpp"
#include "gz_base/gz_gimbal_actuator.hpp"
#include "gz_base/gz_gimbal_encoder.hpp"
#include "gz_base/gz_gimbal_imu.hpp"
#include "gz_base/gz_odometry.hpp"
#include "gz_base/gz_shoot_actuator.hpp"
#include "gz_base/gz_light_bar_cmd.hpp"
#include "gz_base/gz_joint_actuator.hpp"
#include "gz_base/chassis_controller.hpp"
#include "gz_base/gimbal_controller.hpp"
#include "gz_base/shooter_controller.hpp"
#include "gz_base/terrain_controller.hpp"
#include "gz_base/imported_pose_controller.hpp"
#include "gz_base/command_mux.hpp"
#include "gz_base/odometry_publisher.hpp"
#include <interfaces/msg/robot_status.hpp>
#include <std_msgs/msg/bool.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
namespace gz_base {
// Same hardware-module -> controller/publisher composition as Rmua19RobotBaseNode.
class SentryRobotBaseNode {
public:
  explicit SentryRobotBaseNode(const rclcpp::NodeOptions & options=rclcpp::NodeOptions());
  ~SentryRobotBaseNode();
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface() {return node_->get_node_base_interface();}
private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<ignition::transport::Node> gz_node_;
  std::shared_ptr<IgnChassisActuator> chassis_actuator_;
  std::shared_ptr<IgnGimbalActuator> gimbal_actuator_;
  std::shared_ptr<IgnShootActuator> shoot_actuator_;
  std::shared_ptr<IgnLightBarCmd> light_bar_;
  std::shared_ptr<IgnJointActuator> roll_actuator_, big_yaw_actuator_;
  std::shared_ptr<IgnJointActuator> pitch_position_actuator_;
  std::shared_ptr<IgnJointActuator> small_yaw_position_actuator_;
  std::shared_ptr<IgnGimbalEncoder> encoder_;
  std::shared_ptr<IgnGimbalImu> imu_;
  std::shared_ptr<IgnOdometry> odometry_;
  std::shared_ptr<TerrainController> terrain_controller_;
  std::shared_ptr<ImportedPoseController> imported_pose_controller_;
  std::shared_ptr<CommandMux> command_mux_;
  std::shared_ptr<ChassisController> chassis_controller_;
  std::shared_ptr<GimbalController> gimbal_controller_;
  std::shared_ptr<ShooterController> shooter_controller_;
  std::shared_ptr<OdometryPublisher> odometry_publisher_;
  rclcpp::Subscription<interfaces::msg::RobotStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr power_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  bool powered_{true}, is_red_{false}, shooter_enabled_{false};
};
}
