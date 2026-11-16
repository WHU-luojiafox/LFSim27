// Copyright 2021 RoboMaster-OSS
// SPDX-License-Identifier: Apache-2.0
#include "gz_base/sentry_robot_base_node.hpp"
#include <rclcpp_components/register_node_macro.hpp>
#include <stdexcept>
namespace gz_base {
SentryRobotBaseNode::SentryRobotBaseNode(const rclcpp::NodeOptions & options) {
  node_=std::make_shared<rclcpp::Node>("robot_base",options);
  gz_node_=std::make_shared<ignition::transport::Node>();
  const auto robot=node_->declare_parameter<std::string>("robot_name","lfsentry_omni");
  node_->declare_parameter<std::string>("world_name","default");
  const auto profile=node_->declare_parameter<std::string>("model_profile","legacy_four_axis");
  if (profile!="legacy_four_axis" && profile!="urdf_three_axis" && profile!="urdf_four_axis")
    throw std::invalid_argument("Unknown model_profile: "+profile);
  const bool imported=profile=="urdf_three_axis" || profile=="urdf_four_axis";
  if (node_->declare_parameter("enable_command_mux",false)) command_mux_=std::make_shared<CommandMux>(node_);
  is_red_=node_->declare_parameter("robot_color",false);
  shooter_enabled_=node_->declare_parameter("enable_shooter",false);
  if (imported) shooter_enabled_=false;
  const auto prefix="/model/"+robot;
  auto topic=[&](const std::string & key,const std::string & fallback){
    return node_->declare_parameter<std::string>("gazebo_topics."+key,prefix+fallback);
  };
  // Reference hardware modules; control does not pass through ros_gz_bridge.
  chassis_actuator_=std::make_shared<IgnChassisActuator>(node_,gz_node_,topic("chassis_command","/cmd_vel"));
  shoot_actuator_=std::make_shared<IgnShootActuator>(node_,gz_node_,robot,"small_shooter");
  light_bar_=std::make_shared<IgnLightBarCmd>(gz_node_,"/"+robot+"/color/set_state");
  roll_actuator_=std::make_shared<IgnJointActuator>(gz_node_,topic("roll_command","/roll_cmd"));
  big_yaw_actuator_=std::make_shared<IgnJointActuator>(gz_node_,topic("big_yaw_command","/big_yaw_cmd"));
  encoder_=std::make_shared<IgnGimbalEncoder>(node_,gz_node_,topic("joint_state","/joint_state"));
  odometry_=std::make_shared<IgnOdometry>(node_,gz_node_,topic("odometry","/odometry"));
  if (imported) {
    pitch_position_actuator_=std::make_shared<IgnJointActuator>(gz_node_,topic("pitch_position","/pitch_hold_cmd"));
    std::vector<Actuator<double>::SharedPtr> actuators{big_yaw_actuator_,roll_actuator_};
    if (profile=="urdf_four_axis") {
      small_yaw_position_actuator_=std::make_shared<IgnJointActuator>(gz_node_,topic("small_yaw_position","/small_yaw_hold_cmd"));
      actuators.push_back(small_yaw_position_actuator_);
    }
    actuators.push_back(pitch_position_actuator_);
    imported_pose_controller_=std::make_shared<ImportedPoseController>(node_,encoder_->get_position_sensor(),
      encoder_->get_velocity_sensor(),odometry_->get_odometry_sensor(),actuators);
    chassis_controller_=std::make_shared<ChassisController>(node_,chassis_actuator_,[this]{return imported_pose_controller_->can_drive();});
  } else {
    gimbal_actuator_=std::make_shared<IgnGimbalActuator>(node_,gz_node_,topic("pitch_command","/pitch_cmd_vel"),topic("yaw_command","/yaw_cmd_vel"));
    imu_=std::make_shared<IgnGimbalImu>(node_,gz_node_,topic("gimbal_imu","/gimbal_imu"));
    terrain_controller_=std::make_shared<TerrainController>(node_,encoder_->get_position_sensor(),odometry_->get_odometry_sensor(),roll_actuator_,big_yaw_actuator_);
    chassis_controller_=std::make_shared<ChassisController>(node_,chassis_actuator_,[this]{return terrain_controller_->ready();});
    gimbal_controller_=std::make_shared<GimbalController>(node_,gimbal_actuator_,imu_->get_position_sensor(),encoder_->get_position_sensor());
  }
  shooter_controller_=std::make_shared<ShooterController>(node_,shoot_actuator_,[this]{return powered_ && shooter_enabled_ && terrain_controller_ && terrain_controller_->ready();});
  odometry_publisher_=std::make_shared<OdometryPublisher>(node_,odometry_->get_odometry_sensor());
  status_sub_=node_->create_subscription<interfaces::msg::RobotStatus>("/serial_bridge/robot_status",10,
    [this](interfaces::msg::RobotStatus::ConstSharedPtr msg){
      is_red_=msg->robot_color;shoot_actuator_->update_remain_num(msg->projectile_allowance_17mm);
      light_bar_->set_state(powered_ ? (is_red_ ? 1 : 2) : 0);
    });
  power_sub_=node_->create_subscription<std_msgs::msg::Bool>("/sim/enable_power",10,
    [this](std_msgs::msg::Bool::ConstSharedPtr msg){
      if(!msg->data) {chassis_controller_->reset();if(gimbal_controller_) gimbal_controller_->reset();}
      powered_=msg->data;
      if(terrain_controller_) terrain_controller_->set_power(powered_);
      if(imported_pose_controller_) imported_pose_controller_->set_power(powered_);
      chassis_actuator_->enable(powered_);if(gimbal_actuator_) gimbal_actuator_->enable(powered_);
      shoot_actuator_->enable(powered_ && shooter_enabled_);
      light_bar_->set_state(powered_ ? (is_red_ ? 1 : 2) : 0);
    });
  if (!imported) {
    cloud_pub_=node_->create_publisher<sensor_msgs::msg::PointCloud2>("/small_glim/registered_cloud",10);
    cloud_sub_=node_->create_subscription<sensor_msgs::msg::PointCloud2>("/sim/points",rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){auto cloud=*msg;cloud.header.frame_id="lidar_link";cloud_pub_->publish(cloud);});
  }
  chassis_actuator_->enable(true);if(gimbal_actuator_) gimbal_actuator_->enable(true);shoot_actuator_->enable(shooter_enabled_);
  encoder_->enable(true);if(imu_) imu_->enable(true);odometry_->enable(true);
}
SentryRobotBaseNode::~SentryRobotBaseNode() {if(chassis_controller_) chassis_controller_->reset();if(gimbal_controller_) gimbal_controller_->reset();}
}
RCLCPP_COMPONENTS_REGISTER_NODE(gz_base::SentryRobotBaseNode)
