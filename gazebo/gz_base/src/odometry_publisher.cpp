// Copyright 2021 RoboMaster-OSS
// SPDX-License-Identifier: Apache-2.0
#include "gz_base/odometry_publisher.hpp"
namespace gz_base {
OdometryPublisher::OdometryPublisher(rclcpp::Node::SharedPtr node,
  Sensor<nav_msgs::msg::Odometry>::SharedPtr sensor) {
  const auto parent=node->declare_parameter<std::string>("odometry_publisher.frame_id","odom");
  const auto child=node->declare_parameter<std::string>("odometry_publisher.child_frame_id","chassis_link");
  const bool publish_tf=node->declare_parameter("odometry_publisher.publish_tf",true);
  const bool publish_imu_world=node->declare_parameter("odometry_publisher.publish_imu_world",true);
  odom_pub_=node->create_publisher<nav_msgs::msg::Odometry>("/sim/odom",10);
  motion_pub_=node->create_publisher<geometry_msgs::msg::TwistStamped>("/chassis/motion",10);
  if(publish_tf) {
    tf_=std::make_shared<tf2_ros::TransformBroadcaster>(node);
    static_tf_=std::make_shared<tf2_ros::StaticTransformBroadcaster>(node);
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    std::vector<std::string> frames{parent};
    if(publish_imu_world) frames.push_back("imu_world");
    for(const auto & name:frames) {
      geometry_msgs::msg::TransformStamped t;t.header.frame_id="map";t.child_frame_id=name;
      t.transform.rotation.w=1.;transforms.push_back(t);
    }
    static_tf_->sendTransform(transforms);
  }
  sensor->add_callback([this,parent,child](const auto & data,const auto & stamp){
    auto msg=data;msg.header.stamp=stamp;msg.header.frame_id=parent;msg.child_frame_id=child;
    odom_pub_->publish(msg);
    if(tf_) {
      geometry_msgs::msg::TransformStamped t;t.header=msg.header;t.child_frame_id=child;
      t.transform.translation.x=msg.pose.pose.position.x;t.transform.translation.y=msg.pose.pose.position.y;
      t.transform.translation.z=msg.pose.pose.position.z;t.transform.rotation=msg.pose.pose.orientation;tf_->sendTransform(t);
    }
    geometry_msgs::msg::TwistStamped motion;motion.header=msg.header;motion.header.frame_id=child;
    motion.twist=msg.twist.twist;motion_pub_->publish(motion);
  });
}
}
