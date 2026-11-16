// Copyright 2021 RoboMaster-OSS
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "gz_base/gz_gimbal_encoder.hpp"

#include <memory>
#include <string>
#include <cmath>
#include <algorithm>
#include <stdexcept>


namespace gz_base
{

IgnGimbalEncoder::IgnGimbalEncoder(
  rclcpp::Node::SharedPtr node,
  std::shared_ptr<ignition::transport::Node> gz_node,
  const std::string & gz_joint_state_topic)
: node_(node), gz_node_(gz_node), topic_(gz_joint_state_topic)
{
  position_sensor_ = std::make_shared<DataSensor<interfaces::msg::JointState>>(node_);
  velocity_sensor_ = std::make_shared<DataSensor<interfaces::msg::JointState>>(node_);
  roll_names_=node_->declare_parameter<std::vector<std::string>>("joint_mapping.roll", {"roll_joint"});
  big_yaw_names_=node_->declare_parameter<std::vector<std::string>>("joint_mapping.big_yaw", {"big_yaw_joint"});
  yaw_names_=node_->declare_parameter<std::vector<std::string>>("joint_mapping.yaw", {"small_yaw_joint","gimbal_yaw_joint"});
  pitch_names_=node_->declare_parameter<std::vector<std::string>>("joint_mapping.pitch", {"pitch_joint","gimbal_pitch_joint"});
  roll_sign_=node_->declare_parameter("joint_mapping.roll_sign", 1.);
  big_yaw_sign_=node_->declare_parameter("joint_mapping.big_yaw_sign", 1.);
  yaw_sign_=node_->declare_parameter("joint_mapping.yaw_sign", 1.);
  pitch_sign_=node_->declare_parameter("joint_mapping.pitch_sign", 1.);
  require_all_roles_=node_->declare_parameter("joint_mapping.require_all_roles", false);
  for (double sign:{roll_sign_,big_yaw_sign_,yaw_sign_,pitch_sign_})
    if (sign!=1. && sign!=-1.) throw std::invalid_argument("Joint mapping signs must be +1 or -1");
  gz_node_->Subscribe(gz_joint_state_topic, &IgnGimbalEncoder::gz_Joint_state_cb, this);
}

void IgnGimbalEncoder::gz_Joint_state_cb(const ignition::msgs::Model & msg)
{
  if (!enable_) {
    return;
  }
  interfaces::msg::JointState position, velocity;
  bool have_roll=false, have_big_yaw=false, have_yaw=false, have_pitch=false;
  auto matches=[](const auto & names,const std::string & name) {
    return std::find(names.begin(),names.end(),name)!=names.end();
  };
  for (const auto & joint : msg.joint()) {
    const auto name = joint.name().substr(joint.name().find_last_of(':') == std::string::npos ? 0 : joint.name().find_last_of(':')+1);
    const double p = joint.axis1().position(), v = joint.axis1().velocity();
    if (!std::isfinite(p) || !std::isfinite(v)) return;
    if (!joint.has_axis1()) continue;
    if (matches(roll_names_,name)) {position.roll_angle=roll_sign_*p; velocity.roll_angle=roll_sign_*v; have_roll=true;}
    if (matches(big_yaw_names_,name)) {position.big_yaw_angle=big_yaw_sign_*p; velocity.big_yaw_angle=big_yaw_sign_*v; have_big_yaw=true;}
    if (matches(yaw_names_,name)) {position.yaw_angle=yaw_sign_*p; velocity.yaw_angle=yaw_sign_*v; have_yaw=true;}
    if (matches(pitch_names_,name)) {position.pitch_angle=pitch_sign_*p; velocity.pitch_angle=pitch_sign_*v; have_pitch=true;}
  }
  if (!have_roll || !have_big_yaw) return; // Never manufacture READY from absent joints.
  if (require_all_roles_ && (!have_yaw || !have_pitch)) return;
  const rclcpp::Time stamp(msg.header().stamp().sec(), msg.header().stamp().nsec(), RCL_ROS_TIME);
  position.stamp=stamp; velocity.stamp=stamp;
  position_sensor_->update(position, stamp);
  velocity_sensor_->update(velocity, stamp);
}
}  // namespace gz_base
