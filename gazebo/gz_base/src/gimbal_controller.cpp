// Copyright 2021 RoboMaster-OSS
// SPDX-License-Identifier: Apache-2.0
#include "gz_base/gimbal_controller.hpp"
#include <algorithm>
#include <cmath>
namespace gz_base {
GimbalController::GimbalController(rclcpp::Node::SharedPtr node, Actuator<GimbalVelocity>::SharedPtr actuator,
  Sensor<interfaces::msg::JointState>::SharedPtr imu, Sensor<interfaces::msg::JointState>::SharedPtr encoder)
: node_(node), actuator_(actuator) {
  timeout_=node_->declare_parameter("gimbal_controller.command_timeout", .5);
  roll_limit_=node_->declare_parameter("gimbal_controller.max_roll_for_aim", .15);
  if (!std::isfinite(timeout_) || timeout_<=0 || !std::isfinite(roll_limit_) || roll_limit_<0)
    throw std::invalid_argument("Invalid gimbal controller limits");
  for (auto entry : {std::make_pair("pitch_pid", &pitch_pid_), std::make_pair("yaw_pid", &yaw_pid_)}) {
    PidParam p; const std::string key=std::string("gimbal_controller.")+entry.first;
    declare_pid_parameter(node_,key); get_pid_parameter(node_,key,p);
    entry.second->Init(p.p,p.i,p.d,p.imax,p.imin,p.cmdmax,p.cmdmin,p.offset);
  }
  imu->add_callback([this](const auto & value,const auto & stamp) {position_=value;sensor_stamp_=stamp;sensed_=true;});
  encoder->add_callback([this](const auto & value,const auto & stamp) {joints_=value;encoder_stamp_=stamp;encoded_=true;});
  sub_=node_->create_subscription<interfaces::msg::ShootCmd>("/autoaim_controller/shoot_cmd",10,
    [this](interfaces::msg::ShootCmd::ConstSharedPtr msg) {
      if (!std::isfinite(msg->yaw) || !std::isfinite(msg->pitch)) {reset();return;}
      target_yaw_=msg->yaw;target_pitch_=std::clamp<double>(msg->pitch,-M_PI/2,M_PI/2);
      command_stamp_=node_->now();commanded_=true;
    });
  timer_=node_->create_wall_timer(std::chrono::milliseconds(10),[this]{update();});
}
void GimbalController::reset() {commanded_=false;pitch_pid_.Reset();yaw_pid_.Reset();actuator_->set({});}
void GimbalController::update() {
  const auto now=node_->now();const double dt=(now-last_).seconds();last_=now;
  if (dt<=0 || !commanded_ || !sensed_ || !encoded_ || (now-command_stamp_).seconds()<0 ||
      (now-command_stamp_).seconds()>timeout_ || (now-sensor_stamp_).seconds()<0 ||
      (now-sensor_stamp_).seconds()>timeout_ || (now-encoder_stamp_).seconds()<0 ||
      (now-encoder_stamp_).seconds()>timeout_ || std::abs(joints_.roll_angle)>roll_limit_) {reset();return;}
  // Same IMU-angle -> PID -> joint-velocity control as the reference. Aim is inhibited while folded.
  GimbalVelocity command;
  command.pitch=pitch_pid_.Update(position_.pitch_angle-target_pitch_,std::chrono::duration<double>(dt));
  command.yaw=yaw_pid_.Update(std::remainder(position_.yaw_angle-target_yaw_,2*M_PI),std::chrono::duration<double>(dt));
  actuator_->set(command);
}
}
