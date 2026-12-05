// Copyright 2021 RoboMaster-OSS
// SPDX-License-Identifier: Apache-2.0
#include "gz_base/shooter_controller.hpp"
#include <cmath>
namespace gz_base {
ShooterController::ShooterController(rclcpp::Node::SharedPtr node,
  Actuator<ShootRequest>::SharedPtr actuator, std::function<bool()> permitted)
: node_(node),actuator_(actuator),permitted_(permitted) {
  speed_=node_->declare_parameter("shooter_controller.projectile_velocity",18.);
  rate_=node_->declare_parameter("shooter_controller.frequency",10.);
  timeout_=node_->declare_parameter("shooter_controller.command_timeout",.3);
  for(double v:{speed_,rate_,timeout_})if(!std::isfinite(v)||v<=0)throw std::invalid_argument("Invalid shooter limits");
  sub_=node_->create_subscription<interfaces::msg::ShootCmd>("/autoaim_controller/shoot_cmd",10,
    [this](interfaces::msg::ShootCmd::ConstSharedPtr msg){
      const uint8_t next=msg->shoot_mode<=2?msg->shoot_mode:0;
      single_pending_=next==1 && (single_pending_ || mode_!=1);
      mode_=next;command_time_=node_->now();
    });
  timer_=node_->create_wall_timer(std::chrono::milliseconds(10),[this]{
    const auto now=node_->now();const double age=(now-command_time_).seconds();
    if(age<0 || age>timeout_ || !permitted_()){mode_=0;single_pending_=false;return;}
    if(single_pending_ || (mode_==2 && (now-shot_time_).seconds()>=1./rate_)) {
      actuator_->set(ShootRequest{1,speed_});shot_time_=now;single_pending_=false;
    }
  });
}
}
