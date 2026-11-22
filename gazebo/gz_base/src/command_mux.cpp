// SPDX-License-Identifier: Apache-2.0
#include "gz_base/command_mux.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gz_base {
CommandMux::CommandMux(rclcpp::Node::SharedPtr node): node_(node) {
  frame_=node_->declare_parameter<std::string>("command_mux.frame","chassis_link");
  timeout_=node_->declare_parameter("command_mux.command_timeout",.5);
  readiness_timeout_=node_->declare_parameter("command_mux.readiness_timeout",.5);
  max_linear_=node_->declare_parameter("command_mux.max_linear_speed",.3);
  max_angular_=node_->declare_parameter("command_mux.max_yaw_rate",.5);
  for (double value:{timeout_,readiness_timeout_,max_linear_,max_angular_})
    if (!std::isfinite(value) || value<=0.) throw std::invalid_argument("Invalid command mux limits");
  velocity_pub_=node_->create_publisher<geometry_msgs::msg::TwistStamped>("/sim/selected_cmd_vel",10);
  shape_pub_=node_->create_publisher<interfaces::msg::RoboCmd>("/sim/selected_chassis_cmd",10);
  heading_pub_=node_->create_publisher<geometry_msgs::msg::QuaternionStamped>("/sim/selected_hole_heading",10);
  status_pub_=node_->create_publisher<std_msgs::msg::String>("/sim/control_status",10);
  heading_enabled_pub_=node_->create_publisher<std_msgs::msg::Bool>("/sim/heading_enabled",10);
  manual_sub_=node_->create_subscription<geometry_msgs::msg::TwistStamped>("/sim/manual_cmd_vel",10,
    [this](const geometry_msgs::msg::TwistStamped::SharedPtr message){
      select("manual","manual_motion");manual_=*message;have_manual_=true;
    });
  navigation_sub_=node_->create_subscription<geometry_msgs::msg::TwistStamped>("/nav_executor_omni/cmd_vel",10,
    [this](const geometry_msgs::msg::TwistStamped::SharedPtr message){navigation_=*message;have_navigation_=true;});
  mode_sub_=node_->create_subscription<std_msgs::msg::String>("/sim/control_mode",10,
    [this](const std_msgs::msg::String::SharedPtr message){
      if(message->data=="auto") {
        if(navigation_ready())select("auto","automatic_request");
        else select("manual","automatic_request_rejected_not_ready");
      } else select("manual","manual_request");
    });
  ready_sub_=node_->create_subscription<std_msgs::msg::Bool>("/sim/navigation_ready",10,
    [this](const std_msgs::msg::Bool::SharedPtr message){
      if (mode_=="auto" && ready_ && !message->data) select("manual","health_not_ready");
      ready_=message->data;have_ready_=true;ready_stamp_=node_->now();
    });
  manual_shape_sub_=node_->create_subscription<interfaces::msg::RoboCmd>("/sim/manual_chassis_cmd",10,
    [this](const interfaces::msg::RoboCmd::SharedPtr message){select("manual","manual_shape");shape_pub_->publish(*message);});
  navigation_shape_sub_=node_->create_subscription<interfaces::msg::RoboCmd>("/nav_executor_omni/chassis_cmd",10,
    [this](const interfaces::msg::RoboCmd::SharedPtr message){
      if (mode_=="auto" && navigation_ready()) shape_pub_->publish(*message);
    });
  heading_sub_=node_->create_subscription<geometry_msgs::msg::QuaternionStamped>("/nav_executor_omni/hole_heading",10,
    [this](const geometry_msgs::msg::QuaternionStamped::SharedPtr message){
      const double age=(node_->now()-rclcpp::Time(message->header.stamp)).seconds();
      const auto & q=message->quaternion;
      const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
      if (mode_=="auto" && navigation_ready() && message->header.frame_id=="map"
          && age>=-.01 && age<=timeout_ && std::isfinite(norm) && std::abs(norm-1.)<.01)
        heading_pub_->publish(*message);
    });
  timer_=node_->create_wall_timer(std::chrono::milliseconds(10),[this]{update();});
}
bool CommandMux::fresh(const geometry_msgs::msg::TwistStamped & message) const {
  const double age=(node_->now()-rclcpp::Time(message.header.stamp)).seconds();
  return message.header.frame_id==frame_ && age>=-.01 && age<=timeout_
    && std::isfinite(message.twist.linear.x) && std::isfinite(message.twist.linear.y)
    && std::isfinite(message.twist.angular.z);
}
bool CommandMux::navigation_ready() const {
  const double age=(node_->now()-ready_stamp_).seconds();
  return have_ready_ && ready_ && age>=-.01 && age<=readiness_timeout_;
}
void CommandMux::select(const std::string & mode, const std::string & reason) {
  mode_reason_=reason;
  if (mode_==mode) return;
  mode_=mode;have_manual_=false;have_navigation_=false;
  geometry_msgs::msg::TwistStamped stop;stop.header.stamp=node_->now();stop.header.frame_id=frame_;
  velocity_pub_->publish(stop);
  std_msgs::msg::Bool disabled;disabled.data=false;heading_enabled_pub_->publish(disabled);
}
void CommandMux::update() {
  const auto now=node_->now();
  if (now<last_time_) {select("manual","clock_reset");have_manual_=false;have_navigation_=false;have_ready_=false;}
  last_time_=now;
  if (mode_=="auto" && have_ready_ && ready_ && !navigation_ready()) select("manual","health_status_stale");
  geometry_msgs::msg::TwistStamped output;output.header.stamp=now;output.header.frame_id=frame_;
  const bool automatic=mode_=="auto";
  std_msgs::msg::Bool heading_enabled;heading_enabled.data=automatic && navigation_ready();
  heading_enabled_pub_->publish(heading_enabled);
  const bool valid=automatic ? navigation_ready() && have_navigation_ && fresh(navigation_)
                             : have_manual_ && fresh(manual_);
  if (valid) output=automatic?navigation_:manual_;
  const double speed=std::hypot(output.twist.linear.x,output.twist.linear.y);
  if (speed>max_linear_) {output.twist.linear.x*=max_linear_/speed;output.twist.linear.y*=max_linear_/speed;}
  output.twist.angular.z=std::clamp(output.twist.angular.z,-max_angular_,max_angular_);
  velocity_pub_->publish(output);
  std_msgs::msg::String status;
  status.data="{\"mode\":\""+mode_+"\",\"mode_reason\":\""+mode_reason_+"\",\"navigation_ready\":"+(navigation_ready()?"true":"false")+
    ",\"command_valid\":"+(valid?"true":"false")+",\"reason\":\""+
    (automatic && !navigation_ready()?"navigation_not_ready":valid?"command":"command_timeout_or_idle")+"\"}";
  status_pub_->publish(status);
}
}
