// SPDX-License-Identifier: Apache-2.0
#include "gz_base/terrain_controller.hpp"
#include <cmath>
namespace gz_base {
namespace {
double yaw(const geometry_msgs::msg::Quaternion & q) {
  return std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
}
}
TerrainController::TerrainController(rclcpp::Node::SharedPtr node,
  Sensor<interfaces::msg::JointState>::SharedPtr encoder, Sensor<nav_msgs::msg::Odometry>::SharedPtr odometry,
  Actuator<double>::SharedPtr roll, Actuator<double>::SharedPtr big_yaw)
: node_(node), roll_(roll), big_yaw_(big_yaw) {
  roll_down_ = node_->declare_parameter("terrain_controller.roll_down", -M_PI/2);
  roll_up_ = node_->declare_parameter("terrain_controller.roll_up", 0.);
  tolerance_ = node_->declare_parameter("terrain_controller.joint_tolerance", .04);
  feedback_timeout_ = node_->declare_parameter("terrain_controller.feedback_timeout", .3);
  transform_timeout_ = node_->declare_parameter("terrain_controller.transform_timeout", 5.);
  for (double v : {tolerance_, feedback_timeout_, transform_timeout_})
    if (!std::isfinite(v) || v <= 0) throw std::invalid_argument("Invalid terrain controller limits");
  if (!std::isfinite(roll_down_) || !std::isfinite(roll_up_) || roll_down_ >= roll_up_)
    throw std::invalid_argument("Invalid roll targets");
  supercap_ = node_->declare_parameter("feedback.supercap_energy", 1000);
  buffercap_ = node_->declare_parameter("feedback.buffercap_energy", 60);
  power_limit_ = node_->declare_parameter("feedback.power_limit", 100);
  status_pub_ = node_->create_publisher<interfaces::msg::NavStatus>("/serial_bridge/chassis_status", 10);
  joint_pub_ = node_->create_publisher<interfaces::msg::JointState>("/serial_bridge/joint_state", 10);
  encoder->add_callback([this](const auto & data, const rclcpp::Time & stamp) {
    joints_ = data; joint_stamp_ = stamp; have_joints_ = true;
  });
  odometry->add_callback([this](const auto & data, const rclcpp::Time & stamp) {
    odom_ = data; odom_stamp_ = stamp; have_odom_ = true;
  });
  mode_sub_ = node_->create_subscription<interfaces::msg::RoboCmd>("/nav_executor_omni/chassis_cmd", 10,
    [this](interfaces::msg::RoboCmd::ConstSharedPtr msg) {mode(*msg);});
  heading_sub_ = node_->create_subscription<geometry_msgs::msg::QuaternionStamped>("/nav_executor_omni/hole_heading", 10,
    [this](geometry_msgs::msg::QuaternionStamped::ConstSharedPtr msg) {
      const auto & q = msg->quaternion;
      const double norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
      const double age = (node_->now()-rclcpp::Time(msg->header.stamp,RCL_ROS_TIME)).seconds();
      if (msg->header.frame_id == "map" && std::isfinite(norm) && std::abs(norm-1.) < .01 && age >= -.05 && age <= .5) {
        heading_ = yaw(q); have_heading_ = true;
      }
    });
  timer_ = node_->create_wall_timer(std::chrono::milliseconds(20), [this] {update();});
}
void TerrainController::mode(const interfaces::msg::RoboCmd & msg) {
  if ((msg.mode != 3 && msg.mode != 4) || msg.mode == target_ || !powered_) return;
  target_ = msg.mode; transition_ = node_->now(); active_ = true; fault_ = false;
  state_ = target_ == 3 ? 3 : 5; publish_status();
}
void TerrainController::publish_status() {
  interfaces::msg::NavStatus msg; msg.transform_state = state_;
  if (have_odom_) {msg.vx=odom_.twist.twist.linear.x; msg.vy=odom_.twist.twist.linear.y; msg.omega=odom_.twist.twist.angular.z;}
  msg.remaining_energy_supercap=supercap_; msg.remaining_energy_buffercap=buffercap_; msg.rfr_pwr_limit=power_limit_;
  status_pub_->publish(msg);
}
void TerrainController::update() {
  const auto now = node_->now();
  if (now < last_time_) {
    have_joints_=false; have_odom_=false; have_heading_=false; active_=false; fault_=false;
    target_=4; shape_=4; state_=0;
  }
  last_time_=now;
  const double target = target_ == 3 ? roll_down_ : roll_up_;
  if (powered_) {
    roll_->set(target);
    const bool odom_fresh = have_odom_ && (now-odom_stamp_).seconds() >= 0 && (now-odom_stamp_).seconds() <= feedback_timeout_;
    if (have_heading_ && odom_fresh) big_yaw_->set(std::remainder(heading_-yaw(odom_.pose.pose.orientation),2*M_PI));
    else if (!have_heading_) big_yaw_->set(0.);
  }
  const bool fresh = have_joints_ && (now-joint_stamp_).seconds() >= 0 && (now-joint_stamp_).seconds() <= feedback_timeout_;
  if (active_ && (now-transition_).seconds() > transform_timeout_) fault_=true;
  if (!powered_ || !fresh) state_=0;
  else if (fault_) state_=6;
  else if (active_) {
    if (now > transition_ && std::abs(joints_.roll_angle-target) <= tolerance_) {shape_=target_; state_=4; active_=false;}
    else state_ = target_ == 3 ? 3 : 5;
  } else state_=std::abs(joints_.roll_angle-target) <= tolerance_ ? 4 : 2;
  publish_status();
  if (fresh) {auto msg=joints_; msg.stamp=joint_stamp_; msg.transformed=shape_; joint_pub_->publish(msg);}
}
}
