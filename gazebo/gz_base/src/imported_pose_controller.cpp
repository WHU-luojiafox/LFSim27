// SPDX-License-Identifier: Apache-2.0
#include "gz_base/imported_pose_controller.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <set>
#include <iomanip>
#include <sstream>

namespace gz_base {
ImportedPoseController::ImportedPoseController(rclcpp::Node::SharedPtr node,
  Sensor<interfaces::msg::JointState>::SharedPtr encoder,
  Sensor<interfaces::msg::JointState>::SharedPtr velocity,
  Sensor<nav_msgs::msg::Odometry>::SharedPtr odometry,
  const std::vector<Actuator<double>::SharedPtr> & actuators)
: node_(node), actuators_(actuators) {
  if (actuators_.size()!=3 && actuators_.size()!=4)
    throw std::invalid_argument("An imported model requires three or four mechanism actuators");
  feedback_timeout_=node_->declare_parameter("imported_pose.feedback_timeout",.3);
  future_tolerance_=node_->declare_parameter("imported_pose.feedback_future_tolerance",0.);
  tolerance_=node_->declare_parameter("imported_pose.hold_tolerance",.04);
  if (!std::isfinite(feedback_timeout_) || feedback_timeout_<=0 ||
      !std::isfinite(tolerance_) || tolerance_<=0 || !std::isfinite(future_tolerance_) ||
      future_tolerance_<0 || future_tolerance_>feedback_timeout_)
    throw std::invalid_argument("Invalid hold settings");
  const std::vector<std::string> defaults=actuators_.size()==4 ?
    std::vector<std::string>{"big_yaw","fold","yaw","pitch"} : std::vector<std::string>{"yaw","fold","pitch"};
  roles_=node_->declare_parameter<std::vector<std::string>>("imported_pose.roles",defaults);
  command_signs_=node_->declare_parameter<std::vector<double>>("imported_pose.command_signs",std::vector<double>(actuators_.size(),1.));
  if (roles_.size()!=actuators_.size() || command_signs_.size()!=actuators_.size() ||
      std::set<std::string>(roles_.begin(),roles_.end()).size()!=roles_.size())
    throw std::invalid_argument("Imported role and actuator mappings must be one-to-one");
  for (const auto & role:roles_)
    if (role!="big_yaw" && role!="yaw" && role!="fold" && role!="pitch")
      throw std::invalid_argument("Unknown imported role: "+role);
  for (double sign:command_signs_)
    if (sign!=1. && sign!=-1.) throw std::invalid_argument("Invalid imported command sign");
  yaw_shared_=node_->declare_parameter("imported_pose.yaw_shared",actuators_.size()==3);
  if (yaw_shared_!=(actuators_.size()==3)) throw std::invalid_argument("Yaw sharing disagrees with physical actuator count");
  node_->get_parameter("model_profile",profile_);
  calibration_json_=node_->declare_parameter<std::string>("imported_pose.calibration_json","{}");
  folding_enabled_=node_->declare_parameter("imported_pose.folding_enabled",false);
  lidar_enabled_=node_->declare_parameter("imported_pose.lidar_enabled",false);
  lidar_imu_enabled_=node_->declare_parameter("imported_pose.lidar_imu_enabled",false);
  navigation_enabled_=node_->declare_parameter("imported_pose.navigation_enabled",false);
  if (navigation_enabled_) {
    if (!folding_enabled_) throw std::invalid_argument("Integrated control requires confirmed fold/restore poses");
    if (actuators_.size()!=4) throw std::invalid_argument("Integrated heading control requires independent Big Yaw");
    big_axis_sign_=node_->declare_parameter("imported_pose.big_yaw_axis_sign",1.);
    if (big_axis_sign_!=1. && big_axis_sign_!=-1.) throw std::invalid_argument("Big Yaw must rotate about chassis Z");
    heading_timeout_=node_->declare_parameter("imported_pose.heading_timeout",.5);
    if (!std::isfinite(heading_timeout_) || heading_timeout_<=0.) throw std::invalid_argument("Invalid heading timeout");
    heading_tf_=std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    heading_listener_=std::make_shared<tf2_ros::TransformListener>(*heading_tf_,node_,false);
    heading_enabled_sub_=node_->create_subscription<std_msgs::msg::Bool>("/sim/heading_enabled",10,
      [this](const std_msgs::msg::Bool::SharedPtr message){heading_enabled_=message->data;if(!heading_enabled_) heading_stamp_=rclcpp::Time(0,0,RCL_ROS_TIME);});
    heading_sub_=node_->create_subscription<geometry_msgs::msg::QuaternionStamped>("/sim/selected_hole_heading",10,
      [this](const geometry_msgs::msg::QuaternionStamped::SharedPtr message){
        const auto & q=message->quaternion;
        const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
        const double age=(node_->now()-rclcpp::Time(message->header.stamp)).seconds();
        if (message->header.frame_id!="map" || age<-.01 || age>heading_timeout_
            || !std::isfinite(norm) || std::abs(norm-1.)>.01) return;
        heading_yaw_=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
        heading_stamp_=rclcpp::Time(message->header.stamp);
      });
  }
  if (folding_enabled_) {
    folded_=node_->declare_parameter<std::vector<double>>("imported_pose.fold_targets",std::vector<double>{});
    restored_=node_->declare_parameter<std::vector<double>>("imported_pose.restore_targets",std::vector<double>{});
    speeds_=node_->declare_parameter<std::vector<double>>("imported_pose.joint_speeds",std::vector<double>{});
    transform_timeout_=node_->declare_parameter("imported_pose.transform_timeout",10.);
    settle_time_=node_->declare_parameter("imported_pose.transform_settle_time",.2);
    velocity_tolerance_=node_->declare_parameter("imported_pose.transform_joint_velocity_tolerance",.08);
    stop_linear_=node_->declare_parameter("imported_pose.transform_stop_linear_speed",.02);
    stop_yaw_=node_->declare_parameter("imported_pose.transform_stop_yaw_rate",.03);
    if (folded_.size()!=roles_.size() || restored_.size()!=roles_.size() || speeds_.size()!=roles_.size())
      throw std::invalid_argument("Fold/restore poses and speeds must cover all mechanism axes");
    for (size_t i=0;i<roles_.size();++i)
      if (!std::isfinite(folded_[i]) || !std::isfinite(restored_[i]) ||
          !std::isfinite(speeds_[i]) || speeds_[i]<=0)
        throw std::invalid_argument("Invalid imported pose target or speed");
    for (double v:{transform_timeout_,settle_time_,velocity_tolerance_,stop_linear_,stop_yaw_})
      if (!std::isfinite(v) || v<=0) throw std::invalid_argument("Invalid transformation settings");
    held_=restored_; active_=true; stopping_=true;
  }
  joint_pub_=node_->create_publisher<interfaces::msg::JointState>("/serial_bridge/joint_state",10);
  status_pub_=node_->create_publisher<interfaces::msg::NavStatus>("/serial_bridge/chassis_status",10);
  model_status_pub_=node_->create_publisher<std_msgs::msg::String>("/sim/model_status",10);
  encoder->add_callback([this](const auto & data,const auto & stamp) {
    joints_=data; joint_stamp_=stamp; have_joints_=true;
  });
  velocity->add_callback([this](const auto & data,const auto & stamp) {
    velocities_=data; velocity_stamp_=stamp; have_velocity_=true;
  });
  odometry->add_callback([this](const auto & data,const auto & stamp) {
    odom_=data; odom_stamp_=stamp; have_odom_=true;
  });
  const auto mode_topic=node_->declare_parameter<std::string>("imported_pose.mode_topic","/nav_executor_omni/chassis_cmd");
  mode_sub_=node_->create_subscription<interfaces::msg::RoboCmd>(mode_topic,10,
    [this](interfaces::msg::RoboCmd::ConstSharedPtr msg) {
      if (folding_enabled_) mode(msg->mode);
      else if (msg->mode==3 || msg->mode==4)
        RCLCPP_WARN_THROTTLE(node_->get_logger(),*node_->get_clock(),3000,
          "Fold/restore rejected: target angles and safe ranges are unknown");
    });
  aim_sub_=node_->create_subscription<interfaces::msg::ShootCmd>("/autoaim_controller/shoot_cmd",10,
    [this](interfaces::msg::ShootCmd::ConstSharedPtr) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(),*node_->get_clock(),3000,
        "Aim rejected: safe ranges and IMU mounting calibration are unknown");
    });
  timer_=node_->create_wall_timer(std::chrono::milliseconds(20),[this]{update();});
  RCLCPP_INFO(node_->get_logger(),
    "Imported model: %s; navigation input %s, aim disabled",
    folding_enabled_ ? "confirmed fold/restore poses and all-axis readiness checks" : "measured pose hold only",
    navigation_enabled_ ? "gated by integrated control" : "disabled");
}
bool ImportedPoseController::fresh(const rclcpp::Time & stamp) const {
  const double age=(node_->now()-stamp).seconds();
  return age>=-future_tolerance_ && age<=feedback_timeout_;
}
std::vector<double> ImportedPoseController::positions(const interfaces::msg::JointState & data) const {
  std::vector<double> positions;
  for (const auto & role:roles_) {
    if (role=="big_yaw") positions.push_back(data.big_yaw_angle);
    else if (role=="yaw") positions.push_back(data.yaw_angle);
    else if (role=="fold") positions.push_back(data.roll_angle);
    else positions.push_back(data.pitch_angle);
  }
  return positions;
}
bool ImportedPoseController::can_drive() const {
  return drive_block_reason(node_->now())=="ready";
}
void ImportedPoseController::update_heading() {
  const bool previous=heading_active_;heading_active_=false;
  if (!navigation_enabled_ || !holding_) return;
  const auto index=std::find(roles_.begin(),roles_.end(),"big_yaw")-roles_.begin();
  if (active_ || shape_==3) return; // Folded/transition poses retain all four confirmed targets.
  const double age=(node_->now()-heading_stamp_).seconds();
  if (heading_enabled_ && heading_stamp_.nanoseconds() && age>=-.01 && age<=heading_timeout_) {
    try {
      const auto transform=heading_tf_->lookupTransform("map","chassis_link",tf2::TimePointZero);
      const double tf_age=(node_->now()-rclcpp::Time(transform.header.stamp)).seconds();
      if (tf_age>=-.01 && tf_age<=heading_timeout_) {
        const auto & q=transform.transform.rotation;
        const double yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
        const double target=command_signs_[index]*(heading_yaw_-yaw)/big_axis_sign_;
        const double current=current_positions()[index];
        held_[index]=current+std::remainder(target-current,2*3.141592653589793);
        heading_active_=true;
      }
    } catch (const tf2::TransformException&) {}
  }
  if (previous && !heading_active_) {
    held_[index]=target_==3?folded_[index]:restored_[index];settled_=false;
    settled_since_=rclcpp::Time(0,0,RCL_ROS_TIME);
  }
}
void ImportedPoseController::set_power(bool enabled) {
  if (enabled==powered_) return;
  powered_=enabled;
  if (!enabled && holding_ && have_joints_ && fresh(joint_stamp_)) commanded_=current_positions();
  if (folding_enabled_) {
    settled_=false;
    settled_since_=rclcpp::Time(0,0,RCL_ROS_TIME);
    stop_window_.reset();
    if (active_) {stopping_=true;transition_=node_->now();}
  }
}
void ImportedPoseController::mode(uint8_t target) {
  if ((target!=3 && target!=4) || !powered_ || target==target_) return;
  target_=target; held_=target==3 ? folded_ : restored_;
  active_=true; stopping_=true; settled_=false; fault_=false;
  transition_=node_->now();
  stop_window_.reset();
  settled_since_=rclcpp::Time(0,0,RCL_ROS_TIME);
  RCLCPP_INFO(node_->get_logger(),"Imported pose requested: %s; stopping chassis first",
    target==3 ? "fold" : "restore");
}
std::string ImportedPoseController::feedback_block_reason(const rclcpp::Time & now) const {
  if (!holding_) return have_joints_ ? "pose_hold_not_captured" : "joint_feedback_missing";
  if (!have_joints_) return "joint_feedback_missing";
  if (!have_odom_) return "odometry_feedback_missing";
  const double joint_age=(now-joint_stamp_).seconds(), odom_age=(now-odom_stamp_).seconds();
  if (joint_age < -future_tolerance_) return "joint_feedback_from_future";
  if (joint_age>feedback_timeout_) return "joint_feedback_stale";
  if (odom_age < -future_tolerance_) return "odometry_feedback_from_future";
  if (odom_age>feedback_timeout_) return "odometry_feedback_stale";
  if (folding_enabled_) {
    if (!have_velocity_) return "joint_velocity_feedback_missing";
    const double age=(now-velocity_stamp_).seconds();
    if (age < -future_tolerance_) return "joint_velocity_feedback_from_future";
    if (age>feedback_timeout_) return "joint_velocity_feedback_stale";
  }
  return "";
}
std::string ImportedPoseController::drive_block_reason(const rclcpp::Time & now) const {
  if (!powered_) return "power_disabled";
  const auto feedback=feedback_block_reason(now);
  if (!feedback.empty()) return feedback;
  if (fault_) return "transform_timeout";
  if (active_) {
    if (stopping_) return target_==3 ? "stopping_for_fold" : "stopping_for_restore";
    return target_==3 ? "folding" : "restoring";
  }
  const auto positions=current_positions();
  for (size_t i=0;i<positions.size();++i)
    if (!(heading_active_ && roles_[i]=="big_yaw") && std::abs(positions[i]-held_[i])>tolerance_) return "hold_error:"+roles_[i];
  if (folding_enabled_ && !settled_) return "pose_settling";
  return "ready";
}
void ImportedPoseController::update() {
  const auto now=node_->now();
  const double dt=std::clamp((now-last_time_).seconds(),0.,.05);
  if (now<last_time_) {
    have_joints_=false;have_odom_=false;have_velocity_=false;holding_=false;
    active_=folding_enabled_;stopping_=folding_enabled_;settled_=false;fault_=false;
    target_=4;shape_=0;held_=restored_;
    stop_window_.reset();
    settled_since_=rclcpp::Time(0,0,RCL_ROS_TIME);
  }
  last_time_=now;
  const bool feedback=have_joints_ && fresh(joint_stamp_);
  if (feedback && !holding_) {
    commanded_=current_positions();
    if (!folding_enabled_) held_=commanded_;
    transition_=now;
    holding_=true;
  }
  const bool feedback_ok=feedback_block_reason(now).empty();
  update_heading();
  if (folding_enabled_) {
    const auto zero=rclcpp::Time(0,0,RCL_ROS_TIME);
    if (active_ && holding_ && powered_ && !fault_ && (now-transition_).seconds()>transform_timeout_) {
      fault_=true;settled_=false;
      if (feedback) commanded_=current_positions();
    }
    if (feedback_ok && powered_ && !fault_) {
      if (active_ && stopping_) {
        const auto & p=odom_.pose.pose.position;
        const auto & q=odom_.pose.pose.orientation;
        const double yaw=std::atan2(2.*(q.w*q.z+q.x*q.y),1.-2.*(q.y*q.y+q.z*q.z));
        if (stop_window_.observe(p.x,p.y,yaw,odom_stamp_.seconds(),
                                 settle_time_,stop_linear_,stop_yaw_)) stopping_=false;
      }
      if (!stopping_)
        for (size_t i=0;i<commanded_.size();++i)
          commanded_[i]+=std::clamp(held_[i]-commanded_[i],-speeds_[i]*dt,speeds_[i]*dt);
      bool arrived=!stopping_;
      const auto current=current_positions(), velocity=positions(velocities_);
      for (size_t i=0;i<current.size();++i)
        arrived=arrived && (heading_active_ && roles_[i]=="big_yaw" ? true : std::abs(current[i]-held_[i])<=tolerance_ &&
          (!active_ || std::abs(velocity[i])<=velocity_tolerance_) &&
          std::abs(commanded_[i]-held_[i])<1e-9);
      if (!arrived) {settled_=false;settled_since_=zero;}
      else if (settled_since_.nanoseconds()==0) settled_since_=now;
      else if ((now-settled_since_).seconds()>=settle_time_) {
        settled_=true;
        if (active_) {
          active_=false;shape_=target_;
          RCLCPP_INFO(node_->get_logger(),"Imported pose ready: %s; all mechanism axes settled",
            target_==3 ? "folded" : "restored");
        }
      }
    } else {
      settled_=false;settled_since_=zero;stop_window_.reset();
      if (active_) stopping_=true;
    }
  } else commanded_=held_;
  if (holding_)
    for (size_t i=0;i<actuators_.size();++i) actuators_[i]->set(command_signs_[i]*commanded_[i]);
  if (feedback) {
    auto message=joints_;message.stamp=joint_stamp_;message.transformed=folding_enabled_ ? shape_ : 0;
    joint_pub_->publish(message);
  }
  interfaces::msg::NavStatus status;
  const auto reason=drive_block_reason(now);
  status.transform_state=!folding_enabled_ || !powered_ || !feedback_ok ? 0 :
    fault_ ? 6 : active_ ? (target_==3 ? 3 : 5) : reason=="ready" ? 4 : 2;
  if (have_odom_ && fresh(odom_stamp_)) {
    status.vx=odom_.twist.twist.linear.x;status.vy=odom_.twist.twist.linear.y;
    status.omega=odom_.twist.twist.angular.z;
  }
  status_pub_->publish(status);
  if (reason!="ready") {
    double max_error=0.;
    if (holding_ && have_joints_) {
      const auto current=current_positions();
      for (size_t i=0;i<current.size();++i)
        max_error=std::max(max_error,std::abs(current[i]-held_[i]));
    }
    RCLCPP_WARN_THROTTLE(node_->get_logger(),*node_->get_clock(),2000,
      "Imported manual motion blocked: %s; joint_age=%.6fs odom_age=%.6fs max_hold_error=%.6frad",
      reason.c_str(),have_joints_?(now-joint_stamp_).seconds():-1.,
      have_odom_?(now-odom_stamp_).seconds():-1.,max_error);
  }
  auto number=[](double value) {
    std::ostringstream out;
    if (std::isfinite(value)) out<<std::setprecision(15)<<value;
    else out<<"null";
    return out.str();
  };
  std::ostringstream errors, targets, commands, velocity;
  const auto positions=current_positions();
  const auto rates=this->positions(velocities_);
  errors<<'{';targets<<'{';commands<<'{';velocity<<'{';
  for (size_t i=0;i<roles_.size();++i) {
    if (i) {errors<<',';targets<<',';commands<<',';velocity<<',';}
    errors<<'"'<<roles_[i]<<"\":";
    if (holding_ && have_joints_) errors<<number(positions[i]-held_[i]);
    else errors<<"null";
    targets<<'"'<<roles_[i]<<"\":"<<(held_.size()==roles_.size() ? number(held_[i]) : "null");
    commands<<'"'<<roles_[i]<<"\":"<<(commanded_.size()==roles_.size() ? number(commanded_[i]) : "null");
    velocity<<'"'<<roles_[i]<<"\":"<<(have_velocity_ ? number(rates[i]) : "null");
  }
  errors<<'}';targets<<'}';commands<<'}';velocity<<'}';
  std_msgs::msg::String diagnostic;
  diagnostic.data=std::string("{\"profile\":\"")+profile_+"\",\"mechanism_axis_count\":"+
    std::to_string(actuators_.size())+",\"manual_motion_ready\":"+
    (reason=="ready"?"true":"false")+",\"manual_motion_block_reason\":\""+reason+
    "\",\"joint_feedback_age_s\":"+(have_joints_?number((now-joint_stamp_).seconds()):"null")+
    ",\"odometry_feedback_age_s\":"+(have_odom_?number((now-odom_stamp_).seconds()):"null")+
    ",\"hold_error_rad\":"+errors.str()+",\"hold_tolerance_rad\":"+number(tolerance_)+
    ",\"feedback_timeout_s\":"+number(feedback_timeout_)+
    ",\"feedback_future_tolerance_s\":"+number(future_tolerance_)+
    ",\"joint_velocity_feedback_age_s\":"+(have_velocity_?number((now-velocity_stamp_).seconds()):"null")+
    ",\"joint_velocity_rad_s\":"+velocity.str()+",\"target_feedback_rad\":"+targets.str()+
    ",\"command_feedback_rad\":"+commands.str()+",\"transform_state\":"+std::to_string(status.transform_state)+
    ",\"transformed\":"+std::to_string(shape_)+",\"requested_shape\":"+std::to_string(target_)+
    ",\"pose_hold_captured\":"+(holding_?"true":"false")+
    ",\"yaw_shared\":"+(yaw_shared_?"true":"false")+",\"navigation_enabled\":"+(navigation_enabled_?"true":"false")+
    ",\"heading_following\":"+(heading_active_?"true":"false")+",\"folding_enabled\":"+
    (folding_enabled_?"true":"false")+","
    "\"aiming_enabled\":false,\"lidar_enabled\":"+std::string(lidar_enabled_?"true":"false")+
    ",\"lidar_imu_enabled\":"+std::string(lidar_imu_enabled_?"true":"false")+
    ",\"gimbal_imu_enabled\":false,\"calibration\":"+
    calibration_json_+"}";
  model_status_pub_->publish(diagnostic);
}
}
