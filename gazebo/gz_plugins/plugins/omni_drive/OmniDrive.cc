// Copyright 2026 RMOSS contributors
// SPDX-License-Identifier: Apache-2.0
#include "OmniDrive.hh"
#include "OmniKinematics.hh"
#include "SlopeAssist.hh"
#include <chrono>
#include <deque>
#include <mutex>
#include <set>
#include <sstream>
#include <ignition/common/Console.hh>
#include <ignition/gazebo/Conversions.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/World.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/JointVelocity.hh>
#include <ignition/gazebo/components/JointVelocityCmd.hh>
#include <ignition/msgs/Utility.hh>
#include <ignition/msgs/imu.pb.h>
#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

using namespace ignition;
using namespace ignition::gazebo;

namespace rmoss
{
class OmniDrivePrivate
{
public:
  void Command(const msgs::Twist &msg)
  {
    std::lock_guard<std::mutex> lock(mutex);
    command = Eigen::Vector3d(msg.linear().x(), msg.linear().y(), msg.angular().z());
    if (!command.allFinite()) command.setZero();
    lastCommand = simTime;
    haveCommand = true;
  }
  void Power(const msgs::Boolean &msg) {
    std::lock_guard<std::mutex> lock(mutex);
    powered = msg.data();
    if (!powered) {command.setZero(); haveCommand = false;}
  }
  void Imu(const msgs::IMU &msg) {
    const auto &q = msg.orientation();
    Eigen::Quaterniond rotation(q.w(), q.x(), q.y(), q.z());
    const auto &a = msg.linear_acceleration();
    const double stamp = double(msg.header().stamp().sec())+1.e-9*msg.header().stamp().nsec();
    std::lock_guard<std::mutex> lock(mutex);
    if (!std::isfinite(stamp) || stamp > simTime+.02 || stamp < simTime-1.) return;
    if (stamp < imuStamp && stamp >= simTime-1.) return;
    imuValid = rotation.coeffs().allFinite() && rotation.norm() > .5 && rotation.norm() < 1.5
      && std::isfinite(a.x()) && std::isfinite(a.y()) && std::isfinite(a.z());
    if (imuValid) {imuRotation = rotation.normalized(); imuAcceleration = std::hypot(std::hypot(a.x(), a.y()), a.z());}
    imuStamp = stamp;
  }
  bool ready{false}, haveCommand{false};
  Entity chassis{kNullEntity};
  std::vector<Entity> joints;
  std::unique_ptr<OmniKinematics> kinematics;
  transport::Node node;
  transport::Node::Publisher odom;
  transport::Node::Publisher status;
  std::string odomFrame, baseFrame, commandTopic, imuTopic, powerTopic;
  std::mutex mutex;
  Eigen::Vector3d command{Eigen::Vector3d::Zero()};
  double simTime{0}, lastCommand{0}, lastOdom{-1};
  double timeout{0.5}, odomFrequency{50};
  double maxSpeed{2}, maxYawRate{3};
  double linearGain{120}, angularGain{60}, maxForce{150}, maxTorque{50};
  bool powered{true}, imuValid{false};
  double imuStamp{-1}, imuAcceleration{0};
  Eigen::Quaterniond imuRotation{Eigen::Quaterniond::Identity()};
  SlopeAssistConfig slopeConfig;
  std::unique_ptr<SlopeAssist> slope;
  Entity imuLink{kNullEntity};
  Eigen::Vector3d gravityWorld{0, 0, -9.8};
  bool gravityReady{false};
  struct Mount {double stamp; Eigen::Quaterniond rotation;};
  std::deque<Mount> mounts;
  SlopeAssistOutput assist;
  Eigen::Vector3d lastTarget{Eigen::Vector3d::Zero()}, lastActual{Eigen::Vector3d::Zero()};
  Eigen::Vector2d lastForce{Eigen::Vector2d::Zero()};
  double lastImuAge{-1};
};

OmniDrive::OmniDrive() : data(std::make_unique<OmniDrivePrivate>()) {}
OmniDrive::~OmniDrive()
{
  // Stop transport callbacks before destroying command state and its mutex.
  if (!data->commandTopic.empty()) data->node.Unsubscribe(data->commandTopic);
  if (!data->imuTopic.empty()) data->node.Unsubscribe(data->imuTopic);
  if (!data->powerTopic.empty()) data->node.Unsubscribe(data->powerTopic);
}

void OmniDrive::Configure(const Entity &entity,
  const std::shared_ptr<const sdf::Element> &sdf,
  EntityComponentManager &ecm, EventManager &)
{
  try
  {
    Model model(entity);
    if (!model.Valid(ecm)) throw std::invalid_argument("attach OmniDrive to a model");
    auto config = sdf->Clone();
    auto required = [](const sdf::ElementPtr &element, const std::string &key) {
      if (!element->HasElement(key)) throw std::invalid_argument("missing element: " + key);
    };
    required(config, "chassis_link");
    const auto linkName = config->Get<std::string>("chassis_link");
    data->chassis = model.LinkByName(ecm, linkName);
    if (data->chassis == kNullEntity) throw std::invalid_argument("chassis link not found");
    required(config, "wheel");
    std::vector<OmniWheel> wheels;
    std::set<std::string> names;
    for (auto wheel = config->GetElement("wheel"); wheel; wheel = wheel->GetNextElement("wheel"))
    {
      for (const auto &key : {"joint", "x", "y", "rolling_angle", "radius", "max_angular_speed"})
        required(wheel, key);
      const auto name = wheel->Get<std::string>("joint");
      const Entity joint = model.JointByName(ecm, name);
      if (joint == kNullEntity || !names.insert(name).second)
        throw std::invalid_argument("missing or duplicate wheel joint: " + name);
      data->joints.push_back(joint);
      if (!ecm.Component<components::JointVelocity>(joint))
        ecm.CreateComponent(joint, components::JointVelocity());
      wheels.push_back({wheel->Get<double>("x"), wheel->Get<double>("y"),
        wheel->Get<double>("rolling_angle"), wheel->Get<double>("radius"),
        wheel->Get<double>("max_angular_speed")});
    }
    data->kinematics = std::make_unique<OmniKinematics>(wheels);
    auto positive = [&](const std::string &key, double &value) {
      value = config->Get<double>(key, value).first;
      if (!std::isfinite(value) || value <= 0) throw std::invalid_argument("invalid " + key);
    };
    positive("command_timeout", data->timeout);
    positive("odom_frequency", data->odomFrequency);
    positive("max_linear_speed", data->maxSpeed);
    positive("max_yaw_rate", data->maxYawRate);
    positive("linear_gain", data->linearGain);
    positive("angular_gain", data->angularGain);
    positive("max_force", data->maxForce);
    positive("max_torque", data->maxTorque);
    const auto prefix = "/model/" + model.Name(ecm);
    const auto topic = config->Get<std::string>("topic", prefix + "/cmd_vel").first;
    data->commandTopic = topic;
    data->powerTopic = topic+"/enabled";
    const auto odomTopic = config->Get<std::string>("odom_topic", prefix + "/odometry").first;
    data->odomFrame = config->Get<std::string>("odom_frame", "odom").first;
    data->baseFrame = config->Get<std::string>("base_frame", linkName).first;
    data->odom = data->node.Advertise<msgs::Odometry>(odomTopic);
    data->status = data->node.Advertise<msgs::StringMsg>(prefix+"/drive_status");
    if (!data->odom || !data->status || !data->node.Subscribe(topic, &OmniDrivePrivate::Command, data.get())
        || !data->node.Subscribe(data->powerTopic, &OmniDrivePrivate::Power, data.get()))
      throw std::invalid_argument("invalid transport topic");
    if (config->HasElement("slope_assist")) {
      auto slope = config->GetElement("slope_assist");
      auto &c = data->slopeConfig;
      c.enabled = slope->Get<bool>("enabled", false).first;
      if (c.enabled) {
        auto value = [&](const char *key, double &target) {required(slope,key); target=slope->Get<double>(key);};
        value("robot_mass",c.mass); value("enter_angle",c.enterAngle); value("exit_angle",c.exitAngle);
        value("max_angle",c.maxAngle); value("filter_time",c.filterTime); value("enter_time",c.enterTime);
        value("exit_time",c.exitTime); value("imu_timeout",c.imuTimeout); value("gravity_gain",c.gravityGain);
        value("support_timeout",c.supportTimeout);
        value("force_rate",c.forceRate); value("slip_speed",c.slipSpeed); value("slip_ratio",c.slipRatio);
        value("slip_time",c.slipTime); value("clear_time",c.clearTime);
        value("integral_gain",c.integralGain); value("integral_limit",c.integralLimit);
        c.feedbackGain=data->linearGain; c.forceLimit=data->maxForce;
        required(slope,"imu_link"); required(slope,"imu_topic");
        data->imuLink = model.LinkByName(ecm,slope->Get<std::string>("imu_link"));
        if (data->imuLink == kNullEntity) throw std::invalid_argument("slope IMU link not found");
        data->imuTopic = slope->Get<std::string>("imu_topic");
        if (!data->node.Subscribe(data->imuTopic,&OmniDrivePrivate::Imu,data.get()))
          throw std::invalid_argument("invalid slope IMU topic");
        // Spawned-model ancestry may not be complete during Configure. Resolve
        // the world gravity on the first physics update before enabling assist.
      }
    }
    data->slope = std::make_unique<SlopeAssist>(data->slopeConfig);
    Link(data->chassis).EnableVelocityChecks(ecm);
    data->ready = true;
    ignmsg << "OmniDrive: " << wheels.size() << " wheels, command " << topic << std::endl;
  }
  catch (const std::exception &error)
  {
    ignerr << "OmniDrive disabled: " << error.what() << std::endl;
  }
}

void OmniDrive::PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm)
{
  if (!data->ready) return;
  Eigen::Vector3d target = Eigen::Vector3d::Zero();
  bool powered;
  bool imuValid;
  double imuStamp, imuAcceleration;
  Eigen::Quaterniond imuRotation;
  const double now = std::chrono::duration<double>(info.simTime).count();
  {
    std::lock_guard<std::mutex> lock(data->mutex);
    if (now < data->simTime)
    {
      data->haveCommand = false;
      data->command.setZero();
      data->lastOdom = -1;
      data->imuStamp = -1; data->imuValid = false;
      data->mounts.clear(); data->slope->Reset();
    }
    data->simTime = now;
    powered = data->powered;
    imuValid = data->imuValid; imuStamp = data->imuStamp;
    imuRotation = data->imuRotation; imuAcceleration = data->imuAcceleration;
    if (powered && data->haveCommand && now - data->lastCommand <= data->timeout)
      target = data->command;
  }
  if (info.paused || info.dt <= std::chrono::steady_clock::duration::zero()) return;
  if (data->slopeConfig.enabled) {
    const auto gravity = World(worldEntity(ecm)).Gravity(ecm);
    data->gravityReady = gravity && gravity->Length() >= 1.;
    if (data->gravityReady) data->gravityWorld=Eigen::Vector3d(gravity->X(),gravity->Y(),gravity->Z());
  }
  // Preserve the ratios of vx, vy and omega for all actuator limits.
  const double scale = std::max({1.0, std::hypot(target.x(), target.y()) / data->maxSpeed,
    std::abs(target.z()) / data->maxYawRate});
  target = data->kinematics->limit(target / scale);
  const Link link(data->chassis);
  const auto pose = link.WorldPose(ecm);
  const auto worldLinear = link.WorldLinearVelocity(ecm);
  const auto worldAngular = link.WorldAngularVelocity(ecm);
  if (!pose || !worldLinear || !worldAngular) return;
  const auto linear = pose->Rot().RotateVectorReverse(*worldLinear);
  const auto angular = pose->Rot().RotateVectorReverse(*worldAngular);
  data->lastActual = Eigen::Vector3d(linear.X(),linear.Y(),angular.Z());
  if (!data->lastActual.allFinite()) {
    data->slope->Reset();
    for (const auto joint : data->joints)
      ecm.SetComponentData<components::JointVelocityCmd>(joint,{0.});
    data->assist = SlopeAssistOutput();
    data->assist.ready = false; data->assist.reason = "invalid_motion";
    data->lastActual.setZero(); data->lastTarget.setZero(); data->lastForce.setZero();
    return;
  }
  Eigen::VectorXd measured(data->joints.size());
  bool wheelValid = true;
  for (size_t i=0; i<data->joints.size(); ++i) {
    const auto *v = ecm.Component<components::JointVelocity>(data->joints[i]);
    if (!v || v->Data().size()!=1 || !std::isfinite(v->Data()[0])) {wheelValid=false; break;}
    measured[i] = v->Data()[0];
  }
  Eigen::Vector3d wheelMotion = Eigen::Vector3d::Zero();
  if (wheelValid) wheelMotion = data->kinematics->bodyVelocity(measured);
  Eigen::Vector3d gravityBody = Eigen::Vector3d::Zero();
  const double imuAge = now-imuStamp;
  data->lastImuAge = imuStamp >= 0 ? imuAge : -1.;
  bool fresh = imuValid && data->gravityReady && imuAge >= -.01 && imuAge <= data->slopeConfig.imuTimeout;
  if (data->slopeConfig.enabled && fresh && !data->mounts.empty()) {
    auto best = data->mounts.begin();
    for (auto it=data->mounts.begin(); it!=data->mounts.end(); ++it)
      if (std::abs(it->stamp-imuStamp) < std::abs(best->stamp-imuStamp)) best=it;
    fresh = std::abs(best->stamp-imuStamp) <= .02;
    if (fresh) gravityBody = BodyGravity(imuRotation,best->rotation,data->gravityWorld);
  } else if (data->slopeConfig.enabled) fresh=false;
  const double gravity = data->gravityWorld.norm();
  const bool supported = imuAcceleration > .25*gravity && imuAcceleration < 3.*gravity;
  data->assist = data->slope->Update(std::chrono::duration<double>(info.dt).count(),
    gravityBody,fresh,supported,powered,target,data->lastActual,wheelMotion,wheelValid);
  if (!powered) {data->assist.ready=false; data->assist.propulsionAllowed=false; data->assist.reason="power_disabled";}
  if (!data->assist.ready || !data->assist.propulsionAllowed || !powered) target.setZero();
  data->lastTarget = target;
  const auto wheelSpeeds = data->kinematics->wheelSpeeds(target);
  for (size_t i=0; i<data->joints.size(); ++i)
    ecm.SetComponentData<components::JointVelocityCmd>(data->joints[i],{wheelSpeeds[i]});
  math::Vector3d force(data->linearGain * (target.x() - linear.X()),
    data->linearGain * (target.y() - linear.Y()), 0);
  force.X() += data->assist.feedforward.x(); force.Y() += data->assist.feedforward.y();
  force.X() += data->assist.velocityForce.x(); force.Y() += data->assist.velocityForce.y();
  if (!powered || !data->assist.propulsionAllowed) force.Set(0,0,0);
  if (force.Length() > data->maxForce) force *= data->maxForce / force.Length();
  data->lastForce = Eigen::Vector2d(force.X(),force.Y());
  const double torque = (!powered || !data->assist.propulsionAllowed) ? 0. : std::max(-data->maxTorque, std::min(data->maxTorque,
    data->angularGain * (target.z() - angular.Z())));
  // Equivalent planar traction, as in MecanumDrive2; collisions remain physical.
  link.AddWorldWrench(ecm, pose->Rot().RotateVector(force),
    pose->Rot().RotateVector(math::Vector3d(0, 0, torque)));
}

void OmniDrive::PostUpdate(const UpdateInfo &info, const EntityComponentManager &ecm)
{
  if (!data->ready || info.paused) return;
  const double now = std::chrono::duration<double>(info.simTime).count();
  if (data->slopeConfig.enabled) {
    const auto body = Link(data->chassis).WorldPose(ecm);
    const auto sensor = worldPose(data->imuLink,ecm);
    if (body) {
      const auto q = body->Rot().Inverse()*sensor.Rot();
      data->mounts.push_back({now,Eigen::Quaterniond(q.W(),q.X(),q.Y(),q.Z())});
      while (!data->mounts.empty() && now-data->mounts.front().stamp > .3) data->mounts.pop_front();
    }
  }
  if (now - data->lastOdom < 1.0 / data->odomFrequency) return;
  const Link link(data->chassis);
  const auto pose = link.WorldPose(ecm);
  const auto linear = link.WorldLinearVelocity(ecm);
  const auto angular = link.WorldAngularVelocity(ecm);
  if (!pose || !linear || !angular) return;
  msgs::Odometry msg;
  // Ground truth in world-aligned odom; twist is in the child/body frame.
  msgs::Set(msg.mutable_pose(), *pose);
  msgs::Set(msg.mutable_twist()->mutable_linear(), pose->Rot().RotateVectorReverse(*linear));
  msgs::Set(msg.mutable_twist()->mutable_angular(), pose->Rot().RotateVectorReverse(*angular));
  msg.mutable_header()->mutable_stamp()->CopyFrom(convert<msgs::Time>(info.simTime));
  auto frame = msg.mutable_header()->add_data();
  frame->set_key("frame_id");
  frame->add_value(data->odomFrame);
  auto child = msg.mutable_header()->add_data();
  child->set_key("child_frame_id");
  child->add_value(data->baseFrame);
  data->odom.Publish(msg);
  const auto &s = data->assist;
  std::ostringstream json;
  json << "{\"enabled\":" << (data->slopeConfig.enabled?"true":"false")
    << ",\"ready\":" << (s.ready?"true":"false") << ",\"reason\":\"" << s.reason << "\""
    << ",\"propulsion_allowed\":" << (s.propulsionAllowed?"true":"false")
    << ",\"slope_active\":" << (s.active?"true":"false") << ",\"tilt_deg\":" << s.tilt*180./3.141592653589793
    << ",\"imu_age_s\":" << data->lastImuAge
    << ",\"gravity_force_xy\":[" << s.feedforward.x() << "," << s.feedforward.y() << "]"
    << ",\"velocity_integral_force_xy\":[" << s.velocityForce.x() << "," << s.velocityForce.y() << "]"
    << ",\"applied_force_xy\":[" << data->lastForce.x() << "," << data->lastForce.y() << "]"
    << ",\"target_velocity\":[" << data->lastTarget.x() << "," << data->lastTarget.y() << "," << data->lastTarget.z() << "]"
    << ",\"body_velocity\":[" << data->lastActual.x() << "," << data->lastActual.y() << "," << data->lastActual.z() << "]"
    << ",\"slip_speed_mps\":" << s.slipSpeed << ",\"slip_duration_s\":" << s.slipDuration
    << ",\"slip_warning\":" << (s.slipWarning?"true":"false")
    << ",\"traction_blocked\":" << (s.tractionBlocked?"true":"false") << "}";
  msgs::StringMsg status; status.set_data(json.str()); data->status.Publish(status);
  data->lastOdom = now;
}
}  // namespace rmoss

IGNITION_ADD_PLUGIN(rmoss::OmniDrive, ignition::gazebo::System,
  rmoss::OmniDrive::ISystemConfigure, rmoss::OmniDrive::ISystemPreUpdate,
  rmoss::OmniDrive::ISystemPostUpdate)
IGNITION_ADD_PLUGIN_ALIAS(rmoss::OmniDrive, "rmoss::OmniDrive")
