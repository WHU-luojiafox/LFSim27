// SPDX-License-Identifier: Apache-2.0
#include "gz_base/gz_joint_actuator.hpp"
#include <cmath>
namespace gz_base {
IgnJointActuator::IgnJointActuator(std::shared_ptr<ignition::transport::Node> node,
  const std::string & topic) : node_(node), publisher_(node_->Advertise<ignition::msgs::Double>(topic)) {}
void IgnJointActuator::set(const double & target) {
  if (!std::isfinite(target)) return;
  ignition::msgs::Double message; message.set_data(target); publisher_.Publish(message);
}
}
