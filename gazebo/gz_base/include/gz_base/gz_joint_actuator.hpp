// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "gz_base/hardware_interface.hpp"
#include <ignition/transport/Node.hh>
namespace gz_base {
// Position command transport for the sentry's additional roll / big-yaw joints.
class IgnJointActuator : public Actuator<double> {
public:
  IgnJointActuator(std::shared_ptr<ignition::transport::Node> node, const std::string & topic);
  void set(const double & target) override;
private:
  std::shared_ptr<ignition::transport::Node> node_;
  ignition::transport::Node::Publisher publisher_;
};
}
