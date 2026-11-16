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

#include "gz_bridge/rfid_bridge_node.hpp"

#include <stdexcept>
#include <std_msgs/msg/detail/string__struct.hpp>

#include <thread>
#include <memory>
#include <string>

#include "ros_gz_bridge/convert.hpp"

namespace gz_bridge
{

RfidBridgeNode::RfidBridgeNode(const rclcpp::NodeOptions & options)
{
  node_ = std::make_shared<rclcpp::Node>("rfid_bridge", options);
  robot_name_ = node_->declare_parameter<std::string>("robot_name", "lfsentry_omni");
  const int bit = node_->declare_parameter<int>("supplier_bit", 19);
  if (bit < 0 || bit > 31) throw std::invalid_argument("supplier_bit outside uint32 range");
  supplier_mask_ = uint32_t{1} << bit;
  auto topic = node_->declare_parameter<std::string>("detector_topic", "/model/blue_supplier/performer_detector/status");
  rfid_pub_ = node_->create_publisher<interfaces::msg::RFIDStatus>("/serial_bridge/rfid_status", 10);
  gz_node_ = std::make_shared<ignition::transport::Node>();
  gz_node_->Subscribe(topic, &RfidBridgeNode::gz_rfid_cb, this);
}

void RfidBridgeNode::gz_rfid_cb(const ignition::msgs::Pose & msg)
{
  if (msg.name() != robot_name_) return;
  // PerformerDetector provides explicit entering / leaving state in header.
  for (const auto & entry : msg.header().data()) {
    if (entry.key() == "state" && entry.value_size() > 0) {
      interfaces::msg::RFIDStatus status;
      status.rfid_status = entry.value(0) == "1" ? supplier_mask_ : 0;
      rfid_pub_->publish(status);
    }
  }
}
}  // namespace gz_bridge
