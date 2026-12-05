// SPDX-License-Identifier: Apache-2.0
#pragma once
namespace gz_base {
// Internal actuator payload, not another ROS interface package.
struct GimbalVelocity { double pitch{0}; double yaw{0}; };
struct ShootRequest { int projectile_num{0}; double projectile_velocity{18.0}; };
}
