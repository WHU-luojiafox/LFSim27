// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cmath>

namespace gz_base {
// Gazebo constraint velocities can oscillate while the body pose is stationary.
// Certify a dwell from independent, timestamped pose samples, retaining the
// configured linear/yaw thresholds rather than accepting a larger raw speed.
class StoppedPoseWindow {
public:
  void reset() { have_anchor_ = false; }
  bool observe(double x, double y, double yaw, double stamp,
               double dwell, double linear_limit, double yaw_limit) {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) || !std::isfinite(stamp)) {
      reset(); return false;
    }
    if (!have_anchor_ || stamp < last_stamp_) {
      anchor(x,y,yaw,stamp); return false;
    }
    if (stamp == last_stamp_) return false; // No new feedback cannot complete a dwell.
    last_stamp_ = stamp;
    const double angle = std::atan2(std::sin(yaw-yaw_), std::cos(yaw-yaw_));
    if (std::hypot(x-x_,y-y_) > linear_limit*dwell || std::abs(angle) > yaw_limit*dwell) {
      anchor(x,y,yaw,stamp); return false;
    }
    return stamp-stamp_ >= dwell;
  }
private:
  void anchor(double x,double y,double yaw,double stamp) {
    have_anchor_=true;x_=x;y_=y;yaw_=yaw;stamp_=last_stamp_=stamp;
  }
  bool have_anchor_=false;
  double x_=0.,y_=0.,yaw_=0.,stamp_=0.,last_stamp_=0.;
};
} // namespace gz_base
