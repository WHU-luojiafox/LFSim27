// SPDX-License-Identifier: Apache-2.0
#ifndef RMOSS_SLOPE_ASSIST_HH
#define RMOSS_SLOPE_ASSIST_HH

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rmoss {
struct SlopeAssistConfig {
  bool enabled{false};
  double mass{1.0}, enterAngle{0.0872664626}, exitAngle{0.0523598776};
  double maxAngle{0.488692191}, filterTime{0.15}, enterTime{0.20}, exitTime{0.40};
  double imuTimeout{0.15}, gravityGain{1.0}, forceRate{300.0};
  double supportTimeout{0.1};
  double slipSpeed{0.12}, slipRatio{0.75}, slipTime{1.5}, clearTime{0.5};
  double integralGain{120.}, integralLimit{80.}, feedbackGain{120.}, forceLimit{150.};
  void Validate() const {
    for (double x : {mass, enterAngle, exitAngle, maxAngle, filterTime, enterTime,
                     exitTime, imuTimeout, gravityGain, forceRate, slipSpeed,
                     slipRatio, slipTime, clearTime, supportTimeout,
                     integralGain, integralLimit, feedbackGain, forceLimit})
      if (!std::isfinite(x) || x <= 0) throw std::invalid_argument("invalid slope assist parameter");
    if (!(exitAngle < enterAngle && enterAngle < maxAngle && maxAngle < 1.2)
        || gravityGain > 1.0 || slipRatio >= 1.0 || integralLimit > forceLimit)
      throw std::invalid_argument("invalid slope assist thresholds");
  }
};

struct SlopeAssistOutput {
  bool ready{true}, propulsionAllowed{true}, active{false}, slipWarning{false}, tractionBlocked{false};
  double tilt{0}, slipSpeed{0}, slipDuration{0};
  Eigen::Vector2d feedforward{Eigen::Vector2d::Zero()};
  Eigen::Vector2d velocityForce{Eigen::Vector2d::Zero()};
  const char *reason{"disabled"};
};

// Quaternion convention: R_world_sensor and R_body_sensor map local vectors
// into the named parent frame. Mounting rotation includes the measured big yaw.
inline Eigen::Vector3d BodyGravity(const Eigen::Quaterniond &worldSensor,
  const Eigen::Quaterniond &bodySensor, const Eigen::Vector3d &worldGravity) {
  const Eigen::Quaterniond worldBody = worldSensor.normalized() * bodySensor.normalized().conjugate();
  return worldBody.conjugate() * worldGravity;
}

class SlopeAssist {
public:
  explicit SlopeAssist(const SlopeAssistConfig &config = {}) : config_(config) {config_.Validate();}
  void Reset() {
    initialized_ = active_ = blocked_ = false;
    enter_ = exit_ = slip_ = clear_ = unsupported_ = 0.;
    gravity_.setZero(); force_.setZero(); integral_.setZero(); previousRequest_.setZero();
  }
  SlopeAssistOutput Update(double dt, const Eigen::Vector3d &gravityBody,
      bool imuValid, bool supported, bool powered, const Eigen::Vector3d &requested,
      const Eigen::Vector3d &actual, const Eigen::Vector3d &wheelMotion, bool wheelValid) {
    SlopeAssistOutput out;
    if (!config_.enabled) return out;
    if (!std::isfinite(dt) || dt <= 0 || dt > .25) {
      Reset(); out.ready = false; out.reason = "time_discontinuity"; return out;
    }
    if (!requested.allFinite() || !actual.allFinite() || (wheelValid && !wheelMotion.allFinite())) {
      Reset(); out.ready = false; out.reason = "invalid_motion"; return out;
    }
    if (!powered) {
      Reset(); out.ready = false; out.propulsionAllowed = false; out.reason = "power_disabled"; return out;
    }
    if (!imuValid || !gravityBody.allFinite() || gravityBody.norm() < 1.) {
      force_.setZero(); integral_.setZero(); initialized_ = active_ = false; enter_ = exit_ = 0.;
      unsupported_ = 0.;
      out.ready = false; out.reason = "imu_unavailable"; return out;
    }
    if (!supported) {
      // A ramp seam can produce a one-sample acceleration spike. Remove all
      // propulsion immediately, but only sustained loss of support disarms auto.
      unsupported_ += dt;
      out.propulsionAllowed = false; out.tractionBlocked = blocked_;
      out.ready = !blocked_ && unsupported_ < config_.supportTimeout;
      if (!out.ready) {
        active_ = false; enter_ = exit_ = 0.; force_.setZero(); integral_.setZero();
      }
      out.active = active_;
      out.tilt = initialized_ ? std::atan2(gravity_.head<2>().norm(), -gravity_.z()) : 0.;
      out.reason = blocked_ ? "traction_blocked"
        : out.ready ? "support_transient" : "unsupported_or_impact";
      return out;
    }
    unsupported_ = 0.;
    if (!initialized_) {gravity_ = gravityBody; initialized_ = true;}
    else {
      const double weight = 1. - std::exp(-dt/config_.filterTime);
      gravity_ += weight*(gravityBody-gravity_);
    }
    out.tilt = std::atan2(gravity_.head<2>().norm(), -gravity_.z());
    if (out.tilt > config_.maxAngle || gravity_.z() >= 0) {
      active_ = false; force_.setZero(); integral_.setZero(); enter_ = exit_ = 0.;
      out.ready = false; out.reason = "tilt_limit"; return out;
    }
    enter_ = out.tilt >= config_.enterAngle ? enter_+dt : 0.;
    exit_ = out.tilt <= config_.exitAngle ? exit_+dt : 0.;
    if (!active_ && enter_ >= config_.enterTime) active_ = true;
    if (active_ && exit_ >= config_.exitTime) active_ = false;

    const double speed = requested.head<2>().norm();
    // The front wheels can reach a ramp while the chassis is still level.
    // A bounded velocity integrator supplies breakaway effort at low commands;
    // it is cleared for stopping/pure turning, reversed requests and all faults.
    constexpr double stoppedSpeed = .005;
    if (speed > stoppedSpeed && wheelValid && !blocked_) {
      // Keep accumulated world effort consistent as the body turns. Omnidrive
      // navigation may correct yaw while translating up a ramp.
      const Eigen::Rotation2Dd rotation(-actual.z()*dt);
      integral_ = rotation*integral_;
      previousRequest_ = rotation*previousRequest_;
      if (previousRequest_.dot(requested.head<2>()) < 0) integral_.setZero();
      const Eigen::Vector2d error = requested.head<2>()-actual.head<2>();
      if (integral_.norm() > 0 && error.dot(integral_) < -.02*integral_.norm())
        integral_ *= std::exp(-dt/.1); // release breakaway effort after motion starts
      const Eigen::Vector2d total = config_.feedbackGain*error+force_+integral_;
      if (total.norm() < config_.forceLimit || total.dot(error) < 0)
        integral_ += config_.integralGain*dt*error;
      if (integral_.norm() > config_.integralLimit)
        integral_ *= config_.integralLimit/integral_.norm();
    } else integral_.setZero();
    previousRequest_ = requested.head<2>();
    out.slipSpeed = wheelValid ? (wheelMotion.head<2>()-actual.head<2>()).norm() : 0.;
    const double progress = speed > stoppedSpeed ? actual.head<2>().dot(requested.head<2>())/speed : 0.;
    const Eigen::Vector2d attemptedForce = config_.feedbackGain*(requested.head<2>()-actual.head<2>())
      +force_+integral_;
    const bool effortEstablished = integral_.norm() >= .8*config_.integralLimit
      || attemptedForce.norm() >= .95*config_.forceLimit;
    out.slipWarning = wheelValid && speed > stoppedSpeed && wheelMotion.head<2>().norm() > stoppedSpeed
      && effortEstablished && out.slipSpeed > std::min(config_.slipSpeed, config_.slipRatio*speed)
      && progress < (1.-config_.slipRatio)*speed;
    slip_ = out.slipWarning ? slip_+dt : std::max(0., slip_-2.*dt);
    if (slip_ >= config_.slipTime) blocked_ = true;
    const bool stoppedRequest = speed <= stoppedSpeed && std::abs(requested.z()) < .03;
    clear_ = stoppedRequest && actual.head<2>().norm() < .05 && std::abs(actual.z()) < .1
      ? clear_+dt : 0.;
    if (clear_ >= config_.clearTime) {blocked_ = false; slip_ = 0.;}
    if (blocked_) integral_.setZero();

    // Zero commands retain gravity compensation for a controlled hill hold.
    // Losing IMU support or disabling power removes it immediately above.
    Eigen::Vector2d desired = Eigen::Vector2d::Zero();
    if (active_ && wheelValid) desired = -config_.mass*config_.gravityGain*gravity_.head<2>();
    const Eigen::Vector2d delta = desired-force_;
    const double step = config_.forceRate*dt;
    force_ += delta.norm() > step ? delta*(step/delta.norm()) : delta;
    out.feedforward = force_; out.active = active_; out.slipDuration = slip_;
    out.velocityForce = integral_;
    out.tractionBlocked = blocked_;
    out.ready = !blocked_ && wheelValid;
    out.reason = blocked_ ? "traction_blocked" : !wheelValid ? "wheel_feedback_unavailable"
      : active_ ? "slope_assist" : "flat";
    return out;
  }
private:
  SlopeAssistConfig config_;
  bool initialized_{false}, active_{false}, blocked_{false};
  double enter_{0}, exit_{0}, slip_{0}, clear_{0}, unsupported_{0};
  Eigen::Vector3d gravity_{Eigen::Vector3d::Zero()};
  Eigen::Vector2d force_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d integral_{Eigen::Vector2d::Zero()}, previousRequest_{Eigen::Vector2d::Zero()};
};
}  // namespace rmoss
#endif
