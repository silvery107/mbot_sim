// Differential drive kinematics and odometry in the MBot firmware convention
// (ROS-free). Index 0 is the left wheel, index 1 the right wheel. The firmware
// mirrors the right wheel, so driving forward gives left > 0 and right < 0.
#ifndef MBOT_SIM_EMULATORS__KINEMATICS_HPP_
#define MBOT_SIM_EMULATORS__KINEMATICS_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "mbot_sim_emulators/geometry.hpp"

namespace mbot_sim_emulators
{

struct DiffDriveGeometry
{
  double wheel_radius{0.04183};  // R [m]
  double base_radius{0.085};     // B, half the track width [m]
};

// Wheel angular velocities [rad/s] in the firmware convention.
struct WheelSpeeds
{
  double left{0.0};
  double right{0.0};
};

struct BodyTwist
{
  double vx{0.0};  // [m/s]
  double wz{0.0};  // [rad/s], counter-clockwise positive
};

inline WheelSpeeds inverseKinematics(const BodyTwist & twist, const DiffDriveGeometry & g)
{
  return {
    (twist.vx - g.base_radius * twist.wz) / g.wheel_radius,
    (-twist.vx - g.base_radius * twist.wz) / g.wheel_radius};
}

inline BodyTwist forwardKinematics(const WheelSpeeds & w, const DiffDriveGeometry & g)
{
  return {
    g.wheel_radius * (w.left - w.right) / 2.0,
    g.wheel_radius * (-w.left - w.right) / (2.0 * g.base_radius)};
}

// Encoder count of a wheel turned by `angle` [rad] from its zero position.
inline int64_t angleToTicks(double angle, int ticks_per_rev)
{
  return static_cast<int64_t>(std::floor(angle * ticks_per_rev / kTwoPi));
}

inline double ticksToAngle(int64_t ticks, int ticks_per_rev)
{
  return static_cast<double>(ticks) * kTwoPi / ticks_per_rev;
}

struct EncoderTicks
{
  int64_t left{0};
  int64_t right{0};
};

// Gazebo wheel joint angles increase on both wheels when driving forward.
// The firmware sees the right wheel mirrored, so its angle is negated.
inline EncoderTicks encoderTicksFromJoints(
  double left_joint_angle, double right_joint_angle, int ticks_per_rev)
{
  return {
    angleToTicks(left_joint_angle, ticks_per_rev),
    angleToTicks(-right_joint_angle, ticks_per_rev)};
}

// Wheel speeds measured from encoder tick deltas over `dt` seconds.
inline WheelSpeeds wheelSpeedsFromTicks(
  const EncoderTicks & delta, double dt, int ticks_per_rev)
{
  if (dt <= 0.0) {
    return {};
  }
  return {
    ticksToAngle(delta.left, ticks_per_rev) / dt,
    ticksToAngle(delta.right, ticks_per_rev) / dt};
}

// One step of an exactly discretised first-order lag with time constant tau.
inline double firstOrderLag(double state, double target, double dt, double tau)
{
  if (tau <= 0.0) {
    return target;
  }
  return state + (1.0 - std::exp(-dt / tau)) * (target - state);
}

// Firmware dead reckoning (mbot_calculate_odometry): forward Euler, theta in (-pi, pi].
struct Odometry2D
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};

  void integrate(const BodyTwist & twist, double dt)
  {
    x += twist.vx * dt * std::cos(theta);
    y += twist.vx * dt * std::sin(theta);
    theta = wrapAngle(theta + twist.wz * dt);
  }

  void reset() {*this = Odometry2D{};}
};

// Decimates a fixed-rate loop into a lower output rate without drift.
class RateDivider
{
public:
  RateDivider() = default;
  RateDivider(double rate_hz, double loop_hz)
  : ratio_(loop_hz > 0.0 ? std::clamp(rate_hz / loop_hz, 0.0, 1.0) : 0.0) {}

  // Call once per loop tick. Returns true when the output is due.
  bool tick()
  {
    phase_ += ratio_;
    if (phase_ >= 1.0 - 1e-9) {
      phase_ -= 1.0;
      return true;
    }
    return false;
  }

private:
  double ratio_{0.0};
  double phase_{0.0};
};

}  // namespace mbot_sim_emulators

#endif  // MBOT_SIM_EMULATORS__KINEMATICS_HPP_
