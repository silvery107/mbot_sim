// Planar pose helpers shared by the emulators (ROS-free).
#ifndef MBOT_SIM_EMULATORS__GEOMETRY_HPP_
#define MBOT_SIM_EMULATORS__GEOMETRY_HPP_

#include <cmath>

namespace mbot_sim_emulators
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

// Wraps an angle into (-pi, pi], the same interval as the firmware.
inline double wrapAngle(double angle)
{
  double a = std::fmod(angle + kPi, kTwoPi);
  if (a <= 0.0) {
    a += kTwoPi;
  }
  return a - kPi;
}

// Yaw (rotation about z) of a unit quaternion.
inline double yawFromQuaternion(double w, double x, double y, double z)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

// Pose `b` expressed in the frame of `a`, mapped into the parent frame of `a`.
inline Pose2D compose(const Pose2D & a, const Pose2D & b)
{
  const double c = std::cos(a.yaw);
  const double s = std::sin(a.yaw);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrapAngle(a.yaw + b.yaw)};
}

// Linear interpolation, s in [0, 1]. Yaw follows the shortest arc.
inline Pose2D interpolate(const Pose2D & a, const Pose2D & b, double s)
{
  return {
    a.x + s * (b.x - a.x),
    a.y + s * (b.y - a.y),
    wrapAngle(a.yaw + s * wrapAngle(b.yaw - a.yaw))};
}

}  // namespace mbot_sim_emulators

#endif  // MBOT_SIM_EMULATORS__GEOMETRY_HPP_
