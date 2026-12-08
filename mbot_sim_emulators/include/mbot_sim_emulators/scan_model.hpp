// LaserScan timing and per-beam measurement rules (ROS-free).
#ifndef MBOT_SIM_EMULATORS__SCAN_MODEL_HPP_
#define MBOT_SIM_EMULATORS__SCAN_MODEL_HPP_

#include <cmath>
#include <limits>
#include <optional>
#include <random>
#include <string>

#include "mbot_sim_emulators/geometry.hpp"
#include "mbot_sim_emulators/raycast.hpp"

namespace mbot_sim_emulators
{

// Which end of the ranges array is measured first.
// kReverse: index N-1 first and index 0 last (sllidar with angle_compensate).
// kForward: index 0 first.
enum class BeamTimeOrder { kReverse, kForward };

inline std::optional<BeamTimeOrder> parseBeamTimeOrder(const std::string & text)
{
  if (text == "reverse") {
    return BeamTimeOrder::kReverse;
  }
  if (text == "forward") {
    return BeamTimeOrder::kForward;
  }
  return std::nullopt;
}

// Measurement time of beam i relative to the scan start [s].
inline double beamTimeOffset(int i, int num_beams, double scan_time, BeamTimeOrder order)
{
  if (num_beams < 2) {
    return 0.0;
  }
  const int k = order == BeamTimeOrder::kReverse ? num_beams - 1 - i : i;
  return k * scan_time / (num_beams - 1);
}

// Angle of beam i in the lidar frame for a full turn [-pi, pi] whose first and
// last beams point the same way.
inline double beamAngle(int i, int num_beams)
{
  return num_beams < 2 ? -kPi : -kPi + i * kTwoPi / (num_beams - 1);
}

// Turns a ray-cast result into a reported range: +inf for no return, dropout,
// grazing incidence, or a noisy range outside [min_valid_range, max_valid_range].
struct RangeModel
{
  double min_valid_range{0.15};
  double max_valid_range{6.0};
  double noise_std{0.004};       // constant part of the noise std [m]
  double noise_rel{0.002};       // range-proportional part of the noise std
  double dropout_prob{0.01};
  double grazing_dropout_deg{80.0};

  template<class Rng>
  double measure(const std::optional<RayHit> & hit, Rng & rng) const
  {
    constexpr double kInf = std::numeric_limits<double>::infinity();
    if (!hit) {
      return kInf;
    }
    if (dropout_prob > 0.0 &&
      std::uniform_real_distribution<double>(0.0, 1.0)(rng) < dropout_prob)
    {
      return kInf;
    }
    if (hit->cos_incidence < std::cos(grazing_dropout_deg * kPi / 180.0)) {
      return kInf;
    }
    double range = hit->distance;
    const double sigma = noise_std + noise_rel * range;
    if (sigma > 0.0) {
      range += std::normal_distribution<double>(0.0, sigma)(rng);
    }
    if (range < min_valid_range || range > max_valid_range) {
      return kInf;
    }
    return range;
  }
};

}  // namespace mbot_sim_emulators

#endif  // MBOT_SIM_EMULATORS__SCAN_MODEL_HPP_
