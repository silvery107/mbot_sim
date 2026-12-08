// Time-indexed ring buffer of planar poses with linear interpolation (ROS-free).
#ifndef MBOT_SIM_EMULATORS__POSE_BUFFER_HPP_
#define MBOT_SIM_EMULATORS__POSE_BUFFER_HPP_

#include <algorithm>
#include <cstdint>
#include <deque>
#include <iterator>
#include <optional>

#include "mbot_sim_emulators/geometry.hpp"

namespace mbot_sim_emulators
{

class PoseBuffer
{
public:
  // Keeps samples no older than `window_ns` relative to the newest one.
  explicit PoseBuffer(int64_t window_ns)
  : window_ns_(window_ns) {}

  // Appends a sample. Samples older than the newest one are rejected and a
  // sample with the newest stamp replaces it.
  bool add(int64_t stamp_ns, const Pose2D & pose)
  {
    if (!samples_.empty()) {
      if (stamp_ns < samples_.back().stamp_ns) {
        return false;
      }
      if (stamp_ns == samples_.back().stamp_ns) {
        samples_.back().pose = pose;
        return true;
      }
    }
    samples_.push_back({stamp_ns, pose});
    while (samples_.size() > 2 && samples_.front().stamp_ns < stamp_ns - window_ns_) {
      samples_.pop_front();
    }
    return true;
  }

  // Pose at `stamp_ns`, or nothing when the stamp is outside the buffered span.
  std::optional<Pose2D> at(int64_t stamp_ns) const
  {
    if (!covers(stamp_ns, stamp_ns)) {
      return std::nullopt;
    }
    const auto upper = std::lower_bound(
      samples_.begin(), samples_.end(), stamp_ns,
      [](const Sample & s, int64_t t) {return s.stamp_ns < t;});
    if (upper->stamp_ns == stamp_ns) {
      return upper->pose;
    }
    const auto lower = std::prev(upper);
    const double s = static_cast<double>(stamp_ns - lower->stamp_ns) /
      static_cast<double>(upper->stamp_ns - lower->stamp_ns);
    return interpolate(lower->pose, upper->pose, s);
  }

  bool covers(int64_t from_ns, int64_t to_ns) const
  {
    return !samples_.empty() && samples_.front().stamp_ns <= from_ns &&
           to_ns <= samples_.back().stamp_ns;
  }

  bool empty() const {return samples_.empty();}
  std::size_t size() const {return samples_.size();}
  int64_t oldestStamp() const {return samples_.front().stamp_ns;}
  int64_t newestStamp() const {return samples_.back().stamp_ns;}
  void clear() {samples_.clear();}

private:
  struct Sample
  {
    int64_t stamp_ns;
    Pose2D pose;
  };

  int64_t window_ns_;
  std::deque<Sample> samples_;
};

}  // namespace mbot_sim_emulators

#endif  // MBOT_SIM_EMULATORS__POSE_BUFFER_HPP_
