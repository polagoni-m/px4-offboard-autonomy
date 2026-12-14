// Test inputs used by the V&V scenarios: reference steps and fault injection.
//
// None of this is used in a nominal run (all parameters default to "off").
//   ReferenceSteps  piecewise-constant position offsets added to the hover
//                   reference, for step-response tests. The offset is not
//                   previewed: the MPC sees the step only once it is active.
//   DropoutSchedule periodic gaps in the setpoint stream (shorter than PX4's
//                   offboard-loss timeout), for setpoint-dropout detection.
//   DelayLine       fixed transport delay on the published setpoints, for
//                   lag detection.
#pragma once

#include <cmath>
#include <cstddef>
#include <deque>
#include <stdexcept>
#include <vector>

#include <Eigen/Core>

namespace px4_offboard_control
{

class ReferenceSteps
{
public:
  ReferenceSteps() = default;

  /// `times_s` strictly increasing and >= 0; `offsets` flat x,y,z triples, one per time.
  /// Throws std::invalid_argument on malformed input.
  static ReferenceSteps fromFlat(
    const std::vector<double> & times_s, const std::vector<double> & offsets)
  {
    if (offsets.size() != 3 * times_s.size()) {
      throw std::invalid_argument(
          "step.offsets must hold one x,y,z triple per entry of step.times_s");
    }
    ReferenceSteps s;
    for (std::size_t i = 0; i < times_s.size(); ++i) {
      if (!std::isfinite(times_s[i]) || times_s[i] < 0.0 ||
        (i > 0 && times_s[i] <= times_s[i - 1]))
      {
        throw std::invalid_argument("step.times_s must be finite, >= 0 and strictly increasing");
      }
      const Eigen::Vector3d o(offsets[3 * i], offsets[3 * i + 1], offsets[3 * i + 2]);
      if (!o.allFinite()) {
        throw std::invalid_argument("step.offsets must be finite");
      }
      s.times_.push_back(times_s[i]);
      s.offsets_.push_back(o);
    }
    return s;
  }

  bool empty() const {return times_.empty();}
  std::size_t size() const {return times_.size();}
  double lastTime() const {return times_.empty() ? 0.0 : times_.back();}

  /// Index of the last step whose time is <= t, or -1 before the first step.
  int indexAt(double t) const
  {
    int idx = -1;
    for (std::size_t i = 0; i < times_.size(); ++i) {
      if (t >= times_[i]) {
        idx = static_cast<int>(i);
      }
    }
    return idx;
  }

  /// Total offset active at time t (zero before the first step).
  Eigen::Vector3d offsetAt(double t) const
  {
    const int idx = indexAt(t);
    return idx < 0 ? Eigen::Vector3d::Zero() : offsets_[static_cast<std::size_t>(idx)];
  }

private:
  std::vector<double> times_;
  std::vector<Eigen::Vector3d> offsets_;
};

/// Drops the stream for the last `duration_s` of every `period_s` window, t >= 0.
struct DropoutSchedule
{
  double period_s{-1.0};
  double duration_s{0.0};

  bool enabled() const {return period_s > 0.0 && duration_s > 0.0 && duration_s < period_s;}

  bool active(double t) const
  {
    if (!enabled() || !(t >= 0.0)) {
      return false;
    }
    return std::fmod(t, period_s) >= period_s - duration_s;
  }
};

/// Delays a stream by `delay` samples. Until the line is full, the oldest
/// sample is repeated, so the output never has gaps.
template<typename T>
class DelayLine
{
public:
  explicit DelayLine(std::size_t delay = 0)
  : delay_(delay) {}

  std::size_t delay() const {return delay_;}

  T push(const T & sample)
  {
    buffer_.push_back(sample);
    while (buffer_.size() > delay_ + 1) {
      buffer_.pop_front();
    }
    return buffer_.front();
  }

  void clear() {buffer_.clear();}
  std::size_t size() const {return buffer_.size();}

private:
  std::size_t delay_;
  std::deque<T> buffer_;
};

}  // namespace px4_offboard_control
