#include "px4_offboard_control/geofence.hpp"

#include <cmath>
#include <limits>
#include <sstream>

#include "px4_offboard_control/trajectory.hpp"

namespace px4_offboard_control
{

bool Geofence::contains(const Eigen::Vector3d & p, double shrink) const
{
  if (!p.allFinite()) {
    return false;
  }
  for (int i = 0; i < 3; ++i) {
    if (p(i) < min(i) + shrink || p(i) > max(i) - shrink) {
      return false;
    }
  }
  return true;
}

bool Geofence::breached(const Eigen::Vector3d & p, const Eigen::Vector3d & v) const
{
  if (!contains(p)) {
    return true;
  }
  if (!v.allFinite()) {
    return false;  // no usable velocity: judge on position alone
  }
  return !contains(p + v * lookahead_s);
}

double CylinderObstacle::clearance(const Eigen::Vector3d & p) const
{
  if (p.z() > height) {
    return std::numeric_limits<double>::infinity();
  }
  return (p.head<2>() - center).norm() - radius;
}

PlanCheck validateTrajectory(
  const PolynomialTrajectory & trajectory, const Geofence & fence,
  const std::vector<CylinderObstacle> & obstacles, double obstacle_clearance, double dt)
{
  PlanCheck check;
  check.min_obstacle_clearance = std::numeric_limits<double>::infinity();
  if (trajectory.empty()) {
    check.ok = false;
    check.reason = "empty trajectory";
    return check;
  }
  const double t_end = trajectory.duration();
  for (double t = 0.0; ; t += dt) {
    const double tc = std::min(t, t_end);
    const Eigen::Vector3d p = trajectory.derivative(tc, 0);
    if (check.ok && !fence.contains(p, fence.margin)) {
      std::ostringstream os;
      os << "trajectory leaves geofence (minus margin) at t=" << tc << " s, p=["
         << p.transpose() << "]";
      check.ok = false;
      check.reason = os.str();
    }
    for (const auto & obs : obstacles) {
      const double c = obs.clearance(p);
      check.min_obstacle_clearance = std::min(check.min_obstacle_clearance, c);
      if (check.ok && c < obstacle_clearance) {
        std::ostringstream os;
        os << "trajectory passes within " << c << " m of obstacle '" << obs.name
           << "' at t=" << tc << " s (required " << obstacle_clearance << " m)";
        check.ok = false;
        check.reason = os.str();
      }
    }
    if (tc >= t_end) {
      break;
    }
  }
  return check;
}

}  // namespace px4_offboard_control
