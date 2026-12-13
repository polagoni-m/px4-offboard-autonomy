// Geofence and static-obstacle checks (ENU frame).
//
// The fence is an axis-aligned box [min, max] in the local ENU frame. Two uses:
//   1. Mission validation at configure time: the planned trajectory is sampled
//      and must stay inside the fence shrunk by `margin` and outside every
//      obstacle inflated by `obstacle_clearance`.
//   2. Runtime monitoring in the control loop: the current position, and a
//      constant-velocity prediction `lookahead_s` ahead, must be inside the
//      fence. A breach triggers the state machine's failsafe.
#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>

namespace px4_offboard_control
{

class PolynomialTrajectory;

struct Geofence
{
  Eigen::Vector3d min{-50.0, -50.0, -1.0};
  Eigen::Vector3d max{50.0, 50.0, 20.0};
  double margin{0.5};        ///< shrink applied when validating plans [m]
  double lookahead_s{1.0};   ///< constant-velocity look-ahead for runtime checks [s]

  /// True if p is inside the fence shrunk by `shrink` on every side.
  bool contains(const Eigen::Vector3d & p, double shrink = 0.0) const;

  /// Runtime check: current position and p + v * lookahead_s inside the fence.
  bool breached(const Eigen::Vector3d & p, const Eigen::Vector3d & v) const;
};

/// Vertical cylinder obstacle from z = 0 up to `height`.
struct CylinderObstacle
{
  std::string name;
  Eigen::Vector2d center{0.0, 0.0};
  double radius{0.5};
  double height{5.0};

  /// Horizontal clearance from p to the cylinder surface (negative inside),
  /// or +inf if p is above the cylinder.
  double clearance(const Eigen::Vector3d & p) const;
};

struct PlanCheck
{
  bool ok{true};
  std::string reason;
  double min_obstacle_clearance{0.0};  ///< over the sampled trajectory [m]
};

/// Samples the trajectory every `dt` seconds and checks fence and obstacles.
PlanCheck validateTrajectory(
  const PolynomialTrajectory & trajectory, const Geofence & fence,
  const std::vector<CylinderObstacle> & obstacles, double obstacle_clearance,
  double dt = 0.05);

}  // namespace px4_offboard_control
