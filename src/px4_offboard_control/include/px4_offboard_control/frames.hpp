// Frame conventions used throughout the stack.
//
// The ROS side of this project (mission YAML, obstacles, logged data, plots) uses
// ENU: x = East, y = North, z = Up, which is the ROS REP-103 convention and the
// Gazebo world frame. PX4 works in NED for its local frame (x = North,
// y = East, z = Down) and in FRD for the body frame. Conversion only ever happens
// at the boundary to px4_msgs, so the core libraries (trajectory, MPC, geofence,
// state machine) are frame-agnostic and are fed ENU data.
//
// PX4's local NED origin is the EKF origin, which in SITL is the spawn point of
// the vehicle; Gazebo spawns the x500 at the world origin, so ENU mission
// coordinates coincide with Gazebo world coordinates (up to the small height of
// the vehicle's body origin above ground).
#pragma once

#include <array>
#include <cmath>

#include <Eigen/Core>

namespace px4_offboard_control
{

/// Swap x/y and negate z. The same operation maps ENU->NED and NED->ENU.
inline Eigen::Vector3d enuToNed(const Eigen::Vector3d & enu)
{
  return {enu.y(), enu.x(), -enu.z()};
}

inline Eigen::Vector3d nedToEnu(const Eigen::Vector3d & ned)
{
  return {ned.y(), ned.x(), -ned.z()};
}

/// Yaw conversion. ENU yaw is measured from East, counter-clockwise (about Up).
/// NED yaw (PX4 heading) is measured from North, clockwise (about Down).
/// yaw_ned = pi/2 - yaw_enu, wrapped to (-pi, pi].
inline double wrapAngle(double a)
{
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a <= 0.0) {
    a += 2.0 * M_PI;
  }
  return a - M_PI;
}

inline double yawEnuToNed(double yaw_enu) {return wrapAngle(M_PI_2 - yaw_enu);}
inline double yawNedToEnu(double yaw_ned) {return wrapAngle(M_PI_2 - yaw_ned);}

/// px4_msgs use std::array<float, 3>; helpers keep conversions in one place.
inline std::array<float, 3> toArray(const Eigen::Vector3d & v)
{
  return {static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z())};
}

inline std::array<float, 3> nanArray()
{
  return {std::nanf(""), std::nanf(""), std::nanf("")};
}

}  // namespace px4_offboard_control
