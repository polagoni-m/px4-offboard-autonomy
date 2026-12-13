#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "px4_offboard_control/geofence.hpp"
#include "px4_offboard_control/trajectory.hpp"

using px4_offboard_control::CylinderObstacle;
using px4_offboard_control::Geofence;
using px4_offboard_control::PolynomialTrajectory;
using px4_offboard_control::TrajectoryLimits;
using px4_offboard_control::validateTrajectory;

namespace
{
Geofence fence()
{
  Geofence g;
  g.min = Eigen::Vector3d(-10, -10, -1);
  g.max = Eigen::Vector3d(10, 10, 8);
  g.margin = 0.5;
  g.lookahead_s = 1.0;
  return g;
}
}  // namespace

TEST(Geofence, ContainsWithAndWithoutShrink)
{
  const auto g = fence();
  EXPECT_TRUE(g.contains({0, 0, 3}));
  EXPECT_TRUE(g.contains({9.8, 0, 3}));
  EXPECT_FALSE(g.contains({9.8, 0, 3}, 0.5));
  EXPECT_FALSE(g.contains({0, 0, 8.1}));
  EXPECT_FALSE(g.contains({0, -10.1, 3}));
}

TEST(Geofence, NonFinitePositionIsOutside)
{
  const auto g = fence();
  EXPECT_FALSE(g.contains({std::nan(""), 0, 0}));
  EXPECT_TRUE(g.breached({std::nan(""), 0, 0}, {0, 0, 0}));
}

TEST(Geofence, LookaheadCatchesImminentBreach)
{
  const auto g = fence();
  // 9 m east, flying east at 2 m/s: inside now, outside in 1 s.
  EXPECT_FALSE(g.breached({9, 0, 3}, {0, 0, 0}));
  EXPECT_TRUE(g.breached({9, 0, 3}, {2, 0, 0}));
  // Flying away from the boundary is fine.
  EXPECT_FALSE(g.breached({9, 0, 3}, {-2, 0, 0}));
  // Unknown velocity: judged on position only.
  EXPECT_FALSE(g.breached({9, 0, 3}, {std::nan(""), 0, 0}));
}

TEST(Geofence, CylinderClearance)
{
  CylinderObstacle c{"pillar", {2.0, 0.0}, 0.5, 4.0};
  EXPECT_NEAR(c.clearance({0, 0, 1}), 1.5, 1e-12);
  EXPECT_LT(c.clearance({2.1, 0, 1}), 0.0);
  EXPECT_EQ(c.clearance({2.0, 0, 5}), std::numeric_limits<double>::infinity());
}

TEST(Geofence, ValidateRejectsPathThroughObstacle)
{
  const auto traj = PolynomialTrajectory::plan({{-5, 0, 2}, {5, 0, 2}}, TrajectoryLimits{});
  const std::vector<CylinderObstacle> obstacles{{"pillar", {0.0, 0.0}, 0.5, 4.0}};
  const auto check = validateTrajectory(traj, fence(), obstacles, 1.0);
  EXPECT_FALSE(check.ok);
  EXPECT_NE(check.reason.find("pillar"), std::string::npos);
  EXPECT_LT(check.min_obstacle_clearance, 0.0);
}

TEST(Geofence, ValidateAcceptsPathAroundObstacle)
{
  const auto traj = PolynomialTrajectory::plan(
    {{-5, 0, 2}, {0, 3, 2}, {5, 0, 2}}, TrajectoryLimits{});
  const std::vector<CylinderObstacle> obstacles{{"pillar", {0.0, 0.0}, 0.5, 4.0}};
  const auto check = validateTrajectory(traj, fence(), obstacles, 1.0);
  EXPECT_TRUE(check.ok) << check.reason;
  EXPECT_GT(check.min_obstacle_clearance, 1.0);
}

TEST(Geofence, ValidateAcceptsPathOverLowObstacle)
{
  const auto traj = PolynomialTrajectory::plan({{-5, 0, 6}, {5, 0, 6}}, TrajectoryLimits{});
  const std::vector<CylinderObstacle> obstacles{{"low_box", {0.0, 0.0}, 0.5, 2.0}};
  EXPECT_TRUE(validateTrajectory(traj, fence(), obstacles, 1.0).ok);
}

TEST(Geofence, ValidateRejectsPathLeavingFence)
{
  const auto traj = PolynomialTrajectory::plan({{0, 0, 2}, {9.8, 0, 2}}, TrajectoryLimits{});
  const auto check = validateTrajectory(traj, fence(), {}, 1.0);
  EXPECT_FALSE(check.ok);
  EXPECT_NE(check.reason.find("geofence"), std::string::npos);
}
