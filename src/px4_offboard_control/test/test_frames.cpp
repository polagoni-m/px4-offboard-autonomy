#include <gtest/gtest.h>

#include <cmath>

#include "px4_offboard_control/frames.hpp"

using px4_offboard_control::enuToNed;
using px4_offboard_control::nedToEnu;
using px4_offboard_control::wrapAngle;
using px4_offboard_control::yawEnuToNed;
using px4_offboard_control::yawNedToEnu;

TEST(Frames, EnuToNedAxes)
{
  // 1 m East, 2 m North, 3 m Up  ->  2 m North, 1 m East, -3 m Down.
  const Eigen::Vector3d ned = enuToNed({1.0, 2.0, 3.0});
  EXPECT_DOUBLE_EQ(ned.x(), 2.0);
  EXPECT_DOUBLE_EQ(ned.y(), 1.0);
  EXPECT_DOUBLE_EQ(ned.z(), -3.0);
}

TEST(Frames, RoundTrip)
{
  const Eigen::Vector3d v(-4.5, 0.25, 7.0);
  EXPECT_TRUE(nedToEnu(enuToNed(v)).isApprox(v));
  EXPECT_TRUE(enuToNed(nedToEnu(v)).isApprox(v));
}

TEST(Frames, YawConversion)
{
  // Facing East: ENU yaw 0, NED heading +90 deg.
  EXPECT_NEAR(yawEnuToNed(0.0), M_PI_2, 1e-12);
  // Facing North: ENU yaw +90 deg, NED heading 0.
  EXPECT_NEAR(yawEnuToNed(M_PI_2), 0.0, 1e-12);
  // Facing West: ENU yaw 180 deg, NED heading -90 deg.
  EXPECT_NEAR(yawEnuToNed(M_PI), -M_PI_2, 1e-12);
  for (double a = -3.0; a < 3.0; a += 0.37) {
    EXPECT_NEAR(wrapAngle(yawNedToEnu(yawEnuToNed(a)) - a), 0.0, 1e-12);
  }
}

TEST(Frames, WrapAngle)
{
  EXPECT_NEAR(wrapAngle(3 * M_PI), M_PI, 1e-12);
  EXPECT_NEAR(wrapAngle(-M_PI_2 - 2 * M_PI), -M_PI_2, 1e-12);
  EXPECT_NEAR(wrapAngle(0.1), 0.1, 1e-12);
}
