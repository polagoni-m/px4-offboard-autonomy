#include <gtest/gtest.h>

#include "px4_offboard_control/mission_state_machine.hpp"

using px4_offboard_control::MissionState;
using px4_offboard_control::MissionStateMachine;
using px4_offboard_control::SetpointSource;
using px4_offboard_control::StateMachineConfig;
using px4_offboard_control::StateMachineInputs;
using px4_offboard_control::StateMachineOutput;

namespace
{

/// Small harness that advances time and keeps a mutable vehicle snapshot.
class SmHarness
{
public:
  explicit SmHarness(const StateMachineConfig & cfg = StateMachineConfig{})
  : sm(cfg)
  {
    in.vehicle.status_received = true;
    in.vehicle.preflight_checks_pass = true;
    in.vehicle.position_valid = true;
    in.vehicle.position_age_s = 0.01;
    in.vehicle.landed = true;
    sm.start(0.0);
  }

  StateMachineOutput step(double dt = 0.02)
  {
    in.now_s += dt;
    return sm.step(in);
  }

  /// Steps until `state` is reached or `max_s` elapses; returns the outputs seen.
  bool runUntil(MissionState state, double max_s)
  {
    const double end = in.now_s + max_s;
    while (in.now_s < end) {
      last = step();
      if (sm.state() == state) {
        return true;
      }
    }
    return false;
  }

  /// Drives the nominal path up to MISSION.
  void toMission()
  {
    ASSERT_TRUE(runUntil(MissionState::kOffboardRequest, 1.0));
    in.vehicle.offboard = true;
    ASSERT_TRUE(runUntil(MissionState::kArming, 2.0));
    in.vehicle.armed = true;
    ASSERT_TRUE(runUntil(MissionState::kTakeoff, 1.0));
    sm.setPhaseDuration(5.0);
    in.vehicle.landed = false;
    in.trajectory_finished = true;
    in.tracking_error_m = 0.1;
    ASSERT_TRUE(runUntil(MissionState::kMission, 1.0));
    sm.setPhaseDuration(30.0);
    in.trajectory_finished = false;
  }

  MissionStateMachine sm;
  StateMachineInputs in;
  StateMachineOutput last;
};

}  // namespace

TEST(StateMachine, NominalMissionReachesComplete)
{
  SmHarness h;
  EXPECT_EQ(h.sm.state(), MissionState::kPreflight);

  auto out = h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kOffboardRequest);
  EXPECT_EQ(out.source, SetpointSource::kHold);

  // No OFFBOARD request until setpoints have been primed for 1 s.
  bool requested_early = false;
  for (int i = 0; i < 40; ++i) {
    requested_early |= h.step().request_offboard;
  }
  EXPECT_FALSE(requested_early);
  bool requested = false;
  for (int i = 0; i < 20; ++i) {
    requested |= h.step().request_offboard;
  }
  EXPECT_TRUE(requested);

  h.in.vehicle.offboard = true;
  out = h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kArming);
  EXPECT_TRUE(out.request_arm);

  h.in.vehicle.armed = true;
  out = h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kTakeoff);
  EXPECT_TRUE(out.plan_takeoff);
  EXPECT_EQ(out.source, SetpointSource::kTakeoff);
  h.sm.setPhaseDuration(5.0);
  h.in.vehicle.landed = false;

  // Trajectory finished but still far from the reference: stay in TAKEOFF.
  h.in.trajectory_finished = true;
  h.in.tracking_error_m = 2.0;
  h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kTakeoff);
  h.in.tracking_error_m = 0.2;
  out = h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kMission);
  EXPECT_TRUE(out.plan_mission);
  EXPECT_EQ(out.source, SetpointSource::kMission);
  h.sm.setPhaseDuration(20.0);

  h.in.trajectory_finished = false;
  h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kMission);
  h.in.trajectory_finished = true;
  out = h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kLanding);
  EXPECT_TRUE(out.request_land);

  // PX4 switches to AUTO_LAND, touches down and auto-disarms.
  h.in.vehicle.offboard = false;
  out = h.step();
  EXPECT_EQ(out.source, SetpointSource::kNone);
  h.in.vehicle.landed = true;
  h.in.vehicle.armed = false;
  h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kComplete);
  EXPECT_TRUE(MissionStateMachine::isTerminal(h.sm.state()));
}

TEST(StateMachine, PreflightTimeoutAborts)
{
  StateMachineConfig cfg;
  cfg.preflight_timeout_s = 2.0;
  SmHarness h(cfg);
  h.in.vehicle.preflight_checks_pass = false;
  EXPECT_TRUE(h.runUntil(MissionState::kAborted, 3.0));
  EXPECT_EQ(h.sm.lastReason(), "preflight timeout");
}

TEST(StateMachine, WaitsForValidPositionBeforeRequestingOffboard)
{
  SmHarness h;
  h.in.vehicle.position_valid = false;
  const auto out = h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kPreflight);
  EXPECT_EQ(out.source, SetpointSource::kNone);
  h.in.vehicle.position_valid = true;
  h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kOffboardRequest);
}

TEST(StateMachine, OffboardRequestIsRetriedThenTimesOut)
{
  StateMachineConfig cfg;
  cfg.offboard_timeout_s = 4.0;
  SmHarness h(cfg);
  int requests = 0;
  while (h.sm.state() != MissionState::kAborted && h.in.now_s < 6.0) {
    requests += h.step().request_offboard ? 1 : 0;
  }
  EXPECT_EQ(h.sm.state(), MissionState::kAborted);
  // Priming 1 s, then one request per second until the 4 s timeout.
  EXPECT_GE(requests, 3);
  EXPECT_LE(requests, 4);
}

TEST(StateMachine, ArmingTimeoutAborts)
{
  StateMachineConfig cfg;
  cfg.arming_timeout_s = 2.0;
  SmHarness h(cfg);
  ASSERT_TRUE(h.runUntil(MissionState::kOffboardRequest, 1.0));
  h.in.vehicle.offboard = true;
  ASSERT_TRUE(h.runUntil(MissionState::kArming, 2.0));
  EXPECT_TRUE(h.runUntil(MissionState::kAborted, 3.0));
  EXPECT_EQ(h.sm.lastReason(), "arming timeout");
}

TEST(StateMachine, PositionLossInFlightTriggersFailsafeLand)
{
  SmHarness h;
  h.toMission();
  h.in.vehicle.position_valid = false;
  const auto out = h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kFailsafeLand);
  EXPECT_TRUE(out.request_land);
  EXPECT_EQ(out.source, SetpointSource::kNone);
  EXPECT_EQ(h.sm.lastReason(), "position estimate lost");
}

TEST(StateMachine, StalePositionCountsAsLost)
{
  SmHarness h;
  h.toMission();
  h.in.vehicle.position_age_s = 0.8;  // default timeout 0.5 s
  h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kFailsafeLand);
}

TEST(StateMachine, GeofenceBreachTriggersFailsafeLand)
{
  SmHarness h;
  h.toMission();
  h.in.geofence_breach = true;
  const auto out = h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kFailsafeLand);
  EXPECT_TRUE(out.request_land);
  EXPECT_EQ(h.sm.lastReason(), "geofence breach");
}

TEST(StateMachine, Px4LeavingOffboardHandsOverControl)
{
  // Models PX4's own offboard-loss failsafe (data-link loss): the node must
  // stop streaming and must not try to re-take control.
  SmHarness h;
  h.toMission();
  h.in.vehicle.offboard = false;
  auto out = h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kPx4Failsafe);
  EXPECT_EQ(out.source, SetpointSource::kNone);
  for (int i = 0; i < 100; ++i) {
    out = h.step();
    EXPECT_FALSE(out.request_offboard);
    EXPECT_FALSE(out.request_arm);
  }
  h.in.vehicle.landed = true;
  h.in.vehicle.armed = false;
  h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kAborted);
}

TEST(StateMachine, UnexpectedDisarmAborts)
{
  SmHarness h;
  h.toMission();
  h.in.vehicle.armed = false;
  h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kAborted);
}

TEST(StateMachine, MissionTimeoutLands)
{
  SmHarness h;
  h.toMission();  // phase duration 30 s + 20 s margin
  EXPECT_TRUE(h.runUntil(MissionState::kFailsafeLand, 60.0));
  EXPECT_EQ(h.sm.lastReason(), "mission timeout");
}

TEST(StateMachine, FailsafeLandEndsAborted)
{
  SmHarness h;
  h.toMission();
  h.in.geofence_breach = true;
  h.step();
  ASSERT_EQ(h.sm.state(), MissionState::kFailsafeLand);
  h.in.vehicle.offboard = false;  // PX4 in AUTO_LAND
  h.in.vehicle.landed = true;
  h.in.vehicle.armed = false;
  h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kAborted);
  EXPECT_NE(h.sm.lastReason().find("geofence breach"), std::string::npos);
}

TEST(StateMachine, LandedButArmedRequestsDisarmAfterWait)
{
  SmHarness h;
  h.toMission();
  h.in.trajectory_finished = true;
  ASSERT_TRUE(h.runUntil(MissionState::kLanding, 1.0));
  h.in.vehicle.offboard = false;
  h.in.vehicle.landed = true;
  bool disarm_early = false;
  for (int i = 0; i < 100; ++i) {  // 2 s < disarm_wait_s
    disarm_early |= h.step().request_disarm;
  }
  EXPECT_FALSE(disarm_early);
  bool disarm = false;
  for (int i = 0; i < 100; ++i) {
    disarm |= h.step().request_disarm;
  }
  EXPECT_TRUE(disarm);
}

TEST(StateMachine, LandCommandRetriedWhilePx4StillInOffboard)
{
  SmHarness h;
  h.toMission();
  h.in.trajectory_finished = true;
  ASSERT_TRUE(h.runUntil(MissionState::kLanding, 1.0));
  int lands = 0;
  for (int i = 0; i < 150; ++i) {  // 3 s, PX4 ignores the command
    const auto out = h.step();
    lands += out.request_land ? 1 : 0;
    EXPECT_EQ(out.source, SetpointSource::kHold);  // keep the stream alive meanwhile
  }
  EXPECT_GE(lands, 2);
}

TEST(StateMachine, ExternalAbortOnGroundAndInAir)
{
  SmHarness ground;
  ground.sm.abort(ground.in.now_s, "planning failed", false);
  EXPECT_EQ(ground.sm.state(), MissionState::kAborted);

  SmHarness air;
  air.toMission();
  air.sm.abort(air.in.now_s, "planning failed", true);
  EXPECT_EQ(air.sm.state(), MissionState::kFailsafeLand);
}

TEST(StateMachine, HoverOnlyGoesFromTakeoffToLanding)
{
  StateMachineConfig cfg;
  cfg.fly_mission = false;
  SmHarness h(cfg);
  ASSERT_TRUE(h.runUntil(MissionState::kOffboardRequest, 1.0));
  h.in.vehicle.offboard = true;
  ASSERT_TRUE(h.runUntil(MissionState::kArming, 2.0));
  h.in.vehicle.armed = true;
  ASSERT_TRUE(h.runUntil(MissionState::kTakeoff, 1.0));
  h.in.vehicle.landed = false;
  h.in.trajectory_finished = true;
  h.in.tracking_error_m = 0.1;
  const auto out = h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kLanding);
  EXPECT_TRUE(out.request_land);
  EXPECT_FALSE(out.plan_mission);
}

TEST(StateMachine, StateNamesAreUnique)
{
  EXPECT_STREQ(px4_offboard_control::toString(MissionState::kMission), "MISSION");
  EXPECT_STREQ(px4_offboard_control::toString(MissionState::kFailsafeLand), "FAILSAFE_LAND");
  EXPECT_STREQ(px4_offboard_control::toString(MissionState::kPx4Failsafe), "PX4_FAILSAFE");
}

TEST(StateMachine, WaitsForPreflightChecksBeforeRequestingOffboard)
{
  SmHarness h;
  h.in.vehicle.preflight_checks_pass = false;
  for (int i = 0; i < 100; ++i) {
    const auto out = h.step();
    EXPECT_FALSE(out.request_offboard);
    EXPECT_FALSE(out.request_arm);
  }
  EXPECT_EQ(h.sm.state(), MissionState::kPreflight);
  h.in.vehicle.preflight_checks_pass = true;
  h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kOffboardRequest);
}

TEST(StateMachine, ArmIsNeverRequestedBeforePx4ConfirmsOffboard)
{
  SmHarness h;
  // PX4 never switches to OFFBOARD: the node must not arm, and gives up.
  bool armed_requested = false;
  while (h.sm.state() != MissionState::kAborted && h.in.now_s < 20.0) {
    armed_requested |= h.step().request_arm;
  }
  EXPECT_FALSE(armed_requested);
  EXPECT_EQ(h.sm.state(), MissionState::kAborted);
}

TEST(StateMachine, LeavingOffboardWhileArmingAborts)
{
  SmHarness h;
  ASSERT_TRUE(h.runUntil(MissionState::kOffboardRequest, 1.0));
  h.in.vehicle.offboard = true;
  ASSERT_TRUE(h.runUntil(MissionState::kArming, 2.0));
  h.in.vehicle.offboard = false;
  const auto out = h.step();
  EXPECT_EQ(h.sm.state(), MissionState::kAborted);
  EXPECT_FALSE(out.request_arm);
}
