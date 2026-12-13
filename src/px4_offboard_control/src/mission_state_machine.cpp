#include "px4_offboard_control/mission_state_machine.hpp"

namespace px4_offboard_control
{

const char * toString(MissionState s)
{
  switch (s) {
    case MissionState::kIdle: return "IDLE";
    case MissionState::kPreflight: return "PREFLIGHT";
    case MissionState::kOffboardRequest: return "OFFBOARD_REQUEST";
    case MissionState::kArming: return "ARMING";
    case MissionState::kTakeoff: return "TAKEOFF";
    case MissionState::kMission: return "MISSION";
    case MissionState::kLanding: return "LANDING";
    case MissionState::kComplete: return "COMPLETE";
    case MissionState::kFailsafeLand: return "FAILSAFE_LAND";
    case MissionState::kPx4Failsafe: return "PX4_FAILSAFE";
    case MissionState::kAborted: return "ABORTED";
  }
  return "UNKNOWN";
}

MissionStateMachine::MissionStateMachine(const StateMachineConfig & config)
: cfg_(config) {}

bool MissionStateMachine::isAirborneState(MissionState s)
{
  return s == MissionState::kTakeoff || s == MissionState::kMission;
}

bool MissionStateMachine::isTerminal(MissionState s)
{
  return s == MissionState::kComplete || s == MissionState::kAborted;
}

void MissionStateMachine::start(double now_s)
{
  if (state_ != MissionState::kIdle) {
    return;
  }
  StateMachineOutput dummy;
  transition(MissionState::kPreflight, now_s, "start requested", dummy);
}

void MissionStateMachine::setPhaseDuration(double duration_s)
{
  phase_deadline_ = entry_time_ + duration_s + cfg_.phase_timeout_margin_s;
}

void MissionStateMachine::abort(double now_s, const std::string & reason, bool airborne)
{
  if (isTerminal(state_)) {
    return;
  }
  StateMachineOutput dummy;
  transition(airborne ? MissionState::kFailsafeLand : MissionState::kAborted, now_s, reason, dummy);
}

void MissionStateMachine::transition(
  MissionState next, double now_s, const std::string & reason, StateMachineOutput & out)
{
  state_ = next;
  entry_time_ = now_s;
  last_command_time_ = -1e9;  // first command of the new state goes out immediately
  phase_deadline_ = 1e9;
  landed_since_ = -1.0;
  reason_ = reason;
  out.state = next;
  out.transitioned = true;
  out.reason = reason;
}

bool MissionStateMachine::retryDue(double now_s)
{
  if (now_s - last_command_time_ >= cfg_.command_retry_s) {
    last_command_time_ = now_s;
    return true;
  }
  return false;
}

StateMachineOutput MissionStateMachine::step(const StateMachineInputs & in)
{
  StateMachineOutput out;
  out.state = state_;
  out.reason = reason_;
  const double now = in.now_s;
  const auto & v = in.vehicle;
  const bool position_ok = v.position_valid && v.position_age_s <= cfg_.position_timeout_s;
  const double in_state = now - entry_time_;

  switch (state_) {
    case MissionState::kIdle:
      break;

    case MissionState::kPreflight:
      out.source = position_ok ? SetpointSource::kHold : SetpointSource::kNone;
      if (v.status_received && v.preflight_checks_pass && position_ok && !v.armed) {
        transition(MissionState::kOffboardRequest, now, "preflight checks passed", out);
        out.source = SetpointSource::kHold;
      } else if (in_state > cfg_.preflight_timeout_s) {
        transition(MissionState::kAborted, now, "preflight timeout", out);
      }
      break;

    case MissionState::kOffboardRequest:
      out.source = SetpointSource::kHold;
      if (!position_ok) {
        transition(MissionState::kAborted, now, "position estimate lost on ground", out);
        out.source = SetpointSource::kNone;
      } else if (v.offboard) {
        transition(MissionState::kArming, now, "PX4 in OFFBOARD", out);
        out.request_arm = retryDue(now);
      } else if (in_state > cfg_.offboard_timeout_s) {
        transition(MissionState::kAborted, now, "timeout waiting for OFFBOARD", out);
        out.source = SetpointSource::kNone;
      } else if (in_state >= cfg_.setpoint_priming_s && retryDue(now)) {
        // PX4 rejects OFFBOARD unless setpoints are already streaming.
        out.request_offboard = true;
      }
      break;

    case MissionState::kArming:
      out.source = SetpointSource::kHold;
      if (v.armed) {
        transition(MissionState::kTakeoff, now, "armed", out);
        out.source = SetpointSource::kTakeoff;
        out.plan_takeoff = true;
      } else if (!v.offboard) {
        transition(MissionState::kAborted, now, "left OFFBOARD before arming", out);
        out.source = SetpointSource::kNone;
      } else if (in_state > cfg_.arming_timeout_s) {
        transition(MissionState::kAborted, now, "arming timeout", out);
        out.source = SetpointSource::kNone;
      } else if (retryDue(now)) {
        out.request_arm = true;
      }
      break;

    case MissionState::kTakeoff:
    case MissionState::kMission: {
        const bool takeoff = state_ == MissionState::kTakeoff;
        out.source = takeoff ? SetpointSource::kTakeoff : SetpointSource::kMission;
        // Failsafes first, in order of severity.
        if (!v.armed) {
          transition(MissionState::kAborted, now, "vehicle disarmed in flight", out);
          out.source = SetpointSource::kNone;
        } else if (!v.offboard) {
          transition(MissionState::kPx4Failsafe, now, "PX4 left OFFBOARD (failsafe or override)",
            out);
          out.source = SetpointSource::kNone;
        } else if (!position_ok) {
          transition(MissionState::kFailsafeLand, now, "position estimate lost", out);
          out.source = SetpointSource::kNone;
          out.request_land = retryDue(now);
        } else if (in.geofence_breach) {
          transition(MissionState::kFailsafeLand, now, "geofence breach", out);
          out.source = SetpointSource::kHold;
          out.request_land = retryDue(now);
        } else if (in.trajectory_finished && in.tracking_error_m <= cfg_.arrival_tolerance_m) {
          if (takeoff && !cfg_.fly_mission) {
            transition(MissionState::kLanding, now, "hover complete (no mission)", out);
            out.source = SetpointSource::kHold;
            out.request_land = retryDue(now);
          } else if (takeoff) {
            transition(MissionState::kMission, now, "takeoff altitude reached", out);
            out.source = SetpointSource::kMission;
            out.plan_mission = true;
          } else {
            transition(MissionState::kLanding, now, "mission complete", out);
            out.source = SetpointSource::kHold;
            out.request_land = retryDue(now);
          }
        } else if (now > phase_deadline_) {
          transition(MissionState::kFailsafeLand, now,
            takeoff ? "takeoff timeout" : "mission timeout", out);
          out.source = SetpointSource::kHold;
          out.request_land = retryDue(now);
        }
        break;
      }

    case MissionState::kLanding:
    case MissionState::kFailsafeLand: {
        const bool nominal = state_ == MissionState::kLanding;
        // Keep the offboard stream alive (holding) until PX4 has switched to
        // AUTO_LAND, so it never sees an offboard loss in between.
        out.source = (v.offboard && position_ok) ? SetpointSource::kHold : SetpointSource::kNone;
        if (v.landed) {
          if (landed_since_ < 0.0) {
            landed_since_ = now;
          }
        } else {
          landed_since_ = -1.0;
        }
        if (v.landed && !v.armed) {
          if (nominal) {
            transition(MissionState::kComplete, now, "landed and disarmed", out);
          } else {
            transition(MissionState::kAborted, now, "landed after failsafe: " + reason_, out);
          }
          out.source = SetpointSource::kNone;
        } else if (v.landed && v.armed && now - landed_since_ > cfg_.disarm_wait_s) {
          out.request_disarm = retryDue(now);
        } else if (v.offboard) {
          out.request_land = retryDue(now);
        } else if (nominal && in_state > cfg_.landing_timeout_s) {
          transition(MissionState::kFailsafeLand, now, "landing timeout", out);
          out.request_land = retryDue(now);
        }
        break;
      }

    case MissionState::kPx4Failsafe:
      out.source = SetpointSource::kNone;
      if (v.landed && !v.armed) {
        transition(MissionState::kAborted, now, "PX4 failsafe ended landed and disarmed", out);
      }
      break;

    case MissionState::kComplete:
      out.source = SetpointSource::kNone;
      break;

    case MissionState::kAborted:
      out.source = SetpointSource::kNone;
      if (v.armed && v.landed) {
        out.request_disarm = retryDue(now);
      }
      break;
  }
  return out;
}

}  // namespace px4_offboard_control
