// Mission state machine, free of ROS so it can be unit tested exhaustively.
//
//   IDLE -> PREFLIGHT -> OFFBOARD_REQUEST -> ARMING -> TAKEOFF -> MISSION -> LANDING -> COMPLETE
//
// Failsafe transitions (checked first, every step, while airborne in TAKEOFF/MISSION):
//   position estimate invalid or stale  -> FAILSAFE_LAND  (node commands PX4 AUTO_LAND)
//   geofence breach (now or look-ahead) -> FAILSAFE_LAND
//   PX4 left OFFBOARD (e.g. its own offboard-loss failsafe, RC override)
//                                       -> PX4_FAILSAFE   (node stops commanding, PX4 owns the vehicle)
//   unexpected disarm                   -> ABORTED
// Timeouts: every state has a deadline; on the ground a timeout aborts (and
// disarms if armed), in the air a timeout lands.
//
// The state machine only decides; the node turns the output into px4_msgs.
#pragma once

#include <cstdint>
#include <string>

#include <Eigen/Core>

namespace px4_offboard_control
{

enum class MissionState : std::uint8_t
{
  kIdle = 0,
  kPreflight,
  kOffboardRequest,
  kArming,
  kTakeoff,
  kMission,
  kLanding,
  kComplete,
  kFailsafeLand,
  kPx4Failsafe,
  kAborted,
};

const char * toString(MissionState s);

/// What the node should stream as setpoints in the current state.
enum class SetpointSource : std::uint8_t
{
  kNone = 0,      ///< stop streaming (PX4 is in control)
  kHold,          ///< hold the position latched when the state was entered
  kTakeoff,       ///< follow the takeoff trajectory
  kMission,       ///< follow the mission trajectory
};

struct VehicleSnapshot
{
  bool status_received{false};
  bool armed{false};
  bool offboard{false};          ///< nav_state == NAVIGATION_STATE_OFFBOARD
  bool preflight_checks_pass{false};
  bool landed{true};
  bool position_valid{false};    ///< xy/z position and velocity valid flags
  double position_age_s{1e9};    ///< time since the last local-position sample
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};  ///< ENU
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};  ///< ENU
};

struct StateMachineInputs
{
  double now_s{0.0};
  VehicleSnapshot vehicle;
  bool trajectory_finished{false};  ///< reference time has passed the end of the active trajectory
  double tracking_error_m{0.0};     ///< |p - p_ref|
  bool geofence_breach{false};
};

struct StateMachineOutput
{
  MissionState state{MissionState::kIdle};
  SetpointSource source{SetpointSource::kNone};
  bool request_offboard{false};
  bool request_arm{false};
  bool request_land{false};
  bool request_disarm{false};
  bool plan_takeoff{false};     ///< entered TAKEOFF this step: plan the takeoff trajectory
  bool plan_mission{false};     ///< entered MISSION this step: plan the mission trajectory
  bool transitioned{false};
  std::string reason;           ///< why the last transition happened
};

struct StateMachineConfig
{
  double preflight_timeout_s{90.0};
  double setpoint_priming_s{1.0};      ///< stream setpoints this long before asking for OFFBOARD
  double offboard_timeout_s{10.0};
  double arming_timeout_s{10.0};
  double phase_timeout_margin_s{20.0}; ///< allowed overrun beyond the planned trajectory duration
  double landing_timeout_s{60.0};
  double command_retry_s{1.0};         ///< re-send PX4 commands at this interval until acknowledged by state
  double position_timeout_s{0.5};      ///< local position older than this counts as lost
  double arrival_tolerance_m{0.5};     ///< tracking error allowed to declare a phase finished
  double settle_timeout_s{5.0};        ///< extra time after trajectory end to get within tolerance
  double disarm_wait_s{3.0};           ///< wait for PX4 auto-disarm before commanding disarm
  bool fly_mission{true};              ///< false: TAKEOFF (+ hover) goes straight to LANDING
};

class MissionStateMachine
{
public:
  explicit MissionStateMachine(const StateMachineConfig & config = StateMachineConfig{});

  /// Leaves IDLE and starts the preflight phase.
  void start(double now_s);

  /// Duration of the trajectory just planned for TAKEOFF / MISSION; sets the phase deadline.
  void setPhaseDuration(double duration_s);

  /// Abort from outside (e.g. mission planning failed). Lands if airborne.
  void abort(double now_s, const std::string & reason, bool airborne);

  StateMachineOutput step(const StateMachineInputs & in);

  MissionState state() const {return state_;}
  const std::string & lastReason() const {return reason_;}
  double stateEntryTime() const {return entry_time_;}

  static bool isAirborneState(MissionState s);
  static bool isTerminal(MissionState s);

private:
  void transition(
    MissionState next, double now_s, const std::string & reason,
    StateMachineOutput & out);
  bool retryDue(double now_s);

  StateMachineConfig cfg_;
  MissionState state_{MissionState::kIdle};
  double entry_time_{0.0};
  double last_command_time_{-1e9};
  double phase_deadline_{1e9};
  double landed_since_{-1.0};
  std::string reason_;
};

}  // namespace px4_offboard_control
