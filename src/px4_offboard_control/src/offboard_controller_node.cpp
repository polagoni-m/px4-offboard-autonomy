#include "px4_offboard_control/offboard_controller_node.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <sstream>

#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/msg/transition.hpp>

#include "px4_offboard_control/frames.hpp"

namespace px4_offboard_control
{

using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleCommandAck;
using px4_msgs::msg::VehicleLandDetected;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleStatus;
using px4_offboard_interfaces::msg::TrackingStatus;

namespace
{

// PX4 publishes /fmu/out/* with BEST_EFFORT + TRANSIENT_LOCAL writers and
// subscribes to /fmu/in/* with BEST_EFFORT + VOLATILE readers (see
// uxrce_dds_client/utilities.hpp in PX4 v1.16). A BEST_EFFORT/VOLATILE reader
// is compatible with the former; a BEST_EFFORT writer with the latter.
rclcpp::QoS px4OutQos()
{
  return rclcpp::QoS(rclcpp::KeepLast(5)).best_effort().durability_volatile();
}

// Setpoints: only the newest one matters, so best effort with depth 1.
rclcpp::QoS px4SetpointQos()
{
  return rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
}

// Commands: the PX4 reader is best effort anyway, so delivery is not
// guaranteed end to end; the state machine re-sends each command until the
// vehicle state confirms it. A small queue avoids dropping a burst locally.
rclcpp::QoS px4CommandQos()
{
  return rclcpp::QoS(rclcpp::KeepLast(10)).best_effort().durability_volatile();
}

std::vector<Eigen::Vector3d> toPoints(const std::vector<double> & flat)
{
  std::vector<Eigen::Vector3d> pts;
  for (std::size_t i = 0; i + 2 < flat.size(); i += 3) {
    pts.emplace_back(flat[i], flat[i + 1], flat[i + 2]);
  }
  return pts;
}

void fill(std::array<double, 3> & dst, const Eigen::Vector3d & v)
{
  dst = {v.x(), v.y(), v.z()};
}

}  // namespace

OffboardControllerNode::OffboardControllerNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("offboard_controller", options)
{
  declareParameters();
  if (get_parameter("autostart").as_bool()) {
    // Used when the node runs inside a component container, where launch
    // cannot drive lifecycle transitions directly.
    autostart_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {
          autostart_timer_->cancel();
          if (configure().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
            activate();
          }
        });
  }
}

void OffboardControllerNode::declareParameters()
{
  declare_parameter("controller", "baseline_ff");
  declare_parameter("control_rate_hz", 50.0);
  declare_parameter("autostart", false);

  declare_parameter("takeoff.altitude", 3.0);
  declare_parameter("takeoff.max_velocity", 1.0);
  declare_parameter("takeoff.max_acceleration", 1.0);
  declare_parameter("takeoff.hover_s", 0.0);

  declare_parameter("mission.enabled", true);
  declare_parameter("mission.waypoints", std::vector<double>{});
  declare_parameter("mission.validate", true);

  declare_parameter("trajectory.order", 4);
  declare_parameter("trajectory.max_velocity", 2.0);
  declare_parameter("trajectory.max_acceleration", 2.0);
  declare_parameter("trajectory.limit_utilisation", 0.95);

  declare_parameter("mpc.horizon", 20);
  declare_parameter("mpc.dt", 0.1);
  declare_parameter("mpc.tau_xy", 0.3);
  declare_parameter("mpc.tau_z", 0.3);
  declare_parameter("mpc.q_pos", 10.0);
  declare_parameter("mpc.q_vel", 1.0);
  declare_parameter("mpc.r_u", 0.5);
  declare_parameter("mpc.r_du", 2.0);
  declare_parameter("mpc.terminal_scale", 5.0);
  declare_parameter("mpc.v_max_xy", 3.0);
  declare_parameter("mpc.v_max_z", 1.5);
  declare_parameter("mpc.a_max_xy", 3.0);
  declare_parameter("mpc.a_max_z", 2.0);

  declare_parameter("geofence.min", std::vector<double>{-30.0, -30.0, -1.0});
  declare_parameter("geofence.max", std::vector<double>{30.0, 30.0, 15.0});
  declare_parameter("geofence.margin", 0.5);
  declare_parameter("geofence.lookahead_s", 1.0);

  declare_parameter("obstacles.names", std::vector<std::string>{});
  declare_parameter("obstacles.cylinders", std::vector<double>{});  // x, y, radius, height per obstacle
  declare_parameter("obstacles.clearance", 1.0);

  declare_parameter("state_machine.preflight_timeout_s", 90.0);
  declare_parameter("state_machine.offboard_timeout_s", 10.0);
  declare_parameter("state_machine.arming_timeout_s", 10.0);
  declare_parameter("state_machine.phase_timeout_margin_s", 20.0);
  declare_parameter("state_machine.landing_timeout_s", 60.0);
  declare_parameter("state_machine.position_timeout_s", 0.5);
  declare_parameter("state_machine.arrival_tolerance_m", 0.5);

  declare_parameter("fault.stop_stream_after_s", -1.0);
  declare_parameter("fault.drop_position_after_s", -1.0);

  // V&V test inputs; all off by default.
  // Reference steps during the takeoff hover: times relative to the end of the
  // takeoff trajectory, offsets (x, y, z triples, ENU) relative to the takeoff target.
  declare_parameter("step.times_s", std::vector<double>{});
  declare_parameter("step.offsets", std::vector<double>{});
  // Fixed delay on the published tracking setpoints (added latency).
  declare_parameter("fault.command_delay_s", 0.0);
  // Periodic setpoint dropouts after MISSION starts: the last duration_s of every period_s.
  declare_parameter("fault.setpoint_dropout_period_s", -1.0);
  declare_parameter("fault.setpoint_dropout_duration_s", 0.0);
}

bool OffboardControllerNode::loadParameters(std::string & error)
{
  controller_name_ = get_parameter("controller").as_string();
  if (controller_name_ == "baseline_ff") {
    controller_ = ControllerType::kBaselineFeedForward;
  } else if (controller_name_ == "baseline_pos") {
    controller_ = ControllerType::kBaselinePositionOnly;
  } else if (controller_name_ == "mpc") {
    controller_ = ControllerType::kMpc;
  } else {
    error = "unknown controller '" + controller_name_ + "' (baseline_ff | baseline_pos | mpc)";
    return false;
  }
  control_rate_hz_ = get_parameter("control_rate_hz").as_double();
  if (!(control_rate_hz_ >= 2.0)) {
    error = "control_rate_hz must be >= 2 Hz (PX4 offboard minimum)";
    return false;
  }
  takeoff_altitude_ = get_parameter("takeoff.altitude").as_double();
  takeoff_limits_.max_velocity = get_parameter("takeoff.max_velocity").as_double();
  takeoff_limits_.max_acceleration = get_parameter("takeoff.max_acceleration").as_double();
  hover_s_ = get_parameter("takeoff.hover_s").as_double();

  mission_enabled_ = get_parameter("mission.enabled").as_bool();
  const auto flat = get_parameter("mission.waypoints").as_double_array();
  if (flat.size() % 3 != 0 || (mission_enabled_ && flat.empty())) {
    error = "mission.waypoints must be a non-empty flat list of x,y,z triples (ENU)";
    return false;
  }
  waypoints_ = toPoints(flat);
  validate_mission_ = get_parameter("mission.validate").as_bool();

  trajectory_order_ = static_cast<int>(get_parameter("trajectory.order").as_int());
  mission_limits_.max_velocity = get_parameter("trajectory.max_velocity").as_double();
  mission_limits_.max_acceleration = get_parameter("trajectory.max_acceleration").as_double();
  mission_limits_.limit_utilisation = get_parameter("trajectory.limit_utilisation").as_double();
  takeoff_limits_.limit_utilisation = mission_limits_.limit_utilisation;

  mpc_config_.horizon = static_cast<int>(get_parameter("mpc.horizon").as_int());
  mpc_config_.dt = get_parameter("mpc.dt").as_double();
  mpc_config_.tau_xy = get_parameter("mpc.tau_xy").as_double();
  mpc_config_.tau_z = get_parameter("mpc.tau_z").as_double();
  mpc_config_.q_pos = get_parameter("mpc.q_pos").as_double();
  mpc_config_.q_vel = get_parameter("mpc.q_vel").as_double();
  mpc_config_.r_u = get_parameter("mpc.r_u").as_double();
  mpc_config_.r_du = get_parameter("mpc.r_du").as_double();
  mpc_config_.terminal_scale = get_parameter("mpc.terminal_scale").as_double();
  mpc_config_.v_max_xy = get_parameter("mpc.v_max_xy").as_double();
  mpc_config_.v_max_z = get_parameter("mpc.v_max_z").as_double();
  mpc_config_.a_max_xy = get_parameter("mpc.a_max_xy").as_double();
  mpc_config_.a_max_z = get_parameter("mpc.a_max_z").as_double();

  const auto gmin = get_parameter("geofence.min").as_double_array();
  const auto gmax = get_parameter("geofence.max").as_double_array();
  if (gmin.size() != 3 || gmax.size() != 3) {
    error = "geofence.min/max must have 3 elements";
    return false;
  }
  geofence_.min = Eigen::Vector3d(gmin[0], gmin[1], gmin[2]);
  geofence_.max = Eigen::Vector3d(gmax[0], gmax[1], gmax[2]);
  geofence_.margin = get_parameter("geofence.margin").as_double();
  geofence_.lookahead_s = get_parameter("geofence.lookahead_s").as_double();

  const auto names = get_parameter("obstacles.names").as_string_array();
  const auto cyl = get_parameter("obstacles.cylinders").as_double_array();
  if (cyl.size() % 4 != 0 || (!names.empty() && names.size() * 4 != cyl.size())) {
    error = "obstacles.cylinders must be x,y,radius,height quadruples matching obstacles.names";
    return false;
  }
  obstacles_.clear();
  for (std::size_t i = 0; i < cyl.size() / 4; ++i) {
    CylinderObstacle o;
    o.name = names.empty() ? "obstacle_" + std::to_string(i) : names[i];
    o.center = Eigen::Vector2d(cyl[4 * i], cyl[4 * i + 1]);
    o.radius = cyl[4 * i + 2];
    o.height = cyl[4 * i + 3];
    obstacles_.push_back(o);
  }
  obstacle_clearance_ = get_parameter("obstacles.clearance").as_double();

  sm_config_.preflight_timeout_s = get_parameter("state_machine.preflight_timeout_s").as_double();
  sm_config_.offboard_timeout_s = get_parameter("state_machine.offboard_timeout_s").as_double();
  sm_config_.arming_timeout_s = get_parameter("state_machine.arming_timeout_s").as_double();
  sm_config_.phase_timeout_margin_s =
    get_parameter("state_machine.phase_timeout_margin_s").as_double();
  sm_config_.landing_timeout_s = get_parameter("state_machine.landing_timeout_s").as_double();
  sm_config_.position_timeout_s = get_parameter("state_machine.position_timeout_s").as_double();
  sm_config_.arrival_tolerance_m = get_parameter("state_machine.arrival_tolerance_m").as_double();

  sm_config_.fly_mission = mission_enabled_;

  fault_stop_stream_after_s_ = get_parameter("fault.stop_stream_after_s").as_double();
  fault_drop_position_after_s_ = get_parameter("fault.drop_position_after_s").as_double();

  try {
    reference_steps_ = ReferenceSteps::fromFlat(
      get_parameter("step.times_s").as_double_array(),
      get_parameter("step.offsets").as_double_array());
  } catch (const std::invalid_argument & e) {
    error = e.what();
    return false;
  }
  if (!reference_steps_.empty() && !(reference_steps_.lastTime() < hover_s_)) {
    error = "step.times_s must lie inside the takeoff hover (takeoff.hover_s)";
    return false;
  }
  const double delay_s = get_parameter("fault.command_delay_s").as_double();
  if (!(delay_s >= 0.0)) {
    error = "fault.command_delay_s must be >= 0";
    return false;
  }
  fault_delay_ticks_ = static_cast<std::size_t>(std::lround(delay_s * control_rate_hz_));
  setpoint_delay_ = DelayLine<TrajectorySetpoint>(fault_delay_ticks_);
  fault_dropout_.period_s = get_parameter("fault.setpoint_dropout_period_s").as_double();
  fault_dropout_.duration_s = get_parameter("fault.setpoint_dropout_duration_s").as_double();
  return true;
}

OffboardControllerNode::CallbackReturn OffboardControllerNode::on_configure(
  const rclcpp_lifecycle::State &)
{
  std::string error;
  if (!loadParameters(error)) {
    RCLCPP_ERROR(get_logger(), "configure failed: %s", error.c_str());
    return CallbackReturn::FAILURE;
  }
  // Validate the mission as it will be flown from the takeoff point above the
  // local origin, so a bad mission is rejected before anything is armed.
  if (mission_enabled_) {
    if (!planMission(Eigen::Vector3d(0.0, 0.0, takeoff_altitude_), error)) {
      RCLCPP_ERROR(get_logger(), "mission rejected: %s", error.c_str());
      return CallbackReturn::FAILURE;
    }
    RCLCPP_INFO(get_logger(), "mission: %zu waypoints, %.1f s nominal, controller=%s",
      waypoints_.size(), active_trajectory_.duration(), controller_name_.c_str());
  } else {
    RCLCPP_INFO(get_logger(), "mission disabled: takeoff, hover %.1f s, land (controller=%s)",
      hover_s_, controller_name_.c_str());
  }
  active_trajectory_ = PolynomialTrajectory();

  if (controller_ == ControllerType::kMpc) {
    mpc_ = std::make_unique<LinearMpc>(mpc_config_);
  }
  sm_ = std::make_unique<MissionStateMachine>(sm_config_);

  status_sub_ = create_subscription<VehicleStatus>("/fmu/out/vehicle_status_v1", px4OutQos(),
      std::bind(&OffboardControllerNode::onVehicleStatus, this, std::placeholders::_1));
  position_sub_ = create_subscription<VehicleLocalPosition>("/fmu/out/vehicle_local_position",
      px4OutQos(),
      std::bind(&OffboardControllerNode::onLocalPosition, this, std::placeholders::_1));
  land_sub_ = create_subscription<VehicleLandDetected>("/fmu/out/vehicle_land_detected",
      px4OutQos(),
      std::bind(&OffboardControllerNode::onLandDetected, this, std::placeholders::_1));
  ack_sub_ = create_subscription<VehicleCommandAck>("/fmu/out/vehicle_command_ack", px4OutQos(),
      std::bind(&OffboardControllerNode::onCommandAck, this, std::placeholders::_1));

  offboard_mode_pub_ = create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode",
      px4SetpointQos());
  setpoint_pub_ = create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint",
      px4SetpointQos());
  command_pub_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", px4CommandQos());
  status_pub_ = create_publisher<TrackingStatus>("~/status", rclcpp::QoS(rclcpp::KeepLast(50)));
  event_pub_ = create_publisher<std_msgs::msg::String>("~/events",
      rclcpp::QoS(rclcpp::KeepLast(20)).reliable().transient_local());
  return CallbackReturn::SUCCESS;
}

OffboardControllerNode::CallbackReturn OffboardControllerNode::on_activate(
  const rclcpp_lifecycle::State & state)
{
  LifecycleNode::on_activate(state);
  sm_ = std::make_unique<MissionStateMachine>(sm_config_);
  sm_->start(steadyNow());
  last_tick_ = -1.0;
  mission_start_ = -1.0;
  last_step_index_ = -1;
  setpoint_delay_.clear();
  hold_position_.reset();
  last_source_ = SetpointSource::kNone;
  const auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
  timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&OffboardControllerNode::controlStep, this));
  RCLCPP_INFO(get_logger(), "activated: control loop at %.1f Hz", control_rate_hz_);
  return CallbackReturn::SUCCESS;
}

OffboardControllerNode::CallbackReturn OffboardControllerNode::on_deactivate(
  const rclcpp_lifecycle::State & state)
{
  if (timer_) {
    timer_->cancel();
    timer_.reset();
  }
  if (sm_ && MissionStateMachine::isAirborneState(sm_->state())) {
    RCLCPP_WARN(get_logger(),
      "deactivated in flight: setpoint stream stops, PX4 offboard-loss failsafe will engage");
  }
  LifecycleNode::on_deactivate(state);
  return CallbackReturn::SUCCESS;
}

OffboardControllerNode::CallbackReturn OffboardControllerNode::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  status_sub_.reset();
  position_sub_.reset();
  land_sub_.reset();
  ack_sub_.reset();
  offboard_mode_pub_.reset();
  setpoint_pub_.reset();
  command_pub_.reset();
  status_pub_.reset();
  event_pub_.reset();
  mpc_.reset();
  sm_.reset();
  return CallbackReturn::SUCCESS;
}

OffboardControllerNode::CallbackReturn OffboardControllerNode::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  if (timer_) {
    timer_->cancel();
    timer_.reset();
  }
  return CallbackReturn::SUCCESS;
}

double OffboardControllerNode::steadyNow() const
{
  return steady_clock_.now().seconds();
}

uint64_t OffboardControllerNode::px4TimestampUs() const
{
  // The uXRCE-DDS client converts timestamps between agent (system) time and
  // PX4 time using its timesync offset, so outgoing messages carry system time.
  return static_cast<uint64_t>(system_clock_.now().nanoseconds() / 1000);
}

void OffboardControllerNode::onVehicleStatus(const VehicleStatus::SharedPtr msg)
{
  last_status_ = *msg;
  vehicle_.status_received = true;
  vehicle_.armed = msg->arming_state == VehicleStatus::ARMING_STATE_ARMED;
  vehicle_.offboard = msg->nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD;
  vehicle_.preflight_checks_pass = msg->pre_flight_checks_pass;
}

void OffboardControllerNode::onLocalPosition(const VehicleLocalPosition::SharedPtr msg)
{
  const double now = steadyNow();
  if (fault_drop_position_after_s_ >= 0.0 && mission_start_ >= 0.0 &&
    now - mission_start_ >= fault_drop_position_after_s_)
  {
    // Fault injection: behave as if the estimate stopped arriving.
    if (!position_dropped_logged_) {
      RCLCPP_WARN(get_logger(), "FAULT INJECTION: dropping vehicle_local_position input");
      position_dropped_logged_ = true;
    }
    return;
  }
  const int64_t now_us = system_clock_.now().nanoseconds() / 1000;
  last_position_latency_ms_ = static_cast<double>(now_us - static_cast<int64_t>(msg->timestamp)) /
    1000.0;
  last_px4_position_ts_ = msg->timestamp;
  last_px4_position_sample_ = msg->timestamp_sample;
  last_position_time_ = now;
  vehicle_.position_valid = msg->xy_valid && msg->z_valid && msg->v_xy_valid && msg->v_z_valid;
  vehicle_.position = nedToEnu(Eigen::Vector3d(msg->x, msg->y, msg->z));
  vehicle_.velocity = nedToEnu(Eigen::Vector3d(msg->vx, msg->vy, msg->vz));
  if (std::isfinite(msg->heading)) {
    heading_ned_ = msg->heading;
  }
}

void OffboardControllerNode::onLandDetected(const VehicleLandDetected::SharedPtr msg)
{
  vehicle_.landed = msg->landed;
}

void OffboardControllerNode::onCommandAck(const VehicleCommandAck::SharedPtr msg)
{
  // Round trip measured entirely on this host's steady clock, so unlike the
  // timestamp-based latency it does not depend on the uXRCE-DDS time sync.
  // It includes PX4's command handling time in commander.
  const auto it = command_sent_at_.find(msg->command);
  if (it == command_sent_at_.end()) {
    return;
  }
  pending_rtt_ms_ = (steadyNow() - it->second) * 1e3;
  pending_ack_command_ = msg->command;
  pending_ack_result_ = msg->result;
  command_sent_at_.erase(it);
}

bool OffboardControllerNode::planTakeoff(std::string & error)
{
  const Eigen::Vector3d start = vehicle_.position;
  const Eigen::Vector3d target(start.x(), start.y(), takeoff_altitude_);
  if (target.z() - start.z() < 0.5) {
    error = "takeoff altitude must be at least 0.5 m above the current position";
    return false;
  }
  try {
    active_trajectory_ = PolynomialTrajectory::plan({start, target}, takeoff_limits_,
        trajectory_order_);
  } catch (const TrajectoryError & e) {
    error = e.what();
    return false;
  }
  return true;
}

bool OffboardControllerNode::planMission(const Eigen::Vector3d & start, std::string & error)
{
  std::vector<Eigen::Vector3d> pts{start};
  for (const auto & w : waypoints_) {
    if ((w - pts.back()).norm() > 0.05) {
      pts.push_back(w);
    }
  }
  if (pts.size() < 2) {
    error = "mission has no waypoint away from the start point";
    return false;
  }
  try {
    active_trajectory_ = PolynomialTrajectory::plan(pts, mission_limits_, trajectory_order_);
  } catch (const TrajectoryError & e) {
    error = e.what();
    return false;
  }
  if (validate_mission_) {
    const PlanCheck check = validateTrajectory(active_trajectory_, geofence_, obstacles_,
        obstacle_clearance_);
    if (!check.ok) {
      error = check.reason;
      return false;
    }
    RCLCPP_INFO(get_logger(), "mission validated: min obstacle clearance %.2f m",
      check.min_obstacle_clearance);
  }
  return true;
}

void OffboardControllerNode::publishCommand(uint16_t command, float param1, float param2)
{
  VehicleCommand msg{};
  msg.timestamp = px4TimestampUs();
  msg.command = command;
  msg.param1 = param1;
  msg.param2 = param2;
  msg.target_system = 1;
  msg.target_component = 1;
  msg.source_system = 1;
  msg.source_component = 1;
  msg.from_external = true;
  command_sent_at_[command] = steadyNow();
  command_pub_->publish(msg);
}

Eigen::Vector3d OffboardControllerNode::referenceOffset(bool takeoff_phase, double traj_t) const
{
  if (!takeoff_phase || reference_steps_.empty()) {
    return Eigen::Vector3d::Zero();
  }
  return reference_steps_.offsetAt(traj_t - active_trajectory_.duration());
}

void OffboardControllerNode::publishEvent(const std::string & text)
{
  RCLCPP_INFO(get_logger(), "%s", text.c_str());
  std_msgs::msg::String ev;
  ev.data = text;
  event_pub_->publish(ev);
}

void OffboardControllerNode::publishSetpoint(
  const SetpointSource source, const TrajectorySample * ref,
  const Eigen::Vector3d & velocity_command, bool velocity_mode)
{
  OffboardControlMode mode{};
  mode.timestamp = px4TimestampUs();
  mode.position = !velocity_mode;
  mode.velocity = velocity_mode;
  offboard_mode_pub_->publish(mode);

  TrajectorySetpoint sp{};
  sp.timestamp = mode.timestamp;
  sp.position = nanArray();
  sp.velocity = nanArray();
  sp.acceleration = nanArray();
  sp.jerk = nanArray();
  sp.yawspeed = std::nanf("");
  if (source == SetpointSource::kHold) {
    sp.position = toArray(enuToNed(*hold_position_));
    sp.yaw = hold_yaw_ned_;
  } else if (velocity_mode) {
    sp.velocity = toArray(enuToNed(velocity_command));
    sp.yaw = hold_yaw_ned_;
  } else {
    sp.position = toArray(enuToNed(ref->position));
    if (controller_ == ControllerType::kBaselineFeedForward) {
      // PX4's position controller adds these as velocity / acceleration feed-forward.
      sp.velocity = toArray(enuToNed(ref->velocity));
      sp.acceleration = toArray(enuToNed(ref->acceleration));
    }
    sp.yaw = hold_yaw_ned_;
  }
  const bool tracking = source == SetpointSource::kTakeoff || source == SetpointSource::kMission;
  if (fault_delay_ticks_ > 0 && tracking) {
    // Fault injection: publish the setpoint computed fault_delay_ticks_ ticks ago.
    sp = setpoint_delay_.push(sp);
    sp.timestamp = mode.timestamp;
  } else {
    setpoint_delay_.clear();
  }
  setpoint_pub_->publish(sp);
}

void OffboardControllerNode::controlStep()
{
  const double now = steadyNow();
  const double loop_period_ms = last_tick_ > 0.0 ? (now - last_tick_) * 1e3 : 0.0;
  last_tick_ = now;
  vehicle_.position_age_s = now - last_position_time_;

  // Reference on the active trajectory (TAKEOFF / MISSION).
  const auto state_before = sm_->state();
  const bool tracking = MissionStateMachine::isAirborneState(state_before) &&
    !active_trajectory_.empty();
  TrajectorySample ref;
  double traj_t = -1.0;
  if (tracking) {
    traj_t = now - trajectory_start_;
    ref = active_trajectory_.sample(traj_t);
    ref.position += referenceOffset(state_before == MissionState::kTakeoff, traj_t);
  }

  StateMachineInputs in;
  in.now_s = now;
  in.vehicle = vehicle_;
  const double hold_at_end = state_before == MissionState::kTakeoff ? hover_s_ : 0.0;
  in.trajectory_finished = tracking && traj_t >= active_trajectory_.duration() + hold_at_end;
  in.tracking_error_m = tracking ? (vehicle_.position - ref.position).norm() : 0.0;
  const bool breach = vehicle_.position_valid &&
    geofence_.breached(vehicle_.position, vehicle_.velocity);
  in.geofence_breach = breach;

  StateMachineOutput out = sm_->step(in);
  if (out.transitioned) {
    std::ostringstream os;
    os << toString(state_before) << " -> " << toString(out.state) << ": " << out.reason;
    publishEvent(os.str());
  }

  std::string error;
  if (out.plan_takeoff) {
    hold_yaw_ned_ = heading_ned_;
    if (planTakeoff(error)) {
      trajectory_start_ = now;
      sm_->setPhaseDuration(active_trajectory_.duration() + hover_s_);
      last_velocity_command_ = vehicle_.velocity;
    } else {
      RCLCPP_ERROR(get_logger(), "takeoff planning failed: %s", error.c_str());
      sm_->abort(now, "takeoff planning failed", true);
      out.source = SetpointSource::kHold;
      out.request_land = true;
    }
  }
  if (out.plan_mission) {
    const Eigen::Vector3d start = active_trajectory_.derivative(active_trajectory_.duration(), 0);
    if (planMission(start, error)) {
      trajectory_start_ = now;
      mission_start_ = now;
      sm_->setPhaseDuration(active_trajectory_.duration());
      RCLCPP_INFO(get_logger(), "mission trajectory: %.1f s, %zu segments",
        active_trajectory_.duration(), active_trajectory_.numSegments());
    } else {
      RCLCPP_ERROR(get_logger(), "mission planning failed: %s", error.c_str());
      sm_->abort(now, "mission planning failed", true);
      out.source = SetpointSource::kHold;
      out.request_land = true;
    }
  }
  const bool now_tracking = out.source == SetpointSource::kTakeoff ||
    out.source == SetpointSource::kMission;
  Eigen::Vector3d step_offset = Eigen::Vector3d::Zero();
  if (now_tracking) {
    traj_t = now - trajectory_start_;
    ref = active_trajectory_.sample(traj_t);
    step_offset = referenceOffset(out.source == SetpointSource::kTakeoff, traj_t);
    ref.position += step_offset;
    if (out.source == SetpointSource::kTakeoff && !reference_steps_.empty()) {
      const int idx = reference_steps_.indexAt(traj_t - active_trajectory_.duration());
      if (idx != last_step_index_ && idx >= 0) {
        std::ostringstream os;
        os << "reference step " << idx + 1 << ": offset (" << step_offset.x() << ", " <<
          step_offset.y() << ", " << step_offset.z() << ") m";
        publishEvent(os.str());
      }
      last_step_index_ = idx;
    }
  }

  // PX4 commands.
  if (out.request_offboard) {
    publishCommand(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0F, 6.0F);  // custom main mode 6 = OFFBOARD
  }
  if (out.request_arm) {
    publishCommand(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0F);
  }
  if (out.request_land) {
    publishCommand(VehicleCommand::VEHICLE_CMD_NAV_LAND);
  }
  if (out.request_disarm) {
    publishCommand(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0F);
  }

  // Setpoint stream.
  const bool stream_stopped = fault_stop_stream_after_s_ >= 0.0 && mission_start_ >= 0.0 &&
    now - mission_start_ >= fault_stop_stream_after_s_;
  if (stream_stopped && !stream_stopped_logged_) {
    RCLCPP_WARN(get_logger(), "FAULT INJECTION: setpoint stream stopped (simulated link loss)");
    stream_stopped_logged_ = true;
  }
  const bool dropout = mission_start_ >= 0.0 && fault_dropout_.active(now - mission_start_);
  if (dropout && !dropout_logged_) {
    RCLCPP_WARN(get_logger(), "FAULT INJECTION: periodic setpoint dropouts (%.2f s every %.2f s)",
      fault_dropout_.duration_s, fault_dropout_.period_s);
    dropout_logged_ = true;
  }
  const bool suppress = stream_stopped || dropout;
  Eigen::Vector3d command_velocity = now_tracking ? ref.velocity : Eigen::Vector3d::Zero();
  MpcResult mpc_result;
  bool published = false;
  if (out.source == SetpointSource::kHold) {
    if (last_source_ != SetpointSource::kHold || !hold_position_) {
      hold_position_ = vehicle_.position;
      if (!MissionStateMachine::isAirborneState(state_before)) {
        hold_yaw_ned_ = heading_ned_;
      }
    }
    if (!suppress) {
      publishSetpoint(out.source, nullptr, Eigen::Vector3d::Zero(), false);
      published = true;
    }
  } else if (now_tracking) {
    const bool use_mpc = controller_ == ControllerType::kMpc;
    if (use_mpc) {
      MpcReference mref;
      for (int k = 0; k <= mpc_config_.horizon; ++k) {
        const auto s = active_trajectory_.sample(traj_t + k * mpc_config_.dt);
        // A reference step is not previewed: the active offset applies to the whole horizon.
        mref.position.push_back(s.position + step_offset);
        mref.velocity.push_back(s.velocity);
        mref.acceleration.push_back(s.acceleration);
      }
      mpc_result = mpc_->solve(vehicle_.position, vehicle_.velocity, mref, last_velocity_command_);
      command_velocity = mpc_result.velocity_command;
      last_velocity_command_ = command_velocity;
    }
    if (!suppress) {
      publishSetpoint(out.source, &ref, command_velocity, use_mpc);
      published = true;
    }
  }
  last_source_ = out.source;

  // Status for logging / evaluation.
  TrackingStatus st;
  st.stamp = system_clock_.now();
  st.state = toString(sm_->state());
  st.controller = controller_name_;
  st.trajectory_time = now_tracking ? traj_t : -1.0;
  fill(st.position, vehicle_.position);
  fill(st.velocity, vehicle_.velocity);
  fill(st.reference_position, now_tracking ? ref.position : vehicle_.position);
  fill(st.reference_velocity, now_tracking ? ref.velocity : Eigen::Vector3d::Zero());
  fill(st.reference_acceleration, now_tracking ? ref.acceleration : Eigen::Vector3d::Zero());
  fill(st.command_velocity, command_velocity);
  st.tracking_error = now_tracking ? (vehicle_.position - ref.position).norm() : 0.0;
  st.setpoint_published = published;
  st.solver_ok = controller_ == ControllerType::kMpc ? mpc_result.solved : true;
  st.solver_iterations = mpc_result.max_iterations;
  st.solve_time_ms = mpc_result.solve_time_s * 1e3;
  st.px4_position_timestamp_us = last_px4_position_ts_;
  st.px4_position_sample_us = last_px4_position_sample_;
  st.position_receive_latency_ms = last_position_latency_ms_;
  st.loop_period_ms = loop_period_ms;
  st.command_rtt_ms = pending_rtt_ms_;
  st.acked_command = pending_ack_command_;
  st.ack_result = pending_ack_result_;
  pending_rtt_ms_ = -1.0;
  pending_ack_command_ = 0;
  st.nav_state = last_status_ ? last_status_->nav_state : 0;
  st.armed = vehicle_.armed;
  st.geofence_breach = breach;
  status_pub_->publish(st);
}

}  // namespace px4_offboard_control

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(px4_offboard_control::OffboardControllerNode)
