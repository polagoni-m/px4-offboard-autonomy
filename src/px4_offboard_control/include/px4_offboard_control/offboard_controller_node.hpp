// Lifecycle node that flies a waypoint mission in PX4 OFFBOARD mode.
//
// Lifecycle:
//   configure  : read parameters, plan + validate the mission against the
//                geofence and obstacles (fails the transition if invalid),
//                create subscriptions and (inactive) publishers.
//   activate   : start the control timer and the mission state machine.
//   deactivate : stop the timer. If this happens in flight, the setpoint stream
//                stops, which PX4 treats exactly like a data-link loss
//                (COM_OF_LOSS_T, then COM_OBL_RC_ACT).
//
// Threading: all callbacks share the node's default mutually-exclusive
// callback group and the node is spun by a single-threaded executor. The
// control step (MPC solve included) takes well under the 20 ms period (see
// results/), and keeping every callback on one thread means vehicle state
// is never read while it is being written, without any locks.
#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <std_msgs/msg/string.hpp>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include "px4_offboard_interfaces/msg/tracking_status.hpp"
#include "px4_offboard_control/geofence.hpp"
#include "px4_offboard_control/mission_state_machine.hpp"
#include "px4_offboard_control/mpc.hpp"
#include "px4_offboard_control/test_inputs.hpp"
#include "px4_offboard_control/trajectory.hpp"

namespace px4_offboard_control
{

enum class ControllerType {kBaselineFeedForward, kBaselinePositionOnly, kMpc};

class OffboardControllerNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit OffboardControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  void declareParameters();
  bool loadParameters(std::string & error);
  void controlStep();

  void onVehicleStatus(const px4_msgs::msg::VehicleStatus::SharedPtr msg);
  void onLocalPosition(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg);
  void onLandDetected(const px4_msgs::msg::VehicleLandDetected::SharedPtr msg);
  void onCommandAck(const px4_msgs::msg::VehicleCommandAck::SharedPtr msg);

  bool planTakeoff(std::string & error);
  bool planMission(const Eigen::Vector3d & start, std::string & error);

  void publishCommand(uint16_t command, float param1 = 0.0F, float param2 = 0.0F);
  Eigen::Vector3d referenceOffset(bool takeoff_phase, double traj_t) const;
  void publishEvent(const std::string & text);
  void publishSetpoint(
    const SetpointSource source, const TrajectorySample * ref,
    const Eigen::Vector3d & velocity_command, bool velocity_mode);
  uint64_t px4TimestampUs() const;
  double steadyNow() const;

  // Parameters
  ControllerType controller_{ControllerType::kBaselineFeedForward};
  std::string controller_name_;
  double control_rate_hz_{50.0};
  double takeoff_altitude_{3.0};
  double hover_s_{0.0};
  bool mission_enabled_{true};
  std::vector<Eigen::Vector3d> waypoints_;
  TrajectoryLimits takeoff_limits_;
  TrajectoryLimits mission_limits_;
  int trajectory_order_{4};
  MpcConfig mpc_config_;
  Geofence geofence_;
  std::vector<CylinderObstacle> obstacles_;
  double obstacle_clearance_{1.0};
  bool validate_mission_{true};
  StateMachineConfig sm_config_;
  double fault_stop_stream_after_s_{-1.0};
  double fault_drop_position_after_s_{-1.0};
  // V&V test inputs (all off by default, see test_inputs.hpp)
  ReferenceSteps reference_steps_;
  DropoutSchedule fault_dropout_;
  std::size_t fault_delay_ticks_{0};

  // Runtime state (only touched from the single executor thread)
  std::unique_ptr<MissionStateMachine> sm_;
  std::unique_ptr<LinearMpc> mpc_;
  VehicleSnapshot vehicle_;
  std::optional<px4_msgs::msg::VehicleStatus> last_status_;
  double last_position_time_{-1e9};
  uint64_t last_px4_position_ts_{0};
  uint64_t last_px4_position_sample_{0};
  double last_position_latency_ms_{0.0};
  float heading_ned_{0.0F};
  float hold_yaw_ned_{0.0F};
  std::optional<Eigen::Vector3d> hold_position_;
  SetpointSource last_source_{SetpointSource::kNone};
  PolynomialTrajectory active_trajectory_;
  double trajectory_start_{0.0};
  Eigen::Vector3d last_velocity_command_{Eigen::Vector3d::Zero()};
  double last_tick_{-1.0};
  double mission_start_{-1.0};
  bool stream_stopped_logged_{false};
  bool position_dropped_logged_{false};
  bool dropout_logged_{false};
  int last_step_index_{-1};
  DelayLine<px4_msgs::msg::TrajectorySetpoint> setpoint_delay_;
  // Command round trip: steady-clock send time of the last command per id.
  std::map<uint32_t, double> command_sent_at_;
  double pending_rtt_ms_{-1.0};
  uint32_t pending_ack_command_{0};
  uint8_t pending_ack_result_{0};

  // ROS interfaces
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr autostart_timer_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr position_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr ack_sub_;
  rclcpp_lifecycle::LifecyclePublisher<px4_msgs::msg::OffboardControlMode>::SharedPtr
    offboard_mode_pub_;
  rclcpp_lifecycle::LifecyclePublisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr
    setpoint_pub_;
  rclcpp_lifecycle::LifecyclePublisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
  rclcpp_lifecycle::LifecyclePublisher<px4_offboard_interfaces::msg::TrackingStatus>::SharedPtr
    status_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr event_pub_;
  rclcpp::Clock system_clock_{RCL_SYSTEM_TIME};
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
};

}  // namespace px4_offboard_control
