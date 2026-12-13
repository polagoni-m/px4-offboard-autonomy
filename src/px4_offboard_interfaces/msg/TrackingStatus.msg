# Per-control-tick status of px4_offboard_control, published at the control rate.
# All vectors are in the local ENU frame (x East, y North, z Up), metres / seconds.

builtin_interfaces/Time stamp        # node system-clock time of this control tick
string state                         # MissionState name, e.g. "MISSION"
string controller                    # "baseline_ff", "baseline_pos" or "mpc"
float64 trajectory_time              # time along the active trajectory [s], -1 if none

float64[3] position                  # latest estimate from /fmu/out/vehicle_local_position
float64[3] velocity
float64[3] reference_position        # trajectory reference at trajectory_time
float64[3] reference_velocity
float64[3] reference_acceleration
float64[3] command_velocity          # velocity setpoint sent to PX4 (MPC), or reference velocity (baselines)
float64 tracking_error               # |position - reference_position| [m]

bool setpoint_published              # false when the setpoint stream is stopped (or source is NONE)
bool solver_ok                       # MPC: OSQP reported SOLVED on all axes
int32 solver_iterations
float64 solve_time_ms

uint64 px4_position_timestamp_us     # VehicleLocalPosition.timestamp (agent-synchronised PX4 time)
uint64 px4_position_sample_us        # VehicleLocalPosition.timestamp_sample
float64 position_receive_latency_ms  # node system-clock receipt time minus px4 timestamp
float64 loop_period_ms               # steady-clock time since the previous control tick
float64 command_rtt_ms               # VehicleCommand -> VehicleCommandAck round trip (host steady
                                     # clock) if an ack arrived since the last tick, else -1
uint32 acked_command                 # command id of that ack (0 if none)
uint8 ack_result                     # VehicleCommandAck.result of that ack

uint8 nav_state                      # VehicleStatus.nav_state
bool armed
bool geofence_breach
