"""Column layout of status.csv written by the recorder (no ROS imports)."""

STATUS_FIELDS = [
    'recv_time_s', 'stamp_s', 'state', 'controller', 'traj_t',
    'px', 'py', 'pz', 'vx', 'vy', 'vz',
    'rx', 'ry', 'rz', 'rvx', 'rvy', 'rvz', 'rax', 'ray', 'raz',
    'cvx', 'cvy', 'cvz', 'error', 'published', 'solver_ok', 'solver_iterations',
    'solve_time_ms', 'px4_ts_us', 'px4_sample_us', 'latency_ms', 'loop_period_ms',
    'nav_state', 'armed', 'geofence_breach', 'command_rtt_ms', 'acked_command', 'ack_result',
]
