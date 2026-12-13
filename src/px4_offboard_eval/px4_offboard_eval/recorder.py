"""Record one SITL run to CSV files.

Files written to `output_dir`:
  status.csv          every TrackingStatus from the controller (50 Hz)
  setpoints.csv       receipt time of every /fmu/in/trajectory_setpoint message
  vehicle_status.csv  /fmu/out/vehicle_status_v1 (nav_state, arming_state, failsafe)
  timesync.csv        /fmu/out/timesync_status (uXRCE-DDS time-sync round trip / offset)
  events.csv          controller state-machine transitions
  run.json            metadata and how the run ended

With `exit_on_terminal`, the node exits a few seconds after the controller
reports COMPLETE or ABORTED (or after `max_duration_s`), which ends the launch.
"""

import csv
import json
import os
import time

from px4_msgs.msg import TimesyncStatus, TrajectorySetpoint, VehicleStatus
from px4_offboard_eval.schema import STATUS_FIELDS
from px4_offboard_interfaces.msg import TrackingStatus
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def _px4_qos(depth=10):
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth,
                      reliability=ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.VOLATILE)


class RunRecorder(Node):

    def __init__(self):
        super().__init__('run_recorder')
        self.declare_parameter('output_dir', '')
        self.declare_parameter('exit_on_terminal', True)
        self.declare_parameter('max_duration_s', 240.0)
        self.declare_parameter('linger_s', 3.0)
        self.declare_parameter('controller_node', 'offboard_controller')
        out = self.get_parameter('output_dir').value
        if not out:
            raise RuntimeError('output_dir parameter is required')
        os.makedirs(out, exist_ok=True)
        self.out = out
        self.exit_on_terminal = self.get_parameter('exit_on_terminal').value
        self.max_duration = float(self.get_parameter('max_duration_s').value)
        self.linger = float(self.get_parameter('linger_s').value)
        ctrl = self.get_parameter('controller_node').value

        self._files = {}
        self._writers = {}
        self._open('status', STATUS_FIELDS)
        self._open('setpoints', ['recv_time_s', 'px4_timestamp_us'])
        self._open('vehicle_status', ['recv_time_s', 'timestamp_us', 'nav_state',
                                      'arming_state', 'failsafe', 'pre_flight_checks_pass'])
        self._open('timesync', ['recv_time_s', 'timestamp_us', 'round_trip_time_us',
                                'estimated_offset_us', 'observed_offset_us'])
        self._open('events', ['recv_time_s', 'event'])

        self.start_wall = time.time()
        self.terminal_since = None
        self.final_state = None
        self.done = False
        self.last_nav = None

        self.create_subscription(TrackingStatus, f'/{ctrl}/status', self._on_status, 100)
        self.create_subscription(
            String, f'/{ctrl}/events', self._on_event,
            QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(TrajectorySetpoint, '/fmu/in/trajectory_setpoint',
                                 self._on_setpoint, _px4_qos(50))
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1',
                                 self._on_vehicle_status, _px4_qos())
        self.create_subscription(TimesyncStatus, '/fmu/out/timesync_status',
                                 self._on_timesync, _px4_qos())
        self.create_timer(0.5, self._check_done)
        self.get_logger().info(f'recording to {out}')

    def _open(self, name, fields):
        f = open(os.path.join(self.out, f'{name}.csv'), 'w', newline='')
        w = csv.writer(f)
        w.writerow(fields)
        self._files[name] = f
        self._writers[name] = w

    @staticmethod
    def _now():
        # Monotonic: WSL2 steps CLOCK_REALTIME when it resyncs with the host,
        # which would show up as fake gaps in the receive times.
        return time.monotonic()

    def _on_status(self, m: TrackingStatus):
        row = [
            self._now(), m.stamp.sec + m.stamp.nanosec * 1e-9, m.state, m.controller,
            m.trajectory_time, *m.position, *m.velocity, *m.reference_position,
            *m.reference_velocity, *m.reference_acceleration, *m.command_velocity,
            m.tracking_error, int(m.setpoint_published), int(m.solver_ok), m.solver_iterations,
            m.solve_time_ms, m.px4_position_timestamp_us, m.px4_position_sample_us,
            m.position_receive_latency_ms, m.loop_period_ms, m.nav_state, int(m.armed),
            int(m.geofence_breach), m.command_rtt_ms, m.acked_command, m.ack_result,
        ]
        self._writers['status'].writerow(row)
        if m.state in ('COMPLETE', 'ABORTED'):
            if self.terminal_since is None:
                self.terminal_since = time.time()
                self.final_state = m.state
                self.get_logger().info(f'controller reached {m.state}')

    def _on_event(self, m: String):
        self._writers['events'].writerow([self._now(), m.data])

    def _on_setpoint(self, m: TrajectorySetpoint):
        self._writers['setpoints'].writerow([self._now(), m.timestamp])

    def _on_vehicle_status(self, m: VehicleStatus):
        self._writers['vehicle_status'].writerow(
            [self._now(), m.timestamp, m.nav_state, m.arming_state, int(m.failsafe),
             int(m.pre_flight_checks_pass)])
        if m.nav_state != self.last_nav:
            self.get_logger().info(f'PX4 nav_state -> {m.nav_state}')
            self.last_nav = m.nav_state

    def _on_timesync(self, m: TimesyncStatus):
        self._writers['timesync'].writerow(
            [self._now(), m.timestamp, m.round_trip_time, m.estimated_offset, m.observed_offset])

    def _check_done(self):
        for f in self._files.values():
            f.flush()
        elapsed = time.time() - self.start_wall
        ended = None
        if self.terminal_since is not None and time.time() - self.terminal_since > self.linger:
            ended = self.final_state
        elif elapsed > self.max_duration:
            ended = 'TIMEOUT'
        if ended and self.exit_on_terminal and not self.done:
            self.finish(ended)

    def finish(self, how):
        meta_path = os.path.join(self.out, 'run.json')
        meta = {}
        if os.path.isfile(meta_path):
            with open(meta_path) as f:
                meta = json.load(f)
        meta.update({'ended': how, 'recorder_duration_s': time.time() - self.start_wall})
        with open(meta_path, 'w') as f:
            json.dump(meta, f, indent=2)
        for f in self._files.values():
            f.close()
        self.done = True
        self.get_logger().info(f'run ended ({how}); files closed')


def main(args=None):
    rclpy.init(args=args)
    node = RunRecorder()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if not node.done:
            node.finish('INTERRUPTED')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
