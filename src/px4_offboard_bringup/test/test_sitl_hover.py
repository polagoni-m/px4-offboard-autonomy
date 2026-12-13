"""SITL integration test: takeoff -> hover -> land with PX4 SITL in headless Gazebo.

Brings up gz sim (server only), the Micro XRCE-DDS Agent, PX4 SITL (gz_x500)
and the offboard controller, then asserts that the controller's state machine
passes through TAKEOFF and LANDING and ends in COMPLETE (landed and disarmed)
within the timeout, and that the vehicle actually reached the hover altitude.

Skipped when no PX4 SITL build is available (PX4_DIR, default ~/px4/PX4-Autopilot),
unless PX4_SITL_REQUIRED=1 is set (as in the Docker image), in which case a
missing PX4 build or agent is a test failure rather than a skip.
"""

import os
import shutil
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import pytest
import rclpy

PX4_DIR = os.path.expanduser(os.environ.get('PX4_DIR', '~/px4/PX4-Autopilot'))
PX4_BIN = os.path.join(PX4_DIR, 'build', 'px4_sitl_default', 'bin', 'px4')
AGENT = os.environ.get('XRCE_AGENT', 'MicroXRCEAgent')
SITL_AVAILABLE = os.path.isfile(PX4_BIN) and (
    shutil.which(AGENT) is not None or os.path.isfile(AGENT))
SITL_REQUIRED = os.environ.get('PX4_SITL_REQUIRED', '0') == '1'
TIMEOUT_S = 200.0
HOVER_ALTITUDE = 2.5


@pytest.mark.launch_test
def generate_test_description():
    if not SITL_AVAILABLE:
        return LaunchDescription([launch_testing.actions.ReadyToTest()])
    share = get_package_share_directory('px4_offboard_bringup')
    mission = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mission.launch.py')),
        launch_arguments={
            'controller': 'baseline_ff',
            'extra_params_file': os.path.join(share, 'config', 'hover_test.yaml'),
        }.items(),
    )
    return LaunchDescription([mission, launch_testing.actions.ReadyToTest()])


@unittest.skipUnless(SITL_AVAILABLE or SITL_REQUIRED,
                     f'PX4 SITL not found at {PX4_BIN} or agent {AGENT} missing')
class TestTakeoffHoverLand(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_takeoff_hover_land(self):
        self.assertTrue(SITL_AVAILABLE,
                        f'PX4_SITL_REQUIRED=1 but PX4 SITL not found at {PX4_BIN} '
                        f'or agent {AGENT} missing')
        from px4_offboard_interfaces.msg import TrackingStatus

        node = rclpy.create_node('sitl_hover_test')
        states = []
        max_alt = [0.0]

        def on_status(msg):
            if not states or states[-1] != msg.state:
                states.append(msg.state)
                print(f'[test] controller state -> {msg.state}', flush=True)
            max_alt[0] = max(max_alt[0], msg.position[2])

        node.create_subscription(TrackingStatus, '/offboard_controller/status', on_status, 50)
        deadline = time.time() + TIMEOUT_S
        try:
            while time.time() < deadline:
                rclpy.spin_once(node, timeout_sec=0.2)
                if states and states[-1] in ('COMPLETE', 'ABORTED'):
                    break
        finally:
            node.destroy_node()

        self.assertTrue(states, 'no status received from the controller')
        self.assertIn('TAKEOFF', states)
        self.assertIn('LANDING', states)
        self.assertNotIn('FAILSAFE_LAND', states)
        self.assertEqual(states[-1], 'COMPLETE', f'state sequence: {states}')
        self.assertGreater(max_alt[0], HOVER_ALTITUDE - 0.3)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_processes_exited(self, proc_info):
        # gz / PX4 are stopped with SIGINT by launch; any exit code is accepted
        # here, the functional assertions are in TestTakeoffHoverLand.
        self.assertIsNotNone(proc_info)
