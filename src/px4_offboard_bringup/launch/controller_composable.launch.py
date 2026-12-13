"""Run the offboard controller as a component in a single-threaded component container.

Use this when the controller should share a process with other components
(e.g. a perception or planning node) to get intra-process communication.
Launch cannot drive lifecycle transitions of a component, so the node's
`autostart` parameter makes it configure + activate itself.

Starts only the controller; start SITL separately, e.g.
  ros2 launch px4_offboard_bringup sitl.launch.py
  ros2 launch px4_offboard_bringup controller_composable.launch.py controller:=mpc
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    share = get_package_share_directory('px4_offboard_bringup')
    container = ComposableNodeContainer(
        name='offboard_container',
        namespace='',
        package='rclcpp_components',
        # Single-threaded container: same executor choice as the standalone node.
        executable='component_container',
        output='screen',
        composable_node_descriptions=[
            ComposableNode(
                package='px4_offboard_control',
                plugin='px4_offboard_control::OffboardControllerNode',
                name='offboard_controller',
                parameters=[
                    LaunchConfiguration('params_file'),
                    {'controller': LaunchConfiguration('controller'), 'autostart': True},
                    LaunchConfiguration('extra_params_file'),
                ],
            ),
        ],
    )
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='baseline_ff'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'mission.yaml')),
        DeclareLaunchArgument('extra_params_file',
                              default_value=os.path.join(share, 'config', 'empty.yaml')),
        container,
    ])
