"""Full stack: PX4 SITL + XRCE-DDS agent + offboard controller (+ optional recorder).

The controller is a lifecycle node; this file drives it through
configure -> activate as soon as it starts. If `run_dir` is set, the recorder
from px4_offboard_eval writes CSV logs there and the whole launch shuts down
once the mission reaches a terminal state, so one launch == one run.

Examples:
  ros2 launch px4_offboard_bringup mission.launch.py
  ros2 launch px4_offboard_bringup mission.launch.py controller:=mpc seed:=3 run_dir:=/tmp/run1
"""

import os

from ament_index_python.packages import get_package_share_directory
import launch
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
import lifecycle_msgs.msg


def generate_launch_description():
    share = get_package_share_directory('px4_offboard_bringup')
    params_file = LaunchConfiguration('params_file')
    run_dir = LaunchConfiguration('run_dir')
    recording = PythonExpression(["'", run_dir, "' != ''"])

    sitl = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sitl.launch.py')),
        launch_arguments={
            'seed': LaunchConfiguration('seed'),
            'log_dir': run_dir,
            'px4_params': LaunchConfiguration('px4_params'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_sitl')),
    )

    controller = LifecycleNode(
        package='px4_offboard_control',
        executable='offboard_controller',
        name='offboard_controller',
        namespace='',
        output='screen',
        parameters=[
            params_file,
            {
                'controller': LaunchConfiguration('controller'),
                'fault.stop_stream_after_s': LaunchConfiguration('fault_stop_stream_after_s'),
                'fault.drop_position_after_s': LaunchConfiguration('fault_drop_position_after_s'),
            },
            LaunchConfiguration('extra_params_file'),
        ],
    )

    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(controller),
        transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE))
    activate_on_inactive = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=controller, goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(controller),
            transition_id=lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE))]))

    recorder = Node(
        package='px4_offboard_eval',
        executable='recorder',
        name='run_recorder',
        output='screen',
        parameters=[{
            'output_dir': run_dir,
            'exit_on_terminal': True,
            'max_duration_s': LaunchConfiguration('max_duration_s'),
        }],
        condition=IfCondition(recording),
    )
    shutdown_after_recording = RegisterEventHandler(
        OnProcessExit(target_action=recorder,
                      on_exit=[EmitEvent(event=launch.events.Shutdown(reason='run finished'))]),
        condition=IfCondition(recording),
    )

    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='baseline_ff',
                              description='baseline_ff | baseline_pos | mpc'),
        DeclareLaunchArgument('seed', default_value='1'),
        DeclareLaunchArgument('start_sitl', default_value='true'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'mission.yaml')),
        DeclareLaunchArgument('extra_params_file',
                              default_value=os.path.join(share, 'config', 'empty.yaml'),
                              description='Optional overrides applied last'),
        DeclareLaunchArgument('run_dir', default_value='',
                              description='Record CSV logs here and exit when the run ends'),
        DeclareLaunchArgument('max_duration_s', default_value='240.0'),
        DeclareLaunchArgument('px4_params', default_value='COM_OBL_RC_ACT=4 NAV_DLL_ACT=0'),
        DeclareLaunchArgument('fault_stop_stream_after_s', default_value='-1.0'),
        DeclareLaunchArgument('fault_drop_position_after_s', default_value='-1.0'),
        sitl,
        controller,
        configure,
        activate_on_inactive,
        recorder,
        shutdown_after_recording,
    ])
