"""Start Gazebo Harmonic (server only), the Micro XRCE-DDS Agent and PX4 SITL (gz_x500).

PX4 is started in "standalone" mode (PX4_GZ_STANDALONE=1): this launch file
starts `gz sim` with the project's world and PX4 attaches to it and spawns the
x500. Each launch gets a fresh PX4 working directory, so no parameters persist
between runs.

Environment / arguments:
  PX4_DIR      PX4-Autopilot checkout with build/px4_sitl_default built
               (default ~/px4/PX4-Autopilot)
  XRCE_AGENT   path to the MicroXRCEAgent binary (default: MicroXRCEAgent on PATH)
"""

import os
import shutil
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration


def _setup(context, *args, **kwargs):
    px4_dir = os.path.expanduser(LaunchConfiguration('px4_dir').perform(context))
    agent = LaunchConfiguration('xrce_agent').perform(context)
    world = LaunchConfiguration('world').perform(context)
    seed = LaunchConfiguration('seed').perform(context)
    log_dir = LaunchConfiguration('log_dir').perform(context)
    px4_params = LaunchConfiguration('px4_params').perform(context)
    pose = LaunchConfiguration('spawn_pose').perform(context)

    build = os.path.join(px4_dir, 'build', 'px4_sitl_default')
    px4_bin = os.path.join(build, 'bin', 'px4')
    if not os.path.isfile(px4_bin):
        raise RuntimeError(
            f'PX4 SITL binary not found at {px4_bin}; set PX4_DIR or px4_dir:=')
    agent_path = shutil.which(agent) or agent
    if not os.path.isfile(agent_path):
        raise RuntimeError(f'MicroXRCEAgent not found ({agent}); set XRCE_AGENT or xrce_agent:=')

    share = get_package_share_directory('px4_offboard_bringup')
    worlds_dir = os.path.join(share, 'worlds')
    world_file = os.path.join(worlds_dir, f'{world}.sdf')
    if not os.path.isfile(world_file):
        world_file = os.path.join(px4_dir, 'Tools', 'simulation', 'gz', 'worlds', f'{world}.sdf')
    models_dir = os.path.join(px4_dir, 'Tools', 'simulation', 'gz', 'models')

    env = dict(os.environ)
    env['GZ_SIM_RESOURCE_PATH'] = ':'.join(
        p for p in [env.get('GZ_SIM_RESOURCE_PATH', ''), models_dir, worlds_dir] if p)
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = ':'.join(
        p for p in [env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
                    os.path.join(build, 'src', 'modules', 'simulation', 'gz_plugins')] if p)
    env['GZ_SIM_SERVER_CONFIG_PATH'] = os.path.join(
        px4_dir, 'src', 'modules', 'simulation', 'gz_bridge', 'server.config')

    # Agent built from source installs its shared libraries next to bin/.
    agent_env = dict(env)
    agent_lib = os.path.join(os.path.dirname(os.path.dirname(agent_path)), 'lib')
    if os.path.isdir(agent_lib):
        agent_env['LD_LIBRARY_PATH'] = ':'.join(
            p for p in [agent_lib, env.get('LD_LIBRARY_PATH', '')] if p)

    px4_env = dict(env)
    px4_env.update({
        'PX4_GZ_STANDALONE': '1',
        'PX4_SYS_AUTOSTART': '4001',
        'PX4_SIM_MODEL': 'gz_x500',
        'PX4_GZ_WORLD': world,
        'PX4_GZ_MODELS': models_dir,
        'HEADLESS': '1',
    })
    if pose:
        px4_env['PX4_GZ_MODEL_POSE'] = pose
    # PX4 rcS applies PX4_PARAM_<NAME>=<value> environment variables at boot.
    for item in px4_params.split():
        name, _, value = item.partition('=')
        if name and value:
            px4_env[f'PX4_PARAM_{name}'] = value

    workdir = tempfile.mkdtemp(prefix='px4_sitl_')

    def logged(cmd, name):
        if not log_dir:
            return cmd, 'screen'
        os.makedirs(log_dir, exist_ok=True)
        quoted = ' '.join(f"'{c}'" for c in cmd)
        return ['bash', '-c', f'exec {quoted} > {os.path.join(log_dir, name)} 2>&1'], 'log'

    gz_cmd, gz_out = logged(
        ['gz', 'sim', '-s', '-r', '--seed', seed, '-v', '2', world_file], 'gz.log')
    agent_cmd, agent_out = logged([agent_path, 'udp4', '-p', '8888'], 'agent.log')
    px4_cmd, px4_out = logged(
        [px4_bin, '-d', '-w', workdir, os.path.join(build, 'etc')], 'px4.log')

    return [
        ExecuteProcess(cmd=gz_cmd, name='gz_sim', env=env, output=gz_out,
                       sigterm_timeout='5', sigkill_timeout='5'),
        ExecuteProcess(cmd=agent_cmd, name='xrce_agent', env=agent_env, output=agent_out),
        TimerAction(period=2.0, actions=[
            ExecuteProcess(cmd=px4_cmd, name='px4_sitl', env=px4_env, output=px4_out,
                           cwd=workdir, sigterm_timeout='5', sigkill_timeout='5'),
        ]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'px4_dir', default_value=os.environ.get('PX4_DIR', '~/px4/PX4-Autopilot')),
        DeclareLaunchArgument(
            'xrce_agent', default_value=os.environ.get('XRCE_AGENT', 'MicroXRCEAgent')),
        DeclareLaunchArgument('world', default_value='obstacle_course'),
        DeclareLaunchArgument('seed', default_value='1',
                              description='Gazebo random seed (sensor noise)'),
        DeclareLaunchArgument('log_dir', default_value='',
                              description='If set, process output goes to files here'),
        DeclareLaunchArgument('spawn_pose', default_value='',
                              description='x,y,z spawn position (default: world origin)'),
        DeclareLaunchArgument(
            'px4_params', default_value='COM_OBL_RC_ACT=4',
            description='Space-separated NAME=value PX4 parameter overrides'),
        OpaqueFunction(function=_setup),
    ])
