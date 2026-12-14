"""Run repeated SITL missions, one fresh PX4 + Gazebo instance per run.

Each run is `ros2 launch px4_offboard_bringup mission.launch.py` with a run
directory; the recorder ends the launch when the mission reaches a terminal
state. Runs are sequential (one simulator at a time).

Examples:
  ros2 run px4_offboard_eval run_experiments --out runs/nominal \
      --controllers baseline_pos baseline_ff mpc --seeds 1 2 3 4 5
  ros2 run px4_offboard_eval run_experiments --out runs/failsafe --scenario link_loss \
      --controllers baseline_ff --seeds 1
"""

import argparse
import datetime
import glob
import json
import os
import shutil
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory

# PX4 parameter overrides every run gets (see sitl.launch.py).
BASE_PX4_PARAMS = 'COM_OBL_RC_ACT=4 NAV_DLL_ACT=0'
# Fault magnitudes for the analyzer evaluation, chosen in development runs (seed 99):
# MPC_XY_VEL_P_ACC = 10 diverged into large oscillation, 6 gives a clear but bounded one.
# The x500 actually hovers at ~0.73 collective thrust in this SITL (MPC_THR_HOVER = 0.60
# is only the initial value), so MPC_THR_MAX = 0.65 / 0.72 could not take off;
# 0.75 leaves ~3 % margin, 0.78 (mild) ~7 %.
FAULT_XY_VEL_P_ACC = '6.0'
FAULT_THR_MAX = '0.75'
FAULT_THR_MAX_MILD = '0.78'

SCENARIOS = {
    # name: extra launch arguments
    'nominal': [],
    # Takeoff, hover with a 1 m altitude step and a 2 m horizontal step, land.
    'step': ['extra_params_file:={share}/config/step_test.yaml'],
    # Setpoint stream stops 8 s into the mission: PX4 must detect offboard loss.
    'link_loss': ['fault_stop_stream_after_s:=8.0'],
    # The node stops receiving vehicle_local_position 8 s into the mission.
    'position_loss': ['fault_drop_position_after_s:=8.0'],
    # Tight fence, mission validation off: the runtime geofence must trigger.
    'geofence': ['extra_params_file:={share}/config/geofence_test.yaml'],
    # Faults for evaluating the telemetry analyzer (tools/telemetry_analyzer).
    # Mis-tuned PX4 horizontal velocity-loop P gain (default 1.8).
    'fault_gain': [f'px4_params:={BASE_PX4_PARAMS} MPC_XY_VEL_P_ACC={FAULT_XY_VEL_P_ACC}'],
    # Collective thrust capped just above the thrust the x500 needs to hover.
    'fault_thrust': [f'px4_params:={BASE_PX4_PARAMS} MPC_THR_MAX={FAULT_THR_MAX}'],
    'fault_thrust_mild': [f'px4_params:={BASE_PX4_PARAMS} MPC_THR_MAX={FAULT_THR_MAX_MILD}'],
    # Setpoints published 0.3 s late.
    'fault_latency': ['extra_params_file:={share}/config/fault_latency.yaml'],
    # 0.4 s setpoint dropouts every 4 s during the mission.
    'fault_dropout': ['extra_params_file:={share}/config/fault_dropout.yaml'],
}

# Process patterns of one SITL instance, used to clean up after a run.
LEFTOVERS = ['px4_sitl_default/bin/px4', 'gz sim -s -r', 'MicroXRCEAgent udp4 -p 8888',
             'offboard_controller', 'run_recorder']


def _cleanup():
    for pattern in LEFTOVERS:
        subprocess.run(['pkill', '-INT', '-f', pattern], check=False)
    time.sleep(2.0)
    for pattern in LEFTOVERS:
        subprocess.run(['pkill', '-KILL', '-f', pattern], check=False)
    time.sleep(1.0)


def collect_ulog(run_dir):
    """Copy PX4's ULog of the run into run_dir and delete the PX4 working directory."""
    marker = os.path.join(run_dir, 'px4_workdir.txt')
    if not os.path.isfile(marker):
        return None
    workdir = open(marker).read().strip()
    logs = sorted(glob.glob(os.path.join(workdir, 'rootfs', 'log', '*', '*.ulg')),
                  key=os.path.getmtime)
    dst = None
    if logs:
        dst = os.path.join(run_dir, 'px4.ulg')
        shutil.copy2(logs[-1], dst)
    if os.path.basename(workdir).startswith('px4_sitl_'):
        shutil.rmtree(workdir, ignore_errors=True)
    return dst


def run_once(run_dir, controller, seed, scenario, timeout_s, max_duration_s, px4_params=None):
    os.makedirs(run_dir, exist_ok=True)
    share = get_package_share_directory('px4_offboard_bringup')
    extra = [a.format(share=share) for a in SCENARIOS[scenario]]
    if px4_params:
        extra = [a for a in extra if not a.startswith('px4_params:=')]
        extra.append(f'px4_params:={BASE_PX4_PARAMS} {px4_params}')
    meta = {
        'controller': controller, 'seed': seed, 'scenario': scenario,
        'launch_args': extra,
        'started': datetime.datetime.now().isoformat(timespec='seconds'),
    }
    with open(os.path.join(run_dir, 'run.json'), 'w') as f:
        json.dump(meta, f, indent=2)
    cmd = ['ros2', 'launch', 'px4_offboard_bringup', 'mission.launch.py',
           f'controller:={controller}', f'seed:={seed}', f'run_dir:={run_dir}',
           f'max_duration_s:={max_duration_s}'] + extra
    t0 = time.time()
    with open(os.path.join(run_dir, 'launch.log'), 'w') as log:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        try:
            proc.wait(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
    _cleanup()
    ulog = collect_ulog(run_dir)
    with open(os.path.join(run_dir, 'run.json')) as f:
        meta = json.load(f)
    meta['wall_time_s'] = time.time() - t0
    meta['ulog'] = os.path.basename(ulog) if ulog else None
    with open(os.path.join(run_dir, 'run.json'), 'w') as f:
        json.dump(meta, f, indent=2)
    return meta


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', required=True, help='directory for run folders')
    p.add_argument('--controllers', nargs='+', default=['baseline_pos', 'baseline_ff', 'mpc'])
    p.add_argument('--seeds', nargs='+', type=int, default=[1, 2, 3, 4, 5])
    p.add_argument('--scenario', choices=sorted(SCENARIOS), default='nominal')
    p.add_argument('--timeout', type=float, default=300.0, help='hard limit per run [s]')
    p.add_argument('--max-duration', type=float, default=240.0,
                   help='recorder gives up after this many seconds')
    p.add_argument('--px4-params', default=None,
                   help='extra NAME=value PX4 overrides (development runs only)')
    args = p.parse_args()

    _cleanup()
    results = []
    # Interleave controllers so slow drifts of the host affect all of them alike.
    for seed in args.seeds:
        for controller in args.controllers:
            name = f'{args.scenario}_{controller}_seed{seed}'
            run_dir = os.path.abspath(os.path.join(args.out, name))
            print(f'[run_experiments] {name} ...', flush=True)
            meta = run_once(run_dir, controller, seed, args.scenario, args.timeout,
                            args.max_duration, args.px4_params)
            print(f'[run_experiments] {name}: ended={meta.get("ended")} '
                  f'wall={meta["wall_time_s"]:.0f}s', flush=True)
            results.append(meta)
    ok = sum(1 for r in results if r.get('ended') == 'COMPLETE')
    print(f'[run_experiments] {ok}/{len(results)} runs reached COMPLETE')


if __name__ == '__main__':
    main()
