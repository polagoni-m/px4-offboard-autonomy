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
import json
import os
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory

SCENARIOS = {
    # name: extra launch arguments
    'nominal': [],
    # Setpoint stream stops 8 s into the mission: PX4 must detect offboard loss.
    'link_loss': ['fault_stop_stream_after_s:=8.0'],
    # The node stops receiving vehicle_local_position 8 s into the mission.
    'position_loss': ['fault_drop_position_after_s:=8.0'],
    # Tight fence, mission validation off: the runtime geofence must trigger.
    'geofence': ['extra_params_file:={share}/config/geofence_test.yaml'],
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


def run_once(run_dir, controller, seed, scenario, timeout_s, max_duration_s):
    os.makedirs(run_dir, exist_ok=True)
    share = get_package_share_directory('px4_offboard_bringup')
    extra = [a.format(share=share) for a in SCENARIOS[scenario]]
    meta = {
        'controller': controller, 'seed': seed, 'scenario': scenario,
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
    with open(os.path.join(run_dir, 'run.json')) as f:
        meta = json.load(f)
    meta['wall_time_s'] = time.time() - t0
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
                            args.max_duration)
            print(f'[run_experiments] {name}: ended={meta.get("ended")} '
                  f'wall={meta["wall_time_s"]:.0f}s', flush=True)
            results.append(meta)
    ok = sum(1 for r in results if r.get('ended') == 'COMPLETE')
    print(f'[run_experiments] {ok}/{len(results)} runs reached COMPLETE')


if __name__ == '__main__':
    main()
