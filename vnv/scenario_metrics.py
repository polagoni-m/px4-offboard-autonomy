"""Requirement metrics computed from recorded SITL runs.

A run directory is what px4_offboard_eval's recorder writes (status.csv,
setpoints.csv, vehicle_status.csv, events.csv, run.json). All times are the
recorder's monotonic receive times, so they are comparable across files.

Every function returns plain floats / ints / dicts so the pytest scenario
tests can attach them as evidence.
"""

import glob
import json
import math
import os
from typing import Dict, List, Optional, Tuple

import numpy as np
import pandas as pd
from px4_offboard_eval import metrics as eval_metrics
from vnv import REPO_ROOT
import yaml

NAV_OFFBOARD = 14
NAV_AUTO_LAND = 18
ARMING_DISARMED = 1
ARMING_ARMED = 2
FAILSAFE_STATES = ('FAILSAFE_LAND', 'PX4_FAILSAFE', 'ABORTED')
HOLD_WINDOW_S = 3.0


# --------------------------------------------------------------------------- run discovery

def run_dirs(root: str, scenario: Optional[str] = None,
             controller: Optional[str] = None) -> List[str]:
    """Return the run folders under `root` (any depth <= 2), filtered by run.json fields."""
    out = []
    for status in sorted(glob.glob(os.path.join(root, '**', 'status.csv'), recursive=True)):
        d = os.path.dirname(status)
        meta = read_meta(d)
        if scenario and meta.get('scenario') != scenario:
            continue
        if controller and meta.get('controller') != controller:
            continue
        out.append(d)
    return out


def read_meta(run_dir: str) -> Dict:
    p = os.path.join(run_dir, 'run.json')
    if not os.path.isfile(p):
        return {}
    with open(p) as f:
        return json.load(f)


def load(run_dir: str) -> Dict:
    return eval_metrics.load_run(run_dir)


def state_entries(status: pd.DataFrame) -> Dict[str, float]:
    return eval_metrics.state_entry_times(status['recv_time_s'].to_numpy(),
                                          status['state'].astype(str).tolist())


# --------------------------------------------------------------------------- step response

def find_steps(t: np.ndarray, ref: np.ndarray, threshold: float = 0.3) -> List[Tuple[float, int]]:
    """Return times and indices where the reference jumps by more than `threshold` metres."""
    d = np.linalg.norm(np.diff(ref, axis=0), axis=1)
    idx = np.nonzero(d > threshold)[0] + 1
    return [(float(t[i]), int(i)) for i in idx]


def step_response(t: np.ndarray, y: np.ndarray, t_step: float, r0: float, r1: float,
                  t_end: float) -> Dict[str, float]:
    """10-90 % rise time and overshoot of y for a reference step r0 -> r1 at t_step.

    The crossings are measured on the commanded values (not the measured
    initial value), so a standing offset before the step counts against it.
    """
    amp = r1 - r0
    m = (t >= t_step) & (t < t_end)
    tt, yy = t[m], y[m]
    out = {'step_time_s': t_step, 'amplitude': amp, 'rise_time_s': math.nan,
           'overshoot_pct': math.nan, 't10_s': math.nan, 't90_s': math.nan}
    if tt.size == 0 or amp == 0:
        return out
    s = np.sign(amp)
    prog = (yy - r0) * s / abs(amp)          # 0 at r0, 1 at r1
    i10 = np.nonzero(prog >= 0.1)[0]
    i90 = np.nonzero(prog >= 0.9)[0]
    if i10.size:
        out['t10_s'] = float(tt[i10[0]] - t_step)
    if i90.size:
        out['t90_s'] = float(tt[i90[0]] - t_step)
    if i10.size and i90.size:
        out['rise_time_s'] = float(tt[i90[0]] - tt[i10[0]])
    out['overshoot_pct'] = float(max(0.0, (np.max(prog) - 1.0) * 100.0))
    return out


def window_mean_abs(t: np.ndarray, e: np.ndarray, t0: float, t1: float) -> float:
    m = (t >= t0) & (t < t1)
    return float(np.mean(np.abs(e[m]))) if m.any() else math.nan


def step_metrics(run_dir: str) -> Dict[str, object]:
    """Hold errors and step responses of a `step` scenario run.

    Expects two reference steps during the TAKEOFF hover: an altitude step
    (first) and a horizontal step along x (second).
    """
    s = load(run_dir)['status']
    out: Dict[str, object] = {'run': os.path.basename(run_dir)}
    if s.empty:
        out['error'] = 'no status data'
        return out
    entries = state_entries(s)
    tk = s[s['state'] == 'TAKEOFF']
    t = tk['recv_time_s'].to_numpy()
    pos = tk[['px', 'py', 'pz']].to_numpy()
    ref = tk[['rx', 'ry', 'rz']].to_numpy()
    steps = find_steps(t, ref)
    out['steps_found'] = len(steps)
    if len(steps) != 2:
        out['error'] = f'expected 2 reference steps, found {len(steps)}'
        return out
    (t1, i1), (t2, i2) = steps
    t_end = entries.get('LANDING', float(t[-1]))
    ez = pos[:, 2] - ref[:, 2]
    exy = np.linalg.norm(pos[:, :2] - ref[:, :2], axis=1)
    windows = {'before_alt_step': (t1 - HOLD_WINDOW_S, t1),
               'before_pos_step': (t2 - HOLD_WINDOW_S, t2),
               'end_of_hover': (t_end - HOLD_WINDOW_S, t_end)}
    alt_w = {k: window_mean_abs(t, ez, a, b) for k, (a, b) in windows.items()}
    pos_w = {k: window_mean_abs(t, exy, a, b) for k, (a, b) in windows.items()}
    out['alt_hold_windows_m'] = alt_w
    out['pos_hold_windows_m'] = pos_w
    out['alt_hold_ss_error_m'] = float(np.nanmax(list(alt_w.values())))
    out['pos_hold_ss_error_m'] = float(np.nanmax(list(pos_w.values())))
    alt = step_response(t, pos[:, 2], t1, ref[i1 - 1, 2], ref[i1, 2], t2)
    xs = step_response(t, pos[:, 0], t2, ref[i2 - 1, 0], ref[i2, 0], t_end)
    out['alt_step'] = alt
    out['pos_step'] = xs
    out['alt_step_rise_time_s'] = alt['rise_time_s']
    out['alt_step_overshoot_pct'] = alt['overshoot_pct']
    out['pos_step_rise_time_s'] = xs['rise_time_s']
    out['pos_step_overshoot_pct'] = xs['overshoot_pct']
    return out


# --------------------------------------------------------------------------- mission / timing

def mission_metrics(run_dir: str) -> Dict[str, object]:
    """Tracking and setpoint-stream metrics (px4_offboard_eval.metrics.summarize_run)."""
    return eval_metrics.summarize_run(run_dir)


def mpc_metrics(run_dir: str) -> Dict[str, float]:
    """MPC solve time and solved fraction over TAKEOFF + MISSION ticks."""
    s = load(run_dir)['status']
    m = s['state'].isin(['TAKEOFF', 'MISSION']) if not s.empty else None
    if s.empty or not m.any():
        return {'mpc_ticks': 0, 'mpc_solve_p99_ms': math.nan, 'mpc_solved_fraction': math.nan}
    st = s.loc[m, 'solve_time_ms'].to_numpy()
    return {
        'mpc_ticks': int(m.sum()),
        'mpc_solve_mean_ms': float(np.mean(st)),
        'mpc_solve_p99_ms': float(np.percentile(st, 99)),
        'mpc_solve_max_ms': float(np.max(st)),
        'mpc_solved_fraction': float(s.loc[m, 'solver_ok'].astype(bool).mean()),
    }


# --------------------------------------------------------------------------- mode transitions

def mode_metrics(run_dir: str) -> Dict[str, object]:
    d = load(run_dir)
    s, vs, sp = d['status'], d['vehicle_status'], d['setpoints']
    out: Dict[str, object] = {}
    if s.empty or vs.empty:
        out['error'] = 'missing status or vehicle_status data'
        return out
    entries = state_entries(s)
    first_offboard = vs.loc[vs['nav_state'] == NAV_OFFBOARD, 'recv_time_s']
    first_sp = sp['recv_time_s'].min() if not sp.empty else math.nan
    out['setpoint_priming_s'] = (float(first_offboard.iloc[0] - first_sp)
                                 if not first_offboard.empty else math.nan)
    t_takeoff = entries.get('TAKEOFF', math.inf)
    pre = vs[vs['recv_time_s'] <= t_takeoff]
    out['armed_outside_offboard_samples'] = int(
        ((pre['arming_state'] == ARMING_ARMED) & (pre['nav_state'] != NAV_OFFBOARD)).sum())
    passed = vs.loc[vs['pre_flight_checks_pass'] == 1, 'recv_time_s']
    t_pass = float(passed.iloc[0]) if not passed.empty else math.inf
    out['offboard_before_preflight_samples'] = int(
        ((vs['nav_state'] == NAV_OFFBOARD) & (vs['recv_time_s'] < t_pass)).sum())
    order = sorted(entries, key=entries.get)
    out['state_sequence'] = order
    out['final_state'] = str(s['state'].iloc[-1])
    out['nominal_sequence_ok'] = int(nominal_sequence_ok(order, out['final_state']))
    return out


def nominal_sequence_ok(order: List[str], final_state: str) -> bool:
    """Return True if the states follow the nominal order and no failsafe state occurs."""
    required = ['PREFLIGHT', 'OFFBOARD_REQUEST', 'ARMING', 'TAKEOFF', 'LANDING', 'COMPLETE']
    if any(st in order for st in FAILSAFE_STATES) or final_state != 'COMPLETE':
        return False
    pos = [order.index(st) if st in order else -1 for st in required]
    if min(pos) < 0 or pos != sorted(pos):
        return False
    if 'MISSION' in order:
        return order.index('TAKEOFF') < order.index('MISSION') < order.index('LANDING')
    return True


# --------------------------------------------------------------------------- failsafes

def geofence_x_max() -> float:
    """Return the eastern fence wall of the geofence scenario (geofence_test.yaml)."""
    path = os.path.join(REPO_ROOT, 'src', 'px4_offboard_bringup', 'config', 'geofence_test.yaml')
    if not os.path.isfile(path):   # installed workspace only (e.g. the Docker image)
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('px4_offboard_bringup'), 'config',
                            'geofence_test.yaml')
    with open(path) as f:
        p = yaml.safe_load(f)['offboard_controller']['ros__parameters']
    return float(p['geofence']['max'][0])


def failsafe_metrics(run_dir: str) -> Dict[str, object]:
    """Compute trigger time, node / PX4 reaction and landing times of a failsafe run."""
    d = load(run_dir)
    s, vs, ev, sp = d['status'], d['vehicle_status'], d['events'], d['setpoints']
    scen = d['meta'].get('scenario', '?')
    out: Dict[str, object] = {'scenario': scen, 'run': os.path.basename(run_dir)}
    if s.empty:
        out['error'] = 'no status data'
        return out
    out['final_state'] = str(s['state'].iloc[-1])
    entries = state_entries(s)
    t_mission = entries.get('MISSION', math.nan)
    after = s[s['recv_time_s'] > t_mission]
    trigger = math.nan
    if scen == 'link_loss':
        stopped = after[after['published'] == 0]
        trigger = float(stopped['recv_time_s'].iloc[0]) if not stopped.empty else math.nan
    elif scen == 'position_loss':
        # After the injected loss the node never sees a new position sample, so the
        # trigger is the first tick of the final frozen stretch. A single repeated
        # sample earlier (two control ticks between two position messages, common
        # under host load) is not the fault.
        ts = after['px4_ts_us'].to_numpy()
        if len(ts) > 1 and ts[-1] == ts[-2]:
            changed = np.flatnonzero(np.diff(ts) != 0)
            first_frozen = changed[-1] + 2 if len(changed) else 1
            trigger = float(after['recv_time_s'].iloc[first_frozen])
    elif scen == 'geofence':
        br = s[s['geofence_breach'] == 1]
        trigger = float(br['recv_time_s'].iloc[0]) if not br.empty else math.nan
        fence = geofence_x_max()
        out['geofence_x_max_m'] = fence
        out['max_x_m'] = float(s['px'].max())
        out['geofence_excursion_m'] = max(0.0, float(s['px'].max()) - fence)
    out['trigger_time_s'] = trigger
    out['trigger_after_mission_start_s'] = trigger - t_mission
    if not np.isfinite(trigger):
        out['error'] = 'fault trigger not found in the log'
        return out
    if not vs.empty:
        land = vs[(vs['recv_time_s'] >= trigger) & (vs['nav_state'] == NAV_AUTO_LAND)]
        out['px4_mode_change_delay_s'] = (float(land['recv_time_s'].iloc[0] - trigger)
                                          if not land.empty else math.nan)
        dis = vs[(vs['recv_time_s'] >= trigger) & (vs['arming_state'] == ARMING_DISARMED)]
        out['landed_disarmed_after_s'] = (float(dis['recv_time_s'].iloc[0] - trigger)
                                          if not dis.empty else math.nan)
        left = vs[(vs['recv_time_s'] >= trigger) & (vs['nav_state'] != NAV_OFFBOARD)]
        if not left.empty:
            t_left = float(left['recv_time_s'].iloc[0])
            out['px4_left_offboard_after_s'] = t_left - trigger
            # Two control ticks (40 ms) of tolerance for the vehicle_status
            # message to reach the node and for a setpoint already in flight.
            # No setpoints.csv data at all is missing evidence, not "0 setpoints".
            if not sp.empty:
                late = sp[sp['recv_time_s'] > t_left + 0.040]
                out['setpoints_after_px4_failsafe'] = int(len(late))
    if not ev.empty:
        fs = ev[ev['event'].str.contains('-> FAILSAFE_LAND|-> PX4_FAILSAFE', regex=True)]
        if not fs.empty:
            out['node_event'] = str(fs['event'].iloc[0])
            out['node_reaction_delay_s'] = float(fs['recv_time_s'].iloc[0] - trigger)
    return out
