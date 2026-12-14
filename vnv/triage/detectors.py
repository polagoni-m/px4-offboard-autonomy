"""Rule-based event detectors for one run, and the per-run scan.

Every detector is a small numpy function, unit tested on synthetic signals
(vnv/triage/tests). scan_run() applies them to one run folder and returns a JSON-able
record: run identity, repro command, per-detector statistics and a list of events.

Event fields
  type          detector name (see EVENT_TYPES)
  subsystem     suspected subsystem: estimator | controller | offboard link |
                PX4 failsafe | host timing  (heuristic, see attribute())
  severity      info | low | medium | high  (medium and high become tickets)
  t_first_bad_s first bad sample, PX4 time [s since boot] = the ULog clock
  t_rel_s       same instant relative to the node's TAKEOFF entry
  duration_s    length of the interval (0 for point events)
  value / threshold / unit  the measured value and the rule it broke
  detail        one line for a human
  attributed_by why the subsystem was chosen when a precedence rule changed it
"""

import math
import os
import time
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from vnv import REPO_ROOT
from vnv.triage import parsers, RULES_FILE
import yaml

EVENT_TYPES = {
    # type: default subsystem
    'px4_mode_change': 'PX4 failsafe',
    'px4_failsafe_flag': 'PX4 failsafe',
    'node_failsafe': 'controller',
    'estimator_reset': 'estimator',
    'estimator_inconsistency': 'estimator',
    'setpoint_dropout': 'offboard link',
    'command_delay': 'offboard link',
    'thrust_saturation': 'controller',
    'tracking_excursion': 'controller',
    'rate_spike': 'controller',
    'rate_oscillation': 'controller',
    'recorder_stall': 'host timing',
    'clock_step': 'host timing',
    'loop_overrun': 'host timing',
    'px4_log_gap': 'host timing',
    'cpu_load': 'host timing',
    'analyzer_tracking': 'controller',
    'analyzer_lag': 'controller',
    'analyzer_oscillation': 'controller',
}

NAV_OFFBOARD = 14
ARMING_ARMED = 2

# failsafe_flags fields and the subsystem whose problem they report
FLAG_SUBSYSTEM = {
    'offboard_control_signal_lost': 'offboard link',
    'local_position_invalid': 'estimator',
    'local_position_invalid_relaxed': 'estimator',
    'local_altitude_invalid': 'estimator',
    'local_velocity_invalid': 'estimator',
    'global_position_invalid': 'estimator',
    'attitude_invalid': 'estimator',
    'angular_velocity_invalid': 'estimator',
}


def load_rules(path: Optional[str] = None) -> Dict:
    with open(path or RULES_FILE) as f:
        return yaml.safe_load(f)


# =========================================================================== pure helpers

def intervals_from_mask(t: Sequence[float], mask: Sequence[bool], merge_gap_s: float = 0.0,
                        min_duration_s: float = 0.0) -> List[Tuple[float, float, int, int]]:
    """Contiguous True runs of `mask` as (t0, t1, i0, i1) (inclusive indices).

    Runs separated by less than merge_gap_s are merged; runs shorter than
    min_duration_s (t1 - t0) are dropped.
    """
    t = np.asarray(t, dtype=float)
    m = np.asarray(mask, dtype=bool)
    if t.size == 0 or not m.any():
        return []
    d = np.diff(np.concatenate([[0], m.astype(int), [0]]))
    starts, ends = np.nonzero(d == 1)[0], np.nonzero(d == -1)[0] - 1
    runs = [[int(a), int(b)] for a, b in zip(starts, ends)]
    merged = [runs[0]]
    for a, b in runs[1:]:
        if t[a] - t[merged[-1][1]] < merge_gap_s:
            merged[-1][1] = b
        else:
            merged.append([a, b])
    out = []
    for a, b in merged:
        if t[b] - t[a] >= min_duration_s:
            out.append((float(t[a]), float(t[b]), a, b))
    return out


def classify_setpoint_gaps(recv_s: Sequence[float], pub_s: Sequence[float], gap_s: float,
                           clock_step_s: float, window: Optional[Tuple[float, float]] = None
                           ) -> List[Dict]:
    """Classify gaps in the setpoint stream using both clocks.

    recv_s  recorder receive time (host monotonic)       [s]
    pub_s   stamp the node put on the message (PX4 time)  [s]
    For consecutive samples i, i+1 with dr = recv gap and dp = stamp gap:
      dropout         dr > gap_s and dp > gap_s   the node really stopped publishing
      recorder_stall  dr > gap_s and dp <= gap_s  stamps stay periodic, the samples
                                                  arrive late in a burst (PR-003)
      clock_step      dr <= gap_s and |dp - dr| > clock_step_s  the time-sync offset
                                                  jumped, the stream itself is fine
    With a window (recorder time), only samples inside it count and a stream that
    starts late or stops early is a dropout at the window edge.
    """
    r = np.asarray(recv_s, dtype=float)
    p = np.asarray(pub_s, dtype=float)
    order = np.argsort(r)
    r, p = r[order], p[order]
    out: List[Dict] = []
    if window is not None:
        keep = (r >= window[0]) & (r <= window[1])
        r, p = r[keep], p[keep]
        if r.size == 0:
            return [{'kind': 'dropout', 't_recv': window[0], 'gap_recv_s': window[1] - window[0],
                     'gap_pub_s': math.nan, 'edge': True}]
        if r[0] - window[0] > gap_s:
            out.append({'kind': 'dropout', 't_recv': window[0], 'gap_recv_s': r[0] - window[0],
                        'gap_pub_s': math.nan, 'edge': True})
    dr, dp = np.diff(r), np.diff(p)
    for i in range(dr.size):
        kind = None
        if dr[i] > gap_s and dp[i] > gap_s:
            kind = 'dropout'
        elif dr[i] > gap_s:
            kind = 'recorder_stall'
        elif abs(dp[i] - dr[i]) > clock_step_s:
            kind = 'clock_step'
        if kind:
            out.append({'kind': kind, 't_recv': float(r[i]), 'gap_recv_s': float(dr[i]),
                        'gap_pub_s': float(dp[i]), 'edge': False})
    if window is not None and r.size and window[1] - r[-1] > gap_s:
        out.append({'kind': 'dropout', 't_recv': float(r[-1]), 'gap_recv_s': window[1] - r[-1],
                    'gap_pub_s': math.nan, 'edge': True})
    return out


def best_delay(t_cmd: np.ndarray, cmd: np.ndarray, t_rx: np.ndarray, rx: np.ndarray,
               lo_s: float, hi_s: float, step_s: float) -> Dict:
    """Shift d that best explains rx(t) = cmd(t - d) (least RMS difference).

    t_cmd, cmd: what the node computed (its own log), (N,) / (N, k)
    t_rx,  rx : what PX4 received and logged (ULog trajectory_setpoint), same clock.
    Returns delay_s, rms at the best shift, rms at zero shift, samples used.
    """
    t_cmd = np.asarray(t_cmd, dtype=float)
    cmd = np.asarray(cmd, dtype=float)
    t_rx = np.asarray(t_rx, dtype=float)
    rx = np.asarray(rx, dtype=float)
    if cmd.ndim == 1:
        cmd, rx = cmd[:, None], rx[:, None]
    nan = {'delay_s': math.nan, 'rms_best': math.nan, 'rms_zero': math.nan, 'samples': 0}
    if t_cmd.size < 4 or t_rx.size < 4:
        return nan
    sel = (t_rx - hi_s >= t_cmd[0]) & (t_rx - lo_s <= t_cmd[-1]) & np.all(np.isfinite(rx), 1)
    if sel.sum() < 4:
        return nan
    tr, xr = t_rx[sel], rx[sel]
    shifts = np.arange(lo_s, hi_s + step_s / 2, step_s)
    rms = np.empty(shifts.size)
    for i, d in enumerate(shifts):
        c = np.stack([np.interp(tr - d, t_cmd, cmd[:, k]) for k in range(cmd.shape[1])], 1)
        rms[i] = math.sqrt(float(np.mean(np.sum((c - xr) ** 2, 1))))
    j = int(np.argmin(rms))
    z = int(np.argmin(np.abs(shifts)))
    return {'delay_s': float(round(shifts[j], 6)), 'rms_best': float(rms[j]),
            'rms_zero': float(rms[z]), 'samples': int(sel.sum())}


def counter_steps(t: np.ndarray, counter: np.ndarray) -> np.ndarray:
    """Return the times at which an integer counter changes (EKF2 reset counters)."""
    c = np.asarray(counter)
    if c.size < 2:
        return np.array([])
    idx = np.nonzero(np.diff(c.astype(np.int64)) != 0)[0] + 1
    return np.asarray(t, dtype=float)[idx]


def window_mismatch(t: np.ndarray, z: np.ndarray, vz: np.ndarray, window_s: float,
                    valid: Optional[np.ndarray] = None) -> Dict[str, np.ndarray]:
    """Height / vertical-velocity consistency of an estimator output.

    For each window [t_i, t_i + window_s]: |integral of vz dt - (z_j - z_i)|.
    A consistent estimate keeps this small; a height that stays flat while vz says the
    vehicle climbs (PR-004) makes it large. Windows that contain an invalid sample
    (valid == False) are NaN. Also returns the largest sample gap inside each window.
    """
    t = np.asarray(t, dtype=float)
    z = np.asarray(z, dtype=float)
    vz = np.asarray(vz, dtype=float)
    n = t.size
    if n < 3:
        e = np.array([])
        return {'t0': e, 'mismatch': e, 'max_gap': e}
    integ = np.concatenate([[0.0], np.cumsum(0.5 * (vz[1:] + vz[:-1]) * np.diff(t))])
    j = np.searchsorted(t, t + window_s)
    ok = j < n
    i_idx = np.nonzero(ok)[0]
    j_idx = j[ok]
    mism = np.abs((integ[j_idx] - integ[i_idx]) - (z[j_idx] - z[i_idx]))
    dt = np.concatenate([np.diff(t), [0.0]])
    # largest gap in [i, j): sliding max via a simple loop over unique windows (n ~ 1e4)
    gaps = np.array([dt[a:b].max() if b > a else 0.0 for a, b in zip(i_idx, j_idx)])
    if valid is not None:
        bad = np.concatenate([[0], np.cumsum(~np.asarray(valid, dtype=bool))])
        has_bad = (bad[j_idx + 1] - bad[i_idx]) > 0
        mism = np.where(has_bad, np.nan, mism)
    return {'t0': t[i_idx], 'mismatch': mism, 'max_gap': gaps}


def rolling_rms(t: np.ndarray, x: np.ndarray, window_s: float, rate_hz: float = 50.0):
    """RMS of x over a centred window on a uniform grid (resampled at rate_hz)."""
    t = np.asarray(t, dtype=float)
    x = np.asarray(x, dtype=float)
    if t.size < 2:
        return t, x
    g = np.arange(t[0], t[-1], 1.0 / rate_hz)
    xg = np.interp(g, t, x)
    n = max(1, int(round(window_s * rate_hz)))
    c = np.cumsum(np.concatenate([[0.0], xg ** 2]))
    pad_l, pad_r = n // 2, n - 1 - n // 2
    idx = np.arange(g.size)
    lo = np.clip(idx - pad_l, 0, g.size)
    hi = np.clip(idx + pad_r + 1, 0, g.size)
    return g, np.sqrt((c[hi] - c[lo]) / np.maximum(hi - lo, 1))


def flag_onsets(t: np.ndarray, flags: Dict[str, np.ndarray]) -> List[Tuple[str, float]]:
    """(name, time) of every False -> True transition of the boolean flags.

    A flag that is True in its first sample and never clears is a configuration state
    (e.g. no RC / no GCS in SITL), not an event, and is skipped.
    """
    out = []
    for name, v in flags.items():
        v = np.asarray(v).astype(bool)
        if v.size < 2 or v.all():
            continue
        on = np.nonzero(v[1:] & ~v[:-1])[0] + 1
        out += [(name, float(t[i])) for i in on]
    return sorted(out, key=lambda x: x[1])


# =========================================================================== scan

class _Events:
    def __init__(self, t_ref: float):
        self.t_ref = t_ref
        self.items: List[Dict] = []

    def add(self, etype, severity, t_px4, duration_s, value, threshold, unit, detail,
            source, subsystem=None, **extra):
        rel = t_px4 - self.t_ref if np.isfinite(t_px4) and np.isfinite(self.t_ref) else math.nan
        e = {'type': etype, 'subsystem': subsystem or EVENT_TYPES[etype], 'severity': severity,
             't_first_bad_s': _r(t_px4), 't_rel_s': _r(rel), 'duration_s': _r(duration_s),
             'value': _r(value), 'threshold': _r(threshold), 'unit': unit, 'detail': detail,
             'source': source}
        e.update(extra)
        self.items.append(e)
        return e


def _r(x, nd=4):
    try:
        x = float(x)
    except (TypeError, ValueError):
        return None
    return round(x, nd) if math.isfinite(x) else None


def _nonfinite_none(d: Dict) -> Dict:
    return {k: (_r(v) if isinstance(v, (float, np.floating)) else v) for k, v in d.items()}


def scan_run(run_dir: str, rules: Optional[Dict] = None, analyzer: bool = True) -> Dict:
    """Run every detector on one run folder; returns the scan record (JSON-able)."""
    rules = rules or load_rules()
    t_start = time.perf_counter()
    run = parsers.load_run(run_dir)
    meta = run.meta
    entries = run.state_entries()
    win = run.streaming_window()
    t_ref = float(run.node_to_px4(entries['TAKEOFF'])) if 'TAKEOFF' in entries else math.nan
    ev = _Events(t_ref)
    stats: Dict = {}
    u = run.ulog
    air: List[Tuple[float, float]] = []
    if u is not None:
        air = parsers.airborne_intervals(u.get('vehicle_land_detected'))
        if not np.isfinite(t_ref) and air:
            ev.t_ref = t_ref = air[0][0]
    stats['airborne_s'] = _r(sum(b - a for a, b in air))

    if u is not None:
        _detect_modes(run, u, air, entries, ev, rules)
        _detect_estimator(u, air, ev, rules, stats)
        _detect_saturation(u, air, ev, rules, stats)
        _detect_rates(u, air, ev, rules, stats)
        _detect_host_ulog(u, air, ev, rules, stats)
        _detect_command_delay(run, u, ev, rules, stats)
    _detect_node_failsafe(run, ev)
    _detect_setpoints(run, win, ev, rules, stats)
    _detect_tracking(run, ev, rules, stats)
    _detect_loop(run, win, ev, rules, stats)
    checks = {}
    if analyzer:
        checks = _analyzer(run_dir, run, ev)
    attribute(ev.items)
    ev.items.sort(key=lambda e: (e['t_first_bad_s'] if e['t_first_bad_s'] is not None
                                 else math.inf))
    rel = os.path.relpath(os.path.abspath(run_dir), REPO_ROOT)
    return {
        'run': run.name, 'path': rel,
        'ulog': os.path.join(rel, 'px4.ulg') if u is not None else None,
        'scenario': meta.get('scenario'), 'controller': meta.get('controller'),
        'seed': meta.get('seed'),
        'px4_params_extra': parsers.extra_px4_params(meta), 'ended': meta.get('ended'),
        'started': meta.get('started'), 'rerun_command': parsers.rerun_command(meta),
        'takeoff_px4_s': _r(t_ref), 'stats': stats, 'analyzer': checks, 'events': ev.items,
        'bytes_read': run.bytes_read, 'scan_s': _r(time.perf_counter() - t_start, 3)}


# --------------------------------------------------------------------------- detectors

def _detect_modes(run, u, air, entries, ev, rules):
    vs = u.get('vehicle_status')
    ff = u.get('failsafe_flags')
    land_req = [entries[k] for k in ('LANDING', 'FAILSAFE_LAND') if k in entries]
    t_land_req = float(run.node_to_px4(min(land_req))) if land_req else math.inf
    msgs = [(t, m) for t, m in u.messages if '[failsafe]' in m]
    if vs is not None and len(vs['timestamp']):
        t = vs['timestamp'] / 1e6
        nav = vs['nav_state'].astype(int)
        armed = vs['arming_state'].astype(int) == ARMING_ARMED
        fs = vs['failsafe'].astype(bool)
        for i in range(1, t.size):
            if nav[i] == nav[i - 1] or not armed[i - 1] or nav[i - 1] != NAV_OFFBOARD:
                continue
            if t[i] >= t_land_req - rules['modes']['land_request_tolerance_s']:
                continue     # the node asked for the landing: expected
            near = [m for tm, m in msgs if abs(tm - t[i]) <= 1.0]
            ev.add('px4_mode_change', 'high', t[i], 0.0, nav[i], NAV_OFFBOARD, 'nav_state',
                   f'PX4 left OFFBOARD ({nav[i - 1]} -> {nav[i]}) while armed, before the node '
                   f'requested a landing; vehicle_status.failsafe={int(fs[i])}'
                   + (f'; log: {near[0]}' if near else ''), 'ulog')
    onsets = []
    if ff is not None and len(ff['timestamp']):
        t = ff['timestamp'] / 1e6
        flags = {k: v for k, v in ff.items() if k != 'timestamp' and not k.startswith('mode_req')
                 and np.asarray(v).dtype != np.float32}
        onsets = [(n, ti) for n, ti in flag_onsets(t, flags) if parsers.in_intervals([ti], air)[0]
                  # the node stops streaming on purpose once it has asked PX4 to land
                  and not (n == 'offboard_control_signal_lost' and ti >= t_land_req)]
    for name, ti in onsets:
        near = [m for tm, m in msgs if abs(tm - ti) <= 1.0]
        ev.add('px4_failsafe_flag', 'medium', ti, 0.0, 1, 0, 'flag',
               f'failsafe_flags.{name} set in flight' + (f'; log: {near[0]}' if near else ''),
               'ulog', subsystem=FLAG_SUBSYSTEM.get(name, 'PX4 failsafe'), flag=name)
    if not onsets:
        for tm, m in msgs:
            if parsers.in_intervals([tm], air)[0]:
                ev.add('px4_failsafe_flag', 'medium', tm, 0.0, 1, 0, 'message',
                       f'PX4 log message in flight: {m}', 'ulog')


def _detect_node_failsafe(run, ev):
    e = run.csv['events']
    if e.empty:
        return
    for t, text in zip(e['recv_time_s'].to_numpy(), e['event'].astype(str)):
        target = text.split('->', 1)[1].split(':', 1)[0].strip() if '->' in text else ''
        if target not in ('FAILSAFE_LAND', 'PX4_FAILSAFE', 'ABORTED') or text.startswith(
                ('FAILSAFE_LAND', 'PX4_FAILSAFE')):
            continue
        low = text.lower()
        sub = ('estimator' if 'position' in low else 'controller' if 'geofence' in low
               else 'PX4 failsafe' if 'px4' in low else 'controller')
        ev.add('node_failsafe', 'high', float(run.node_to_px4(t)), 0.0, 1, 0, 'event',
               f'node event: {text}', 'ros', subsystem=sub)


def _detect_estimator(u, air, ev, rules, stats):
    r = rules['estimator']
    lp = u.get('vehicle_local_position')
    if lp is None or not len(lp['timestamp']):
        return
    t = lp['timestamp'] / 1e6
    n_air = 0
    for k in ('xy_reset_counter', 'z_reset_counter', 'vxy_reset_counter', 'vz_reset_counter'):
        for ts in counter_steps(t, lp[k]):
            if parsers.in_intervals([ts], air)[0]:
                n_air += 1
                ev.add('estimator_reset', 'high', ts, 0.0, 1, 0, 'reset',
                       f'EKF2 {k.replace("_counter", "")} in flight', 'ulog', counter=k)
    stats['estimator_resets_in_flight'] = n_air
    va = u.get('vehicle_attitude')
    if va is not None and len(va['timestamp']):
        for ts in counter_steps(va['timestamp'] / 1e6, va['quat_reset_counter']):
            if parsers.in_intervals([ts], air)[0]:
                ev.add('estimator_reset', 'info', ts, 0.0, 1, 0, 'reset',
                       'EKF2 attitude (quaternion) reset in flight, e.g. in-flight yaw '
                       'alignment', 'ulog', counter='quat_reset_counter')
    # height / vertical velocity consistency
    ts = lp['timestamp_sample'] / 1e6 if 'timestamp_sample' in lp else t
    valid = parsers.in_intervals(ts, air)
    zc = lp['z_reset_counter'].astype(np.int64)
    valid &= np.concatenate([[True], np.diff(zc) == 0])
    wm = window_mismatch(ts, lp['z'], lp['vz'], r['window_s'], valid)
    med_dt = float(np.median(np.diff(ts))) if ts.size > 1 else math.nan
    stats['lpos_median_dt_s'] = _r(med_dt, 5)
    if wm['mismatch'].size == 0 or not np.isfinite(wm['mismatch']).any():
        stats['estimator_mismatch_max_m'] = None
        return
    stats['estimator_mismatch_max_m'] = _r(np.nanmax(wm['mismatch']))
    bad = np.nan_to_num(wm['mismatch'], nan=0.0) > r['max_mismatch_m']
    for t0, t1, a, b in intervals_from_mask(wm['t0'], bad, merge_gap_s=r['window_s']):
        seg = slice(a, b + 1)
        peak = float(np.nanmax(wm['mismatch'][seg]))
        gap = float(np.max(wm['max_gap'][seg]))
        stall = gap > r['stall_gap_factor'] * med_dt
        ev.add('estimator_inconsistency', 'medium', t0, t1 - t0 + r['window_s'], peak,
               r['max_mismatch_m'], 'm',
               f'integral of vz over {r["window_s"]:.0f} s differs from the height change by '
               f'{peak:.2f} m; largest ULog sample gap in the window {gap * 1e3:.0f} ms',
               'ulog', subsystem='host timing' if stall else 'estimator',
               attributed_by=('ULog sample gap > %.0f x median period (host stall)'
                              % r['stall_gap_factor']) if stall else '')


def _detect_saturation(u, air, ev, rules, stats):
    r = rules['saturation']
    th = u.get('vehicle_thrust_setpoint')
    if th is None or not len(th['timestamp']):
        return
    t = th['timestamp'] / 1e6
    thrust = np.sqrt(th['xyz[0]'] ** 2 + th['xyz[1]'] ** 2 + th['xyz[2]'] ** 2)
    thr_max = u.params.get('MPC_THR_MAX', 1.0)
    sat = thrust >= thr_max - r['thrust_tol']
    am = u.get('actuator_motors')
    if am is not None and len(am['timestamp']):
        cols = sorted((k for k in am if k.startswith('control[')), key=lambda k: int(k[8:-1]))
        mt = am['timestamp'] / 1e6
        mm = np.stack([np.interp(t, mt, np.nan_to_num(am[k], nan=0.0)) for k in cols], 1)
        sat |= mm.max(axis=1) >= r['motor_limit']
    a = parsers.in_intervals(t, air)
    sat &= a
    duty = float(sat.sum() / a.sum()) if a.any() else math.nan
    stats['saturation_duty'] = _r(duty)
    stats['mpc_thr_max'] = _r(thr_max)
    sev = 'high' if duty > r['high_duty'] else 'medium'
    ivs = intervals_from_mask(t, sat, r['merge_gap_s'], r['min_interval_s'])
    stats['saturation_intervals'] = len(ivs)
    for t0, t1, _, _ in ivs[:r['max_events']]:
        ev.add('thrust_saturation', sev, t0, t1 - t0, duty, r['high_duty'], 'duty',
               f'thrust at MPC_THR_MAX={thr_max:.2f} (or a motor >= {r["motor_limit"]}) for '
               f'{t1 - t0:.2f} s; run duty {duty * 100:.1f} % of airborne time', 'ulog')


def _detect_rates(u, air, ev, rules, stats):
    r = rules['rates']
    av = u.get('vehicle_angular_velocity')
    if av is None or not len(av['timestamp']):
        return
    t = av['timestamp'] / 1e6
    w = np.hypot(av['xyz[0]'], av['xyz[1]'])
    a = parsers.in_intervals(t, air)
    if not a.any():
        return
    stats['rate_xy_max_rad_s'] = _r(w[a].max())
    stats['rate_xy_p99_rad_s'] = _r(np.percentile(w[a], 99))
    for t0, t1, i0, i1 in intervals_from_mask(t, a & (w > r['spike_rad_s']), 1.0):
        peak = float(w[i0:i1 + 1].max())
        ev.add('rate_spike', 'high', t0, t1 - t0, peak, r['spike_rad_s'], 'rad/s',
               f'roll/pitch rate peak {peak:.2f} rad/s', 'ulog')
    g, rms = rolling_rms(t, np.where(a, w, 0.0), r['rms_window_s'])
    ga = parsers.in_intervals(g, [(x + r['rms_window_s'], y - r['rms_window_s'])
                                  for x, y in air])
    stats['rate_xy_rms_max_rad_s'] = _r(rms[ga].max()) if ga.any() else None
    for t0, t1, i0, i1 in intervals_from_mask(g, ga & (rms > r['sustained_rms_rad_s']), 1.0):
        peak = float(rms[i0:i1 + 1].max())
        ev.add('rate_oscillation', 'medium', t0, t1 - t0, peak, r['sustained_rms_rad_s'],
               'rad/s', f'{r["rms_window_s"]:.0f} s RMS of the roll/pitch rate up to '
               f'{peak:.2f} rad/s for {t1 - t0:.1f} s', 'ulog')


def _detect_host_ulog(u, air, ev, rules, stats):
    r = rules['host']
    lp = u.get('vehicle_local_position')
    if lp is not None and len(lp['timestamp']) > 2:
        t = lp['timestamp'] / 1e6
        dt = np.diff(t)
        med = float(np.median(dt))
        big = (dt > r['log_gap_factor'] * med) & parsers.in_intervals(t[:-1], air)
        stats['lpos_max_gap_s'] = _r(dt.max())
        for i in np.nonzero(big)[0]:
            ev.add('px4_log_gap', 'low', t[i], dt[i], dt[i], r['log_gap_factor'] * med, 's',
                   f'vehicle_local_position gap of {dt[i] * 1e3:.0f} ms in flight '
                   f'(median {med * 1e3:.1f} ms): the SITL instance stalled', 'ulog')
    for tm, m in u.messages:
        if 'time jump' in m:
            ev.add('clock_step', 'low', tm, 0.0, 1, 0, 'message', f'PX4: {m}', 'ulog')
    cl = u.get('cpuload')
    if cl is not None and len(cl['timestamp']):
        t = cl['timestamp'] / 1e6
        stats['cpuload_max'] = _r(cl['load'].max())
        for t0, t1, i0, i1 in intervals_from_mask(t, cl['load'] > r['cpu_load'], 1.0):
            peak = float(cl['load'][i0:i1 + 1].max())
            ev.add('cpu_load', 'medium', t0, t1 - t0, peak, r['cpu_load'], 'fraction',
                   f'PX4 cpuload up to {peak:.2f}', 'ulog')


def _detect_command_delay(run, u, ev, rules, stats):
    r = rules['command_delay']
    ts = u.get('trajectory_setpoint')
    s = run.csv['status']
    if ts is None or s.empty or not len(ts['timestamp']):
        return
    m = s['state'].isin(['TAKEOFF', 'MISSION']) & (s['px4_ts_us'] > 0)
    if m.sum() < 10:
        return
    ss = s[m]
    tn = parsers.node_px4_to_boot_s(run.csv['timesync'], ss['px4_ts_us'].to_numpy())
    ctrl = str(ss['controller'].iloc[0])
    cols = ['cvx', 'cvy', 'cvz'] if ctrl == 'mpc' else ['rvx', 'rvy', 'rvz']
    cmd = ss[cols].to_numpy()
    good = np.isfinite(tn)
    tn, cmd = tn[good], cmd[good]
    order = np.argsort(tn)
    tn, cmd = tn[order], cmd[order]
    t_rx = ts['timestamp'] / 1e6
    # trajectory_setpoint is NED; the node logs ENU: (x, y, z)_ENU = (y, x, -z)_NED
    rx = np.stack([ts['velocity[1]'], ts['velocity[0]'], -ts['velocity[2]']], 1)
    keep = t_rx > tn[0] + r['settle_s'] if tn.size else np.zeros(t_rx.shape, bool)
    bd = best_delay(tn, cmd, t_rx[keep], rx[keep], r['search_s'][0], r['search_s'][1],
                    r['step_s'])
    stats['command_delay'] = _nonfinite_none(bd)
    if bd['samples'] >= r['min_samples'] and bd['delay_s'] > r['max_delay_s']:
        ev.add('command_delay', 'high', float(tn[0]), float(tn[-1] - tn[0]), bd['delay_s'],
               r['max_delay_s'], 's',
               f'PX4 receives the velocity command {bd["delay_s"] * 1e3:.0f} ms after the node '
               f'computed it (RMS mismatch {bd["rms_best"]:.3f} at that shift vs '
               f'{bd["rms_zero"]:.3f} m/s unshifted, {bd["samples"]} ULog samples)', 'ulog+ros')


def _detect_setpoints(run, win, ev, rules, stats):
    r = rules['setpoints']
    sp = run.csv['setpoints']
    if sp.empty or win is None:
        return
    pub = sp['px4_timestamp_us'].to_numpy() / 1e6
    gaps = classify_setpoint_gaps(sp['recv_time_s'].to_numpy(), pub, r['gap_s'],
                                  r['clock_step_s'], win)
    counts = {'dropout': 0, 'recorder_stall': 0, 'clock_step': 0}
    for g in gaps:
        counts[g['kind']] += 1
        t_px4 = float(run.node_to_px4(g['t_recv']))
        if g['kind'] == 'dropout':
            gap = g['gap_pub_s'] if g['gap_pub_s'] == g['gap_pub_s'] else g['gap_recv_s']
            ev.add('setpoint_dropout', 'high' if gap >= r['dropout_high_s'] else 'medium',
                   t_px4, gap, gap, r['gap_s'], 's',
                   f'no setpoint published for {gap * 1e3:.0f} ms (node stamp and receive '
                   f'time agree)' + (' at the edge of the streaming window' if g['edge']
                                     else ''), 'ros')
        elif g['kind'] == 'recorder_stall':
            ev.add('recorder_stall', 'medium', t_px4, g['gap_recv_s'], g['gap_recv_s'],
                   r['gap_s'], 's',
                   f'recorder received nothing for {g["gap_recv_s"] * 1e3:.0f} ms while the '
                   f'node stamps stay {g["gap_pub_s"] * 1e3:.0f} ms apart (late burst)', 'ros')
        else:
            ev.add('clock_step', 'low', t_px4, 0.0, g['gap_pub_s'] - g['gap_recv_s'],
                   r['clock_step_s'], 's',
                   f'node PX4-time stamp stepped by {(g["gap_pub_s"] - g["gap_recv_s"]) * 1e3:.0f}'
                   f' ms between two setpoints (time-sync re-estimate)', 'ros')
    stats['setpoint_gaps'] = counts


def _detect_tracking(run, ev, rules, stats):
    r = rules['tracking']
    s = run.csv['status']
    if s.empty:
        return
    seg = s[s['state'] == r['phase']]
    if seg.empty:
        stats['tracking_max_error_m'] = None
        return
    t = seg['recv_time_s'].to_numpy()
    e = np.linalg.norm(seg[['px', 'py', 'pz']].to_numpy() - seg[['rx', 'ry', 'rz']].to_numpy(),
                       axis=1)
    stats['tracking_max_error_m'] = _r(np.nanmax(e))
    for t0, t1, i0, i1 in intervals_from_mask(t, e > r['max_error_m'], 0.1):
        peak = float(e[i0:i1 + 1].max())
        ev.add('tracking_excursion', 'high' if t1 - t0 >= r['high_min_duration_s'] else 'medium',
               float(run.node_to_px4(t0)), t1 - t0, peak, r['max_error_m'], 'm',
               f'|p - p_ref| above {r["max_error_m"]} m for {t1 - t0:.2f} s in {r["phase"]} '
               f'(peak {peak:.2f} m)', 'ros')


def _detect_loop(run, win, ev, rules, stats):
    r = rules['host']
    s = run.csv['status']
    if s.empty or win is None or 'loop_period_ms' not in s:
        return
    m = (s['recv_time_s'] >= win[0]) & (s['recv_time_s'] <= win[1])
    lp = s.loc[m, 'loop_period_ms'].to_numpy()
    t = s.loc[m, 'recv_time_s'].to_numpy()
    if lp.size == 0:
        return
    stats['loop_period_max_ms'] = _r(lp.max())
    for i in np.nonzero(lp > r['loop_overrun_ms'])[0]:
        ev.add('loop_overrun', 'medium', float(run.node_to_px4(t[i])), lp[i] / 1e3, lp[i],
               r['loop_overrun_ms'], 'ms',
               f'node control tick took {lp[i]:.0f} ms (nominal 20 ms)', 'ros')


def _analyzer(run_dir, run, ev):
    """Run the existing telemetry analyzer checks (frozen limits.yaml) as run-level events."""
    import sys
    p = os.path.join(REPO_ROOT, 'tools', 'telemetry_analyzer')
    if p not in sys.path:
        sys.path.insert(0, p)
    from telemetry_analyzer.analyze import analyze_run

    a = analyze_run(run_dir)
    out = {}
    t0 = float(run.node_to_px4(a.window[0])) if np.isfinite(a.window[0]) else math.nan
    for res in a.results:
        out[res.check] = {'verdict': res.verdict, 'value': _r(res.value), 'metric': res.metric}
        if res.verdict == 'FLAG' and res.check in ('tracking', 'lag', 'oscillation'):
            ev.add('analyzer_' + res.check, 'medium', t0,
                   a.window[1] - a.window[0], res.value, math.nan, res.metric,
                   f'analyzer {res.check}: {res.detail}', 'analyzer')
    return out


# --------------------------------------------------------------------------- attribution

def attribute(events: List[Dict]) -> None:
    """Root-cause precedence inside one run (documented in rules.yaml / README).

    1. A command delay is a cause; tracking / lag / oscillation symptoms in the same run
       are moved to 'offboard link'.
    2. Real setpoint dropouts likewise take the run's tracking symptoms.
    3. Thrust saturation keeps tracking symptoms at 'controller' (already the default).
    """
    types = {e['type'] for e in events if e['severity'] in ('medium', 'high')}
    symptoms = ('analyzer_tracking', 'analyzer_lag', 'analyzer_oscillation',
                'tracking_excursion')
    cause = None
    if 'command_delay' in types:
        cause = 'command_delay'
    elif 'setpoint_dropout' in types:
        cause = 'setpoint_dropout'
    if cause is None:
        return
    for e in events:
        if e['type'] in symptoms:
            e['subsystem'] = 'offboard link'
            e['attributed_by'] = f'secondary to {cause} in the same run'
