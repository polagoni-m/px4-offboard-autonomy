"""Metrics for recorded offboard runs.

Pure functions on numpy arrays / pandas frames, so they are unit tested
without ROS. The recorder (recorder.py) produces the CSV files read by
`load_run`; see `summarize_run` for the definition of every metric.
"""

from dataclasses import asdict, dataclass
import json
import math
import os
from typing import Dict, Iterable, List, Optional

import numpy as np
import pandas as pd

TERMINAL_STATES = ('COMPLETE', 'ABORTED')


def tracking_errors(position: np.ndarray, reference: np.ndarray) -> np.ndarray:
    """Euclidean error per sample; inputs are (N, 3)."""
    position = np.asarray(position, dtype=float)
    reference = np.asarray(reference, dtype=float)
    if position.shape != reference.shape or position.ndim != 2 or position.shape[1] != 3:
        raise ValueError('position and reference must both be (N, 3)')
    return np.linalg.norm(position - reference, axis=1)


def rmse(errors: Iterable[float]) -> float:
    e = np.asarray(list(errors), dtype=float)
    if e.size == 0:
        return float('nan')
    return float(np.sqrt(np.mean(e ** 2)))


def max_error(errors: Iterable[float]) -> float:
    e = np.asarray(list(errors), dtype=float)
    return float(np.max(e)) if e.size else float('nan')


@dataclass
class RateStats:
    """Statistics of a periodic message stream from its arrival times."""

    count: int
    mean_rate_hz: float
    mean_period_ms: float
    std_period_ms: float          # jitter (standard deviation of the period)
    p99_abs_dev_ms: float         # 99th percentile of |period - nominal|
    max_period_ms: float
    nominal_period_ms: float


def rate_and_jitter(times_s: Iterable[float], nominal_hz: float) -> RateStats:
    """Rate and jitter of a stream given arrival times in seconds (monotonic)."""
    t = np.asarray(list(times_s), dtype=float)
    nominal_ms = 1000.0 / nominal_hz
    if t.size < 2:
        nan = float('nan')
        return RateStats(int(t.size), nan, nan, nan, nan, nan, nominal_ms)
    dt_ms = np.diff(t) * 1000.0
    if np.any(dt_ms < 0):
        raise ValueError('arrival times must be non-decreasing')
    mean_ms = float(np.mean(dt_ms))
    return RateStats(
        count=int(t.size),
        mean_rate_hz=1000.0 / mean_ms if mean_ms > 0 else float('inf'),
        mean_period_ms=mean_ms,
        std_period_ms=float(np.std(dt_ms)),
        p99_abs_dev_ms=float(np.percentile(np.abs(dt_ms - nominal_ms), 99)),
        max_period_ms=float(np.max(dt_ms)),
        nominal_period_ms=nominal_ms,
    )


@dataclass
class LatencyStats:
    count: int
    mean_ms: float
    median_ms: float
    p95_ms: float
    p99_ms: float
    max_ms: float
    min_ms: float


def latency_stats(latency_ms: Iterable[float]) -> LatencyStats:
    x = np.asarray(list(latency_ms), dtype=float)
    x = x[np.isfinite(x)]
    if x.size == 0:
        nan = float('nan')
        return LatencyStats(0, nan, nan, nan, nan, nan, nan)
    return LatencyStats(
        count=int(x.size),
        mean_ms=float(np.mean(x)),
        median_ms=float(np.median(x)),
        p95_ms=float(np.percentile(x, 95)),
        p99_ms=float(np.percentile(x, 99)),
        max_ms=float(np.max(x)),
        min_ms=float(np.min(x)),
    )


def filter_sync_outliers(latency_ms, threshold_ms: float = 50.0):
    """Drop samples taken while the uXRCE-DDS time sync was re-converging.

    The latency is computed across two clocks (PX4 time shifted by the
    client's time-sync offset vs. the host system clock). When the PX4 time
    synchroniser detects a "time jump" it resets, and for several seconds the
    offset is wrong by up to ~2 s, which shows up as a plateau of huge (or
    negative) "latencies". Those samples say nothing about transport delay, so
    samples more than `threshold_ms` from the run median are excluded and the
    excluded fraction is reported alongside the statistics.
    Returns (kept_samples, excluded_fraction).
    """
    x = np.asarray(latency_ms, dtype=float)
    x = x[np.isfinite(x)]
    if x.size == 0:
        return x, float('nan')
    keep = np.abs(x - np.median(x)) <= threshold_ms
    return x[keep], float(1.0 - keep.mean())


MAX_SYNC_OUTLIER_FRACTION = 0.5


def sync_valid(stats: LatencyStats, excluded_fraction: float = 0.0) -> bool:
    """Return True if the one-way latency of a run is usable.

    A negative median is physically impossible, and if more than half of the
    samples were excluded as time-sync outliers the run median itself sits on
    a mis-synchronised plateau, so the filter around it is meaningless.
    """
    if not (np.isfinite(stats.median_ms) and stats.median_ms >= 0.0):
        return False
    return bool(not np.isfinite(excluded_fraction) or
                excluded_fraction <= MAX_SYNC_OUTLIER_FRACTION)


def state_entry_times(times_s: np.ndarray, states: List[str]) -> Dict[str, float]:
    """First time each state name appears in the sequence."""
    entries: Dict[str, float] = {}
    for t, s in zip(times_s, states):
        if s not in entries:
            entries[s] = float(t)
    return entries


def phase_mask(states: pd.Series, phase: str) -> np.ndarray:
    return (states == phase).to_numpy()


def load_run(run_dir: str) -> Dict[str, pd.DataFrame]:
    """Load the CSV files written by the recorder into data frames."""
    frames = {}
    for name in ('status', 'setpoints', 'vehicle_status', 'timesync', 'events'):
        path = os.path.join(run_dir, f'{name}.csv')
        if os.path.isfile(path) and os.path.getsize(path) > 0:
            frames[name] = pd.read_csv(path)
        else:
            frames[name] = pd.DataFrame()
    meta_path = os.path.join(run_dir, 'run.json')
    frames['meta'] = json.load(open(meta_path)) if os.path.isfile(meta_path) else {}
    return frames


def summarize_run(run_dir: str, control_rate_hz: float = 50.0) -> Dict[str, object]:
    """Compute all per-run metrics.

    Tracking metrics use the MISSION phase only (the part flown on the
    minimum-snap waypoint trajectory); TAKEOFF is reported separately.
    Times are from the recorder's / node's clocks:
      * completion time: TAKEOFF entry (armed) -> COMPLETE (landed, disarmed)
      * mission time:    MISSION entry -> LANDING entry
      * control-loop period: node steady clock between control ticks
      * setpoint stream: recorder receipt times of /fmu/in/trajectory_setpoint
      * latency: node system-clock receipt time minus the uXRCE-DDS-synchronised
        PX4 timestamp of vehicle_local_position
    """
    data = load_run(run_dir)
    status = data['status']
    out: Dict[str, object] = dict(data['meta'])
    out['run_dir'] = os.path.basename(os.path.normpath(run_dir))
    if status.empty:
        out['final_state'] = 'NO_DATA'
        return out

    t = status['recv_time_s'].to_numpy()
    states = status['state'].astype(str).tolist()
    out['final_state'] = states[-1]
    out['success'] = states[-1] == 'COMPLETE'
    entries = state_entry_times(t, states)
    if 'TAKEOFF' in entries and 'COMPLETE' in entries:
        out['completion_time_s'] = entries['COMPLETE'] - entries['TAKEOFF']
    if 'MISSION' in entries and 'LANDING' in entries:
        out['mission_time_s'] = entries['LANDING'] - entries['MISSION']

    pos = status[['px', 'py', 'pz']].to_numpy()
    ref = status[['rx', 'ry', 'rz']].to_numpy()
    for phase in ('MISSION', 'TAKEOFF'):
        m = phase_mask(status['state'], phase)
        if m.any():
            e = tracking_errors(pos[m], ref[m])
            key = phase.lower()
            out[f'{key}_rmse_m'] = rmse(e)
            out[f'{key}_max_error_m'] = max_error(e)
            out[f'{key}_samples'] = int(m.sum())
    m = phase_mask(status['state'], 'MISSION')
    if m.any():
        exy = np.linalg.norm(pos[m, :2] - ref[m, :2], axis=1)
        ez = np.abs(pos[m, 2] - ref[m, 2])
        out['mission_rmse_xy_m'] = rmse(exy)
        out['mission_rmse_z_m'] = rmse(ez)
        if 'solve_time_ms' in status:
            st = status.loc[m, 'solve_time_ms'].to_numpy()
            if np.any(st > 0):
                out['mpc_solve_mean_ms'] = float(np.mean(st))
                out['mpc_solve_p99_ms'] = float(np.percentile(st, 99))
                out['mpc_solve_max_ms'] = float(np.max(st))
                out['mpc_solved_fraction'] = float(status.loc[m, 'solver_ok'].astype(bool).mean())

    loop = status['loop_period_ms'].to_numpy()
    loop = loop[loop > 0]
    if loop.size:
        nominal = 1000.0 / control_rate_hz
        out['loop_period_mean_ms'] = float(np.mean(loop))
        out['loop_period_std_ms'] = float(np.std(loop))
        out['loop_period_p99_abs_dev_ms'] = float(np.percentile(np.abs(loop - nominal), 99))
        out['loop_period_max_ms'] = float(np.max(loop))

    # Setpoint stream: only the window in which the node must stream
    # (TAKEOFF entry -> LANDING entry); outside it the stream is stopped on purpose.
    sp = data['setpoints']
    if not sp.empty and 'TAKEOFF' in entries:
        t_end = entries.get('LANDING', float(t[-1]))
        rt = np.sort(sp['recv_time_s'].to_numpy())
        rt = rt[(rt >= entries['TAKEOFF']) & (rt <= t_end)]
        rs = rate_and_jitter(rt, control_rate_hz)
        for k, v in asdict(rs).items():
            out[f'setpoint_{k}'] = v

    # Latency of vehicle_local_position: one value per new PX4 sample.
    fresh = status.drop_duplicates(subset=['px4_ts_us'])
    fresh = fresh[fresh['px4_ts_us'] > 0]
    if not fresh.empty:
        lat, excluded = filter_sync_outliers(fresh['latency_ms'].to_numpy())
        ls = latency_stats(lat)
        out['latency_raw_median_ms'] = ls.median_ms
        out['latency_sync_outlier_fraction'] = excluded
        # A negative median one-way latency is physically impossible, and a
        # run with most samples excluded has no trustworthy median: in both
        # cases the time-sync offset was wrong for most of the run, so the
        # run's one-way numbers are withheld (command RTT below is unaffected).
        valid = sync_valid(ls, excluded)
        out['latency_sync_valid'] = valid
        for k, v in asdict(ls).items():
            out[f'latency_{k}'] = v if valid else math.nan

    # VehicleCommand -> VehicleCommandAck round trip (host steady clock only).
    if 'command_rtt_ms' in status:
        rtt = status['command_rtt_ms'].to_numpy()
        rtt = rtt[rtt >= 0]
        out['command_rtt_count'] = int(rtt.size)
        if rtt.size:
            out['command_rtt_median_ms'] = float(np.median(rtt))
            out['command_rtt_max_ms'] = float(np.max(rtt))

    vs = data['vehicle_status']
    if not vs.empty:
        out['nav_states_seen'] = sorted(int(x) for x in vs['nav_state'].unique())
    return out


def aggregate(summaries: List[Dict[str, object]], keys: List[str],
              group_key: str = 'controller') -> pd.DataFrame:
    """Mean and standard deviation of `keys` per group (e.g. controller)."""
    df = pd.DataFrame(summaries)
    rows = []
    for name, g in df.groupby(group_key, sort=False):
        row = {group_key: name, 'runs': int(len(g))}
        if 'success' in g:
            row['successes'] = int(g['success'].fillna(False).astype(bool).sum())
        for k in keys:
            if k in g:
                vals = pd.to_numeric(g[k], errors='coerce').dropna()
                row[f'{k}_mean'] = float(vals.mean()) if len(vals) else math.nan
                row[f'{k}_std'] = float(vals.std(ddof=1)) if len(vals) > 1 else math.nan
        rows.append(row)
    return pd.DataFrame(rows)


def format_mean_std(mean: float, std: Optional[float], digits: int = 3) -> str:
    if mean is None or (isinstance(mean, float) and math.isnan(mean)):
        return 'n/a'
    if std is None or (isinstance(std, float) and math.isnan(std)):
        return f'{mean:.{digits}f}'
    return f'{mean:.{digits}f} ± {std:.{digits}f}'
