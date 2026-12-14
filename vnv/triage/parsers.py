"""Load one recorded run for triage: PX4 ULog topics (pyulog) and the recorder's CSV logs.

Clocks
  PX4 time     ULog timestamps, seconds since PX4 boot. Every event is reported on this
               clock ("first bad timestamp"), so it can be found directly in the ULog.
  recorder     recv_time_s in the CSV logs (host monotonic clock).
  node PX4     px4_ts_us / px4_timestamp_us written by the node: PX4 time as estimated by
               the uXRCE-DDS time sync, i.e. PX4 boot time minus estimated_offset_us
               (timesync.csv). The offset is re-estimated after WSL2 clock steps.

status.csv has, on every 50 Hz row, both the recorder time and the PX4 timestamp of the
position sample the node used, so recorder time -> PX4 time is a piecewise-linear map
through those pairs (node_to_px4).
"""

from dataclasses import dataclass, field
import json
import os
from typing import Dict, List, Optional, Tuple

import numpy as np
import pandas as pd

# ULog topics the detectors use (pyulog parses only these).
ULOG_TOPICS = [
    'vehicle_status', 'vehicle_local_position', 'vehicle_angular_velocity',
    'vehicle_attitude', 'vehicle_land_detected', 'vehicle_thrust_setpoint',
    'actuator_motors', 'trajectory_setpoint', 'failsafe_flags', 'cpuload',
]
CSV_FILES = ('status', 'setpoints', 'vehicle_status', 'events', 'timesync')
END_STATES = ('LANDING', 'FAILSAFE_LAND', 'PX4_FAILSAFE', 'ABORTED', 'COMPLETE')


@dataclass
class UlogTopics:
    path: str
    topics: Dict[str, Dict[str, np.ndarray]]
    params: Dict[str, float]
    messages: List[Tuple[float, str]]          # (PX4 time [s], text)

    def get(self, name: str) -> Optional[Dict[str, np.ndarray]]:
        return self.topics.get(name)


@dataclass
class RunData:
    path: str
    meta: Dict
    csv: Dict[str, pd.DataFrame]
    ulog: Optional[UlogTopics] = None
    bytes_read: int = 0
    map_t: np.ndarray = field(default_factory=lambda: np.array([]))   # recorder [s]
    map_px4: np.ndarray = field(default_factory=lambda: np.array([]))  # PX4 boot [s]

    @property
    def name(self) -> str:
        return os.path.basename(os.path.normpath(self.path))

    def node_to_px4(self, t_rec):
        """Map recorder time to PX4 boot time; NaN if no mapping is available."""
        t_rec = np.asarray(t_rec, dtype=float)
        if self.map_t.size < 2:
            return np.full(t_rec.shape, np.nan)
        return np.interp(t_rec, self.map_t, self.map_px4)

    def state_entries(self) -> Dict[str, float]:
        """First recorder time of every node state (status.csv)."""
        s = self.csv['status']
        out: Dict[str, float] = {}
        if s.empty:
            return out
        for t, st in zip(s['recv_time_s'].to_numpy(), s['state'].astype(str)):
            out.setdefault(st, float(t))
        return out

    def streaming_window(self) -> Optional[Tuple[float, float]]:
        """Recorder-time window in which the node streams tracking setpoints.

        Same definition as the analyzer's dropouts check: TAKEOFF entry to the first
        end state after it (or the end of the log).
        """
        e = self.state_entries()
        if 'TAKEOFF' not in e:
            return None
        t0 = e['TAKEOFF']
        ends = [e[k] for k in END_STATES if k in e and e[k] > t0]
        t1 = min(ends) if ends else float(self.csv['status']['recv_time_s'].iloc[-1])
        return t0, t1


def _csv(run_dir: str, name: str) -> Tuple[pd.DataFrame, int]:
    p = os.path.join(run_dir, f'{name}.csv')
    if os.path.isfile(p) and os.path.getsize(p) > 0:
        return pd.read_csv(p), os.path.getsize(p)
    return pd.DataFrame(), 0


def load_ulog(path: str, topics=ULOG_TOPICS) -> UlogTopics:
    from pyulog import ULog

    u = ULog(path, list(topics))
    data: Dict[str, Dict[str, np.ndarray]] = {}
    for d in u.data_list:
        if d.multi_id == 0:
            data[d.name] = d.data
    params = {k: float(v) for k, v in u.initial_parameters.items()}
    msgs = [(m.timestamp / 1e6, m.message.strip()) for m in u.logged_messages]
    return UlogTopics(path, data, params, msgs)


def px4_offsets(timesync: pd.DataFrame, node_ts_us: np.ndarray) -> np.ndarray:
    """estimated_offset_us in force at each node PX4 timestamp (last estimate before it)."""
    ts = timesync
    if ts.empty or 'estimated_offset_us' not in ts:
        return np.full(np.shape(node_ts_us), np.nan)
    ts = ts[ts['estimated_offset_us'] != 0]
    if ts.empty:
        return np.full(np.shape(node_ts_us), np.nan)
    stamps = ts['timestamp_us'].to_numpy().astype(np.int64)
    offs = ts['estimated_offset_us'].to_numpy().astype(np.int64)
    idx = np.clip(np.searchsorted(stamps, node_ts_us, side='right') - 1, 0, len(stamps) - 1)
    return offs[idx].astype(float)


def node_px4_to_boot_s(timesync: pd.DataFrame, node_ts_us) -> np.ndarray:
    """Node-side PX4 timestamps [us] -> PX4 boot time [s] (ULog clock)."""
    raw = np.asarray(node_ts_us).astype(np.int64)
    out = (raw.astype(float) + px4_offsets(timesync, raw)) / 1e6
    # stamps taken before the time sync converged are PX4 boot times, not synced ones;
    # they map to large negative values and are dropped
    return np.where((out > 0) & (out < MAX_BOOT_S), out, np.nan)


MAX_BOOT_S = 1e6


def load_run(run_dir: str, ulog: bool = True) -> RunData:
    meta: Dict = {}
    nbytes = 0
    mp = os.path.join(run_dir, 'run.json')
    if os.path.isfile(mp):
        with open(mp) as f:
            meta = json.load(f)
        nbytes += os.path.getsize(mp)
    csv = {}
    for name in CSV_FILES:
        csv[name], n = _csv(run_dir, name)
        nbytes += n
    run = RunData(run_dir, meta, csv)
    up = os.path.join(run_dir, 'px4.ulg')
    if ulog and os.path.isfile(up):
        run.ulog = load_ulog(up)
        nbytes += os.path.getsize(up)
    run.bytes_read = nbytes
    # recorder time -> PX4 boot time, through the status rows that carry a PX4 stamp
    s = csv['status']
    if not s.empty and 'px4_ts_us' in s:
        ok = s['px4_ts_us'] > 0
        if ok.sum() >= 2:
            t_rec = s.loc[ok, 'recv_time_s'].to_numpy()
            t_px4 = node_px4_to_boot_s(csv['timesync'], s.loc[ok, 'px4_ts_us'].to_numpy())
            good = np.isfinite(t_px4)
            if good.sum() >= 2:
                order = np.argsort(t_rec[good])
                run.map_t, run.map_px4 = t_rec[good][order], t_px4[good][order]
    return run


def airborne_intervals(ld: Optional[Dict[str, np.ndarray]]) -> List[Tuple[float, float]]:
    """[(t0, t1)] in PX4 time where vehicle_land_detected says not landed."""
    if ld is None or len(ld.get('timestamp', [])) == 0:
        return []
    t = ld['timestamp'] / 1e6
    landed = ld['landed'].astype(bool)
    out, start = [], None
    for ti, li in zip(t, landed):
        if not li and start is None:
            start = float(ti)
        elif li and start is not None:
            out.append((start, float(ti)))
            start = None
    if start is not None:
        out.append((start, float(t[-1])))
    return out


def in_intervals(t, intervals) -> np.ndarray:
    t = np.asarray(t, dtype=float)
    m = np.zeros(t.shape, dtype=bool)
    for a, b in intervals:
        m |= (t >= a) & (t <= b)
    return m


def rerun_command(meta: Dict, out_dir: str = 'runs/repro') -> str:
    """Return the run_experiments command that re-flies this run.

    Scenario, controller, seed and any extra PX4 overrides recorded in run.json.
    """
    if not meta:
        return ''
    cmd = (f'ros2 run px4_offboard_eval run_experiments --out {out_dir} '
           f'--scenario {meta.get("scenario", "nominal")} '
           f'--controllers {meta.get("controller", "?")} --seeds {meta.get("seed", "?")}')
    extra = extra_px4_params(meta)
    if extra:
        cmd += f' --px4-params "{extra}"'
    return cmd


BASE_PX4_PARAMS = ('COM_OBL_RC_ACT=4', 'NAV_DLL_ACT=0')   # every run gets these
SCENARIO_PX4_PARAMS = {   # overrides that the scenario itself sets (run_experiments.py)
    'fault_gain': ('MPC_XY_VEL_P_ACC=6.0',),
    'fault_thrust': ('MPC_THR_MAX=0.75',),
    'fault_thrust_mild': ('MPC_THR_MAX=0.78',),
}


def extra_px4_params(meta: Dict) -> str:
    """PX4 overrides in run.json beyond the base set and the scenario's own ones."""
    for arg in meta.get('launch_args', []):
        if arg.startswith('px4_params:='):
            items = arg.split(':=', 1)[1].split()
            skip = set(BASE_PX4_PARAMS) | set(SCENARIO_PX4_PARAMS.get(meta.get('scenario'), ()))
            return ' '.join(i for i in items if i not in skip)
    return ''
