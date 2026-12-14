"""Load a recorded run: the recorder's CSV logs and, if present, PX4's ULog.

CSV (written by px4_offboard_eval's recorder, monotonic receive times):
  status.csv          50 Hz controller status: state, position, reference, commands
  setpoints.csv       receive time of every /fmu/in/trajectory_setpoint
  vehicle_status.csv  PX4 nav_state / arming_state
  events.csv          controller state transitions and test-input events
  run.json            scenario, controller, seed, how the run ended
ULog (px4.ulg, copied from the PX4 SITL working directory by run_experiments):
  vehicle_thrust_setpoint, actuator_motors, vehicle_land_detected, parameters
"""

from dataclasses import dataclass, field
import json
import os
from typing import Dict, Optional

import numpy as np
import pandas as pd


@dataclass
class UlogData:
    path: str
    t_s: np.ndarray                      # thrust setpoint times [s, PX4 boot time]
    thrust: np.ndarray                   # |collective thrust setpoint|, normalised
    motors_t_s: np.ndarray
    motors: np.ndarray                   # (N, m) normalised motor commands
    airborne_intervals: list             # [(t0, t1), ...] from vehicle_land_detected
    params: Dict[str, float] = field(default_factory=dict)

    def airborne_mask(self, t: np.ndarray) -> np.ndarray:
        m = np.zeros(t.shape, dtype=bool)
        for a, b in self.airborne_intervals:
            m |= (t >= a) & (t <= b)
        return m


@dataclass
class Run:
    path: str
    meta: Dict
    status: pd.DataFrame
    setpoints: pd.DataFrame
    vehicle_status: pd.DataFrame
    events: pd.DataFrame
    ulog: Optional[UlogData] = None

    @property
    def name(self) -> str:
        return os.path.basename(os.path.normpath(self.path))


def _csv(run_dir: str, name: str) -> pd.DataFrame:
    p = os.path.join(run_dir, f'{name}.csv')
    if os.path.isfile(p) and os.path.getsize(p) > 0:
        return pd.read_csv(p)
    return pd.DataFrame()


def load_run(run_dir: str, ulog: bool = True) -> Run:
    meta = {}
    mp = os.path.join(run_dir, 'run.json')
    if os.path.isfile(mp):
        with open(mp) as f:
            meta = json.load(f)
    run = Run(run_dir, meta, _csv(run_dir, 'status'), _csv(run_dir, 'setpoints'),
              _csv(run_dir, 'vehicle_status'), _csv(run_dir, 'events'))
    up = os.path.join(run_dir, 'px4.ulg')
    if ulog and os.path.isfile(up):
        run.ulog = load_ulog(up)
    return run


def _topic(ulog, name, instance=0):
    for d in ulog.data_list:
        if d.name == name and d.multi_id == instance:
            return d.data
    return None


def load_ulog(path: str) -> UlogData:
    """Thrust, motor commands, landed state and parameters from a PX4 ULog."""
    from pyulog import ULog  # optional dependency, only needed for ULog input

    topics = ['vehicle_thrust_setpoint', 'actuator_motors', 'vehicle_land_detected']
    u = ULog(path, topics)
    th = _topic(u, 'vehicle_thrust_setpoint')
    if th is not None:
        t = th['timestamp'] / 1e6
        thrust = np.sqrt(th['xyz[0]'] ** 2 + th['xyz[1]'] ** 2 + th['xyz[2]'] ** 2)
    else:
        t, thrust = np.array([]), np.array([])
    am = _topic(u, 'actuator_motors')
    if am is not None:
        mt = am['timestamp'] / 1e6
        cols = sorted((k for k in am if k.startswith('control[')),
                      key=lambda k: int(k[8:-1]))
        motors = np.stack([am[k] for k in cols], axis=1).astype(float)
    else:
        mt, motors = np.array([]), np.zeros((0, 0))
    ld = _topic(u, 'vehicle_land_detected')
    intervals = []
    if ld is not None:
        lt = ld['timestamp'] / 1e6
        landed = ld['landed'].astype(bool)
        start = None
        for ti, li in zip(lt, landed):
            if not li and start is None:
                start = ti
            elif li and start is not None:
                intervals.append((start, ti))
                start = None
        if start is not None:
            intervals.append((start, float(lt[-1])))
    params = {k: float(v) for k, v in u.initial_parameters.items()}
    return UlogData(path, t, thrust, mt, motors, intervals, params)
