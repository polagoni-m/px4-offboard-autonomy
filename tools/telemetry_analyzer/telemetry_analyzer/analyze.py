"""Run every check on one recorded run and compare it with the configured limits."""

from dataclasses import dataclass, field
import math
import os
from typing import Dict, List, Optional

import numpy as np
from telemetry_analyzer import checks
from telemetry_analyzer.loaders import load_run, Run
import yaml

DEFAULT_LIMITS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                              'limits.yaml')
CHECKS = ('tracking', 'lag', 'oscillation', 'saturation', 'dropouts')
END_STATES = ('LANDING', 'FAILSAFE_LAND', 'PX4_FAILSAFE', 'ABORTED', 'COMPLETE')


@dataclass
class CheckResult:
    check: str
    verdict: str                  # OK | FLAG | N/A
    value: float
    limit: str
    metric: str
    detail: str = ''
    extra: Dict = field(default_factory=dict)


@dataclass
class Analysis:
    run: Run
    phase: str
    window: tuple
    results: List[CheckResult]
    series: Dict = field(default_factory=dict)   # data for the debrief plots

    @property
    def flags(self) -> List[str]:
        return [r.check for r in self.results if r.verdict == 'FLAG']

    @property
    def verdict(self) -> str:
        return 'ANOMALIES FLAGGED' if self.flags else 'NO ANOMALY FLAGGED'

    def result(self, name: str) -> Optional[CheckResult]:
        return next((r for r in self.results if r.check == name), None)


def load_limits(path: Optional[str] = None) -> Dict:
    with open(path or DEFAULT_LIMITS) as f:
        return yaml.safe_load(f)


def _entries(status) -> Dict[str, float]:
    out: Dict[str, float] = {}
    for t, s in zip(status['recv_time_s'].to_numpy(), status['state'].astype(str)):
        out.setdefault(s, float(t))
    return out


def _not_computable(check: str, metric: str, value: float, what: str) -> Optional[CheckResult]:
    """N/A result if the metric is NaN / inf (NaN in the logged data, constant signal).

    A NaN compares False against every limit, so without this a tracking or
    oscillation check would report OK on data it could not evaluate.
    """
    if value is None or not np.isfinite(value):
        return CheckResult(check, 'N/A', math.nan, '', metric, f'{what} not computable')
    return None


def analyze_run(run_dir: str, limits: Optional[Dict] = None) -> Analysis:
    lim = limits or load_limits()
    run = load_run(run_dir)
    rate = float(lim['sample_rate_hz'])
    s = run.status
    results: List[CheckResult] = []
    series: Dict = {}
    if s.empty:
        na = [CheckResult(c, 'N/A', math.nan, '', '', 'no status.csv data') for c in CHECKS]
        return Analysis(run, '', (math.nan, math.nan), na)

    entries = _entries(s)
    phase = next((p for p in lim['phases'] if p in entries),
                 next((p for p in lim['fallback_phases'] if p in entries), ''))
    seg = s[s['state'] == phase]
    t = seg['recv_time_s'].to_numpy()
    window = (float(t[0]), float(t[-1])) if t.size else (math.nan, math.nan)
    pos = seg[['px', 'py', 'pz']].to_numpy()
    ref = seg[['rx', 'ry', 'rz']].to_numpy()
    series.update(t=t, pos=pos, ref=ref, phase=phase, status=s, entries=entries)

    # --- tracking error (commanded vs measured position)
    c = lim['checks']['tracking']
    if t.size:
        ts = checks.tracking_error(pos, ref)
        na = (_not_computable('tracking', 'rmse_m', ts.rmse_m, 'tracking error')
              or _not_computable('tracking', 'rmse_m', ts.max_error_m, 'tracking error'))
        bad = ts.rmse_m > c['rmse_m'] or ts.max_error_m > c['max_error_m']
        results.append(na or CheckResult(
            'tracking', 'FLAG' if bad else 'OK', ts.rmse_m,
            f'RMSE <= {c["rmse_m"]} m and max <= {c["max_error_m"]} m', 'rmse_m',
            f'RMSE {ts.rmse_m:.3f} m, max {ts.max_error_m:.3f} m over {phase}',
            checks.as_dict(ts)))
    else:
        results.append(CheckResult('tracking', 'N/A', math.nan, '', 'rmse_m', 'no tracked phase'))

    # --- lag (cross-correlation of commanded vs measured velocity)
    c = lim['checks']['lag']
    if t.size > rate * 4:
        cols_c = ['rvx', 'rvy', 'rvz'] if c['signal'] == 'velocity' else ['rx', 'ry', 'rz']
        cols_m = ['vx', 'vy', 'vz'] if c['signal'] == 'velocity' else ['px', 'py', 'pz']
        g, cm = checks.resample(t, seg[cols_c].to_numpy(), rate)
        _, me = checks.resample(t, seg[cols_m].to_numpy(), rate)
        le = checks.estimate_lag(cm, me, rate, c['search_s'])
        bad = not (le.lag_s <= c['max_lag_s'])
        results.append(_not_computable('lag', 'lag_s', le.lag_s, 'lag') or CheckResult(
            'lag', 'FLAG' if bad else 'OK', le.lag_s, f'<= {c["max_lag_s"]} s', 'lag_s',
            f'measured {c["signal"]} lags the command by {le.lag_s * 1e3:.0f} ms '
            f'(peak correlation {le.peak_correlation:.2f})', checks.as_dict(le)))
        series['lag'] = le
    else:
        results.append(CheckResult('lag', 'N/A', math.nan, '', 'lag_s', 'segment too short'))

    # --- oscillation (spectral peak / zero crossings of the high-passed error)
    c = lim['checks']['oscillation']
    if t.size > rate * 4:
        g, err = checks.resample(t, pos - ref, rate)
        os_ = checks.oscillation(err, rate, tuple(c['band_hz']), c['hp_window_s'],
                                 c['peak_bw_hz'])
        bad = os_.hp_rms_m > c['max_hp_rms_m'] and os_.peak_fraction > c['min_peak_fraction']
        # A zero high-passed error has no spectral peak (peak share NaN): nothing oscillates.
        na = _not_computable('oscillation', 'hp_rms_m', os_.hp_rms_m, 'high-passed error')
        if na is None and os_.hp_rms_m > c['max_hp_rms_m']:
            na = _not_computable('oscillation', 'hp_rms_m', os_.peak_fraction, 'spectral peak')
        results.append(na or CheckResult(
            'oscillation', 'FLAG' if bad else 'OK', os_.hp_rms_m,
            f'flag if hp RMS > {c["max_hp_rms_m"]} m and peak share > {c["min_peak_fraction"]}',
            'hp_rms_m',
            f'high-passed error RMS {os_.hp_rms_m * 100:.1f} cm, peak {os_.peak_hz:.2f} Hz '
            f'holds {os_.peak_fraction * 100:.0f} % of in-band power, '
            f'zero-crossing rate {os_.zero_crossing_hz:.2f} Hz', checks.as_dict(os_)))
        series['osc'] = os_
        series['err_hp'] = (g, np.stack([checks.high_pass(err[:, i], rate, c['hp_window_s'])
                                         for i in range(3)], axis=1))
    else:
        results.append(CheckResult('oscillation', 'N/A', math.nan, '', 'hp_rms_m',
                                   'segment too short'))

    # --- actuator / thrust saturation (PX4 ULog)
    c = lim['checks']['saturation']
    u = run.ulog
    if u is not None and u.t_s.size:
        thr_max = u.params.get('MPC_THR_MAX', 1.0)
        air = u.airborne_mask(u.t_s)
        motors = None
        if u.motors.size:
            motors = np.stack([np.interp(u.t_s, u.motors_t_s, u.motors[:, i])
                               for i in range(u.motors.shape[1])], axis=1)
            motors = motors[air]
        sat = checks.saturation_duty(u.thrust[air], thr_max, motors, c['motor_limit'],
                                     c['thrust_tol'])
        bad = not (sat.duty <= c['max_duty'])
        results.append(_not_computable('saturation', 'saturation_duty', sat.duty,
                                       'saturation duty (no airborne samples)') or CheckResult(
            'saturation', 'FLAG' if bad else 'OK', sat.duty, f'<= {c["max_duty"]}',
            'saturation_duty',
            f'{sat.duty * 100:.1f} % of airborne time saturated (thrust at MPC_THR_MAX = '
            f'{thr_max:.2f}: {sat.thrust_duty * 100:.1f} %, motor >= {c["motor_limit"]}: '
            f'{sat.motor_duty * 100:.1f} %)', checks.as_dict(sat)))
        series.update(ulog=u, ulog_air=air, thr_max=thr_max)
    else:
        results.append(CheckResult('saturation', 'N/A', math.nan, '', 'saturation_duty',
                                   'no PX4 ULog (px4.ulg) in the run folder'))

    # --- setpoint dropouts (recorder receive times)
    c = lim['checks']['dropouts']
    sp = run.setpoints
    if not sp.empty and 'TAKEOFF' in entries:
        t0 = entries['TAKEOFF']
        ends = [entries[e] for e in END_STATES if e in entries and entries[e] > t0]
        t1 = min(ends) if ends else float(s['recv_time_s'].iloc[-1])
        ds = checks.dropouts(sp['recv_time_s'].to_numpy(), lim['setpoint_rate_hz'],
                             c['gap_factor'], (t0, t1))
        bad = ds.count > c['max_count']
        results.append(CheckResult(
            'dropouts', 'FLAG' if bad else 'OK', float(ds.count), f'<= {c["max_count"]} gaps',
            'dropout_count',
            f'{ds.count} gaps > {ds.gap_threshold_s * 1e3:.0f} ms (longest '
            f'{ds.longest_s * 1e3:.0f} ms, {ds.total_s:.2f} s missing) while streaming',
            checks.as_dict(ds)))
        series['setpoint_window'] = (t0, t1)
        series['dropouts'] = ds
    else:
        results.append(CheckResult('dropouts', 'N/A', math.nan, '', 'dropout_count',
                                   'no setpoints or no TAKEOFF'))
    return Analysis(run, phase, window, results, series)
