import csv
import json
import math
import os

import numpy as np
from px4_offboard_eval import metrics
from px4_offboard_eval.schema import STATUS_FIELDS
import pytest


def test_tracking_errors_and_rmse():
    pos = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 3.0, 4.0]])
    ref = np.zeros((3, 3))
    e = metrics.tracking_errors(pos, ref)
    np.testing.assert_allclose(e, [0.0, 1.0, 5.0])
    assert metrics.rmse(e) == pytest.approx(math.sqrt((0 + 1 + 25) / 3))
    assert metrics.max_error(e) == 5.0


def test_tracking_errors_shape_check():
    with pytest.raises(ValueError):
        metrics.tracking_errors(np.zeros((3, 2)), np.zeros((3, 2)))
    with pytest.raises(ValueError):
        metrics.tracking_errors(np.zeros((3, 3)), np.zeros((4, 3)))


def test_empty_inputs_give_nan():
    assert math.isnan(metrics.rmse([]))
    assert math.isnan(metrics.max_error([]))
    assert metrics.latency_stats([]).count == 0
    assert metrics.rate_and_jitter([1.0], 50.0).count == 1


def test_rate_and_jitter_perfect_stream():
    t = np.arange(0, 10, 0.02)
    rs = metrics.rate_and_jitter(t, 50.0)
    assert rs.mean_rate_hz == pytest.approx(50.0, rel=1e-9)
    assert rs.std_period_ms == pytest.approx(0.0, abs=1e-9)
    assert rs.p99_abs_dev_ms == pytest.approx(0.0, abs=1e-9)
    assert rs.max_period_ms == pytest.approx(20.0)


def test_rate_and_jitter_with_gap_and_noise():
    rng = np.random.default_rng(0)
    periods = 0.02 + rng.normal(0, 0.001, 1000)
    periods[500] = 0.2  # one 200 ms gap
    t = np.concatenate([[0.0], np.cumsum(periods)])
    rs = metrics.rate_and_jitter(t, 50.0)
    assert rs.max_period_ms == pytest.approx(200.0, rel=1e-6)
    assert 0.9 < rs.std_period_ms < 7.0
    assert rs.mean_rate_hz < 50.0


def test_rate_and_jitter_rejects_unsorted():
    with pytest.raises(ValueError):
        metrics.rate_and_jitter([0.0, 0.1, 0.05], 50.0)


def test_latency_stats_ignores_non_finite():
    ls = metrics.latency_stats([1.0, 2.0, 3.0, float('nan'), float('inf')])
    assert ls.count == 3
    assert ls.mean_ms == pytest.approx(2.0)
    assert ls.median_ms == pytest.approx(2.0)
    assert ls.max_ms == 3.0
    assert ls.min_ms == 1.0


def test_filter_sync_outliers():
    lat = np.concatenate([np.full(90, 4.0), np.full(10, 1900.0)])
    kept, frac = metrics.filter_sync_outliers(lat)
    assert kept.size == 90
    assert frac == pytest.approx(0.1)
    kept, frac = metrics.filter_sync_outliers([])
    assert kept.size == 0


def test_state_entry_times():
    t = np.array([0.0, 1.0, 2.0, 3.0, 4.0])
    s = ['PREFLIGHT', 'TAKEOFF', 'TAKEOFF', 'MISSION', 'COMPLETE']
    e = metrics.state_entry_times(t, s)
    assert e == {'PREFLIGHT': 0.0, 'TAKEOFF': 1.0, 'MISSION': 3.0, 'COMPLETE': 4.0}


def _write_synthetic_run(run_dir, offset=0.1):
    """Synthetic run: 2 s takeoff, 4 s mission with a constant error, landing."""
    os.makedirs(run_dir, exist_ok=True)
    with open(os.path.join(run_dir, 'run.json'), 'w') as f:
        json.dump({'controller': 'mpc', 'seed': 1}, f)
    rows = []
    t = 0.0
    phases = [('TAKEOFF', 100), ('MISSION', 200), ('LANDING', 50), ('COMPLETE', 10)]
    k = 0
    for state, n in phases:
        for _ in range(n):
            row = dict.fromkeys(STATUS_FIELDS, 0)
            row.update({'recv_time_s': t, 'state': state, 'controller': 'mpc',
                        'px': 1.0 + (offset if state == 'MISSION' else 0.0), 'py': 2.0, 'pz': 3.0,
                        'rx': 1.0, 'ry': 2.0, 'rz': 3.0,
                        'px4_ts_us': 1000 + 2 * (k // 2), 'latency_ms': 1.5,
                        'loop_period_ms': 20.0, 'solve_time_ms': 0.4 if state == 'MISSION' else 0,
                        'solver_ok': 1})
            rows.append(row)
            t += 0.02
            k += 1
    with open(os.path.join(run_dir, 'status.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=STATUS_FIELDS)
        w.writeheader()
        w.writerows(rows)
    with open(os.path.join(run_dir, 'setpoints.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['recv_time_s', 'px4_timestamp_us'])
        for i in range(300):
            w.writerow([i * 0.02, i])


def test_summarize_run_synthetic(tmp_path):
    run_dir = str(tmp_path / 'run')
    _write_synthetic_run(run_dir, offset=0.1)
    s = metrics.summarize_run(run_dir)
    assert s['controller'] == 'mpc'
    assert s['final_state'] == 'COMPLETE'
    assert s['success'] is True
    assert s['mission_rmse_m'] == pytest.approx(0.1)
    assert s['mission_max_error_m'] == pytest.approx(0.1)
    assert s['takeoff_rmse_m'] == pytest.approx(0.0)
    assert s['mission_time_s'] == pytest.approx(200 * 0.02)
    assert s['completion_time_s'] == pytest.approx(350 * 0.02)
    assert s['setpoint_mean_rate_hz'] == pytest.approx(50.0)
    assert s['latency_median_ms'] == pytest.approx(1.5)
    # px4 timestamps repeat in pairs; only unique samples are counted.
    assert s['latency_count'] == 180
    assert s['latency_sync_outlier_fraction'] == 0.0
    assert s['mpc_solve_mean_ms'] == pytest.approx(0.4)
    assert s['loop_period_mean_ms'] == pytest.approx(20.0)


def test_summarize_missing_run(tmp_path):
    s = metrics.summarize_run(str(tmp_path))
    assert s['final_state'] == 'NO_DATA'


def test_aggregate_mean_std(tmp_path):
    summaries = [
        {'controller': 'a', 'success': True, 'mission_rmse_m': 0.1},
        {'controller': 'a', 'success': True, 'mission_rmse_m': 0.3},
        {'controller': 'b', 'success': False, 'mission_rmse_m': 0.5},
    ]
    df = metrics.aggregate(summaries, ['mission_rmse_m'])
    a = df[df.controller == 'a'].iloc[0]
    assert a['runs'] == 2 and a['successes'] == 2
    assert a['mission_rmse_m_mean'] == pytest.approx(0.2)
    assert a['mission_rmse_m_std'] == pytest.approx(math.sqrt(0.02))
    b = df[df.controller == 'b'].iloc[0]
    assert b['successes'] == 0 and math.isnan(b['mission_rmse_m_std'])


def test_format_mean_std():
    assert metrics.format_mean_std(0.12345, 0.01) == '0.123 ± 0.010'
    assert metrics.format_mean_std(float('nan'), 0.1) == 'n/a'
    assert metrics.format_mean_std(1.0, float('nan'), 1) == '1.0'


def test_sync_valid_rejects_negative_median():
    good = metrics.latency_stats([3.0, 4.0, 5.0])
    bad = metrics.latency_stats([-52.0, -50.0, -49.0])
    assert metrics.sync_valid(good)
    assert not metrics.sync_valid(bad)


def test_sync_valid_rejects_mostly_excluded_run():
    good = metrics.latency_stats([3.0, 4.0, 5.0])
    assert metrics.sync_valid(good, 0.44)
    assert not metrics.sync_valid(good, 0.8)
