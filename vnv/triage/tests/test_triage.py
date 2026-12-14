"""Unit tests of the log triage.

Parsers, detectors on synthetic signals, clustering, report generation and scoring.
No SITL data needed.
"""

import json
import math
import os
import sys

import numpy as np
import pandas as pd
import pytest

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))))
if REPO not in sys.path:
    sys.path.insert(0, REPO)

from vnv import requirements as vreq  # noqa: E402
from vnv.triage import cluster as tcl  # noqa: E402
from vnv.triage import detectors as det  # noqa: E402
from vnv.triage import evaluate as tev  # noqa: E402
from vnv.triage import parsers  # noqa: E402
from vnv.triage import report  # noqa: E402

RULES = det.load_rules()
OFFSET_US = -1_000_000_000_000   # node PX4 stamp = boot time - offset


# --------------------------------------------------------------------------- helpers

def test_intervals_merge_and_min_duration():
    t = np.arange(0, 10, 0.1)
    m = np.zeros(t.size, bool)
    m[10:20] = True          # 1.0-1.9 s
    m[21:25] = True          # 2.1-2.4 s: 0.2 s gap -> merged with merge_gap 0.3
    m[60:61] = True          # single sample: dropped by min_duration
    iv = det.intervals_from_mask(t, m, merge_gap_s=0.3, min_duration_s=0.05)
    assert len(iv) == 1
    assert iv[0][0] == pytest.approx(1.0) and iv[0][1] == pytest.approx(2.4)
    assert len(det.intervals_from_mask(t, m)) == 3
    assert det.intervals_from_mask(t, np.zeros(t.size, bool)) == []


def test_setpoint_gaps_dropout_stall_and_clock_step():
    recv = np.arange(0, 4, 0.02)
    pub = recv + 100.0
    # real dropout at 1.0 s: both clocks skip 0.4 s
    keep = ~((recv > 1.0) & (recv < 1.4))
    recv, pub = recv[keep], pub[keep]
    # recorder stall at 2.0 s: stamps periodic, the samples arrive in a burst at 2.19 s
    idx = np.nonzero((recv > 2.0) & (recv < 2.2))[0]
    recv[idx] = 2.19 + 1e-4 * np.arange(idx.size)
    # clock step at 3.0 s: stamps jump +0.5 s, receive time continuous
    pub[recv > 3.0] += 0.5
    kinds = [g['kind'] for g in det.classify_setpoint_gaps(recv, pub, 0.06, 0.06)]
    assert kinds.count('dropout') == 1
    assert kinds.count('recorder_stall') == 1
    assert kinds.count('clock_step') == 1


def test_setpoint_gaps_window_edges():
    recv = np.arange(1.0, 3.0, 0.02)
    gaps = det.classify_setpoint_gaps(recv, recv, 0.06, 0.06, window=(0.5, 3.5))
    assert [g['edge'] for g in gaps] == [True, True]
    assert all(g['kind'] == 'dropout' for g in gaps)
    assert det.classify_setpoint_gaps([], [], 0.06, 0.06, (0, 1))[0]['kind'] == 'dropout'


def test_best_delay_recovers_shift():
    t = np.arange(0, 30, 0.02)
    cmd = np.stack([np.sin(0.7 * t), np.cos(0.4 * t), 0.2 * np.sin(1.3 * t)], 1)
    t_rx = np.arange(2, 28, 0.2)
    for true in (0.0, 0.3):
        rx = np.stack([np.interp(t_rx - true, t, cmd[:, k]) for k in range(3)], 1)
        bd = det.best_delay(t, cmd, t_rx, rx, -0.2, 1.0, 0.01)
        assert bd['delay_s'] == pytest.approx(true, abs=0.011)
        assert bd['rms_best'] < 1e-3
    assert det.best_delay(t[:2], cmd[:2], t_rx, rx, -0.2, 1.0, 0.01)['samples'] == 0


def test_counter_steps():
    t = np.arange(6.0)
    assert list(det.counter_steps(t, [0, 0, 1, 1, 3, 3])) == [2.0, 4.0]
    assert det.counter_steps(t[:1], [0]).size == 0


def test_window_mismatch_consistent_and_inconsistent():
    t = np.arange(0, 5, 0.01)
    vz = np.full(t.size, -0.5)
    z = -0.5 * t
    wm = det.window_mismatch(t, z, vz, 1.0)
    assert np.nanmax(wm['mismatch']) < 1e-9
    # PR-004 symptom: the height stays flat while vz says climbing at 0.3 m/s
    wm = det.window_mismatch(t, np.zeros(t.size), np.full(t.size, -0.3), 1.0)
    assert np.nanmax(wm['mismatch']) == pytest.approx(0.3, abs=0.01)
    valid = np.ones(t.size, bool)
    valid[200] = False
    wm = det.window_mismatch(t, np.zeros(t.size), np.full(t.size, -0.3), 1.0, valid)
    assert np.isnan(wm['mismatch'][150]) and np.isfinite(wm['mismatch'][300])


def test_rolling_rms_of_sine():
    t = np.arange(0, 20, 0.004)
    g, rms = det.rolling_rms(t, 2.0 * np.sin(2 * np.pi * 3 * t), 2.0)
    mid = (g > 3) & (g < 17)
    assert rms[mid] == pytest.approx(np.full(mid.sum(), 2.0 / math.sqrt(2)), rel=0.02)


def test_flag_onsets_skip_always_on():
    t = np.arange(5.0)
    on = det.flag_onsets(t, {'always': np.ones(5), 'battery': np.array([0, 0, 1, 1, 0]),
                             'twice': np.array([0, 1, 0, 1, 1])})
    assert on == [('twice', 1.0), ('battery', 2.0), ('twice', 3.0)]


# --------------------------------------------------------------------------- parsers

def test_clock_mapping_and_presync_stamps():
    ts = pd.DataFrame({'timestamp_us': [10_000_000 - OFFSET_US, 20_000_000 - OFFSET_US],
                       'estimated_offset_us': [OFFSET_US, OFFSET_US + 500_000]})
    boot = parsers.node_px4_to_boot_s(ts, [15_000_000 - OFFSET_US, 25_000_000 - OFFSET_US,
                                           5_000_000])
    assert boot[0] == pytest.approx(15.0)
    assert boot[1] == pytest.approx(25.5)       # offset re-estimated after a clock step
    assert np.isnan(boot[2])                     # stamp from before the sync converged


def test_airborne_intervals_and_membership():
    ld = {'timestamp': np.array([0, 1, 2, 3, 4]) * 1e6, 'landed': np.array([1, 0, 0, 1, 0])}
    iv = parsers.airborne_intervals(ld)
    assert iv == [(1.0, 3.0), (4.0, 4.0)]
    assert list(parsers.in_intervals([0.5, 2.0, 3.5], iv)) == [False, True, False]
    assert parsers.airborne_intervals(None) == []


def test_rerun_command_and_extra_params():
    meta = {'scenario': 'fault_gain', 'controller': 'mpc', 'seed': 2, 'launch_args': [
        'px4_params:=COM_OBL_RC_ACT=4 NAV_DLL_ACT=0 MPC_XY_VEL_P_ACC=6.0']}
    assert parsers.extra_px4_params(meta) == ''
    assert parsers.rerun_command(meta).endswith('--scenario fault_gain --controllers mpc '
                                                '--seeds 2')
    meta = {'scenario': 'nominal', 'controller': 'baseline_ff', 'seed': 1, 'launch_args': [
        'px4_params:=COM_OBL_RC_ACT=4 NAV_DLL_ACT=0 MC_ROLLRATE_P=0.9 MC_PITCHRATE_P=0.9']}
    assert parsers.extra_px4_params(meta) == 'MC_ROLLRATE_P=0.9 MC_PITCHRATE_P=0.9'
    assert '--px4-params "MC_ROLLRATE_P=0.9 MC_PITCHRATE_P=0.9"' in parsers.rerun_command(meta)
    assert parsers.rerun_command({}) == ''


def _synthetic_run(d, dropout=True, overrun=True):
    """CSV-only run: 50 Hz status, TAKEOFF at 1 s, MISSION 3-13 s, LANDING at 13 s."""
    t = np.arange(0.0, 15.0, 0.02)
    state = np.where(t < 1, 'ARMING', np.where(t < 3, 'TAKEOFF', np.where(t < 13, 'MISSION',
                                                                          'LANDING')))
    ref = np.stack([np.sin(0.3 * t), np.zeros(t.size), np.full(t.size, 2.0)], 1)
    pos = ref.copy()
    pos[(t > 6) & (t < 6.5), 0] += 0.8           # 0.5 s excursion above 0.5 m
    node_us = ((t + 50.0) * 1e6).astype(np.int64) - OFFSET_US   # PX4 boot = recv + 50 s
    loop = np.full(t.size, 20.0)
    if overrun:
        loop[int(8.0 / 0.02)] = 95.0
    pd.DataFrame({'recv_time_s': t, 'state': state, 'controller': 'mpc',
                  'px': pos[:, 0], 'py': pos[:, 1], 'pz': pos[:, 2],
                  'rx': ref[:, 0], 'ry': ref[:, 1], 'rz': ref[:, 2],
                  'px4_ts_us': node_us, 'loop_period_ms': loop}).to_csv(
        os.path.join(d, 'status.csv'), index=False)
    sp = (t >= 1.0) & (t < 13.0)
    if dropout:
        sp &= ~((t > 5.0) & (t < 5.7))           # 0.7 s real dropout
    pd.DataFrame({'recv_time_s': t[sp], 'px4_timestamp_us': node_us[sp]}).to_csv(
        os.path.join(d, 'setpoints.csv'), index=False)
    pd.DataFrame({'recv_time_s': [0.5, 1.0, 3.0, 13.0],
                  'event': ['PREFLIGHT -> OFFBOARD_REQUEST: ok', 'ARMING -> TAKEOFF: armed',
                            'TAKEOFF -> MISSION: reached', 'MISSION -> LANDING: done']}).to_csv(
        os.path.join(d, 'events.csv'), index=False)
    pd.DataFrame({'recv_time_s': [0.0], 'timestamp_us': [node_us[0]],
                  'estimated_offset_us': [OFFSET_US]}).to_csv(
        os.path.join(d, 'timesync.csv'), index=False)
    with open(os.path.join(d, 'run.json'), 'w') as f:
        json.dump({'scenario': 'fault_dropout', 'controller': 'mpc', 'seed': 7,
                   'ended': 'COMPLETE', 'launch_args': []}, f)


def test_load_run_maps_recorder_time_to_px4(tmp_path):
    _synthetic_run(str(tmp_path))
    run = parsers.load_run(str(tmp_path))
    assert run.ulog is None and run.bytes_read > 0
    assert float(run.node_to_px4(4.0)) == pytest.approx(54.0)
    assert run.streaming_window() == pytest.approx((1.0, 13.0))


def test_scan_run_on_synthetic_csv_run(tmp_path):
    _synthetic_run(str(tmp_path))
    rec = det.scan_run(str(tmp_path), RULES, analyzer=False)
    types = {e['type']: e for e in rec['events']}
    drop = types['setpoint_dropout']
    assert drop['subsystem'] == 'offboard link' and drop['severity'] == 'high'
    assert drop['t_first_bad_s'] == pytest.approx(55.0, abs=0.03)     # PX4 clock
    assert drop['t_rel_s'] == pytest.approx(4.0, abs=0.03)            # after TAKEOFF
    assert types['loop_overrun']['subsystem'] == 'host timing'
    exc = types['tracking_excursion']
    assert exc['severity'] == 'high' and exc['value'] == pytest.approx(0.8, abs=0.01)
    # precedence: the run has a real dropout, so the tracking symptom goes to the link
    assert exc['subsystem'] == 'offboard link' and 'setpoint_dropout' in exc['attributed_by']
    assert rec['rerun_command'].endswith('--scenario fault_dropout --controllers mpc --seeds 7')
    json.dumps(rec)   # JSON-able


def test_scan_run_clean_synthetic_run_has_no_tickets(tmp_path):
    _synthetic_run(str(tmp_path), dropout=False, overrun=False)
    rec = det.scan_run(str(tmp_path), RULES, analyzer=False)
    rec['events'] = [e for e in rec['events'] if e['type'] != 'tracking_excursion']
    assert tev.ticket_events(rec) == []


# --------------------------------------------------------------------------- clustering

def _scan(path, scenario, events, release=''):
    return {'run': os.path.basename(path), 'path': path, 'scenario': scenario,
            'controller': 'mpc', 'seed': 1, 'ulog': path + '/px4.ulg', 'release': release,
            'px4_params_extra': '', 'rerun_command': 'ros2 run ...', 'events': events}


def _ev(etype, sub, sev='medium', value=1.0, thr=1.0, dur=0.1, t=20.0):
    return {'type': etype, 'subsystem': sub, 'severity': sev, 't_first_bad_s': t,
            't_rel_s': t - 10.0, 'duration_s': dur, 'value': value, 'threshold': thr,
            'unit': 's', 'detail': 'x', 'source': 'test'}


def _two_kinds():
    scans = []
    for k in range(3):      # severe saturation: long, large duty
        scans.append(_scan(f'runs/a/thrust_{k}', 'fault_thrust',
                           [_ev('thrust_saturation', 'controller', 'high', 0.07, 0.05, 3.0)
                            for _ in range(8)]))
    for k in range(3):      # mild saturation: short, small duty
        scans.append(_scan(f'runs/a/mild_{k}', 'fault_thrust_mild',
                           [_ev('thrust_saturation', 'controller', 'medium', 0.002, 0.05,
                                0.1)]))
    scans.append(_scan('runs/a/drop_0', 'fault_dropout',
                       [_ev('setpoint_dropout', 'offboard link', 'medium', 0.4, 0.06, 0.4)]))
    scans.append(_scan('runs/a/nom_0', 'nominal', [_ev('clock_step', 'host timing', 'low')]))
    return scans


def test_instances_skip_low_severity_and_aggregate_per_run():
    insts = tcl.instances(_two_kinds())
    assert len(insts) == 7
    sev = [i for i in insts if i['path'] == 'runs/a/thrust_0'][0]
    assert sev['count'] == 8 and sev['severity'] == 'high'
    assert set(sev['features']) == set(tcl.FEATURES)


def test_cluster_separates_severe_from_mild_and_buckets_by_type():
    insts = tcl.instances(_two_kinds())
    for i in insts:
        i['label'] = i['scenario']
    clusters = tcl.cluster(insts, distance=1.5)
    sat = [c for c in clusters if c['type'] == 'thrust_saturation']
    assert len(sat) == 2
    assert sorted(len(c['members']) for c in sat) == [3, 3]
    assert tcl.purity(clusters) == 1.0
    assert tcl.cluster([], 1.5) == []


def test_purity_of_mixed_cluster():
    c = [{'members': [{'label': 'a'}, {'label': 'a'}, {'label': 'b'}]},
         {'members': [{'label': 'c'}]}]
    assert tcl.purity(c) == pytest.approx(0.75)


def test_majority_tie_break_does_not_depend_on_hash_seed():
    """A tied cluster must get the same majority label in every Python process."""
    import subprocess
    assert tcl.majority(['fault_thrust_mild', 'fault_gain']) == 'fault_gain'
    assert tcl.majority(['b', 'a', 'b']) == 'b'
    code = ('from vnv.triage import cluster as c; '
            "print(c.majority(['fault_thrust_mild', 'fault_thrust', 'fault_gain', 'nominal']))")
    seen = set()
    for seed in range(8):
        env = dict(os.environ, PYTHONHASHSEED=str(seed), PYTHONPATH=REPO)
        seen.add(subprocess.run([sys.executable, '-c', code], env=env, check=True,
                                capture_output=True, text=True).stdout.strip())
    assert seen == {'fault_gain'}


# --------------------------------------------------------------------------- reports

def test_tickets_fields_requirements_and_problem_report_link():
    scans = _two_kinds() + [_scan('runs/b/stall_0', 'nominal',
                                  [_ev('recorder_stall', 'host timing', 'medium', 0.15, 0.06)])]
    insts = tcl.instances(scans)
    tks = report.tickets(tcl.cluster(insts, 1.5), scans, RULES)
    assert [t['id'] for t in tks][:1] == ['TRI-001'] and tks[0]['severity'] == 'high'
    for t in tks:
        for key in ('title', 'count_runs', 'affected_runs', 'repro', 'first_bad',
                    'subsystem', 'requirements', 'problem_reports'):
            assert key in t
        assert t['repro']['ulog'].endswith('px4.ulg')
    stall = [t for t in tks if t['type'] == 'recorder_stall'][0]
    assert [p['id'] for p in stall['problem_reports']] == ['PR-003']
    md = report.tickets_markdown(tks, 'hdr')
    assert '## TRI-001' in md and 'PR-003' in md and 'Re-run' in md


def test_rules_reference_known_requirements_and_event_types():
    known = set(vreq.ids())
    for etype, ids in RULES['requirements'].items():
        assert etype in det.EVENT_TYPES
        assert ids and set(ids) <= known
    assert set(det.EVENT_TYPES) <= set(RULES['requirements'])
    prs = report.problem_reports()
    assert set(RULES['problem_reports']) <= set(prs)


def test_regression_new_fixed_persisting():
    a = [_scan('runs/x/a1', 'nominal', [_ev('loop_overrun', 'host timing')], 'A'),
         _scan('runs/x/a2', 'nominal', [_ev('setpoint_dropout', 'offboard link')], 'A')]
    b = [_scan('runs/x/b1', 'nominal', [_ev('loop_overrun', 'host timing')], 'B'),
         _scan('runs/x/b2', 'nominal', [_ev('rate_spike', 'controller', 'high', 4, 2.86)],
               'B')]
    scans = a + b
    tks = report.tickets(tcl.cluster(tcl.instances(scans), 1.5), scans, RULES, 'REG')
    reg = report.regression(tks, ['runs/x/a1', 'runs/x/a2'], ['runs/x/b1', 'runs/x/b2'],
                            'A', 'B')
    assert reg['summary'] == {'new': 1, 'fixed': 1, 'persisting': 1}
    md = report.regression_markdown(reg)
    assert '1 new, 1 fixed, 1 persisting' in md


def test_load_scans_roundtrip(tmp_path):
    rec = _scan('runs/x/r', 'nominal', [])
    report.write_json(rec, str(tmp_path / 'r.json'))
    report.write_json({'runs': 1}, str(tmp_path / 'runtime.json'))
    got = report.load_scans([str(tmp_path)], release='R')
    assert len(got) == 1 and got[0]['release'] == 'R'


# --------------------------------------------------------------------------- evaluation

def test_evaluate_detection_top1_and_false_tickets():
    labels = {'nominal': None, 'fault_dropout': 'offboard link', 'fault_thrust': 'controller'}
    scans = [
        _scan('runs/e/d1', 'fault_dropout',
              [_ev('loop_overrun', 'host timing', 'medium', t=5.0),
               _ev('setpoint_dropout', 'offboard link', 'high', t=9.0)]),
        _scan('runs/e/t1', 'fault_thrust',
              [_ev('recorder_stall', 'host timing', 'medium', t=5.0),
               _ev('thrust_saturation', 'controller', 'medium', t=9.0)]),
        _scan('runs/e/n1', 'nominal', [_ev('clock_step', 'host timing', 'low')]),
        _scan('runs/e/n2', 'nominal', [_ev('loop_overrun', 'host timing', 'medium')]),
    ]
    res = tev.evaluate(scans, RULES, labels)
    assert res['fault_runs'] == 2 and res['fault_detected'] == 2
    assert res['fault_top1'] == 1          # thrust run: the earlier stall wins on the tie
    assert res['nominal_runs'] == 2 and res['nominal_runs_with_tickets'] == 1
    assert 'Per fault' in tev.markdown(res)


def test_evidence_gaps_flag_missing_inputs_instead_of_clean():
    full = {'ulog': 'runs/x/px4.ulg', 'analyzer': {'tracking': {}},
            'stats': {'airborne_s': 40.0, 'estimator_mismatch_max_m': 0.1,
                      'rate_xy_max_rad_s': 0.5, 'setpoint_gaps': {},
                      'command_delay': {'samples': 180}}}
    assert tev.evidence_gaps(full, RULES) == []
    no_ulog = dict(full, ulog=None)
    assert any('no PX4 ULog' in g for g in tev.evidence_gaps(no_ulog, RULES))
    grounded = dict(full, stats=dict(full['stats'], airborne_s=0.0, command_delay={}))
    g = tev.evidence_gaps(grounded, RULES)
    assert any('airborne' in x for x in g) and any('command delay' in x for x in g)
    assert any('analyzer' in x for x in tev.evidence_gaps(dict(full, analyzer={}), RULES))
    # a nominal run with no ULog has no tickets but is listed, not silently clean
    scans = [_scan('runs/e/n1', 'nominal', [])]
    scans[0].update(ulog=None)
    res = tev.evaluate(scans, RULES, {'nominal': None})
    assert res['nominal_runs_with_tickets'] == 0
    assert res['runs_with_evidence_gaps'] == [scans[0]['run']]
    assert 'missing detector inputs' in tev.markdown(res)
