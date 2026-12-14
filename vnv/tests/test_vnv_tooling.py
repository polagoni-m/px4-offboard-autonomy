"""Tests of the V&V tooling itself: requirement file, metric functions, matrix verdicts.

These run without any SITL data (CI unit job).
"""

import json
import math
import os

import numpy as np
import pandas as pd
import pytest

from vnv import matrix
from vnv import requirements as vreq
from vnv import scenario_metrics as sm


def test_requirement_file_is_complete():
    doc = vreq.load()
    reqs = doc['requirements']
    assert len(reqs) >= 25
    for r in reqs:
        assert 'shall' in r['text'], r['id']
        assert r['set_on'] and r['set_at_commit'], r['id']
        assert r.get('rationale'), r['id']
    gmap = matrix.load_gtest_map()
    assert set(gmap) <= {r['id'] for r in reqs}
    # Every requirement verified by unit tests has at least one linked gtest or pytest.
    for r in reqs:
        if r['method'] == 'unit':
            assert gmap.get(r['id']), f'{r["id"]} has no linked unit test'


@pytest.mark.parametrize('value,limit,ok', [
    (0.1, {'op': '<=', 'value': 0.1}, True),
    (0.11, {'op': '<=', 'value': 0.1}, False),
    (1.0, {'op': '>=', 'value': 1.0}, True),
    (0, {'op': '==', 'value': 0}, True),
    (50.2, {'op': 'between', 'value': [49.0, 51.0]}, True),
    (48.9, {'op': 'between', 'value': [49.0, 51.0]}, False),
    (math.nan, {'op': '<=', 'value': 1.0}, False),
    (None, {'op': '<=', 'value': 1.0}, False),
])
def test_limit_check(value, limit, ok):
    assert vreq.check(value, limit) is ok


def test_limit_check_rejects_unknown_op():
    with pytest.raises(ValueError):
        vreq.check(1.0, {'op': '<', 'value': 2.0})
    assert vreq.describe({'op': '<=', 'value': 0.1, 'unit': 'm'}) == '<= 0.1 m'
    assert vreq.describe({'op': 'between', 'value': [49, 51], 'unit': 'Hz'}) == '49..51 Hz'


def test_step_response_first_order():
    t = np.arange(0.0, 15.0, 0.02)
    k = 1.0
    y = np.where(t < 5.0, 3.0, 3.0 + 1.0 * (1 - np.exp(-k * (t - 5.0))))
    r = sm.step_response(t, y, 5.0, 3.0, 4.0, 15.0)
    assert r['rise_time_s'] == pytest.approx(math.log(9) / k, abs=0.03)
    assert r['overshoot_pct'] == pytest.approx(0.0, abs=1e-6)


def test_step_response_overshoot_and_negative_step():
    t = np.arange(0.0, 10.0, 0.01)
    wn, zeta = 3.0, 0.3
    wd = wn * math.sqrt(1 - zeta ** 2)
    s = 1 - np.exp(-zeta * wn * t) * (np.cos(wd * t) + zeta / math.sqrt(1 - zeta ** 2) *
                                      np.sin(wd * t))
    y = 2.0 - 2.0 * s                                   # step from 2.0 down to 0.0
    r = sm.step_response(t, y, 0.0, 2.0, 0.0, 10.0)
    expected = 100 * math.exp(-zeta * math.pi / math.sqrt(1 - zeta ** 2))
    assert r['overshoot_pct'] == pytest.approx(expected, rel=0.02)
    assert r['amplitude'] == -2.0


def test_step_response_never_reaching_90_percent():
    t = np.arange(0.0, 5.0, 0.02)
    r = sm.step_response(t, np.full(t.size, 0.5), 0.0, 0.0, 1.0, 5.0)
    assert math.isnan(r['rise_time_s'])
    assert not vreq.check(r['rise_time_s'], {'op': '<=', 'value': 2.65})


def test_find_steps():
    t = np.arange(0.0, 10.0, 0.1)
    ref = np.zeros((t.size, 3))
    ref[t >= 3.0, 2] = 1.0
    ref[t >= 6.0, 0] = 2.0
    steps = sm.find_steps(t, ref)
    assert [round(s[0], 3) for s in steps] == [3.0, 6.0]


@pytest.mark.parametrize('order,final,ok', [
    (['PREFLIGHT', 'OFFBOARD_REQUEST', 'ARMING', 'TAKEOFF', 'MISSION', 'LANDING', 'COMPLETE'],
     'COMPLETE', True),
    (['PREFLIGHT', 'OFFBOARD_REQUEST', 'ARMING', 'TAKEOFF', 'LANDING', 'COMPLETE'],
     'COMPLETE', True),
    (['PREFLIGHT', 'OFFBOARD_REQUEST', 'ARMING', 'TAKEOFF', 'FAILSAFE_LAND', 'ABORTED'],
     'ABORTED', False),
    (['PREFLIGHT', 'ARMING', 'OFFBOARD_REQUEST', 'TAKEOFF', 'LANDING', 'COMPLETE'],
     'COMPLETE', False),
    (['PREFLIGHT', 'OFFBOARD_REQUEST', 'ARMING', 'TAKEOFF', 'LANDING', 'MISSION', 'COMPLETE'],
     'COMPLETE', False),
])
def test_nominal_sequence(order, final, ok):
    assert sm.nominal_sequence_ok(order, final) is ok


def _write_run(path, scenario, controller, status, vs, sp, events):
    os.makedirs(path, exist_ok=True)
    pd.DataFrame(status).to_csv(os.path.join(path, 'status.csv'), index=False)
    pd.DataFrame(vs).to_csv(os.path.join(path, 'vehicle_status.csv'), index=False)
    pd.DataFrame(sp).to_csv(os.path.join(path, 'setpoints.csv'), index=False)
    pd.DataFrame(events).to_csv(os.path.join(path, 'events.csv'), index=False)
    with open(os.path.join(path, 'run.json'), 'w') as f:
        json.dump({'scenario': scenario, 'controller': controller, 'seed': 1}, f)


def test_mode_and_failsafe_metrics_on_synthetic_run(tmp_path):
    t = np.round(np.arange(0.0, 20.0, 0.02), 3)
    state = np.where(t < 2, 'PREFLIGHT', np.where(t < 3.2, 'OFFBOARD_REQUEST', np.where(
        t < 3.3, 'ARMING', np.where(t < 5, 'TAKEOFF', np.where(t < 10, 'MISSION', np.where(
            t < 10.5, 'PX4_FAILSAFE', 'ABORTED'))))))
    published = ((t < 8.0)).astype(int)
    status = {'recv_time_s': t, 'state': state, 'published': published,
              'px4_ts_us': (t * 1e6).astype(int), 'geofence_breach': 0, 'px': 0.0}
    vst = np.arange(0.0, 20.0, 0.1)
    nav = np.where((vst >= 3.0) & (vst < 9.1), 14, np.where(vst >= 9.1, 18, 4))
    arm = np.where((vst >= 3.25) & (vst < 15.0), 2, 1)
    vs = {'recv_time_s': vst, 'nav_state': nav, 'arming_state': arm,
          'pre_flight_checks_pass': np.where(vst >= 1.0, 1, 0)}
    spt = t[(t >= 1.9) & (t < 8.0)]
    run = str(tmp_path / 'link_loss_mpc_seed1')
    _write_run(run, 'link_loss', 'mpc', status, vs, {'recv_time_s': spt},
               {'recv_time_s': [10.0], 'event': ['MISSION -> PX4_FAILSAFE: PX4 left OFFBOARD']})
    m = sm.mode_metrics(run)
    assert m['setpoint_priming_s'] == pytest.approx(1.1, abs=0.01)
    assert m['armed_outside_offboard_samples'] == 0
    assert m['offboard_before_preflight_samples'] == 0
    assert m['nominal_sequence_ok'] == 0
    f = sm.failsafe_metrics(run)
    assert f['trigger_time_s'] == pytest.approx(8.0)
    assert f['px4_mode_change_delay_s'] == pytest.approx(1.1, abs=1e-6)
    assert f['landed_disarmed_after_s'] == pytest.approx(7.0, abs=1e-6)
    assert f['setpoints_after_px4_failsafe'] == 0
    assert f['node_reaction_delay_s'] == pytest.approx(2.0)
    assert sm.run_dirs(str(tmp_path), scenario='link_loss') == [run]
    assert sm.run_dirs(str(tmp_path), scenario='geofence') == []


def test_position_loss_trigger_ignores_isolated_repeated_samples(tmp_path):
    # Position samples freeze for good at t = 8.0 s; a single repeated sample at
    # t = 6.0 s (two control ticks between two position messages) is not the fault.
    t = np.round(np.arange(0.0, 12.0, 0.02), 3)
    state = np.where(t < 5, 'TAKEOFF', np.where(t < 8.5, 'MISSION', 'FAILSAFE_LAND'))
    sample = np.where(t < 8.0, t, 7.98)
    sample[(t > 5.995) & (t < 6.005)] = 5.98
    status = {'recv_time_s': t, 'state': state, 'published': 1,
              'px4_ts_us': np.round(sample * 1e6).astype(int), 'geofence_breach': 0, 'px': 0.0}
    run = str(tmp_path / 'position_loss_mpc_seed1')
    _write_run(run, 'position_loss', 'mpc', status,
               {'recv_time_s': [0.0], 'nav_state': [14], 'arming_state': [2]},
               {'recv_time_s': t[t < 8.5]},
               {'recv_time_s': [8.5], 'event': ['MISSION -> FAILSAFE_LAND: position lost']})
    f = sm.failsafe_metrics(run)
    assert f['trigger_time_s'] == pytest.approx(8.0)
    assert f['node_reaction_delay_s'] == pytest.approx(0.5)


def test_failsafe_setpoint_count_needs_setpoint_log(tmp_path):
    # An empty setpoints.csv is missing evidence: the metric must be absent (the
    # requirement test then fails on NaN), not 0 setpoints.
    t = np.round(np.arange(0.0, 12.0, 0.02), 3)
    state = np.where(t < 5, 'TAKEOFF', np.where(t < 8.5, 'MISSION', 'PX4_FAILSAFE'))
    status = {'recv_time_s': t, 'state': state, 'published': (t < 8.0).astype(int),
              'px4_ts_us': (t * 1e6).astype(int), 'geofence_breach': 0, 'px': 0.0}
    vst = np.arange(0.0, 12.0, 0.1)
    vs = {'recv_time_s': vst, 'nav_state': np.where(vst < 9.0, 14, 18),
          'arming_state': 2, 'pre_flight_checks_pass': 1}
    run = str(tmp_path / 'link_loss_mpc_seed1')
    _write_run(run, 'link_loss', 'mpc', status, vs, {'recv_time_s': []},
               {'recv_time_s': [9.0], 'event': ['MISSION -> PX4_FAILSAFE: PX4 left OFFBOARD']})
    f = sm.failsafe_metrics(run)
    assert f['px4_left_offboard_after_s'] == pytest.approx(1.0, abs=0.05)
    assert 'setpoints_after_px4_failsafe' not in f
    assert not vreq.check(f.get('setpoints_after_px4_failsafe', math.nan),
                          {'op': '==', 'value': 0})


def _records():
    return [
        {'nodeid': 'vnv/tests/test_sitl_scenarios.py::test_a', 'reqs': ['R-1'], 'sitl': True,
         'outcome': 'passed', 'message': '',
         'evidence': [{'req': 'R-1', 'metric': 'm', 'value': 0.05, 'limit': '<= 0.1 m',
                       'passed': True, 'source': 'runs/vnv/nominal/run1/status.csv'}]},
        {'nodeid': 'x::test_b', 'reqs': ['R-2'], 'sitl': True, 'outcome': 'failed',
         'message': 'E  R-2 not met', 'evidence': [
             {'req': 'R-2', 'metric': 'm', 'value': 0.3, 'limit': '<= 0.1 m', 'passed': False,
              'source': 'runs/vnv/nominal/run1/status.csv'}]},
        {'nodeid': 'x::test_c', 'reqs': ['R-3'], 'sitl': True, 'outcome': 'skipped',
         'message': 'no recorded SITL run', 'evidence': []},
    ]


def test_matrix_verdicts(tmp_path):
    doc = {'meta': {}, 'requirements': [
        {'id': 'R-1', 'text': 'shall a', 'method': 'test', 'limit': {'op': '<=', 'value': 0.1},
         'set_on': 'd', 'set_at_commit': 'c'},
        {'id': 'R-2', 'text': 'shall b', 'method': 'test', 'set_on': 'd', 'set_at_commit': 'c'},
        {'id': 'R-3', 'text': 'shall c', 'method': 'both', 'set_on': 'd', 'set_at_commit': 'c'},
        {'id': 'R-4', 'text': 'shall d', 'method': 'unit', 'set_on': 'd', 'set_at_commit': 'c'},
        {'id': 'R-5', 'text': 'shall e', 'method': 'unit', 'set_on': 'd', 'set_at_commit': 'c'},
    ]}
    gtests = [{'name': 'pkg.Suite.Good', 'outcome': 'passed', 'message': '', 'file': 'f'},
              {'name': 'pkg.Suite.Other', 'outcome': 'passed', 'message': '', 'file': 'f'}]
    gmap = {'R-3': ['*.Suite.Good'], 'R-4': ['*.Suite.Good', '*.Suite.Missing']}
    rows = matrix.build(doc, _records(), gtests, gmap)
    v = {r['id']: r['verdict'] for r in rows}
    assert v == {'R-1': 'PASS', 'R-2': 'FAIL', 'R-3': 'NOT TESTED', 'R-4': 'PASS',
                 'R-5': 'NOT TESTED'}
    notes = {r['id']: r['notes'] for r in rows}
    assert 'SITL evidence missing' in notes['R-3']
    assert 'matched nothing' in notes['R-4']
    assert 'no test linked' in notes['R-5']
    assert 'all 1 runs within limit' in rows[0]['evidence']
    assert matrix.summary(rows) == {'requirements': 5, 'verified': 3, 'pass': 2, 'fail': 1,
                                    'not_tested': 2}
    s = matrix.write(rows, str(tmp_path), doc)
    assert s['pass'] == 2
    for ext in ('csv', 'md', 'html'):
        assert os.path.getsize(tmp_path / f'traceability_matrix.{ext}') > 100
    assert 'no problem report yet' in notes['R-2']
    prs = [{'id': 'PR-9', 'requirements': ['R-2', 'R-1'], 'status': 'open',
            'summary': 'root cause'}]
    rows = matrix.build(doc, _records(), gtests, gmap, prs)
    notes = {r['id']: r['notes'] for r in rows}
    assert notes['R-2'].startswith('PR-9 (open): root cause')
    assert 'PR-9' not in notes['R-1']  # a report is only shown against a FAIL


def test_gtest_xml_parsing(tmp_path):
    xml = tmp_path / 'test_x.gtest.xml'
    xml.write_text(
        '<testsuites><testsuite name="S">'
        '<testcase name="Ok" classname="pkg.S" status="run" result="completed"/>'
        '<testcase name="Bad" classname="pkg.S"><failure message="boom"/></testcase>'
        '<testcase name="Skip" classname="pkg.S" result="skipped"><skipped/></testcase>'
        '</testsuite></testsuites>')
    res = {r['name']: r['outcome'] for r in matrix.load_gtest_results([str(tmp_path)])}
    assert res == {'pkg.S.Ok': 'passed', 'pkg.S.Bad': 'failed', 'pkg.S.Skip': 'skipped'}
