"""End-to-end analyzer tests on synthetic run folders (recorder CSV layout)."""

import json
import math
import os

import numpy as np
import pandas as pd
import pytest
from telemetry_analyzer import debrief
from telemetry_analyzer.__main__ import main as cli_main
from telemetry_analyzer.analyze import analyze_run, load_limits
from telemetry_analyzer.evaluate import evaluate, label, outcome, summarize, write_markdown

RATE = 50.0


def make_run(path, scenario='nominal', delay_s=0.05, osc_amp=0.0, gap=None, seed=1):
    """Write a 40 s MISSION on a smooth reference; measured = delayed reference (+ oscillation)."""
    os.makedirs(path, exist_ok=True)
    rng = np.random.default_rng(seed)
    t_pre = np.arange(0.0, 5.0, 1 / RATE)
    t_m = np.arange(5.0, 45.0, 1 / RATE)
    t_post = np.arange(45.0, 48.0, 1 / RATE)
    t = np.concatenate([t_pre, t_m, t_post])
    state = (['TAKEOFF'] * t_pre.size + ['MISSION'] * t_m.size + ['LANDING'] * t_post.size)
    tau = t - 5.0
    ref = np.stack([3 * np.sin(0.3 * tau), 2 * np.cos(0.2 * tau), 3 + 0.5 * np.sin(0.1 * tau)], 1)
    vref = np.stack([0.9 * np.cos(0.3 * tau), -0.4 * np.sin(0.2 * tau), 0.05 * np.cos(0.1 * tau)],
                    1)
    k = int(round(delay_s * RATE))
    pos = np.roll(ref, k, axis=0)
    vel = np.roll(vref, k, axis=0)
    pos[:, 0] += osc_amp * np.sin(2 * np.pi * 1.2 * t)
    vel[:, 0] += osc_amp * 2 * np.pi * 1.2 * np.cos(2 * np.pi * 1.2 * t)
    pos += 0.002 * rng.standard_normal(pos.shape)
    df = pd.DataFrame({'recv_time_s': t, 'state': state,
                       'px': pos[:, 0], 'py': pos[:, 1], 'pz': pos[:, 2],
                       'vx': vel[:, 0], 'vy': vel[:, 1], 'vz': vel[:, 2],
                       'rx': ref[:, 0], 'ry': ref[:, 1], 'rz': ref[:, 2],
                       'rvx': vref[:, 0], 'rvy': vref[:, 1], 'rvz': vref[:, 2],
                       'cvx': vref[:, 0], 'cvy': vref[:, 1], 'cvz': vref[:, 2]})
    df.to_csv(os.path.join(path, 'status.csv'), index=False)
    sp = np.arange(0.0, 45.0, 1 / RATE)
    if gap:
        sp = sp[(sp < gap[0]) | (sp > gap[1])]
    pd.DataFrame({'recv_time_s': sp, 'px4_timestamp_us': (sp * 1e6).astype(int)}).to_csv(
        os.path.join(path, 'setpoints.csv'), index=False)
    pd.DataFrame({'recv_time_s': [0.0, 5.0, 45.0],
                  'event': ['ARMING -> TAKEOFF: armed', 'TAKEOFF -> MISSION: takeoff',
                            'MISSION -> LANDING: mission complete']}).to_csv(
        os.path.join(path, 'events.csv'), index=False)
    with open(os.path.join(path, 'run.json'), 'w') as f:
        json.dump({'scenario': scenario, 'controller': 'mpc', 'seed': seed}, f)
    return path


def test_nominal_synthetic_run_has_no_flags(tmp_path):
    a = analyze_run(make_run(str(tmp_path / 'nominal_mpc_seed1')))
    assert a.phase == 'MISSION'
    v = {r.check: r.verdict for r in a.results}
    assert v == {'tracking': 'OK', 'lag': 'OK', 'oscillation': 'OK', 'saturation': 'N/A',
                 'dropouts': 'OK'}
    assert a.result('lag').value == pytest.approx(0.05, abs=0.03)
    assert a.verdict == 'NO ANOMALY FLAGGED'


def test_faults_are_flagged_by_their_check(tmp_path):
    lag = analyze_run(make_run(str(tmp_path / 'lag'), delay_s=0.6))
    assert lag.result('lag').verdict == 'FLAG'
    osc = analyze_run(make_run(str(tmp_path / 'osc'), osc_amp=0.08))
    assert osc.result('oscillation').verdict == 'FLAG'
    assert osc.result('oscillation').extra['peak_hz'] == pytest.approx(1.2, abs=0.25)
    drop = analyze_run(make_run(str(tmp_path / 'drop'), gap=(20.0, 20.5)))
    assert drop.result('dropouts').verdict == 'FLAG'
    assert drop.result('dropouts').value == 1


def test_missing_data_is_not_evaluated(tmp_path):
    d = tmp_path / 'empty'
    d.mkdir()
    a = analyze_run(str(d))
    assert all(r.verdict == 'N/A' for r in a.results)


def test_nan_metrics_are_not_evaluated_not_ok(tmp_path):
    # NaN positions (no valid estimate) must not compare as "within the limit".
    d = make_run(str(tmp_path / 'nan_mpc_seed1'))
    st = pd.read_csv(os.path.join(d, 'status.csv'))
    st.loc[st['state'] == 'MISSION', ['px', 'vx']] = np.nan
    st.to_csv(os.path.join(d, 'status.csv'), index=False)
    v = {r.check: r.verdict for r in analyze_run(d).results}
    assert v['tracking'] == 'N/A'
    assert v['lag'] == 'N/A'
    assert v['oscillation'] == 'N/A'
    assert v['dropouts'] == 'OK'


def test_debrief_writes_markdown_html_png(tmp_path):
    run = make_run(str(tmp_path / 'osc_run'), osc_amp=0.08)
    a = analyze_run(run)
    files = debrief.write(a, str(tmp_path / 'out'))
    md = open(files['md']).read()
    assert '# Test debrief: osc_run' in md
    assert 'ANOMALIES FLAGGED' in md and 'oscillation' in md
    assert 'Suggested next steps' in md and 'Sustained oscillation at' in md
    assert os.path.getsize(files['png']) > 10000
    assert 'data:image/png;base64,' in open(files['html']).read()


def test_cli_exit_status(tmp_path):
    ok = make_run(str(tmp_path / 'a'))
    bad = make_run(str(tmp_path / 'b'), delay_s=0.6)
    assert cli_main([ok, '--out', str(tmp_path / 'deb')]) == 0
    assert cli_main([ok, bad, '--out', str(tmp_path / 'deb')]) == 1
    assert os.path.isfile(tmp_path / 'deb' / 'b' / 'debrief.md')


def test_evaluation_scoring(tmp_path):
    root = tmp_path / 'runs'
    make_run(str(root / 'n1'), scenario='nominal')
    make_run(str(root / 'f1'), scenario='fault_latency', delay_s=0.6)
    make_run(str(root / 'f2'), scenario='fault_dropout')          # fault missed -> FN
    runs = evaluate([str(root)], load_limits())
    s = summarize(runs).set_index('check')
    assert s.loc['lag', 'TP'] == 1
    assert s.loc['dropouts', 'FN'] == 1
    assert s.loc['tracking', 'TN'] == 1
    assert s.loc['saturation', 'not_evaluated'] == 3
    assert label({'scenarios': {}}, 'x', 'lag') is None
    assert outcome('unscored', 'FLAG') == 'UNSCORED_FLAG'
    assert math.isnan(s.loc['oscillation', 'recall'])
    write_markdown(summarize(runs), runs, str(tmp_path / 'eval.md'))
    assert '| lag | 1 | 0 |' in (tmp_path / 'eval.md').read_text()
