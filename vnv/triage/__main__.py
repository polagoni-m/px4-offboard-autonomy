"""Batch log triage.

python3 -m vnv.triage scan ROOT... --out DIR [--release NAME] [--no-analyzer]
    find every run folder (status.csv) below the ROOTs, run all detectors, write one
    JSON scan record per run plus DIR/runtime.json
python3 -m vnv.triage report SCANDIR... --out DIR [--prefix TRI]
    cluster the events of all scans and write triage_report.{md,json}
python3 -m vnv.triage regress --a NAME SCANDIR... --b NAME SCANDIR... --out DIR
    cluster both releases together and write regression_<a>_vs_<b>.{md,json}
python3 -m vnv.triage evaluate SCANDIR... --out DIR
    score against labels.yaml: eval.{md,json,csv}
python3 -m vnv.triage calibrate SCANDIR... --out FILE
    the statistics behind the CALIB values in rules.yaml
"""

import argparse
import csv
import os
import sys
import time

import numpy as np
from vnv.triage import cluster as tcl
from vnv.triage import detectors, evaluate, report


def find_runs(roots):
    out = []
    for r in roots:
        for dp, _, fs in os.walk(r):
            if 'status.csv' in fs:
                out.append(dp)
    return sorted(set(out))


def cmd_scan(a):
    rules = detectors.load_rules(a.rules)
    runs = find_runs(a.roots)
    os.makedirs(a.out, exist_ok=True)
    t0 = time.perf_counter()
    total = 0
    for d in runs:
        rec = detectors.scan_run(d, rules, analyzer=not a.no_analyzer)
        if a.release:
            rec['release'] = a.release
        total += rec['bytes_read']
        name = rec['path'].replace('/', '__') + '.json'
        report.write_json(rec, os.path.join(a.out, name))
        n = sum(1 for e in rec['events'] if e['severity'] in ('medium', 'high'))
        print(f'[triage] {rec["path"]}: {len(rec["events"])} events, {n} ticket-worthy, '
              f'{rec["scan_s"]:.1f} s', flush=True)
    wall = time.perf_counter() - t0
    rt = {'runs': len(runs), 'wall_s': round(wall, 2), 'bytes': total,
          'gb': round(total / 1e9, 4),
          'runs_per_min': round(len(runs) / (wall / 60.0), 2) if wall > 0 else None,
          'analyzer': not a.no_analyzer, 'cpu_count': os.cpu_count()}
    report.write_json(rt, os.path.join(a.out, 'runtime.json'))
    print(f'[triage] {len(runs)} runs, {total / 1e9:.3f} GB in {wall:.1f} s '
          f'({rt["runs_per_min"]} runs/min)')
    return 0


def _scans(paths, release=None):
    return [s for s in report.load_scans(paths, release) if s.get('run')]


def cmd_report(a):
    rules = detectors.load_rules(a.rules)
    scans = _scans(a.scans)
    insts = tcl.instances(scans, rules['cluster']['min_severity'])
    clusters = tcl.cluster(insts, rules['cluster']['distance'])
    tks = report.tickets(clusters, scans, rules, a.prefix)
    gaps = {s['path']: evaluate.evidence_gaps(s, rules) for s in scans}
    gaps = {k: v for k, v in gaps.items() if v}
    head = (f'{len(scans)} runs scanned; {len(insts)} anomaly instances (run x event type x '
            f'subsystem, severity >= {rules["cluster"]["min_severity"]}) in {len(tks)} '
            'clusters, one ticket each. PX4 SITL + Gazebo runs only. Times are PX4 time (ULog '
            'clock, s since boot) and seconds after the node entered TAKEOFF. Runs with '
            f'missing detector inputs (a detector could not run, so no ticket does not mean '
            f'clean): {len(gaps)}' + ''.join(f'; {k}: {", ".join(v)}' for k, v in gaps.items())
            + '.')
    report.write_text(report.tickets_markdown(tks, head),
                      os.path.join(a.out, f'{a.name}.md'))
    report.write_json({'runs': len(scans), 'instances': len(insts),
                       'runs_with_evidence_gaps': gaps, 'tickets': tks},
                      os.path.join(a.out, f'{a.name}.json'))
    print(f'[triage] {len(tks)} tickets from {len(scans)} runs -> {a.out}/{a.name}.md')
    return 0


def cmd_regress(a):
    rules = detectors.load_rules(a.rules)
    sa = _scans(a.a[1:], a.a[0])
    sb = _scans(a.b[1:], a.b[0])
    scans = sa + sb
    insts = tcl.instances(scans, rules['cluster']['min_severity'])
    clusters = tcl.cluster(insts, rules['cluster']['distance'])
    tks = report.tickets(clusters, scans, rules, a.prefix)
    reg = report.regression(tks, [s['path'] for s in sa], [s['path'] for s in sb],
                            a.a[0], a.b[0])
    base = os.path.join(a.out, f'regression_{a.a[0]}_vs_{a.b[0]}')
    report.write_text(report.regression_markdown(reg, a.note or ''), base + '.md')
    report.write_json({'regression': reg, 'tickets': tks}, base + '.json')
    print(f'[triage] {reg["summary"]} -> {base}.md')
    return 0


def cmd_evaluate(a):
    rules = detectors.load_rules(a.rules)
    scans = _scans(a.scans)
    res = evaluate.evaluate(scans, rules)
    os.makedirs(a.out, exist_ok=True)
    report.write_text(evaluate.markdown(res, a.note or ''), os.path.join(a.out, 'eval.md'))
    report.write_json(res, os.path.join(a.out, 'eval.json'))
    with open(os.path.join(a.out, 'eval.csv'), 'w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(['scenario', 'expected', 'runs', 'detected', 'top1', 'false_ticket_runs',
                    'other_subsystems_or_types'])
        for p in res['per_scenario']:
            w.writerow([p['scenario'], p['expected'], p['runs'], p.get('detected', ''),
                        p.get('top1', ''), p.get('runs_with_tickets', ''),
                        ';'.join(p.get('other_subsystems', p.get('types', [])))])
    print(f'[triage] detected {res["fault_detected"]}/{res["fault_runs"]}, top-1 '
          f'{res["fault_top1"]}/{res["fault_runs"]}, nominal false-ticket runs '
          f'{res["nominal_runs_with_tickets"]}/{res["nominal_runs"]}, purity '
          f'{res["purity"]:.3f}')
    return 0


def cmd_calibrate(a):
    scans = _scans(a.scans)
    gain_faults = ('MPC_XY_VEL_P_ACC', 'MC_ROLLRATE_P', 'MC_PITCHRATE_P')
    rows = []
    for s in scans:
        st = s['stats']
        launch = s.get('px4_params_extra') or ''
        gain = s['scenario'] == 'fault_gain' or any(g in launch for g in gain_faults) or \
            'gain' in s['path']
        cd = st.get('command_delay') or {}
        rows.append({'path': s['path'], 'scenario': s['scenario'], 'extra': launch,
                     'gain': gain,
                     'rate_max': st.get('rate_xy_max_rad_s'),
                     'rate_rms': st.get('rate_xy_rms_max_rad_s'),
                     'mismatch': st.get('estimator_mismatch_max_m'),
                     'cpu': st.get('cpuload_max'), 'delay': cd.get('delay_s')})
    lines = ['# Triage calibration statistics', '',
             'Development runs only (seed 99): runs/dev and runs/triage_dev. These numbers set '
             'the CALIB values in vnv/triage/rules.yaml before any evaluation run was scanned.',
             '', '| Run | Scenario | Extra PX4 params | Loop-gain fault | Rate peak [rad/s] | '
             'Rate 2 s RMS max [rad/s] | Height/vz 1 s mismatch max [m] | cpuload max | '
             'Command delay [s] |', '|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        lines.append(f'| {r["path"]} | {r["scenario"]} | {r["extra"] or "-"} | '
                     f'{"yes" if r["gain"] else "no"} | {r["rate_max"]} | {r["rate_rms"]} | '
                     f'{r["mismatch"]} | {r["cpu"]} | {r["delay"]} |')
    ng = [r for r in rows if not r['gain']]

    def mx(key, rs):
        v = [r[key] for r in rs if r[key] is not None]
        return max(v) if v else float('nan')
    mism = [r['mismatch'] for r in rows if r['mismatch'] is not None]
    nodelay = [r['delay'] for r in rows if r['delay'] is not None and 'lat' not in r['path']]
    lat = [r['delay'] for r in rows if r['delay'] is not None and 'lat' in r['path']]
    lines += ['', '## Derived thresholds', '',
              f'- rates.spike_rad_s = 1.5 x {mx("rate_max", ng)} (largest peak, runs without a '
              f'loop-gain fault) = {1.5 * mx("rate_max", ng):.2f}',
              f'- rates.sustained_rms_rad_s = 1.5 x {mx("rate_rms", ng)} = '
              f'{1.5 * mx("rate_rms", ng):.2f}',
              f'- estimator.max_mismatch_m = 2 x median of per-run worst '
              f'({float(np.median(mism)):.3f}) = {2 * float(np.median(mism)):.2f}',
              f'- host.cpu_load = 2 x {mx("cpu", rows)} = {2 * mx("cpu", rows):.2f}',
              f'- command_delay: runs without a delay fault {min(nodelay)}..{max(nodelay)} s, '
              f'latency runs {sorted(lat)} s -> max_delay_s 0.10 (5 control ticks)']
    report.write_text('\n'.join(lines) + '\n', a.out)
    print('\n'.join(lines[-6:]))
    return 0


def main(argv=None):
    p = argparse.ArgumentParser(prog='python3 -m vnv.triage', description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--rules', default=None, help='rules file (default vnv/triage/rules.yaml)')
    sub = p.add_subparsers(dest='cmd', required=True)
    s = sub.add_parser('scan')
    s.add_argument('roots', nargs='+')
    s.add_argument('--out', required=True)
    s.add_argument('--release', default='')
    s.add_argument('--no-analyzer', action='store_true')
    s.set_defaults(fn=cmd_scan)
    r = sub.add_parser('report')
    r.add_argument('scans', nargs='+')
    r.add_argument('--out', required=True)
    r.add_argument('--name', default='triage_report')
    r.add_argument('--prefix', default='TRI')
    r.set_defaults(fn=cmd_report)
    g = sub.add_parser('regress')
    g.add_argument('--a', nargs='+', required=True, metavar='NAME_THEN_SCANS')
    g.add_argument('--b', nargs='+', required=True, metavar='NAME_THEN_SCANS')
    g.add_argument('--out', required=True)
    g.add_argument('--prefix', default='REG')
    g.add_argument('--note', default='')
    g.set_defaults(fn=cmd_regress)
    e = sub.add_parser('evaluate')
    e.add_argument('scans', nargs='+')
    e.add_argument('--out', required=True)
    e.add_argument('--note', default='')
    e.set_defaults(fn=cmd_evaluate)
    c = sub.add_parser('calibrate')
    c.add_argument('scans', nargs='+')
    c.add_argument('--out', required=True)
    c.set_defaults(fn=cmd_calibrate)
    a = p.parse_args(argv)
    return a.fn(a)


if __name__ == '__main__':
    sys.exit(main())
