"""Defect-ticket style triage report (Markdown + JSON) and the release comparison."""

import csv
import json
import os
from typing import Dict, List, Optional

from vnv import PROBLEM_REPORTS_FILE, REPO_ROOT
from vnv import requirements as vreq
from vnv.triage import severity_rank
import yaml

MATRIX_CSV = os.path.join(REPO_ROOT, 'results', 'vnv', 'traceability_matrix.csv')

TITLES = {
    'px4_mode_change': 'PX4 leaves OFFBOARD in flight before the node asks to land',
    'px4_failsafe_flag': 'PX4 failsafe flag raised in flight',
    'node_failsafe': 'Node enters a failsafe state',
    'estimator_reset': 'EKF2 position / height reset in flight',
    'estimator_inconsistency': 'Height and vertical velocity estimate disagree',
    'setpoint_dropout': 'Offboard setpoint stream stops',
    'command_delay': 'Commands reach PX4 late (command-path delay)',
    'thrust_saturation': 'Collective thrust at MPC_THR_MAX in flight',
    'tracking_excursion': 'Mission tracking error above 0.5 m',
    'rate_spike': 'Roll/pitch rate spike',
    'rate_oscillation': 'Sustained roll/pitch rate oscillation',
    'recorder_stall': 'Recorder stall: setpoints arrive late in a burst',
    'clock_step': 'Time-sync clock step',
    'loop_overrun': 'Node control tick overrun',
    'px4_log_gap': 'PX4 SITL stall (ULog sample gap)',
    'cpu_load': 'High PX4 CPU load',
    'analyzer_tracking': 'Analyzer: mission tracking RMSE / max above limit',
    'analyzer_lag': 'Analyzer: velocity response lags the command',
    'analyzer_oscillation': 'Analyzer: oscillating tracking error',
}


def matrix_verdicts(path: str = MATRIX_CSV) -> Dict[str, str]:
    if not os.path.isfile(path):
        return {}
    with open(path) as f:
        return {r['id']: r['verdict'] for r in csv.DictReader(f)}


def problem_reports(path: str = PROBLEM_REPORTS_FILE) -> Dict[str, Dict]:
    with open(path) as f:
        return {r['id']: r for r in yaml.safe_load(f)['reports']}


def match_problem_reports(cluster: Dict, sigs: Dict) -> List[str]:
    """PR ids whose signature (event types, optional subsystems, optional runs) matches."""
    out = []
    paths = [i['path'] for i in cluster['members']]
    for pr, sig in sorted(sigs.items()):
        if cluster['type'] not in sig.get('types', []):
            continue
        if sig.get('subsystems') and cluster['subsystem'] not in sig['subsystems']:
            continue
        if sig.get('runs') and not any(p.endswith(r) or ('/' + r) in p
                                       for p in paths for r in sig['runs']):
            continue
        out.append(pr)
    return out


def _fmt(x, nd=2):
    return '-' if x is None else f'{x:.{nd}f}'


def _affected(i: Dict) -> Dict:
    return {'run': i['run'], 'path': i['path'], 'release': i.get('release', ''),
            'scenario': i['scenario'], 'controller': i['controller'], 'seed': i['seed'],
            'events': i['count'], 'first_bad_s': i['first_event']['t_first_bad_s'],
            't_rel_s': i['first_event']['t_rel_s']}


def tickets(clusters: List[Dict], scans: List[Dict], rules: Dict,
            prefix: str = 'TRI') -> List[Dict]:
    verdicts = matrix_verdicts()
    prs = problem_reports()
    known = set(vreq.ids())
    by_path = {s['path']: s for s in scans}
    out = []
    order = sorted(clusters, key=lambda c: (
        -max(severity_rank(i['severity']) for i in c['members']),
        -len({i['path'] for i in c['members']}), c['type']))
    for n, c in enumerate(order, 1):
        mem = sorted(c['members'], key=lambda i: i['path'])
        first = min(mem, key=lambda i: (i['first_event']['t_rel_s']
                                        if i['first_event']['t_rel_s'] is not None else 1e9))
        rep = by_path.get(first['path'], {})
        req_ids = [r for r in rules['requirements'].get(c['type'], []) if r in known]
        peaks = [e['value'] for i in mem for e in i['events'] if e.get('value') is not None]
        pr_ids = match_problem_reports(c, rules.get('problem_reports', {}))
        t = {
            'id': f'{prefix}-{n:03d}',
            'title': f'{TITLES.get(c["type"], c["type"])} [{c["subsystem"]}]',
            'type': c['type'], 'subsystem': c['subsystem'],
            'severity': max((i['severity'] for i in mem), key=severity_rank),
            'count_events': sum(i['count'] for i in mem), 'count_runs': len(mem),
            'value_range': [min(peaks), max(peaks)] if peaks else None,
            'unit': first['first_event'].get('unit'),
            'affected_runs': [_affected(i) for i in mem],
            'first_bad': {
                'run': first['run'], 'path': first['path'],
                't_first_bad_s': first['first_event']['t_first_bad_s'],
                't_rel_s': first['first_event']['t_rel_s'],
                'detail': first['first_event']['detail']},
            'repro': {
                'run_dir': first['path'], 'ulog': rep.get('ulog'),
                'scenario': rep.get('scenario'), 'controller': rep.get('controller'),
                'seed': rep.get('seed'), 'px4_params_extra': rep.get('px4_params_extra'),
                'command': rep.get('rerun_command')},
            'requirements': [{'id': r, 'matrix_verdict': verdicts.get(r, 'n/a')}
                             for r in req_ids],
            'problem_reports': [{'id': p, 'status': prs[p]['status'],
                                 'summary': ' '.join(prs[p]['summary'].split())}
                                for p in pr_ids if p in prs],
            'attribution': sorted({e.get('attributed_by') for i in mem for e in i['events']
                                   if e.get('attributed_by')}),
        }
        out.append(t)
    return out


def tickets_markdown(tks: List[Dict], header: str = '') -> str:
    lines = ['# Triage report', '']
    if header:
        lines += [header, '']
    lines += ['| Ticket | Severity | Suspected subsystem | Title | Runs | Events | '
              'Problem report |', '|---|---|---|---|---|---|---|']
    for t in tks:
        prs = ', '.join(p['id'] for p in t['problem_reports']) or '-'
        lines.append(f'| {t["id"]} | {t["severity"]} | {t["subsystem"]} | {t["title"]} | '
                     f'{t["count_runs"]} | {t["count_events"]} | {prs} |')
    for t in tks:
        fb = t['first_bad']
        lines += ['', f'## {t["id"]}: {t["title"]}', '',
                  f'- **Severity:** {t["severity"]}; **suspected subsystem:** {t["subsystem"]}'
                  + (f' ({"; ".join(t["attribution"])})' if t['attribution'] else ''),
                  f'- **Count:** {t["count_events"]} events in {t["count_runs"]} runs'
                  + (f'; value range {_fmt(t["value_range"][0], 3)}-'
                     f'{_fmt(t["value_range"][1], 3)} {t["unit"]}' if t['value_range'] else ''),
                  f'- **First bad:** `{fb["run"]}` at PX4 t = {_fmt(fb["t_first_bad_s"])} s '
                  f'({_fmt(fb["t_rel_s"])} s after TAKEOFF): {fb["detail"]}',
                  f'- **Repro artifact:** `{t["repro"]["ulog"] or t["repro"]["run_dir"]}` '
                  f'(run folder `{t["repro"]["run_dir"]}`, scenario {t["repro"]["scenario"]}, '
                  f'controller {t["repro"]["controller"]}, seed {t["repro"]["seed"]})',
                  f'- **Re-run:** `{t["repro"]["command"]}`',
                  '- **Requirements:** ' + (', '.join(
                      f'{r["id"]} ({r["matrix_verdict"]})' for r in t['requirements']) or '-'),
                  '- **Problem report:** ' + ('; '.join(f'{p["id"]} ({p["status"]}): '
                                                        f'{p["summary"]}'
                                                        for p in t['problem_reports'])
                                              or 'none matches'),
                  '', '| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |',
                  '|---|---|---|---|---|']
        for r in t['affected_runs']:
            lines.append(f'| {r["path"]} | {r["release"] or "-"} | {r["events"]} | '
                         f'{_fmt(r["first_bad_s"])} | {_fmt(r["t_rel_s"])} |')
    return '\n'.join(lines) + '\n'


def regression(tks: List[Dict], runs_a: List[str], runs_b: List[str], name_a: str,
               name_b: str) -> Dict:
    """Classify each ticket as new, fixed or persisting by the releases it touches."""
    rows = []
    for t in tks:
        a = sorted({r['path'] for r in t['affected_runs'] if r['release'] == name_a})
        b = sorted({r['path'] for r in t['affected_runs'] if r['release'] == name_b})
        status = 'persisting' if a and b else 'new' if b else 'fixed' if a else 'n/a'
        rows.append({'ticket': t['id'], 'title': t['title'], 'subsystem': t['subsystem'],
                     'severity': t['severity'], 'status': status, 'runs_a': len(a),
                     'runs_b': len(b),
                     'problem_reports': [p['id'] for p in t['problem_reports']]})
    count = {k: sum(1 for r in rows if r['status'] == k) for k in ('new', 'fixed', 'persisting')}
    return {'release_a': name_a, 'release_b': name_b, 'runs_a': len(runs_a),
            'runs_b': len(runs_b), 'summary': count, 'clusters': rows}


def regression_markdown(reg: Dict, note: str = '') -> str:
    a, b = reg['release_a'], reg['release_b']
    s = reg['summary']
    lines = [f'# Regression summary: {a} -> {b}', '']
    if note:
        lines += [note, '']
    lines += [f'{reg["runs_a"]} runs in `{a}`, {reg["runs_b"]} runs in `{b}`. '
              f'**{s["new"]} new, {s["fixed"]} fixed, {s["persisting"]} persisting** clusters.',
              '', f'| Status | Ticket | Severity | Subsystem | Title | Runs in {a} | '
              f'Runs in {b} | Problem report |', '|---|---|---|---|---|---|---|---|']
    rank = {'new': 0, 'persisting': 1, 'fixed': 2, 'n/a': 3}
    for r in sorted(reg['clusters'], key=lambda r: (rank[r['status']], r['ticket'])):
        lines.append(f'| {r["status"]} | {r["ticket"]} | {r["severity"]} | {r["subsystem"]} | '
                     f'{r["title"]} | {r["runs_a"]}/{reg["runs_a"]} | {r["runs_b"]}/'
                     f'{reg["runs_b"]} | {", ".join(r["problem_reports"]) or "-"} |')
    return '\n'.join(lines) + '\n'


def write_json(obj, path: str):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, 'w') as f:
        json.dump(obj, f, indent=1, sort_keys=False)
        f.write('\n')


def write_text(text: str, path: str):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, 'w') as f:
        f.write(text)


def load_scans(paths: List[str], release: Optional[str] = None) -> List[Dict]:
    """Scan records from JSON files or folders of them (one record per file)."""
    out = []
    for p in paths:
        files = ([os.path.join(dp, f) for dp, _, fs in os.walk(p) for f in fs
                  if f.endswith('.json')] if os.path.isdir(p) else [p])
        for fp in sorted(files):
            with open(fp) as f:
                rec = json.load(f)
            if isinstance(rec, dict) and 'events' in rec:
                if release is not None:
                    rec['release'] = release
                out.append(rec)
    return out
