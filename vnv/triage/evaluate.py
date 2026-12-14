"""Score the triage against the injected faults (labels.yaml).

Per run, the *suspected subsystem* is the subsystem of its top ticket-worthy event:
highest severity first, then the earliest first-bad timestamp (the first anomaly is the
most likely cause). A fault run counts as
  detected  if any ticket-worthy event names the expected subsystem
  top-1     if the top event names it
A nominal run with any ticket-worthy event is a false-ticket run. Clustering purity is
the share of clustered instances whose run label (scenario) is the majority label of
their cluster.
"""

import math
from typing import Dict, List, Optional

from vnv.triage import cluster as tcl
from vnv.triage import LABELS_FILE, severity_rank
import yaml


def load_labels(path: Optional[str] = None) -> Dict:
    with open(path or LABELS_FILE) as f:
        return yaml.safe_load(f)['scenarios']


def ticket_events(scan: Dict, min_severity: str = 'medium') -> List[Dict]:
    floor = severity_rank(min_severity)
    return [e for e in scan['events'] if severity_rank(e['severity']) >= floor]


def top_event(scan: Dict, min_severity: str = 'medium') -> Optional[Dict]:
    evs = ticket_events(scan, min_severity)
    if not evs:
        return None
    return sorted(evs, key=lambda e: (-severity_rank(e['severity']),
                                      e['t_first_bad_s'] if e['t_first_bad_s'] is not None
                                      else math.inf))[0]


def evaluate(scans: List[Dict], rules: Dict, labels: Optional[Dict] = None) -> Dict:
    labels = labels or load_labels()
    sev = rules['cluster']['min_severity']
    runs = []
    for s in scans:
        scen = s.get('scenario')
        if scen not in labels:
            continue
        exp = labels[scen]
        evs = ticket_events(s, sev)
        subs = sorted({e['subsystem'] for e in evs})
        top = top_event(s, sev)
        runs.append({'run': s['run'], 'path': s['path'], 'scenario': scen,
                     'controller': s.get('controller'), 'expected': exp,
                     'subsystems': subs, 'top_subsystem': top['subsystem'] if top else None,
                     'top_type': top['type'] if top else None,
                     'detected': (exp in subs) if exp else None,
                     'top1': (top is not None and top['subsystem'] == exp) if exp else None,
                     'ticket_events': len(evs),
                     'types': sorted({e['type'] for e in evs})})
    per = []
    for scen in labels:
        rs = [r for r in runs if r['scenario'] == scen]
        if not rs:
            continue
        exp = labels[scen]
        row = {'scenario': scen, 'expected': exp or '-', 'runs': len(rs)}
        if exp:
            row.update(detected=sum(r['detected'] for r in rs),
                       top1=sum(r['top1'] for r in rs),
                       other_subsystems=sorted({x for r in rs for x in r['subsystems']
                                                if x != exp}))
        else:
            row.update(runs_with_tickets=sum(1 for r in rs if r['ticket_events']),
                       types=sorted({t for r in rs for t in r['types']}))
        per.append(row)
    insts = tcl.instances([s for s in scans if s.get('scenario') in labels], sev)
    for i in insts:
        i['label'] = i['scenario']
    clusters = tcl.cluster(insts, rules['cluster']['distance'])
    ccount = []
    for n, c in enumerate(clusters):
        labs = [i['label'] for i in c['members']]
        top = max(set(labs), key=labs.count)
        ccount.append({'cluster': n, 'type': c['type'], 'subsystem': c['subsystem'],
                       'instances': len(labs), 'majority': top,
                       'majority_share': labs.count(top) / len(labs),
                       'labels': {x: labs.count(x) for x in sorted(set(labs))}})
    nominal_clusters = [c for c in ccount if 'nominal' in c['labels']]
    faults = [r for r in runs if r['expected']]
    return {
        'runs': runs, 'per_scenario': per, 'clusters': ccount,
        'purity': tcl.purity(clusters),
        'clusters_total': len(clusters),
        'clusters_touching_nominal': len(nominal_clusters),
        'clusters_only_nominal': sum(1 for c in nominal_clusters if len(c['labels']) == 1),
        'fault_runs': len(faults),
        'fault_detected': sum(r['detected'] for r in faults),
        'fault_top1': sum(r['top1'] for r in faults),
        'nominal_runs': sum(1 for r in runs if not r['expected']),
        'nominal_runs_with_tickets': sum(1 for r in runs
                                         if not r['expected'] and r['ticket_events'])}


def markdown(res: Dict, header: str = '') -> str:
    lines = ['# Triage evaluation', '']
    if header:
        lines += [header, '']
    lines += [f'- Fault runs: {res["fault_runs"]}; expected subsystem among the tickets: '
              f'**{res["fault_detected"]}/{res["fault_runs"]}**; top-1 suspected subsystem '
              f'correct: **{res["fault_top1"]}/{res["fault_runs"]}**',
              f'- Nominal runs with at least one ticket-worthy event: '
              f'**{res["nominal_runs_with_tickets"]}/{res["nominal_runs"]}**; clusters '
              f'(tickets) that include a nominal run: {res["clusters_touching_nominal"]} of '
              f'{res["clusters_total"]} ({res["clusters_only_nominal"]} with nominal runs only)',
              '- Clustering purity (instances whose fault label is the majority label of '
              'their cluster): '
              f'**{res["purity"] * 100:.0f} %**', '',
              '## Per fault', '',
              '| Scenario | Expected subsystem | Runs | Detected | Top-1 | Other subsystems '
              'ticketed |', '|---|---|---|---|---|---|']
    for p in res['per_scenario']:
        if p['expected'] != '-':
            lines.append(f'| {p["scenario"]} | {p["expected"]} | {p["runs"]} | '
                         f'{p["detected"]}/{p["runs"]} | {p["top1"]}/{p["runs"]} | '
                         f'{", ".join(p["other_subsystems"]) or "-"} |')
        else:
            lines.append(f'| {p["scenario"]} | (none) | {p["runs"]} | false-ticket runs: '
                         f'{p["runs_with_tickets"]}/{p["runs"]} | - | '
                         f'{", ".join(p["types"]) or "-"} |')
    lines += ['', '## Per run', '', '| Run | Expected | Top event (subsystem) | Detected | '
              'Top-1 | Ticket-worthy event types |', '|---|---|---|---|---|---|']
    for r in res['runs']:
        top = f'{r["top_type"]} ({r["top_subsystem"]})' if r['top_type'] else '-'
        det = '-' if r['detected'] is None else ('yes' if r['detected'] else 'no')
        t1 = '-' if r['top1'] is None else ('yes' if r['top1'] else 'no')
        lines.append(f'| {r["run"]} | {r["expected"] or "none"} | {top} | {det} | {t1} | '
                     f'{", ".join(r["types"]) or "-"} |')
    lines += ['', '## Clusters', '', '| # | Type | Subsystem | Instances | Labels | '
              'Majority share |', '|---|---|---|---|---|---|']
    for c in res['clusters']:
        labs = ', '.join(f'{k} {v}' for k, v in c['labels'].items())
        lines.append(f'| {c["cluster"]} | {c["type"]} | {c["subsystem"]} | {c["instances"]} | '
                     f'{labs} | {c["majority_share"] * 100:.0f} % |')
    return '\n'.join(lines) + '\n'
