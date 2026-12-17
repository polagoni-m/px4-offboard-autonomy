"""Group events across runs into anomaly types.

1. Only ticket-worthy events (severity >= rules.cluster.min_severity) take part.
2. Per run, events with the same (type, subsystem) form one *instance* with a signature
   vector:
     log10(event count)
     log10(total duration + 0.01 s)
     log10(max(peak value / threshold, 1e-3))   (1 if the rule has no threshold)
     first-bad time relative to takeoff, divided by 60 s
3. Rule-based buckets: instances are only compared within the same (type, subsystem).
4. Inside a bucket: agglomerative clustering (scipy, average linkage, Euclidean) on the
   features standardized over all instances of the scan, cut at rules.cluster.distance.
No learning, no random state; the same scans always give the same clusters.
"""

import math
from typing import Dict, List

import numpy as np
from vnv.triage import severity_rank

FEATURES = ('log_count', 'log_duration', 'log_magnitude', 'first_bad_min')


def instances(scans: List[Dict], min_severity: str = 'medium') -> List[Dict]:
    """Run-level anomaly instances from scan records (one per run, type, subsystem)."""
    out: Dict = {}
    floor = severity_rank(min_severity)
    for s in scans:
        for e in s['events']:
            if severity_rank(e['severity']) < floor:
                continue
            key = (s['path'], e['type'], e['subsystem'])
            inst = out.setdefault(key, {
                'run': s['run'], 'path': s['path'], 'type': e['type'],
                'subsystem': e['subsystem'], 'scenario': s.get('scenario'),
                'controller': s.get('controller'), 'seed': s.get('seed'),
                'release': s.get('release', ''), 'events': []})
            inst['events'].append(e)
    res = []
    for inst in out.values():
        evs = inst['events']
        mags = []
        for e in evs:
            v, thr = e.get('value'), e.get('threshold')
            if v is not None and thr not in (None, 0):
                mags.append(abs(v) / abs(thr))
            else:
                mags.append(1.0)
        first = min(evs, key=lambda e: e['t_first_bad_s'] if e['t_first_bad_s'] is not None
                    else math.inf)
        dur = sum((e['duration_s'] or 0.0) for e in evs)
        inst.update(
            count=len(evs), total_duration_s=round(dur, 4),
            severity=max((e['severity'] for e in evs), key=severity_rank),
            first_event=first,
            features={'log_count': math.log10(len(evs)),
                      'log_duration': math.log10(dur + 0.01),
                      'log_magnitude': math.log10(max(max(mags), 1e-3)),
                      'first_bad_min': (first['t_rel_s'] or 0.0) / 60.0})
        res.append(inst)
    res.sort(key=lambda i: (i['type'], i['subsystem'], i['path']))
    return res


def standardize(x: np.ndarray) -> np.ndarray:
    mu = x.mean(axis=0)
    sd = x.std(axis=0)
    sd[sd < 1e-9] = 1.0
    return (x - mu) / sd


def cluster(insts: List[Dict], distance: float = 1.5) -> List[Dict]:
    """Assign insts[i]['cluster'] and return the clusters (lists of instances)."""
    from scipy.cluster.hierarchy import fcluster, linkage

    if not insts:
        return []
    x = standardize(np.array([[i['features'][f] for f in FEATURES] for i in insts]))
    buckets: Dict = {}
    for k, inst in enumerate(insts):
        buckets.setdefault((inst['type'], inst['subsystem']), []).append(k)
    clusters = []
    for key in sorted(buckets):
        idx = buckets[key]
        if len(idx) == 1:
            labels = [1]
        else:
            z = linkage(x[idx], method='average', metric='euclidean')
            labels = list(fcluster(z, t=distance, criterion='distance'))
        groups: Dict = {}
        for k, lab in zip(idx, labels):
            groups.setdefault(lab, []).append(insts[k])
        for lab in sorted(groups, key=lambda g: min(i['path'] for i in groups[g])):
            clusters.append({'type': key[0], 'subsystem': key[1], 'members': groups[lab]})
    for n, c in enumerate(clusters):
        for i in c['members']:
            i['cluster'] = n
    return clusters


def majority(labels: List) -> object:
    """Return the most frequent label.

    Ties go to the smallest label, so the result does not depend on set
    iteration order (string hashing is randomized per Python process).
    """
    return max(sorted(set(labels)), key=labels.count)


def purity(clusters: List[Dict], label_key: str = 'label') -> float:
    """Share of instances whose label equals their cluster's majority label."""
    total = hit = 0
    for c in clusters:
        labels = [i.get(label_key) for i in c['members']]
        if not labels:
            continue
        top = majority(labels)
        hit += labels.count(top)
        total += len(labels)
    return hit / total if total else math.nan
