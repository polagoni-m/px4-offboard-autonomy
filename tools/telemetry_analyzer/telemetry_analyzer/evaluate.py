"""Score the analyzer against injected faults (ground_truth.yaml).

  python3 -m telemetry_analyzer.evaluate RUNS_ROOT [RUNS_ROOT ...] --out results/vnv

Writes analyzer_eval.csv (TP / FP / FN / TN and unscored verdicts per check)
and analyzer_eval_runs.csv (verdict and value of every check on every run).
"""

import argparse
import glob
import os

import pandas as pd
from telemetry_analyzer.analyze import analyze_run, CHECKS, load_limits
import yaml

GROUND_TRUTH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                            'ground_truth.yaml')


def label(gt, scenario, check):
    sc = gt['scenarios'].get(scenario)
    if sc is None:
        return None
    if check in sc.get('positive', []):
        return 'positive'
    if check in sc.get('negative', []):
        return 'negative'
    return 'unscored'


def outcome(lab, verdict):
    if verdict == 'N/A' or lab is None:
        return 'NOT_EVALUATED'
    flagged = verdict == 'FLAG'
    if lab == 'positive':
        return 'TP' if flagged else 'FN'
    if lab == 'negative':
        return 'FP' if flagged else 'TN'
    return 'UNSCORED_FLAG' if flagged else 'UNSCORED_OK'


def evaluate(roots, limits=None, gt_path=GROUND_TRUTH):
    with open(gt_path) as f:
        gt = yaml.safe_load(f)
    lim = limits or load_limits()
    rows = []
    for root in roots:
        for st in sorted(glob.glob(os.path.join(root, '**', 'status.csv'), recursive=True)):
            d = os.path.dirname(st)
            a = analyze_run(d, lim)
            scen = a.run.meta.get('scenario', '?')
            for r in a.results:
                lab = label(gt, scen, r.check)
                rows.append({'run': a.run.name, 'scenario': scen,
                             'controller': a.run.meta.get('controller'),
                             'seed': a.run.meta.get('seed'), 'final_state': (
                                 str(a.run.status['state'].iloc[-1])
                                 if not a.run.status.empty else 'NO_DATA'),
                             'check': r.check, 'label': lab, 'verdict': r.verdict,
                             'outcome': outcome(lab, r.verdict), 'metric': r.metric,
                             'value': r.value, 'detail': r.detail})
    return pd.DataFrame(rows)


def summarize(runs: pd.DataFrame) -> pd.DataFrame:
    out = []
    for check in CHECKS:
        g = runs[runs['check'] == check]
        c = g['outcome'].value_counts()
        tp, fp, fn, tn = (int(c.get(k, 0)) for k in ('TP', 'FP', 'FN', 'TN'))
        out.append({
            'check': check, 'TP': tp, 'FP': fp, 'FN': fn, 'TN': tn,
            'recall': tp / (tp + fn) if tp + fn else float('nan'),
            'precision': tp / (tp + fp) if tp + fp else float('nan'),
            'false_positive_rate': fp / (fp + tn) if fp + tn else float('nan'),
            'unscored_flagged': int(c.get('UNSCORED_FLAG', 0)),
            'unscored_ok': int(c.get('UNSCORED_OK', 0)),
            'not_evaluated': int(c.get('NOT_EVALUATED', 0)),
        })
    return pd.DataFrame(out)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('roots', nargs='+', help='folders containing run folders')
    p.add_argument('--out', required=True)
    p.add_argument('--limits', default=None)
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)
    runs = evaluate(args.roots, load_limits(args.limits))
    runs.to_csv(os.path.join(args.out, 'analyzer_eval_runs.csv'), index=False)
    summ = summarize(runs)
    summ.to_csv(os.path.join(args.out, 'analyzer_eval.csv'), index=False)
    print(summ.to_string(index=False))


if __name__ == '__main__':
    main()
