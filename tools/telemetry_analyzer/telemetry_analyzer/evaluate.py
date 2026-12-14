"""Score the analyzer against injected faults (ground_truth.yaml).

  python3 -m telemetry_analyzer.evaluate RUNS_ROOT [RUNS_ROOT ...] --out results/vnv

Writes analyzer_eval.csv (TP / FP / FN / TN and unscored verdicts per check),
analyzer_eval_runs.csv (verdict and value of every check on every run) and
analyzer_eval.md (both as tables).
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


def _pct(x):
    return 'n/a' if pd.isna(x) else f'{100 * x:.0f} %'


def write_markdown(summ: pd.DataFrame, runs: pd.DataFrame, path: str):
    n_runs = runs['run'].nunique()
    lines = ['# Telemetry analyzer evaluation', '',
             f'{n_runs} runs; ground truth in tools/telemetry_analyzer/ground_truth.yaml, '
             'limits in tools/telemetry_analyzer/limits.yaml.', '',
             '| Check | TP | FN | FP | TN | Recall | False-positive rate | '
             'Unscored runs flagged / not flagged | Not evaluated |',
             '|---|---|---|---|---|---|---|---|---|']
    for _, r in summ.iterrows():
        lines.append(f"| {r['check']} | {r['TP']} | {r['FN']} | {r['FP']} | {r['TN']} | "
                     f"{_pct(r['recall'])} | {_pct(r['false_positive_rate'])} | "
                     f"{r['unscored_flagged']} / {r['unscored_ok']} | {r['not_evaluated']} |")
    lines += ['', '## Per run', '',
              '| Run | Final state | ' + ' | '.join(CHECKS) + ' |',
              '|---|---|' + '---|' * len(CHECKS)]
    for name, g in runs.groupby('run', sort=True):
        cells = []
        for c in CHECKS:
            row = g[g['check'] == c].iloc[0]
            v = row['value']
            val = 'n/a' if pd.isna(v) else f'{v:.3g}'
            cells.append(f"{row['verdict']} ({val}) {row['outcome']}")
        lines.append(f"| {name} | {g['final_state'].iloc[0]} | " + ' | '.join(cells) + ' |')
    lines += ['', 'Cell format: verdict (metric value) outcome. Metrics: tracking = RMSE [m], '
              'lag = s, oscillation = high-passed error RMS [m], saturation = duty (fraction), '
              'dropouts = gap count.', '']
    with open(path, 'w') as f:
        f.write('\n'.join(lines))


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
    write_markdown(summ, runs, os.path.join(args.out, 'analyzer_eval.md'))
    print(summ.to_string(index=False))


if __name__ == '__main__':
    main()
