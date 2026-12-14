"""Shared helpers for the requirement-linked scenario tests.

SITL scenario tests read recorded runs from $VNV_RUNS (default runs/vnv, as
written by scripts/run_vnv.sh). If no run of the required scenario exists the
test is skipped, which the traceability matrix reports as NOT TESTED.
"""

import math
import os
import sys

import pytest

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if REPO not in sys.path:
    sys.path.insert(0, REPO)

from vnv import requirements as vreq  # noqa: E402
from vnv import scenario_metrics as sm  # noqa: E402

REQS = vreq.by_id()


def runs_root():
    return os.path.join(REPO, os.environ.get('VNV_RUNS', 'runs/vnv'))


def runs_for(req_id):
    """Return the run folders covering the requirement's scenarios and controllers."""
    r = REQS[req_id]
    dirs = []
    for scen in r['scenario']:
        for ctrl in r['controllers']:
            dirs += sm.run_dirs(runs_root(), scenario=scen, controller=ctrl)
    if not dirs:
        pytest.skip(f'no recorded SITL run for scenario(s) {r["scenario"]} '
                    f'controller(s) {r["controllers"]} under {runs_root()}')
    return dirs


def verify(req_id, metric_fn, evidence, source_file='status.csv'):
    """Evaluate the requirement's metric on every applicable run and assert the limit.

    `metric_fn(run_dir)` returns a dict containing the requirement's metric.
    Every run is recorded as evidence; the assertion lists the runs that fail.
    """
    r = REQS[req_id]
    limit = r['limit']
    failures = []
    for d in runs_for(req_id):
        m = metric_fn(d)
        value = m.get(r['metric'], math.nan)
        ok = vreq.check(value, limit)
        rel = os.path.relpath(os.path.join(d, source_file), REPO)
        evidence(req_id, r['metric'], value, vreq.describe(limit), ok, rel,
                 m.get('error', ''))
        if not ok:
            failures.append(f'{os.path.basename(d)}: {r["metric"]} = {value!r} '
                            f'(limit {vreq.describe(limit)}) {m.get("error", "")}')
    assert not failures, f'{req_id} not met in {len(failures)} run(s):\n' + '\n'.join(failures)
