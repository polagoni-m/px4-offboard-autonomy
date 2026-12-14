"""pytest plugin: requirement markers and evidence records for the traceability matrix.

Use with `python3 -m pytest -p vnv.pytest_plugin --vnv-report results.json`.

  @pytest.mark.req('FC-ALT-001')      links a test to one or more requirement ids
  evidence(req, metric, value, ...)   fixture; attaches measured values to the test

The report holds one record per test: node id, linked requirements, outcome
(passed / failed / skipped), the failure or skip message, and the evidence.
"""

import json
import math
import os

import pytest

_RECORDS = []


def pytest_addoption(parser):
    parser.addoption('--vnv-report', default=None,
                     help='write requirement-linked test results to this JSON file')


def pytest_configure(config):
    config.addinivalue_line('markers', 'req(*ids): requirement ids this test verifies')
    config.addinivalue_line('markers', 'sitl: test reads recorded PX4 SITL runs')


@pytest.fixture
def evidence(request):
    """Collect evidence records (req, metric, value, limit, passed, source, note)."""
    items = []
    request.node._vnv_evidence = items

    def add(req, metric, value, limit, passed, source, note=''):
        if isinstance(value, float) and (math.isnan(value) or math.isinf(value)):
            value = None
        items.append({'req': req, 'metric': metric, 'value': value, 'limit': limit,
                      'passed': bool(passed), 'source': source, 'note': note})
    return add


def _message(rep):
    if rep.passed:
        return ''
    lr = rep.longrepr
    if isinstance(lr, tuple) and len(lr) == 3:      # skip: (file, line, reason)
        return str(lr[2])
    text = getattr(rep, 'longreprtext', '') or str(lr)
    lines = [ln for ln in text.splitlines() if ln.startswith('E ')]
    return '\n'.join(lines)[:1500] if lines else text[-1500:]


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    rep = outcome.get_result()
    final = rep.when == 'call' or (rep.when == 'setup' and not rep.passed)
    if not final:
        return
    reqs = [rid for m in item.iter_markers('req') for rid in m.args]
    _RECORDS.append({
        'nodeid': item.nodeid,
        'reqs': reqs,
        'sitl': item.get_closest_marker('sitl') is not None,
        'outcome': rep.outcome,
        'message': _message(rep),
        'evidence': getattr(item, '_vnv_evidence', []),
    })


def pytest_sessionfinish(session, exitstatus):
    path = session.config.getoption('--vnv-report')
    if not path:
        return
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, 'w') as f:
        json.dump({'records': _RECORDS}, f, indent=1, default=str)
