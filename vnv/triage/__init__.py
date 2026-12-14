"""Batch log triage: event detection, clustering and defect-style reports over many runs.

  vnv/triage/parsers.py     PX4 ULog (pyulog) + recorder CSV loading, clock mapping
  vnv/triage/detectors.py   rule-based event detectors (pure numpy) and the per-run scan
  vnv/triage/cluster.py     run-level anomaly signatures and agglomerative clustering
  vnv/triage/report.py      tickets (Markdown + JSON) and the release-to-release summary
  vnv/triage/evaluate.py    scoring against the injected faults (labels.yaml)
  vnv/triage/rules.yaml     every threshold, with where it comes from

Command line: python3 -m vnv.triage --help
"""

import os

TRIAGE_DIR = os.path.dirname(os.path.abspath(__file__))
RULES_FILE = os.path.join(TRIAGE_DIR, 'rules.yaml')
LABELS_FILE = os.path.join(TRIAGE_DIR, 'labels.yaml')

SUBSYSTEMS = ('estimator', 'controller', 'offboard link', 'PX4 failsafe', 'host timing')
SEVERITIES = ('info', 'low', 'medium', 'high')


def severity_rank(sev: str) -> int:
    return SEVERITIES.index(sev)
