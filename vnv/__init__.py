"""Requirements-based verification for px4-offboard-autonomy.

  requirements/flight_control.yaml   the requirements and acceptance criteria
  vnv/scenario_metrics.py            metrics computed from recorded SITL runs
  vnv/tests/                         pytest tests linked to requirements (@pytest.mark.req)
  requirements/gtest_map.yaml        gtest cases linked to requirements
  requirements/problem_reports.yaml  root cause of each FAIL (limits are never changed)
  vnv/matrix.py                      traceability matrix (csv / md / html)

Run everything with scripts/run_vnv.sh, or `python3 -m vnv --help`.
"""

import os
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REQUIREMENTS_FILE = os.path.join(REPO_ROOT, 'requirements', 'flight_control.yaml')
GTEST_MAP_FILE = os.path.join(REPO_ROOT, 'requirements', 'gtest_map.yaml')
PROBLEM_REPORTS_FILE = os.path.join(REPO_ROOT, 'requirements', 'problem_reports.yaml')

# px4_offboard_eval.metrics is plain numpy/pandas; make it importable without
# a sourced ROS workspace (CI unit job, plain pytest).
_EVAL_SRC = os.path.join(REPO_ROOT, 'src', 'px4_offboard_eval')
try:
    import px4_offboard_eval.metrics  # noqa: F401
except ImportError:  # pragma: no cover - depends on the environment
    if _EVAL_SRC not in sys.path:
        sys.path.insert(0, _EVAL_SRC)
