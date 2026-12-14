#!/usr/bin/env bash
# Requirements-based V&V for px4-offboard-autonomy.
#
#   scripts/run_vnv.sh [stage ...]
#
# Stages (default: all, in this order):
#   sitl       fly the V&V SITL scenarios into $RUNS (nominal, step, failsafes)   ~16 min
#   faults     fly the analyzer evaluation faults into $EVAL_RUNS                ~25 min
#   unit       colcon test (gtest + pytest + lint) for the workspace packages
#   coverage   gcov/lcov line + branch coverage of the C++ unit tests
#   scenario   pytest scenario tests on the recorded runs (vnv/tests)
#   analyzer   analyzer unit tests, debriefs for every run, TP/FP evaluation
#   matrix     traceability matrix -> $OUT/traceability_matrix.{csv,md,html}
#
# Needs a built and sourced workspace (colcon build; source install/setup.bash)
# and, for the SITL stages, PX4_DIR / XRCE_AGENT as in the README.
# Environment: RUNS (runs/vnv), EVAL_RUNS (runs/analyzer_eval), OUT (results/vnv),
# SEEDS ("1 2 3" nominal), STEP_SEEDS ("1 2"), FAULT_SEEDS ("1 2"),
# ROS_DOMAIN_ID / GZ_PARTITION (set them to isolate from other ROS 2 / Gazebo users).
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO"
RUNS="${RUNS:-runs/vnv}"
EVAL_RUNS="${EVAL_RUNS:-runs/analyzer_eval}"
OUT="${OUT:-results/vnv}"
SEEDS="${SEEDS:-1 2 3}"
STEP_SEEDS="${STEP_SEEDS:-1 2}"
FAULT_SEEDS="${FAULT_SEEDS:-1 2}"
CONTROLLERS="mpc baseline_ff"
export PYTHONPATH="$REPO:$REPO/tools/telemetry_analyzer${PYTHONPATH:+:$PYTHONPATH}"
mkdir -p "$OUT"

run_exp() {  # run_experiments with the scenario's own output folder
  local out="$1"; shift
  ros2 run px4_offboard_eval run_experiments --out "$out" "$@"
}

stage_sitl() {
  # shellcheck disable=SC2086
  run_exp "$RUNS/nominal" --scenario nominal --controllers $CONTROLLERS --seeds $SEEDS
  # shellcheck disable=SC2086
  run_exp "$RUNS/step" --scenario step --controllers $CONTROLLERS --seeds $STEP_SEEDS
  for s in link_loss position_loss geofence; do
    run_exp "$RUNS/failsafe" --scenario "$s" --controllers mpc --seeds 1
  done
}

stage_faults() {
  for s in fault_gain fault_latency fault_thrust fault_thrust_mild fault_dropout; do
    # shellcheck disable=SC2086
    run_exp "$EVAL_RUNS/$s" --scenario "$s" --controllers $CONTROLLERS --seeds $FAULT_SEEDS
  done
}

stage_unit() {
  colcon test --packages-select px4_offboard_control px4_offboard_eval px4_offboard_bringup \
    --ctest-args -LE sitl --event-handlers console_cohesion+
  colcon test-result --verbose
  mkdir -p "$OUT/unit"
  rm -f "$OUT"/unit/*.xml
  cp build/px4_offboard_control/test_results/px4_offboard_control/*.gtest.xml "$OUT/unit/"
}

stage_coverage() {
  scripts/coverage.sh "$OUT/coverage"
}

stage_scenario() {
  # Scenario tests never fail the script: a FAIL is a result, recorded in the matrix.
  VNV_RUNS="$RUNS" python3 -m pytest vnv/tests -p vnv.pytest_plugin \
    --vnv-report "$OUT/pytest_results.json" --junitxml "$OUT/pytest_junit.xml" -q -rfEs || true
}

stage_analyzer() {
  python3 -m pytest tools/telemetry_analyzer/tests -q
  # One debrief per recorded run; exit status 1 only means "something was flagged".
  local dirs=()
  for d in "$RUNS"/*/*/ "$EVAL_RUNS"/*/*/; do
    if [ -f "$d/status.csv" ]; then dirs+=("$d"); fi
  done
  if [ ${#dirs[@]} -gt 0 ]; then
    python3 -m telemetry_analyzer "${dirs[@]}" --out "$OUT/debriefs" || true
  fi
  # TP / FP evaluation needs the nominal runs and the fault runs.
  if [ -d "$RUNS/nominal" ] && [ -d "$EVAL_RUNS" ]; then
    python3 -m telemetry_analyzer.evaluate "$RUNS/nominal" "$EVAL_RUNS" --out "$OUT"
  fi
}

stage_matrix() {
  python3 -m vnv matrix --pytest "$OUT/pytest_results.json" --gtest "$OUT/unit" --out "$OUT"
}

stages=("$@")
if [ ${#stages[@]} -eq 0 ]; then
  stages=(sitl faults unit coverage scenario analyzer matrix)
fi
for st in "${stages[@]}"; do
  echo "=== run_vnv: $st"
  "stage_$st"
done
