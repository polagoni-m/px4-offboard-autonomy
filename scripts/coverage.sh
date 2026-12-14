#!/usr/bin/env bash
# Structural coverage (gcov/lcov) of the C++ unit tests of px4_offboard_control.
#
#   scripts/coverage.sh [OUT_DIR]       (default results/vnv/coverage)
#
# Builds px4_offboard_control a second time with --coverage into build_cov/ and
# install_cov/ (the normal build is untouched), runs its gtests, and writes
#   OUT_DIR/coverage_summary.txt   lcov line / function / branch totals
#   OUT_DIR/coverage_by_file.md    per-file line and branch coverage
# Statement (line) and branch coverage only: MC/DC is NOT measured.
# Needs: lcov (>= 2.0) and the workspace built and sourced (px4_msgs and
# px4_offboard_interfaces come from install/).
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO"
OUT="${1:-results/vnv/coverage}"
mkdir -p "$OUT"
B=build_cov
I=install_cov

colcon build --packages-select px4_offboard_control --build-base "$B" --install-base "$I" \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug -DPX4_OFFBOARD_COVERAGE=ON \
  --event-handlers console_cohesion- >/dev/null
lcov --zerocounters --directory "$B/px4_offboard_control" >/dev/null
colcon test --packages-select px4_offboard_control --build-base "$B" --install-base "$I" \
  --ctest-args -L gtest >/dev/null
colcon test-result --test-result-base "$B/px4_offboard_control" | tail -n 1

RC=(--rc branch_coverage=1)
INFO="$B/coverage_all.info"
lcov --capture --directory "$B/px4_offboard_control" --base-directory "$REPO" \
  --output-file "$INFO" "${RC[@]}" --ignore-errors mismatch,inconsistent,negative >/dev/null
# Only the package's own sources: not tests, ROS, Eigen, OSQP or generated messages.
lcov --extract "$INFO" "$REPO/src/px4_offboard_control/src/*" \
  "$REPO/src/px4_offboard_control/include/*" --output-file "$B/coverage.info" "${RC[@]}" \
  --ignore-errors unused >/dev/null
# Same data without the compiler-generated exception branches (gcc emits a
# branch for every call that may throw; those are not decisions in the code).
lcov --extract "$INFO" "$REPO/src/px4_offboard_control/src/*" \
  "$REPO/src/px4_offboard_control/include/*" --output-file "$B/coverage_noexc.info" \
  "${RC[@]}" --rc no_exception_branch=1 --ignore-errors unused >/dev/null

{
  echo "Structural coverage of the px4_offboard_control C++ unit tests (gtest)"
  echo "Generated $(date -Iseconds) at commit $(git rev-parse --short HEAD) with $(lcov --version | head -n1)"
  echo "Scope: src/px4_offboard_control/src and include (tests, ROS 2, Eigen, OSQP excluded)."
  echo "Build: Debug, -O0, --coverage (gcc $(gcc -dumpfullversion))."
  echo "MC/DC (modified condition/decision coverage) is NOT measured."
  echo
  echo "== All branches, including compiler-generated exception branches"
  lcov --summary "$B/coverage.info" "${RC[@]}" 2>&1 | grep -E "lines|functions|branches"
  echo
  echo "== Exception branches excluded (decision branches in the source)"
  lcov --summary "$B/coverage_noexc.info" "${RC[@]}" 2>&1 | grep -E "lines|functions|branches"
} > "$OUT/coverage_summary.txt"

python3 - "$B/coverage_noexc.info" "$REPO" > "$OUT/coverage_by_file.md" <<'EOF'
import os
import sys

info, repo = sys.argv[1], sys.argv[2]
rows, cur = [], None
for line in open(info):
    line = line.strip()
    if line.startswith('SF:'):
        cur = {'file': os.path.relpath(line[3:], repo), 'LF': 0, 'LH': 0, 'BRF': 0, 'BRH': 0}
    elif cur is not None and line.split(':')[0] in ('LF', 'LH', 'BRF', 'BRH'):
        k, v = line.split(':')
        cur[k] = int(v)
    elif line == 'end_of_record' and cur is not None:
        rows.append(cur)
        cur = None


def pct(h, f):
    return f'{100.0 * h / f:.1f} %' if f else 'n/a'


print('| File | Lines hit / total | Line coverage | Branches hit / total | Branch coverage |')
print('|---|---|---|---|---|')
for r in sorted(rows, key=lambda r: r['file']):
    print(f"| {r['file']} | {r['LH']} / {r['LF']} | {pct(r['LH'], r['LF'])} | "
          f"{r['BRH']} / {r['BRF']} | {pct(r['BRH'], r['BRF'])} |")
LH, LF = sum(r['LH'] for r in rows), sum(r['LF'] for r in rows)
BH, BF = sum(r['BRH'] for r in rows), sum(r['BRF'] for r in rows)
print(f'| **total** | {LH} / {LF} | {pct(LH, LF)} | {BH} / {BF} | {pct(BH, BF)} |')
print()
print('Exception branches excluded. MC/DC is not measured.')
EOF
cat "$OUT/coverage_summary.txt"
