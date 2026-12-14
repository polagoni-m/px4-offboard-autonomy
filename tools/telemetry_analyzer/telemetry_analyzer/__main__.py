"""Analyze recorded runs and write a test debrief per run.

  python3 -m telemetry_analyzer RUN_DIR [RUN_DIR ...] [--out DIR] [--limits limits.yaml]

Without --out, the debrief is written into each run folder (debrief.md / .html / .png).
Exit status: 0 if no check flagged in any run, 1 otherwise.
"""

import argparse
import os
import sys

from telemetry_analyzer import debrief
from telemetry_analyzer.analyze import analyze_run, load_limits


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('runs', nargs='+')
    p.add_argument('--out', default=None, help='write debriefs to OUT/<run name>/')
    p.add_argument('--limits', default=None)
    args = p.parse_args(argv)
    lim = load_limits(args.limits)
    any_flag = False
    for d in args.runs:
        a = analyze_run(d, lim)
        out = os.path.join(args.out, a.run.name) if args.out else d
        files = debrief.write(a, out)
        any_flag |= bool(a.flags)
        flags = ', '.join(a.flags) or '-'
        print(f'{a.run.name}: {a.verdict} [{flags}] -> {files["md"]}')
    return 1 if any_flag else 0


if __name__ == '__main__':
    sys.exit(main())
