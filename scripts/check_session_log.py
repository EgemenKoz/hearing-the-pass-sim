#!/usr/bin/env python3
"""Check that message, side and route of every planned walk are in the robot log.

    python scripts/check_session_log.py data/P003 --plan pilot5     # one P, I and A on both sides
    python scripts/check_session_log.py data/P003 --plan schedule   # robot walks of the schedule
    python scripts/check_session_log.py data/P003 --plan P,I_L,A_R  # own list

Run it after every walk (the walks still to come are then listed as missing) and at the end.
Exit code: 0 = complete, 1 = something is missing or inconsistent, 2 = cannot read the input.
Read-only, no ROS. Details: docs/LOG_CHECK.md.
"""
from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from hearing_pass import log_check as lc  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session_dir", help="session folder of one participant, e.g. data/P003")
    ap.add_argument("--plan", required=True,
                    help="pilot5, schedule, or a comma list such as P,I_L,I_R")
    args = ap.parse_args(argv)
    try:
        if args.plan.strip().lower() == "schedule":
            if not os.path.isdir(args.session_dir):
                raise lc.LogCheckError("session folder not found: %s" % args.session_dir)
            plan = lc.schedule_plan(args.session_dir)
        else:
            plan = lc.parse_plan(args.plan)
        result = lc.check_session(args.session_dir, plan)
    except lc.LogCheckError as exc:
        print("ERROR: %s" % exc, file=sys.stderr)
        return 2
    print(lc.format_report(result))
    return 0 if result["complete"] else 1


if __name__ == "__main__":
    sys.exit(main())
