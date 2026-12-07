#!/usr/bin/env python3
"""Generate (or check) the trial schedule of one participant (task T2, no ROS).

The schedule is ``session.n_blocks`` blocks x (``session.robot_per_block`` robot walks +
``session.catch_per_block`` catch walks) from config/experiment.yaml (default 3 x (8 + 2) = 30).
All constraints and the algorithm are documented in src/hearing_pass/schedule.py and
docs/reference/T2.md. The same participant ID and seed give a byte-identical schedule on every
platform and Python version.

Usage:
    python scripts/make_schedule.py 3                     # -> data/P003/schedule_P003.csv/.json
    python scripts/make_schedule.py 3 --seed 1003         # explicit seed (default = participant ID)
    python scripts/make_schedule.py 3 --out /tmp/p3       # other output folder
    python scripts/make_schedule.py 3 --synthetic         # -> data/SYNTHETIC_P003/SYNTHETIC_schedule_P003.*
    python scripts/make_schedule.py 3 --print --dry-run   # show the table, write nothing
    python scripts/make_schedule.py --check data/P003/schedule_P003.csv

Options:
    participant           participant ID 1..999 (zero-padded to 3 digits in file names)
    --seed N              RNG seed (default: participant ID)
    --out DIR             output folder (default: <session.data_dir>/P###, relative to the repo)
    --synthetic           SYNTHETIC_ folder and file names (simulation sessions)
    --code-digits {mixed,4,5}
                          digit-code length (default mixed: half of every condition 4, half 5)
    --config PATH         config file (default: config/experiment.yaml)
    --set KEY=VALUE       config override, e.g. --set session.catch_per_block=2 (repeatable)
    --force               overwrite an existing, different schedule (refused by default)
    --print               print the schedule table
    --dry-run             do not write files
    --check FILE          validate an existing schedule CSV/JSON and exit (0 valid, 1 invalid)

Exit codes: 0 ok, 1 invalid schedule (--check), 2 refused / bad arguments.
"""
from __future__ import annotations

import argparse
import io
import os
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "src"))

from hearing_pass import io_formats as iof  # noqa: E402
from hearing_pass import schedule as sch  # noqa: E402
from hearing_pass.config import ConfigError, load_config, parse_set_args  # noqa: E402


def build_parser():
    ap = argparse.ArgumentParser(
        description="Generate or check the trial schedule of one participant (no ROS).")
    ap.add_argument("participant", nargs="?", type=int, help="participant ID 1..999")
    ap.add_argument("--seed", type=int, default=None, help="RNG seed (default: participant ID)")
    ap.add_argument("--out", default=None, help="output folder (default: <data_dir>/P###)")
    ap.add_argument("--synthetic", action="store_true",
                    help="SYNTHETIC_ folder and file names (simulation sessions)")
    ap.add_argument("--code-digits", default="mixed", choices=list(sch.CODE_DIGITS_OPTIONS))
    ap.add_argument("--config", default=None, help="config file (default config/experiment.yaml)")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                    help="config override (repeatable)")
    ap.add_argument("--force", action="store_true", help="overwrite a different existing schedule")
    ap.add_argument("--print", dest="print_table", action="store_true", help="print the table")
    ap.add_argument("--dry-run", action="store_true", help="write nothing")
    ap.add_argument("--check", default=None, metavar="FILE",
                    help="validate an existing schedule CSV/JSON and exit")
    return ap


def _read_text(path):
    with io.open(path, "r", encoding="utf-8", newline="") as f:
        return f.read()


def default_out_dir(cfg, participant, synthetic=False):
    data_dir = str(cfg.get_path("session.data_dir"))
    if not os.path.isabs(data_dir):
        data_dir = os.path.join(REPO_ROOT, data_dir)
    return iof.session_dir(data_dir, participant, synthetic=synthetic)


def main(argv=None):
    args = build_parser().parse_args(argv)
    try:
        cfg = load_config(args.config, overrides=parse_set_args(args.set))
    except (ConfigError, ValueError, OSError) as e:
        print("ERROR: config: %s" % e, file=sys.stderr)
        return 2

    if args.check:
        try:
            rows = sch.read_schedule(args.check)
        except (sch.ScheduleError, ValueError, KeyError, OSError) as e:
            print("INVALID: %s: %s" % (args.check, e))
            return 1
        problems = sch.check_schedule(rows, cfg=cfg)
        if problems:
            print("INVALID: %s" % args.check)
            for p in problems:
                print("  - %s" % p)
            return 1
        if args.print_table:
            print(sch.format_table(rows))
        print("OK: %s (%d walks, participant %d, seed %d)"
              % (args.check, len(rows), rows[0]["participant"], rows[0]["seed"]))
        return 0

    if args.participant is None:
        print("ERROR: participant ID required (or use --check FILE)", file=sys.stderr)
        return 2
    try:
        rows = sch.schedule_from_config(cfg, args.participant, seed=args.seed,
                                        code_digits=args.code_digits)
    except sch.ScheduleError as e:
        print("ERROR: %s" % e, file=sys.stderr)
        return 2

    if args.print_table or args.dry_run:
        print(sch.format_table(rows))
    if args.dry_run:
        print("dry run: nothing written (participant %d, seed %d)"
              % (rows[0]["participant"], rows[0]["seed"]))
        return 0

    out_dir = args.out or default_out_dir(cfg, args.participant, args.synthetic)
    csv_path, json_path = sch.schedule_paths(out_dir, args.participant, args.synthetic)
    meta = sch.schedule_meta(rows, code_digits=args.code_digits)
    new_csv = sch.schedule_csv_text(rows)
    if os.path.isfile(csv_path) or os.path.isfile(json_path):
        same = os.path.isfile(csv_path) and _read_text(csv_path) == new_csv
        if same and os.path.isfile(json_path):
            try:
                same = sch.read_schedule(json_path) == sch.read_schedule(csv_path)
            except (sch.ScheduleError, ValueError, KeyError):
                same = False
        if same:
            print("unchanged: %s already holds this schedule" % csv_path)
            return 0
        if not args.force:
            print("REFUSED: %s or %s exists with a different schedule (another seed or "
                  "settings?). Use --force to overwrite." % (csv_path, json_path),
                  file=sys.stderr)
            return 2
    csv_path, json_path = sch.write_schedule(rows, out_dir, args.participant,
                                             synthetic=args.synthetic, meta=meta)
    n_catch = sum(1 for r in rows if r["type"] == "catch")
    print("wrote %s" % csv_path)
    print("wrote %s" % json_path)
    print("participant %d, seed %d: %d walks (%d robot, %d catch)%s"
          % (rows[0]["participant"], rows[0]["seed"], len(rows), len(rows) - n_catch, n_catch,
             " SYNTHETIC" if args.synthetic else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
