#!/usr/bin/env python3
"""run_session.py for only the first N walks (run_session.py itself has no walk limit).

    docker/run_walks.py N PARTICIPANT [run_session.py options...]
    e.g. docker/run_walks.py 4 903 --sim --human kinematic

Starts scripts/run_session.py and, once N ``response`` events are in the session's events file,
(N NEW ones: walks answered before this call, e.g. with --resume, do not count) stops it the
way an operator would: Ctrl+C (SIGINT), and a second one if a walk is already
running. A walk that was running at that moment is ended by run_session.py with abort reason
``operator`` - it is NOT one of the N walks. N = 0 runs the whole session.
Prints the wall time of every walk (request_sent -> response). Exit code 0 when N walks were
reached or the session completed, else run_session.py's.
"""
import csv
import glob
import os
import signal
import subprocess
import sys
import time

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    n, part, rest = int(sys.argv[1]), int(sys.argv[2]), sys.argv[3:]
    data_dir = os.path.join(REPO, "data")
    if "--data-dir" in rest:
        data_dir = os.path.abspath(rest[rest.index("--data-dir") + 1])
    pattern = os.path.join(data_dir, "*P%03d" % part, "*events*.csv")

    def events():
        rows = []
        for p in glob.glob(pattern):
            try:
                with open(p, newline="") as f:
                    rows += [(r.get("trial_id"), r.get("event")) for r in csv.DictReader(f)]
            except (OSError, csv.Error):
                pass
        return rows

    proc = subprocess.Popen([sys.executable, "-u", os.path.join(REPO, "scripts", "run_session.py"),
                             str(part)] + rest)
    # walks already answered before this call (--resume) do not count
    old = set(tid for tid, ev in events() if ev == "response")
    t_req, seen_done, reached = {}, set(), False
    try:
        while proc.poll() is None:
            now = time.time()
            for tid, ev in events():
                if ev == "request_sent" and tid not in t_req:
                    t_req[tid] = now
                elif ev == "response" and tid not in seen_done and tid not in old:
                    seen_done.add(tid)
                    print("[run_walks] walk %s done, %.1f s wall (request -> response)"
                          % (tid, now - t_req.get(tid, now)))
                    sys.stdout.flush()
            if n > 0 and len(seen_done) >= n:
                reached = True
                print("[run_walks] %d walks done: stopping the session (SIGINT)" % n)
                sys.stdout.flush()
                for sig, wait in ((signal.SIGINT, 3.0), (signal.SIGINT, 20.0),
                                  (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
                    if proc.poll() is not None:
                        break
                    proc.send_signal(sig)
                    try:
                        proc.wait(timeout=wait)
                    except subprocess.TimeoutExpired:
                        pass
                break
            time.sleep(0.25)
    except KeyboardInterrupt:
        proc.send_signal(signal.SIGINT)
    rc = proc.wait()
    print("[run_walks] run_session.py exit code %s, walks with a response: %d" % (rc, len(seen_done)))
    return 0 if reached else rc


if __name__ == "__main__":
    sys.exit(main())
