#!/usr/bin/env python3
"""Play experimenter E2 for a ROBOT-mode run_session.py (no --sim) in the fake-robot rehearsal.

    drive_session.py [--walks N] [--pause S] [--abort-walk K --abort-after S] -- CMD [ARGS...]
    e.g. drive_session.py --walks 10 -- scripts/robot_session.sh session 906 --data-dir DIR

Starts CMD with a pipe on stdin, reads its output, and answers every prompt of the robot-mode
runner the way an operator would (Enter for the sync chime and each walk, the F2 answers, "n"
to repeats). After N answered walks it types ``q`` at the next prompt (N = 0: whole session).
``--abort-walk K``: types ``a`` + Enter ``--abort-after`` seconds into the K-th walk of this run
(the runner's abort key; without a tty the runner reads whole lines).
All answers are canned: the session this produces is SYNTHETIC, never study data.
Exit code = CMD's.
"""
import argparse
import os
import re
import subprocess
import sys
import threading
import time

NOTE = "SYNTHETIC fakerobot rehearsal"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--walks", type=int, default=0)
    ap.add_argument("--pause", type=float, default=3.0,
                    help="s to wait before starting each walk (robot / person back on the marks)")
    ap.add_argument("--abort-walk", type=int, default=0)
    ap.add_argument("--abort-after", type=float, default=8.0)
    ap.add_argument("cmd", nargs=argparse.REMAINDER)
    a = ap.parse_args()
    cmd = a.cmd[1:] if a.cmd and a.cmd[0] == "--" else a.cmd
    if not cmd:
        ap.error("no command")
    env = dict(os.environ, PYTHONUNBUFFERED="1")
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, env=env)
    st = {"done": 0, "started": 0}

    def send(text):
        sys.stdout.write("\n[drive] -> %r\n" % text)
        sys.stdout.flush()
        try:
            p.stdin.write((text + "\n").encode())
            p.stdin.flush()
        except (BrokenPipeError, OSError):
            pass

    def start_or_quit():
        if a.walks and st["done"] >= a.walks:
            return "q"
        time.sleep(a.pause)
        return ""

    def saved():
        st["done"] += 1
        return ""

    def running():
        st["started"] += 1
        if a.abort_walk and st["started"] == a.abort_walk:
            th = threading.Timer(a.abort_after, lambda: send("a"))
            th.daemon = True
            th.start()
        return None

    rules = [
        (r"Enter = show the code and start the walk, q = stop the session: $", start_or_quit),
        (r"Enter = play the SYNC CHIME .*s = skip: $", lambda: ""),
        (r"reported correctly\? \[y/n/na\]: $", lambda: "y"),
        (r"Comfort 1-7 \[na\]: $", lambda: "5"),
        (r"N\(not sure\) \[na\]: $", lambda: "na"),
        (r"Trial valid\? \[[^\]]*\] \(controller: [^)]*\): $", lambda: ""),
        (r"Note \(Enter = none\): $", lambda: NOTE),
        (r"Save these answers\? \[Y/n\]: $", saved),
        (r"Repeat them now\? \[Y/n\]: $", lambda: "n"),
        (r"BREAK\. Enter = start block \d+, q = stop the session: $",
         lambda: "q" if (a.walks and st["done"] >= a.walks) else ""),
        (r"Continue anyway\? \[y/N\]: $", lambda: "n"),
        (r"assumption\? \[y/N\]: $", lambda: "n"),
        (r"Continue despite the warnings above\? \[y/N\]: $", lambda: "y"),
        (r"not study data\)\? \[y/N\]: $", lambda: "y"),
        (r"Trial \S+ running\.[^\n]*\n$", running),
    ]
    rules = [(re.compile(r, re.S), f) for r, f in rules]
    buf = ""
    fd = p.stdout.fileno()
    while True:
        chunk = os.read(fd, 4096)
        if not chunk:
            break
        text = chunk.decode("utf-8", "replace")
        sys.stdout.write(text)
        sys.stdout.flush()
        buf = (buf + text)[-600:]
        for rx, fn in rules:
            if rx.search(buf):
                ans = fn()
                buf = ""
                if ans is not None:
                    send(ans)
                break
    rc = p.wait()
    print("[drive] command exit code %s, walks answered %d" % (rc, st["done"]))
    return rc


if __name__ == "__main__":
    sys.exit(main())
