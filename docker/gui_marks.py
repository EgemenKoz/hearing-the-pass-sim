#!/usr/bin/env python3
"""Host-side helper of docker/gui.sh --record (standard library only).

    gui_marks.py watch EVENTS_CSV MARKS_FILE
        Poll the session's events.csv and append "<wall epoch> <walk_index> <event> <t_ros>" for
        every NEW controller event, i.e. the wall-clock moment each event became visible.
    gui_marks.py times MARKS_FILE SESSION_DIR REC_START_EPOCH TIME_SCALE VIDEO_DURATION
        Print "<label> <seconds into the final video>" for four moments of the first walk with a
        completed pass: approach, message (shift under way), alongside, after the pass.
        Falls back to four evenly spaced frames when no pass was recorded.
"""
import csv
import glob
import os
import sys
import time

KEEP = ("trial_start", "robot_start", "trigger", "chime_onset", "message_onset", "t0",
        "message_end", "pass_complete", "stop", "safety_stop", "trial_end")


def rows(path):
    try:
        with open(path, newline="") as f:
            return list(csv.DictReader(f))
    except (OSError, csv.Error):
        return []


def watch(events_csv, out):
    seen = len(rows(events_csv))
    while True:
        r = rows(events_csv)
        if len(r) > seen:
            now = time.time()
            with open(out, "a") as f:
                for x in r[seen:]:
                    if x.get("event") in KEEP and x.get("walk_index"):
                        f.write("%.3f %s %s %s\n" % (now, x["walk_index"], x["event"], x.get("t_ros") or "nan"))
            seen = len(r)
        time.sleep(0.1)


def times(marks, session, rec_start, scale, duration):
    ev = {}
    try:
        for line in open(marks):
            w, walk, name, t_ros = line.split()
            ev.setdefault(int(walk), {}).setdefault(name, (float(w), float(t_ros)))
    except OSError:
        pass
    walk = next((k for k in sorted(ev) if "pass_complete" in ev[k] and "trigger" in ev[k]), None)
    out = []
    if walk is not None:
        e = ev[walk]
        wall = lambda n: e[n][0]
        mid = lambda a, b: 0.5 * (wall(a) + wall(b))
        if "robot_start" in e:
            out.append(("approach", mid("robot_start", "trigger")))
        if "message_onset" in e and "t0" in e:
            out.append(("message_shift", mid("message_onset", "t0")))
        # alongside: first trial_##.csv row with gap_along (person_x - robot_x) <= 0, sim time
        # mapped to wall time between the trigger and pass_complete marks
        along = None
        hits = glob.glob(os.path.join(session, "*trial_%02d.csv" % walk))
        (w0, s0), (w1, s1) = e["trigger"], e["pass_complete"]
        if hits and s1 > s0:
            for r in rows(hits[0]):
                try:
                    if float(r["t_ros"]) >= s0 and float(r["gap_along"]) <= 0.0:
                        along = w0 + (float(r["t_ros"]) - s0) * (w1 - w0) / (s1 - s0)
                        break
                except (ValueError, KeyError):
                    continue
        out.append(("alongside", along if along is not None else mid("trigger", "pass_complete")))
        after = wall("pass_complete") + 1.5
        if "stop" in e:
            after = min(after, wall("stop"))
        out.append(("after_pass", after))
        out = [(lab, (w - rec_start) * scale) for lab, w in out]
        out = [(lab, t) for lab, t in out if 0.0 <= t < duration - 0.05]
    if len(out) < 3:
        out = [("frame%d" % (i + 1), duration * f) for i, f in enumerate((0.2, 0.4, 0.6, 0.8))]
    print("# walk %s" % walk)
    for lab, t in out:
        print("%s %.2f" % (lab, t))


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "watch":
        try:
            watch(sys.argv[2], sys.argv[3])
        except KeyboardInterrupt:
            pass
    elif len(sys.argv) == 7 and sys.argv[1] == "times":
        times(sys.argv[2], sys.argv[3], float(sys.argv[4]), float(sys.argv[5]), float(sys.argv[6]))
    else:
        sys.exit(__doc__)
