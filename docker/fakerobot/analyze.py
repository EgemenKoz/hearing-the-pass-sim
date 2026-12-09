#!/usr/bin/env python3
"""Analysis of one fake-robot rehearsal folder (logs/fakerobot_SYNTHETIC_<scenario>/).

    python3 docker/fakerobot/analyze.py logs/fakerobot_SYNTHETIC_<scenario> [--stamp-offset S]

Compares what the REAL-ROBOT nodes published (lidar_person_tracker.py, pass_controller.py) with
the SIMULATED truth of fake_robot.py. Every number is a MODEL ESTIMATE of a SYNTHETIC world:
it shows how the code behaves, it is not a measurement of the robot and not study data.
No ROS needed (numpy only).
"""
import csv
import glob
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(REPO, "src"))

from hearing_pass.config import load_config, parse_set_args  # noqa: E402
from hearing_pass.geometry import rect_circle_distance  # noqa: E402


def read_csv(path):
    if not os.path.isfile(path):
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def col(rows, key, default=np.nan):
    out = []
    for r in rows:
        v = r.get(key, "")
        try:
            out.append(float(v))
        except (TypeError, ValueError):
            out.append(default)
    return np.array(out, dtype=float)


def stats(a, unit="m", scale=1.0):
    a = np.asarray(a, dtype=float)
    a = a[np.isfinite(a)] * scale
    if a.size == 0:
        return "n=0"
    return ("n=%d  mean %+.3f  sd %.3f  mean|e| %.3f  p95|e| %.3f  max|e| %.3f %s"
            % (a.size, a.mean(), a.std(), np.abs(a).mean(), np.percentile(np.abs(a), 95),
               np.abs(a).max(), unit))


class Truth(object):
    def __init__(self, rows):
        self.t = col(rows, "t")
        self.rx, self.ry = col(rows, "rx"), col(rows, "ry")
        self.ryaw = np.unwrap(col(rows, "ryaw"))
        self.v = col(rows, "v")
        self.px, self.py = col(rows, "px"), col(rows, "py")
        self.pvx = col(rows, "pvx")
        self.trial = [r.get("trial_id", "") for r in rows]
        self.cloud_on = col(rows, "cloud_on")
        self.wd = col(rows, "wd_trips")

    def at(self, t):
        t = np.asarray(t, dtype=float)
        f = lambda a: np.interp(t, self.t, a)  # noqa: E731
        return f(self.rx), f(self.ry), f(self.ryaw), f(self.px), f(self.py), f(self.v)

    def rel_base(self, t):
        rx, ry, ryaw, px, py, _ = self.at(t)
        c, s = np.cos(ryaw), np.sin(ryaw)
        dx, dy = px - rx, py - ry
        return c * dx + s * dy, -s * dx + c * dy

    def active(self, t):
        i = np.clip(np.searchsorted(self.t, t), 0, len(self.t) - 1)
        return np.array([bool(self.trial[k]) for k in np.atleast_1d(i)])


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    out = os.path.abspath(args[0])
    stamp_offset = 0.0
    if "--stamp-offset" in sys.argv:
        stamp_offset = float(sys.argv[sys.argv.index("--stamp-offset") + 1])
    rec = os.path.join(out, "rec")
    print("SYNTHETIC / MODEL ESTIMATE - fake-robot rehearsal analysis of %s" % out)
    print("(simulated robot, LiDAR and person; not a measurement, not study data)\n")
    sets = ""
    sc = os.path.join(out, "scenario.yaml")
    if os.path.isfile(sc):
        import yaml
        d = yaml.safe_load(open(sc)) or {}
        sets = str(d.get("set") or "")
        print("scenario: %s" % json.dumps(d, sort_keys=True))
    cfg = load_config(None, overrides=parse_set_args(sets.split()))
    L, W = float(cfg.get_path("robot.length")), float(cfg.get_path("robot.width"))
    R = float(cfg.get_path("person.radius"))
    CW = float(cfg.get_path("corridor.width"))

    truth_rows = read_csv(os.path.join(rec, "SYNTHETIC_truth.csv"))
    if not truth_rows:
        print("no truth recorded: nothing to analyse")
        return 1
    T = Truth(truth_rows)
    print("truth: %.1f s recorded, drive watchdog trips %d" % (T.t[-1] - T.t[0], int(T.wd[-1])))

    # ---------------------------------------------------------------- rates
    print("\n== topic rates seen by the recorder (whole run)")
    for name, key in (("cloud.csv", "/rslidar_points"), ("odom.csv", "/odom"),
                      ("person_pose.csv", "/person_pose"), ("wall_pose.csv", "/hri/wall_pose"),
                      ("state.csv", "/hri/state"), ("cmd_vel.csv", "/cmd_vel")):
        rows = read_csv(os.path.join(rec, "SYNTHETIC_" + name))
        t = col(rows, "t_rx")
        if t.size < 3:
            print("  %-16s %d messages" % (key, t.size))
            continue
        d = np.diff(t)
        print("  %-16s %6d msgs, median rate %.1f Hz, period p95 %.3f s, max gap %.2f s"
              % (key, t.size, 1.0 / np.median(d), np.percentile(d, 95), d.max()))
    crow = read_csv(os.path.join(rec, "SYNTHETIC_cloud.csv"))
    if crow:
        c0 = crow[0]
        print("  cloud: frame %s, %s x %s, point_step %s; receive - stamp: %s"
              % (c0["frame"], c0["width"], c0["height"], c0["point_step"],
                 stats(col(crow, "t_rx") - col(crow, "stamp"), "s")))

    # ---------------------------------------------------------------- tracker
    pp = read_csv(os.path.join(rec, "SYNTHETIC_person_pose.csv"))
    print("\n== /person_pose (lidar_person_tracker.py) against the simulated truth")
    if pp:
        frames = sorted(set(r["frame"] for r in pp))
        t_rx, stamp = col(pp, "t_rx"), col(pp, "stamp") - stamp_offset
        x, y = col(pp, "x"), col(pp, "y")
        print("  frames: %s; %d messages" % (frames, len(pp)))
        bx, by = T.rel_base(stamp)
        ex, ey = x - bx, y - by
        act = T.active(stamp)
        dist = np.hypot(bx, by)
        _, _, _, _, _, rv = T.at(stamp)
        pvx = np.interp(stamp, T.t, T.pvx)
        print("  error in base_link vs truth at the cloud stamp (= end of the revolution):")
        for label, m in (("during trials, all", act),
                         ("during trials, person walking & robot moving",
                          act & (np.abs(pvx) > 0.05) & (rv > 0.05)),
                         ("during trials, range < 2 m", act & (dist < 2.0)),
                         ("during trials, range 2-4 m", act & (dist >= 2.0) & (dist < 4.0)),
                         ("during trials, range >= 4 m", act & (dist >= 4.0)),
                         ("between trials (person standing on the start line)", ~act)):
            if m.sum() == 0:
                continue
            print("    %s" % label)
            print("      longitudinal (base x): %s" % stats(ex[m]))
            print("      lateral      (base y): %s" % stats(ey[m]))
        big = act & ((np.abs(ex) > 0.15) | (np.abs(ey) > 0.15))
        print("  outliers > 0.15 m during trials: %d of %d" % (big.sum(), act.sum()))
        for k in np.where(big)[0][:12]:
            print("    t=%.2f true rel (%.2f, %+.2f) est (%.2f, %+.2f)"
                  % (stamp[k], bx[k], by[k], x[k], y[k]))
        lat = t_rx - stamp
        print("  latency receive - stamp (tracker processing + transport): %s" % stats(lat, "s"))
        m = act & (np.abs(pvx - rv) > 0.05) & (dist > 0.9)
        if m.sum() > 30:
            best = None
            for lag in np.arange(-0.05, 0.30, 0.005):
                bxl, _ = T.rel_base(stamp[m] - lag)
                e = x[m] - bxl
                rms = float(np.sqrt(np.mean((e - np.median(e)) ** 2)))
                if best is None or rms < best[1]:
                    best = (lag, rms)
            print("  effective measurement age before the stamp (lag minimising the spread of "
                  "the longitudinal error while the gap changes): %.3f s (rms %.3f m)"
                  % best)
            print("  => true position -> published pose: about %.3f s (mean) / %.3f s (p95)"
                  % (best[0] + np.nanmean(lat), best[0] + np.nanpercentile(lat, 95)))
        # coverage while a trial is active and the cloud is on
        cl = read_csv(os.path.join(rec, "SYNTHETIC_cloud.csv"))
        cst = col(cl, "stamp") - stamp_offset
        ca = T.active(cst)
        got = np.isin(np.round(cst, 3), np.round(stamp, 3))
        if ca.sum():
            print("  coverage: person published for %d of %d clouds during trials (%.1f %%)"
                  % ((ca & got).sum(), ca.sum(), 100.0 * (ca & got).sum() / ca.sum()))
            miss = cst[ca & ~got]
            if miss.size:
                bxm, bym = T.rel_base(miss)
                print("    missing scans: %d, true rel x range %.2f..%.2f m, rel y %.2f..%.2f m"
                      % (miss.size, bxm.min(), bxm.max(), bym.min(), bym.max()))
    else:
        print("  NO /person_pose messages recorded")

    # ---------------------------------------------------------------- wall fit
    wp = read_csv(os.path.join(rec, "SYNTHETIC_wall_pose.csv"))
    print("\n== /hri/wall_pose (wall fit) against the truth at the scan stamp")
    if wp:
        st = col(wp, "stamp") - stamp_offset
        _, ry, ryaw, _, _, _ = T.at(st)
        print("  y:   %s" % stats(col(wp, "y") - ry))
        print("  yaw: %s" % stats(np.degrees(col(wp, "yaw") - ryaw), "deg"))
        print("  quality min %.2f median %.2f; width median %.3f m"
              % (np.nanmin(col(wp, "quality")), np.nanmedian(col(wp, "quality")),
                 np.nanmedian(col(wp, "width"))))
    else:
        print("  NO wall fixes recorded")

    # ---------------------------------------------------------------- events
    evs = []
    p = os.path.join(rec, "SYNTHETIC_events.jsonl")
    if os.path.isfile(p):
        for line in open(p):
            try:
                d = json.loads(line)
            except ValueError:
                continue
            ev = d.get("ev") or {}
            ev["_t_rx"] = d.get("t_rx")
            evs.append(ev)
    by_trial = {}
    for ev in evs:
        if ev.get("trial_id"):
            by_trial.setdefault(ev["trial_id"], []).append(ev)

    # ---------------------------------------------------------------- controller estimates
    sess = glob.glob(os.path.join(out, "data", "*P[0-9][0-9][0-9]"))
    sdir = sess[0] if sess else None
    print("\n== pass_controller estimates in trial_##.csv against the truth (session %s)" % sdir)
    all_px, all_py, all_rx, all_ry, all_ryaw = [], [], [], [], []
    trial_files = sorted(glob.glob(os.path.join(sdir, "*trial_[0-9]*.csv"))) if sdir else []
    per_trial = {}
    for tf in trial_files:
        rows = read_csv(tf)
        if not rows:
            continue
        t = col(rows, "t_ros")
        rx, ry, ryaw, px, py, _ = T.at(t)
        erx, ery = col(rows, "robot_x") - rx, col(rows, "robot_y") - ry
        eyaw = (col(rows, "robot_yaw") - ryaw + math.pi) % (2 * math.pi) - math.pi
        age = col(rows, "person_age")
        tm = t - age
        _, _, _, pxm, pym, _ = T.at(np.where(np.isfinite(tm), tm, t))
        epx, epy = col(rows, "person_x") - pxm, col(rows, "person_y") - pym
        fresh = np.isfinite(age) & (age < 0.3)
        all_px.append(epx[fresh]); all_py.append(epy[fresh])       # noqa: E702
        all_rx.append(erx); all_ry.append(ery); all_ryaw.append(eyaw)  # noqa: E702
        per_trial[os.path.basename(tf)] = (rows, t)
    if trial_files:
        cat = lambda a: np.concatenate(a) if a else np.array([])  # noqa: E731
        print("  person in the corridor frame (tracker + robot pose; estimate vs truth at the "
              "measurement time t_ros - person_age):")
        print("    longitudinal (corridor x): %s" % stats(cat(all_px)))
        print("    lateral      (corridor y): %s" % stats(cat(all_py)))
        print("  robot pose (odometry reset at trial start + wall fix):")
        print("    x:   %s" % stats(cat(all_rx)))
        print("    y:   %s" % stats(cat(all_ry)))
        print("    yaw: %s" % stats(np.degrees(cat(all_ryaw)), "deg"))

    # ---------------------------------------------------------------- B1 from the LiDAR estimate
    # B1 = -side_sign * (y(t0 + w) - y(t0)); the study takes y from the CAMERA. Here: what the
    # robot's own estimate (trial CSV person_y, analysis.person_source robot) would give.
    w_b1 = float(cfg.get_path("analysis.b1_window_s"))
    b1_rows = []
    for tid, lst in sorted(by_trial.items()):
        t0e = [e for e in lst if e.get("event") == "t0"]
        ts = [e for e in lst if e.get("event") == "trial_start"]
        if not t0e or not ts:
            continue
        side = ts[0].get("side")
        sgn = -1.0 if side == "R" else 1.0
        wi = None
        for e in lst:
            if e.get("event") == "trial_request" and e.get("walk_index") is not None:
                wi = int(e["walk_index"])
        key = [k for k in per_trial if wi is not None and k.endswith("trial_%02d.csv" % wi)]
        if not key:
            continue
        rows, t = per_trial[key[0]]
        age = col(rows, "person_age")
        tm = t - age
        py_est = col(rows, "person_y")
        t0 = float(t0e[0]["t"])
        out_b1 = []
        for tq in (t0, t0 + w_b1):
            ok = np.isfinite(tm) & np.isfinite(py_est)
            if not ok.any() or tq > t[-1] + 0.2:
                out_b1.append((np.nan, np.nan, np.nan))
                continue
            k = np.where(ok)[0][np.argmin(np.abs(tm[ok] - tq))]
            out_b1.append((py_est[k], float(np.interp(tq, T.t, T.py)), abs(tm[k] - tq)))
        (ye0, yt0, d0), (ye1, yt1, d1) = out_b1
        if max(d0, d1) > 0.25 or not np.isfinite(ye0 + ye1):
            b1_rows.append((tid, ts[0].get("stimulus_id"), np.nan, -sgn * (yt1 - yt0)))
        else:
            b1_rows.append((tid, ts[0].get("stimulus_id"), -sgn * (ye1 - ye0),
                            -sgn * (yt1 - yt0)))
    if b1_rows:
        print("\n== B1 (lateral displacement t0 -> t0 + %.1f s) from the robot's LiDAR estimate "
              "vs the simulated truth" % w_b1)
        print("   (the study measures B1 with the camera; this is the fallback "
              "analysis.person_source robot)")
        errs = []
        for tid, sid, be, bt in b1_rows:
            print("  %-14s %-4s B1 lidar %s  true %+.3f  error %s"
                  % (tid, sid, "  NA  " if not np.isfinite(be) else "%+.3f" % be, bt,
                     "  NA" if not np.isfinite(be) else "%+.3f" % (be - bt)))
            if np.isfinite(be):
                errs.append(be - bt)
        print("  B1 error: %s (no estimate at t0 or t0 + w in %d of %d walks)"
              % (stats(errs), len(b1_rows) - len(errs), len(b1_rows)))

    # ---------------------------------------------------------------- per trial
    print("\n== per walk (truth-based numbers are SYNTHETIC)")
    print("  %-14s %-5s %-4s %-12s %-5s | %-28s | %-23s | %s"
          % ("trial", "type", "stim", "outcome", "valid", "trigger gap est/true, person x",
             "min true edge / wall (m)", "safety / abort"))
    cmd = read_csv(os.path.join(rec, "SYNTHETIC_cmd_vel.csv"))
    ct, cv = col(cmd, "t_rx"), col(cmd, "v")
    windows = []
    for tid, lst in by_trial.items():
        names = [e.get("event") for e in lst]
        if "trial_start" not in names:
            if "trial_end" in names or "abort" in names:
                ab = [e for e in lst if e.get("event") == "abort"]
                print("  %-14s REFUSED: %s" % (tid, "; ".join(
                    "%s: %s" % (e.get("reason"), str(e.get("detail"))[:160]) for e in ab)))
            continue
        ts = [e for e in lst if e["event"] == "trial_start"][0]
        te = [e for e in lst if e["event"] == "trial_end"]
        t0 = float(ts["t"])
        t1 = float(te[0]["t"]) if te else T.t[-1]
        windows.append((t0, t1))
        m = (T.t >= t0) & (T.t <= t1 + 1.0)
        edge = np.array([rect_circle_distance(a, b, c, L, W, d, e, R) for a, b, c, d, e in
                         zip(T.rx[m], T.ry[m], T.ryaw[m], T.px[m], T.py[m])]) if m.any() else \
            np.array([np.nan])
        cyaw, syaw = np.abs(np.cos(T.ryaw[m])), np.abs(np.sin(T.ryaw[m]))
        wallc = CW / 2.0 - (np.abs(T.ry[m]) + L / 2.0 * syaw + W / 2.0 * cyaw)
        trig = [e for e in lst if e["event"] == "trigger"]
        trig_s = "-"
        if trig:
            tt = float(trig[0]["t"])
            rx, _, _, px, _, _ = T.at(tt)
            trig_s = "%.2f / %.2f, x %.2f" % (float(trig[0].get("gap")), px - rx, px)
        extra = []
        for e in lst:
            if e["event"] in ("safety_stop", "abort"):
                tt = float(e["t"])
                k = np.where((T.t >= tt) & (np.abs(T.v) < 0.02))[0]
                t_rest = T.t[k[0]] if k.size else np.nan
                rx0, _, _, _, _, v0 = T.at(tt)
                rx1 = np.interp(t_rest, T.t, T.rx) if np.isfinite(t_rest) else np.nan
                e_at = rect_circle_distance(*[float(q) for q in (
                    np.interp(t_rest, T.t, T.rx), np.interp(t_rest, T.t, T.ry),
                    np.interp(t_rest, T.t, T.ryaw))], L, W,
                    float(np.interp(t_rest, T.t, T.px)), float(np.interp(t_rest, T.t, T.py)),
                    R) if np.isfinite(t_rest) else np.nan
                extra.append("%s(%s) at v=%.2f: rest after %.2f s / %.2f m, true edge at rest "
                             "%.2f m" % (e["event"], e.get("reason"), v0, t_rest - tt,
                                         rx1 - rx0, e_at))
        tend = te[0] if te else {}
        print("  %-14s %-5s %-4s %-12s %-5s | %-28s | %5.2f / %5.2f           | %s"
              % (tid, ts.get("type"), ts.get("stimulus_id"), tend.get("outcome"),
                 tend.get("valid_auto"), trig_s, np.nanmin(edge), np.nanmin(wallc),
                 "; ".join(extra) or "-"))
        if tend.get("wall_fixes"):
            print("  %-14s wall_fixes %s  invalid_reasons %s"
                  % ("", json.dumps(tend.get("wall_fixes")), tend.get("invalid_reasons")))
    # cmd_vel outside the trials (must be silent so that the joystick can drive)
    if ct.size:
        inside = np.zeros(ct.shape, dtype=bool)
        for (a, b) in windows:
            inside |= (ct >= a - 0.05) & (ct <= b + 0.8)
        print("\n== /cmd_vel: %d messages, %d outside [trial_start, trial_end + 0.8 s], of "
              "which non-zero %d" % (ct.size, (~inside).sum(),
                                     ((~inside) & (np.abs(cv) > 1e-6)).sum()))
    fl = os.path.join(out, "fake_robot.log")
    if os.path.isfile(fl):
        lines = [ln.strip() for ln in open(fl, errors="replace") if "FAULT" in ln
                 or "fault cleared" in ln]
        if lines:
            print("\n== injected faults (fake_robot.log)")
            for ln in lines:
                print("  " + ln[-200:])
    return 0


if __name__ == "__main__":
    sys.exit(main())
