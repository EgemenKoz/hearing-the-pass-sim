#!/usr/bin/env python3
"""Top-down replay of ONE recorded walk (SYNTHETIC rehearsal sessions or real ones).

    python3 tools/replay_trial.py data/SYNTHETIC_P901 6              # walk_index 6
    python3 tools/replay_trial.py data/SYNTHETIC_P901 2 --out results/SYNTHETIC_show --fps 10

Reads  <session>/[SYNTHETIC_]trial_##.csv            (robot + person poses, 20 Hz)
       <session>/[SYNTHETIC_]events_trial_##.jsonl   (event times; falls back to events.csv)
and writes to --out (default results/SYNTHETIC_show/):
       <prefix>replay_P###_T##_<side>.png   paths + event markers + x(t) timeline
       <prefix>replay_P###_T##_<side>.gif   animation (matplotlib PillowWriter, no ffmpeg)

Geometry (corridor width / length / behind, start and goal lines, robot footprint, person
radius, robot stop line) is taken from the walk's own ``trial_start`` event (the parameters the
controller resolved for that walk), then SYNTHETIC_session.json, then config/experiment.yaml.
Frame = corridor frame (docs/INTERFACES.md §1): x along the walk, +y = participant's left.
A session whose files carry the SYNTHETIC_ prefix gets SYNTHETIC in every title: it is a
pipeline rehearsal with a simulated person, never a study result.
"""
import argparse
import csv
import glob
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Circle, Polygon, Rectangle

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

C_ROBOT, C_PERSON = "#257de0", "#f47230"        # entity colours (fixed: robot blue, person orange)
INK, INK2, GRID, WALL = "#191919", "#666666", "#e4e4e4", "#3a3a3a"
# events shown, in time order of a normal pass: (event name, short label)
EVENTS = [("robot_start", "robot start"), ("trigger", "trigger"), ("chime_onset", "chime"),
          ("message_onset", "message onset"), ("t0", "t0"), ("message_end", "message end"),
          ("pass_complete", "pass complete"), ("stop", "stop"),
          ("safety_stop", "SAFETY STOP"), ("abort", "ABORT")]


def find_one(session, pattern):
    hits = sorted(glob.glob(os.path.join(session, "SYNTHETIC_" + pattern)) or
                  glob.glob(os.path.join(session, pattern)))
    return hits[0] if hits else None


def load_trial(path):
    cols = {}
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        sys.exit("replay_trial: %s has no rows" % path)
    for k in rows[0]:
        if k == "state":
            cols[k] = [r[k] for r in rows]
        else:
            cols[k] = np.array([float(r[k]) if r[k] not in ("", None) else np.nan for r in rows])
    return cols


def load_events(session, walk):
    p = find_one(session, "events_trial_%02d.jsonl" % walk)
    if p:
        with open(p) as f:
            return [json.loads(l) for l in f if l.strip()], p
    p = find_one(session, "events.csv")           # fallback: session-wide events file
    if not p:
        sys.exit("replay_trial: no events file for walk %d in %s" % (walk, session))
    out = []
    with open(p, newline="") as f:
        for r in csv.DictReader(f):
            if r.get("walk_index") in (str(walk), "%02d" % walk) and r.get("t_ros"):
                e = json.loads(r["data"]) if r.get("data") else {}
                if e.get("by") == "run_session":
                    continue
                e.update(event=r["event"], t=float(r["t_ros"]), trial_id=r["trial_id"])
                out.append(e)
    return out, p


def geometry(session, start):
    """corridor / robot / person numbers: trial_start params > session.json > config yaml."""
    cfg = {}
    try:
        import yaml
        with open(os.path.join(REPO, "config", "experiment.yaml")) as f:
            cfg = yaml.safe_load(f)
    except Exception:
        pass
    sj = find_one(session, "session.json")
    if sj:
        with open(sj) as f:
            cfg = json.load(f).get("config", cfg) or cfg
    par = (start or {}).get("params", {})
    cor = dict(cfg.get("corridor", {}), **par.get("corridor", {}))
    rob = dict(cfg.get("robot", {}), **par.get("robot", {}))
    per = dict(cfg.get("person", {}), **par.get("person", {}))
    need = [(cor, k) for k in ("width", "length", "behind", "start_x", "goal_x")] + \
           [(rob, k) for k in ("length", "width", "stop_x")] + [(per, "radius")]
    miss = [k for d, k in need if k not in d]
    if miss:
        sys.exit("replay_trial: geometry keys missing (no trial_start params, session.json or "
                 "PyYAML for config/experiment.yaml): %s" % miss)
    return cor, rob, per, par


def robot_corners(x, y, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(length / 2, width / 2), (length / 2, -width / 2), (-length / 2, -width / 2), (-length / 2, width / 2)]
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in pts]


def interp(t, tt, v):
    ok = ~np.isnan(v)
    if ok.sum() == 0 or t < tt[ok][0] - 1e-6 or t > tt[ok][-1] + 1e-6:
        return np.nan
    return float(np.interp(t, tt[ok], v[ok]))


def draw_corridor(ax, cor, rob, par):
    w, x0 = cor["width"], -cor["behind"]
    x1 = cor["length"] - cor["behind"]
    ax.add_patch(Rectangle((x0, -w / 2), x1 - x0, w, fc="#f6f6f6", ec="none", zorder=0))
    for sgn in (1, -1):                                   # walls at y = +-width/2
        ax.plot([x0, x1], [sgn * w / 2] * 2, color=WALL, lw=3, solid_capstyle="butt", zorder=1)
    ax.plot([x0, x1], [0, 0], color=GRID, lw=1, ls=(0, (6, 4)), zorder=1)
    lines = [(cor["start_x"], "start line", INK), (cor["goal_x"], "goal line", INK),
             (rob["stop_x"], "robot stop_x", INK2)]
    for x, name, col in lines:
        ax.plot([x, x], [-w / 2, w / 2], color=col, lw=1.4, ls="-" if col == INK else ":", zorder=1)
        ax.text(x, w / 2 + 0.06, "%s (x = %g)" % (name, x), ha="center", va="bottom", fontsize=8, color=INK2)
    lane = (par.get("plan") or {}).get("lane_y")
    if lane is not None:
        ax.plot([x0, x1], [lane, lane], color=C_ROBOT, lw=0.8, ls=(0, (2, 3)), alpha=0.6, zorder=1)
        ax.text(x1 - 0.05, lane, "robot lane y = %+.2f" % lane, ha="right",
                va="bottom" if lane > 0 else "top", fontsize=7, color=INK2)
    ax.text(x0 + 0.05, w / 2 - 0.05, "participant's LEFT (+y)", ha="left", va="top", fontsize=7, color=INK2)
    ax.text(x0 + 0.05, -w / 2 + 0.05, "participant's RIGHT (-y)", ha="left", va="bottom", fontsize=7, color=INK2)
    ax.set_xlim(x0 - 0.15, x1 + 0.15)
    ax.set_ylim(-w / 2 - 0.2, w / 2 + 0.32)
    ax.set_aspect("equal")
    ax.set_xlabel("x along the corridor (m)", color=INK2)
    ax.set_ylabel("y (m)", color=INK2)
    ax.tick_params(colors=INK2, labelsize=8)
    for s in ax.spines.values():
        s.set_visible(False)


def setup_timeline(ax, tr, cor, marks, t_end):
    ax.plot(tr["t_trial"], tr["robot_x"], color=C_ROBOT, lw=2, label="robot centre")
    ax.plot(tr["t_trial"], tr["person_x"], color=C_PERSON, lw=2, label="person centre")
    for x in (cor["start_x"], cor["goal_x"]):
        ax.axhline(x, color=GRID, lw=1, zorder=0)
    y_top = ax.get_ylim()[1]
    prev = None
    for i, (n, lab, t) in enumerate(marks, 1):
        ax.axvline(t, color=INK2, lw=0.8, ls=":", zorder=0)
        close = prev is not None and (t - prev) < 0.022 * t_end      # nudge apart, never overlap
        ax.text(t, y_top, str(i), ha="left" if close else "center", va="bottom", fontsize=8,
                color=INK, fontweight="bold")
        prev = t
    ax.set_xlim(0, t_end)
    ax.set_xlabel("time since trial_start (s)   -   numbers = events, see list", color=INK2)
    ax.set_ylabel("x (m)", color=INK2)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.grid(axis="y", color=GRID, lw=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.legend(loc="upper left", fontsize=8, frameon=False, labelcolor=INK2)


def event_list_text(marks):
    return "\n".join("%d  %-15s %5.2f s" % (i, lab, t) for i, (n, lab, t) in enumerate(marks, 1))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session", help="session folder, e.g. data/SYNTHETIC_P901")
    ap.add_argument("walk", type=int, help="walk_index (the ## of trial_##.csv)")
    ap.add_argument("--out", default=os.path.join(REPO, "results", "SYNTHETIC_show"))
    ap.add_argument("--fps", type=float, default=10.0, help="GIF frame rate; playback is real time")
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed factor of the GIF")
    ap.add_argument("--no-gif", action="store_true")
    a = ap.parse_args()

    session = os.path.abspath(a.session)
    tpath = find_one(session, "trial_%02d.csv" % a.walk)
    if not tpath:
        sys.exit("replay_trial: no trial_%02d.csv in %s" % (a.walk, session))
    synthetic = os.path.basename(tpath).startswith("SYNTHETIC_") or "SYNTHETIC" in os.path.basename(session)
    tr = load_trial(tpath)
    events, epath = load_events(session, a.walk)
    start = next((e for e in events if e["event"] == "trial_start"), None)
    end = next((e for e in events if e["event"] == "trial_end"), None)
    cor, rob, per, par = geometry(session, start)
    synthetic = synthetic or bool(par.get("synthetic"))

    # event times on the trial clock: t_trial = t_ros - t_ros of the first CSV row (= trial_start)
    t_ros0 = start["t"] if start else float(tr["t_ros"][0] - tr["t_trial"][0])
    tt = tr["t_trial"]
    marks = []
    for name, lab in EVENTS:
        e = next((e for e in events if e["event"] == name), None)
        if e is not None:
            marks.append((name, lab, e["t"] - t_ros0))
    marks.sort(key=lambda m: m[2])
    merged = []                                   # events at the same instant share one number
    for n, lab, t in marks:
        if merged and abs(t - merged[-1][2]) < 0.02:
            merged[-1] = (merged[-1][0], merged[-1][1] + " + " + lab, merged[-1][2])
        else:
            merged.append((n, lab, t))
    marks = merged
    t_end = float(tt[-1])

    side = (start or {}).get("side", "?")
    stim = (start or {}).get("stimulus_id", "?")
    text = ((par.get("stimulus") or {}).get("text") or "")
    trial_id = (start or {}).get("trial_id", "walk %02d" % a.walk)
    outcome = (end or {}).get("outcome", "no trial_end")
    med = (end or {}).get("min_edge_dist")
    tag = "SYNTHETIC (Gazebo rehearsal, simulated person - not a study result)" if synthetic else "RECORDED"
    title = "%s\n%s: robot passes on the participant's %s, stimulus %s%s" % (
        tag, trial_id, {"L": "LEFT", "R": "RIGHT"}.get(side, side), stim, ' "%s"' % text if text else "")
    sub = "outcome: %s%s   |   robot %.2f x %.2f m, person radius %.3f m, corridor %.2f m wide" % (
        outcome, "" if med is None else ", min edge-to-edge distance %.2f m" % med,
        rob["length"], rob["width"], per["radius"], cor["width"])

    os.makedirs(a.out, exist_ok=True)
    part = os.path.basename(session).replace("SYNTHETIC_", "")
    stem = os.path.join(a.out, "%sreplay_%s_T%02d_%s" % ("SYNTHETIC_" if synthetic else "", part, a.walk, side))

    def base_figure():
        fig = plt.figure(figsize=(13, 7.2), dpi=100, facecolor="white")
        gs = fig.add_gridspec(2, 2, width_ratios=[4.6, 1], height_ratios=[1, 1.15],
                              left=0.06, right=0.985, top=0.86, bottom=0.08, hspace=0.32, wspace=0.03)
        ax = fig.add_subplot(gs[0, :])
        at = fig.add_subplot(gs[1, 0])
        al = fig.add_subplot(gs[1, 1])
        al.axis("off")
        fig.suptitle(title, fontsize=12, color=INK, fontweight="bold", y=0.975)
        fig.text(0.5, 0.875, sub, ha="center", fontsize=9, color=INK2)
        draw_corridor(ax, cor, rob, par)
        setup_timeline(at, tr, cor, marks, t_end)
        al.text(0.0, 1.0, "EVENTS (time since trial_start)", fontsize=9, color=INK, fontweight="bold", va="top")
        al.text(0.0, 0.9, event_list_text(marks), fontsize=8.5, color=INK, va="top", family="monospace",
                linespacing=1.5)
        return fig, ax, at, al

    def state_at(t):
        return (interp(t, tt, tr["robot_x"]), interp(t, tt, tr["robot_y"]), interp(t, tt, tr["robot_yaw"]),
                interp(t, tt, tr["person_x"]), interp(t, tt, tr["person_y"]))

    # ---------- static PNG: full paths, footprints at chosen events, numbered markers
    fig, ax, at, al = base_figure()
    ax.plot(tr["robot_x"], tr["robot_y"], color=C_ROBOT, lw=2, zorder=3, label="robot path")
    ax.plot(tr["person_x"], tr["person_y"], color=C_PERSON, lw=2, zorder=3, label="person path")
    ghosts = {"trigger", "t0", "pass_complete", "stop", "safety_stop", "abort"}
    for i, (name, lab, t) in enumerate(marks, 1):
        rx, ry, ryaw, px, py = state_at(t)
        if name in ghosts and not np.isnan(rx):
            ax.add_patch(Polygon(robot_corners(rx, ry, ryaw, rob["length"], rob["width"]), closed=True,
                                 fc=C_ROBOT, ec=C_ROBOT, alpha=0.16, lw=1, zorder=2))
            if not np.isnan(px):
                ax.add_patch(Circle((px, py), per["radius"], fc=C_PERSON, ec=C_PERSON, alpha=0.16, lw=1, zorder=2))
        for (x, y, col, dy) in ((rx, ry, C_ROBOT, -1), (px, py, C_PERSON, 1)):
            if np.isnan(x):
                continue
            ax.plot([x], [y], marker="o", ms=5, mfc=col, mec="white", mew=1.2, zorder=5)
        # one number per event, above the corridor centre of the pair, staggered to avoid collisions
    # number labels: robot markers labelled below/above the lane on the wall-free side
    w = cor["width"]
    last = {}
    for who, col, ycol, xcol in (("robot", C_ROBOT, "robot_y", "robot_x"), ("person", C_PERSON, "person_y", "person_x")):
        prev_x, lvl = None, 0
        for i, (name, lab, t) in enumerate(marks, 1):
            x, y = interp(t, tt, tr[xcol]), interp(t, tt, tr[ycol])
            if np.isnan(x):
                continue
            lvl = (lvl + 1) % 2 if (prev_x is not None and abs(x - prev_x) < 0.28) else 0
            prev_x = x
            sgn = 1 if who == "person" else -1
            if side == "L":
                sgn = -sgn                       # robot on +y: its numbers go up, the person's down
            ax.annotate(str(i), (x, y), xytext=(0, sgn * (9 + 9 * lvl)), textcoords="offset points",
                        ha="center", va="center", fontsize=7.5, color=INK, fontweight="bold", zorder=6)
    ax.legend(loc="lower right", fontsize=8, frameon=False, ncol=2, labelcolor=INK2,
              bbox_to_anchor=(1.0, -0.02))
    al.text(0.0, 0.02, "Shaded shapes: footprints at\ntrigger, t0, pass complete, stop.\nDots: both positions at each event.",
            fontsize=7.5, color=INK2, va="bottom")
    png = stem + ".png"
    fig.savefig(png, facecolor="white")
    plt.close(fig)
    print("wrote", png)

    if a.no_gif:
        return 0

    # ---------- animation
    fig, ax, at, al = base_figure()
    r_trail, = ax.plot([], [], color=C_ROBOT, lw=1.6, zorder=3)
    p_trail, = ax.plot([], [], color=C_PERSON, lw=1.6, zorder=3)
    r_patch = Polygon(robot_corners(0, 0, 0, rob["length"], rob["width"]), closed=True, fc=C_ROBOT,
                      ec="white", lw=1.5, alpha=0.9, zorder=4)
    p_patch = Circle((0, 0), per["radius"], fc=C_PERSON, ec="white", lw=1.5, alpha=0.9, zorder=4)
    nose, = ax.plot([], [], color="white", lw=2, zorder=5)       # robot heading tick
    ax.add_patch(r_patch)
    ax.add_patch(p_patch)
    r_lab = ax.text(0, 0, "robot", fontsize=8, color=INK, ha="right", va="center", zorder=6)   # behind it
    p_lab = ax.text(0, 0, "person", fontsize=8, color=INK, ha="left", va="center", zorder=6)   # ahead of it
    cursor = at.axvline(0, color=INK, lw=1.2)
    clock = ax.text(1.0, -0.2, "", transform=ax.transAxes, ha="right", va="top", fontsize=10,
                    color=INK, family="monospace")
    banner = ax.text(0.0, -0.2, "", transform=ax.transAxes, ha="left", va="top", fontsize=11,
                     color=INK, fontweight="bold")
    al.text(0.0, 0.02, "The line under the map names\nthe latest event.", fontsize=7.5, color=INK2, va="bottom")

    dt = a.speed / a.fps
    times = list(np.arange(0.0, t_end + 1e-9, dt)) + [t_end] * int(a.fps * 1.5)   # hold the last frame

    def frame(t):
        rx, ry, ryaw, px, py = state_at(t)
        k = tt <= t + 1e-9
        r_trail.set_data(tr["robot_x"][k], tr["robot_y"][k])
        p_trail.set_data(tr["person_x"][k], tr["person_y"][k])
        if not np.isnan(rx):
            r_patch.set_xy(robot_corners(rx, ry, ryaw, rob["length"], rob["width"]))
            nose.set_data([rx, rx + 0.5 * rob["length"] * math.cos(ryaw)], [ry, ry + 0.5 * rob["length"] * math.sin(ryaw)])
            r_lab.set_position((rx - rob["length"] / 2 - 0.1, ry))
        vis = not np.isnan(px)
        p_patch.set_visible(vis)
        p_lab.set_visible(vis)
        if vis:
            p_patch.center = (px, py)
            p_lab.set_position((px + per["radius"] + 0.08, py))
        cursor.set_xdata([t, t])
        clock.set_text("t = %5.2f s" % t)
        done = [(i, lab, te) for i, (n, lab, te) in enumerate(marks, 1) if te <= t + 1e-9]
        banner.set_text("" if not done else "latest event  %d: %s (t = %.2f s)" % done[-1])
        return ()

    anim = FuncAnimation(fig, frame, frames=times, blit=False)
    gif = stem + ".gif"
    anim.save(gif, writer=PillowWriter(fps=a.fps), dpi=80)
    plt.close(fig)
    print("wrote %s (%d frames, %.1f fps, speed x%g)" % (gif, len(times), a.fps, a.speed))
    return 0


if __name__ == "__main__":
    sys.exit(main())
