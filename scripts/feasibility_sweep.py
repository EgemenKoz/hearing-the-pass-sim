#!/usr/bin/env python3
"""Feasibility sweep of the pass manoeuvre (IMPLEMENTATION_TASKS T1; no ROS).

Runs the kinematic model ``hearing_pass.kinematic_model.simulate_pass`` (person walks at a
constant ``v_h`` and does NOT react; the robot starts at rest, accelerates to ``v_robot``,
triggers the message at ``trigger_gap``, shifts to ``offset`` and passes) over a grid and writes

    <out>/feasibility_<grid>.csv          one row per grid point (all columns, see COLUMNS)
    <out>/feasibility_<grid>.md           markdown table of the key columns
    <out>/feasibility_<grid>_verdict.md   per v_robot: max walking speed that still fits
    <out>/feasibility_<grid>_params.json  every fixed parameter and grid axis used (provenance)

All numbers are MODEL ESTIMATES (kinematic, non-reacting person), not measurements.

Grids (``--grid``):
  task  the grid of IMPLEMENTATION_TASKS T1 in the task frame (robot starts at x = 0, no stop_x):
        v_h 0.7..1.4 step 0.1, v_robot {1.2,1.35,1.5}, trigger_gap {1.5,2.0,2.5,3.0},
        offset {0.8,0.95,1.1}, width {2.0,2.7,3.2}, h0 {2,3,4}; acc_v 1.0, robot 0.70 x 0.47,
        person r 0.25 (task values); the other parameters from the config.
  real  the real corridor from config/experiment.yaml (corridor frame, robot starts at
        robot.start_x and always stops at robot.stop_x): width = corridor.width (1.75),
        v_h 0.6..1.4 step 0.1, v_robot {0.8,1.0,1.2,1.5}, trigger_gap {1.5,2.0,2.5},
        offset {0.40,0.45,0.50}, h0 {2,3,4}; acc/dec/footprints/... from the config.

Every axis can be overridden: a comma list ``0.8,1.0`` or an inclusive range ``0.6:1.4:0.1``.

Feasibility for ``--corridor-length Lc`` (measured from the robot's START position along +x;
default from the config: corridor.goal_x - robot.start_x, i.e. robot start -> end of the 5 m
measurement section) requires ALL of:
  completes      the pass completes (outcome ``completed``)
  fits_length    person x at pass completion <= robot_x0 + Lc (the participant is overtaken
                 before the end of the section)
  b1_inside      person x at t0 + analysis.b1_window_s <= robot_x0 + Lc (B1 window measured
                 inside the section)
  person_clear_ok  min person-robot edge distance (whole trial) >= --min-person-clearance
  wall_clear_ok    min robot-wall clearance (swept footprint) >= --min-wall-clearance
``--require-stop-inside`` additionally requires the robot front at rest <= robot_x0 + Lc.

Usage:
  python scripts/feasibility_sweep.py                       # task grid -> results/feasibility
  python scripts/feasibility_sweep.py --grid real --out results/feasibility
  python scripts/feasibility_sweep.py --grid real --v-robot 0.8,0.9 --v-h 0.6:1.2:0.05
  python scripts/feasibility_sweep.py --grid real --person-away 0.10 --message-duration 1.8
  python scripts/feasibility_sweep.py --grid real --set robot.acc_v=0.4 --corridor-length 9.5
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

import numpy as np  # noqa: E402

from hearing_pass import conventions as conv  # noqa: E402
from hearing_pass.config import get, load_config, parse_set_args  # noqa: E402
from hearing_pass.io_formats import write_csv  # noqa: E402
from hearing_pass.kinematic_model import simulate_pass  # noqa: E402

GRIDS = ("task", "real")
AXES = ("v_h", "v_robot", "trigger_gap", "offset", "corridor_width", "h0")

# Grid of IMPLEMENTATION_TASKS T1 (task frame).
TASK_AXES = {
    "v_h": [0.7, 0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4],
    "v_robot": [1.2, 1.35, 1.5],
    "trigger_gap": [1.5, 2.0, 2.5, 3.0],
    "offset": [0.8, 0.95, 1.1],
    "corridor_width": [2.0, 2.7, 3.2],
    "h0": [2.0, 3.0, 4.0],
}
# Values T1 fixes explicitly (everything else comes from the config).
TASK_FIXED = {"acc_v": 1.0, "robot_length": 0.70, "robot_width": 0.47, "person_radius": 0.25,
              "robot_x0": 0.0, "stop_x": None}
TASK_T_MAX = 120.0

# Real-setup grid (team decisions); corridor_width is taken from the config.
REAL_AXES = {
    "v_h": [0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4],
    "v_robot": [0.8, 1.0, 1.2, 1.5],
    "trigger_gap": [1.5, 2.0, 2.5],
    "offset": [0.40, 0.45, 0.50],
    "h0": [2.0, 3.0, 4.0],
}

COLUMNS = [
    "grid", "v_h", "v_robot", "trigger_gap", "offset", "corridor_width", "h0", "side",
    "acc_v", "robot_x0", "person_x0", "stop_x",
    "outcome", "completes", "robot_not_faster", "over_v_limit",
    "t_trigger", "t_pass_complete", "robot_x_pass_complete", "person_x_pass_complete",
    "person_walked_pass_complete", "pass_x_from_robot_start", "message_to_pass_s",
    "t_robot_stop", "robot_x_stop", "required_length",
    "min_person_clearance", "min_person_clearance_pass", "lateral_person_clearance",
    "person_shift_needed", "min_wall_clearance", "person_x_b1_end",
    "corridor_length", "section_end_x",
    "fits_length", "b1_inside", "person_clear_ok", "wall_clear_ok", "feasible", "flags",
]

MD_COLUMNS = [
    ("v_h", "v_h"), ("v_robot", "v_rob"), ("trigger_gap", "gap"), ("offset", "offset"),
    ("corridor_width", "width"), ("h0", "h0"), ("outcome", "outcome"),
    ("t_pass_complete", "t_pass [s]"), ("person_x_pass_complete", "person x [m]"),
    ("required_length", "req. length [m]"), ("message_to_pass_s", "msg->pass [s]"),
    ("min_person_clearance", "min person clr [m]"), ("min_wall_clearance", "min wall clr [m]"),
    ("feasible", "feasible"),
]

EPS = 1e-9
_KEEP = object()  # sentinel: --stop-x not given


# --------------------------------------------------------------------------- parsing

def parse_axis(text):
    """``"0.8,1.0"`` -> [0.8, 1.0]; ``"0.6:1.4:0.1"`` -> inclusive range rounded to 6 decimals."""
    s = str(text).strip()
    if ":" in s:
        parts = [float(p) for p in s.split(":")]
        if len(parts) != 3 or parts[2] <= 0 or parts[1] < parts[0]:
            raise argparse.ArgumentTypeError("range must be start:stop:step with step > 0, "
                                             "stop >= start, got %r" % text)
        start, stop, step = parts
        n = int(math.floor((stop - start) / step + 1e-9)) + 1
        return [round(start + i * step, 6) for i in range(n)]
    vals = [float(p) for p in s.split(",") if p.strip() != ""]
    if not vals:
        raise argparse.ArgumentTypeError("empty axis %r" % text)
    return vals


def _opt_float(text):
    if text is None:
        return None
    if str(text).strip().lower() in ("none", "null", ""):
        return None
    return float(text)


def _shift_start(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return str(text)


# --------------------------------------------------------------------------- setup

def default_corridor_length(cfg):
    """Robot start -> end of the measurement section: corridor.goal_x - robot.start_x."""
    return float(get(cfg, "corridor.goal_x")) - float(get(cfg, "robot.start_x"))


def build_setup(cfg, grid="task", axes=None, fixed=None):
    """Return (axes dict, fixed-parameter dict) for a grid preset, with optional overrides.

    ``axes``: {axis_name: list} overriding preset axes; ``fixed``: {param: value} overriding
    fixed parameters (keys of ``simulate_pass`` plus the extra keys listed below).
    Extra fixed keys: grid, t_max, dt, side, person_away, corridor_length, min_person_clearance,
    min_wall_clearance, require_stop_inside, b1_window_s, v_robot_limit.
    """
    if grid not in GRIDS:
        raise ValueError("grid must be one of %s, got %r" % (GRIDS, grid))
    common = {
        "ahead_margin": float(get(cfg, "robot.ahead_margin")),
        "dec_v": float(get(cfg, "robot.dec_v")),
        "shift_duration": float(get(cfg, "robot.shift_duration")),
        "return_duration": float(get(cfg, "robot.return_duration")),
        "shift_start": get(cfg, "trigger.shift_start"),
        "chime_to_message_s": 0.0,
        "word_end_s": 0.0,
        "message_duration_s": 0.0,
        "side": "R",
        "person_away": 0.0,
        "dt": 0.01,
        "corridor_length": default_corridor_length(cfg),
        "min_person_clearance": float(get(cfg, "safety.side")),
        "min_wall_clearance": float(get(cfg, "robot.wall_margin_min")),
        "require_stop_inside": False,
        "b1_window_s": float(get(cfg, "analysis.b1_window_s")),
        "v_robot_limit": float(get(cfg, "robot.v_robot_limit")),
        "grid": grid,
    }
    if grid == "task":
        ax = {k: list(v) for k, v in TASK_AXES.items()}
        fx = dict(common)
        fx.update(TASK_FIXED)
        fx["t_max"] = TASK_T_MAX
    else:
        ax = {k: list(v) for k, v in REAL_AXES.items()}
        ax["corridor_width"] = [float(get(cfg, "corridor.width"))]
        fx = dict(common)
        fx.update({
            "acc_v": float(get(cfg, "robot.acc_v")),
            "robot_length": float(get(cfg, "robot.length")),
            "robot_width": float(get(cfg, "robot.width")),
            "person_radius": float(get(cfg, "person.radius")),
            "robot_x0": float(get(cfg, "robot.start_x")),
            "stop_x": float(get(cfg, "robot.stop_x")),
            "t_max": float(get(cfg, "trigger.trial_timeout_s")),
        })
    for k, v in (axes or {}).items():
        if k not in AXES:
            raise ValueError("unknown axis %r (axes: %s)" % (k, AXES))
        if v is not None:
            ax[k] = [float(x) for x in v]
    for k, v in (fixed or {}).items():
        if k not in fx:
            raise ValueError("unknown fixed parameter %r" % (k,))
        fx[k] = v
    fx["side"] = conv.check_side(fx["side"])
    return ax, fx


def grid_points(axes):
    """All combinations in the fixed axis order AXES (last axis varies fastest)."""
    pts = [{}]
    for name in AXES:
        pts = [dict(p, **{name: float(v)}) for p in pts for v in axes[name]]
    return pts


# --------------------------------------------------------------------------- one point

def _round(v, nd=4):
    if v is None:
        return None
    if isinstance(v, float) and (math.isnan(v) or math.isinf(v)):
        return None
    return round(float(v), nd)


def evaluate_point(point, fixed):
    """Simulate one grid point and return a row dict with all COLUMNS."""
    fx = fixed
    side = fx["side"]
    away = -conv.side_sign(side)               # +1: person's away direction is +y
    person_y = away * float(fx["person_away"])
    res = simulate_pass(
        v_h=point["v_h"], v_robot=point["v_robot"], acc_v=fx["acc_v"],
        trigger_gap=point["trigger_gap"], ahead_margin=fx["ahead_margin"], h0=point["h0"],
        offset=point["offset"], shift_duration=fx["shift_duration"],
        return_duration=fx["return_duration"], dec_v=fx["dec_v"],
        robot_length=fx["robot_length"], robot_width=fx["robot_width"],
        person_radius=fx["person_radius"], corridor_width=point["corridor_width"],
        stop_x=fx["stop_x"], robot_x0=fx["robot_x0"], person_y=person_y, side=side,
        shift_start=fx["shift_start"], chime_to_message_s=fx["chime_to_message_s"],
        word_end_s=fx["word_end_s"], message_duration_s=fx["message_duration_s"],
        dt=fx["dt"], t_max=fx["t_max"])
    s = res.summary
    x0 = float(fx["robot_x0"])
    L, W, r = float(fx["robot_length"]), float(fx["robot_width"]), float(fx["person_radius"])
    Lc = float(fx["corridor_length"])
    end_x = x0 + Lc
    person_x0 = x0 + point["h0"]

    completes = s["outcome"] == "completed"
    pxc = s["person_x_pass_complete"]
    pass_x = None if pxc is None else pxc - x0
    # lateral edge distance with the robot at full offset next to the person (static)
    lateral = point["offset"] - W / 2.0 - r + float(fx["person_away"])
    shift_needed = max(0.0, float(fx["min_person_clearance"]) - lateral)
    px_b1 = None
    if s["t_t0"] is not None:
        px_b1 = person_x0 + point["v_h"] * (s["t_t0"] + float(fx["b1_window_s"]))

    fits_length = bool(completes and pxc is not None and pxc <= end_x + EPS)
    b1_inside = bool(px_b1 is not None and px_b1 <= end_x + EPS)
    min_edge = s["min_edge_dist"]
    min_wall = s["min_wall_clearance"]
    person_ok = bool(min_edge is not None and min_edge >= fx["min_person_clearance"] - EPS)
    wall_ok = bool(min_wall is not None and min_wall >= fx["min_wall_clearance"] - EPS)
    feasible = fits_length and b1_inside and person_ok and wall_ok
    if fx["require_stop_inside"]:
        x_stop = s["robot_x_stop"]
        feasible = feasible and x_stop is not None and x_stop + L / 2.0 <= end_x + EPS

    flags = list(s["flags"])
    if not completes:
        flags.append("never_completes")
    return {
        "grid": fx["grid"],
        "v_h": point["v_h"], "v_robot": point["v_robot"], "trigger_gap": point["trigger_gap"],
        "offset": point["offset"], "corridor_width": point["corridor_width"], "h0": point["h0"],
        "side": side, "acc_v": float(fx["acc_v"]), "robot_x0": x0, "person_x0": person_x0,
        "stop_x": fx["stop_x"],
        "outcome": s["outcome"], "completes": completes,
        "robot_not_faster": not s["robot_faster"],
        "over_v_limit": point["v_robot"] > float(fx["v_robot_limit"]) + EPS,
        "t_trigger": _round(s["t_trigger"]),
        "t_pass_complete": _round(s["t_pass_complete"]),
        "robot_x_pass_complete": _round(s["robot_x_pass_complete"]),
        "person_x_pass_complete": _round(pxc),
        "person_walked_pass_complete": _round(s["person_walked_pass_complete"]),
        "pass_x_from_robot_start": _round(pass_x),
        "message_to_pass_s": _round(s["message_to_pass_s"]),
        "t_robot_stop": _round(s["t_robot_stop"]),
        "robot_x_stop": _round(s["robot_x_stop"]),
        "required_length": _round(s["required_length"]),
        "min_person_clearance": _round(min_edge),
        "min_person_clearance_pass": _round(s["min_edge_dist_pass"]),
        "lateral_person_clearance": _round(lateral),
        "person_shift_needed": _round(shift_needed),
        "min_wall_clearance": _round(min_wall),
        "person_x_b1_end": _round(px_b1),
        "corridor_length": _round(Lc), "section_end_x": _round(end_x),
        "fits_length": fits_length, "b1_inside": b1_inside,
        "person_clear_ok": person_ok, "wall_clear_ok": wall_ok, "feasible": bool(feasible),
        "flags": ";".join(flags),
    }


def run_sweep(axes, fixed):
    """Evaluate every grid point; returns a list of row dicts (order of ``grid_points``)."""
    return [evaluate_point(p, fixed) for p in grid_points(axes)]


# --------------------------------------------------------------------------- markdown

def _md_cell(v, key=None):
    if isinstance(v, bool):
        return "yes" if v else "no"
    if v is None or v == "":
        return "never" if key in ("t_pass_complete", "person_x_pass_complete",
                                  "message_to_pass_s") else "-"
    if isinstance(v, float):
        return "%.2f" % v
    return str(v)


def _header(fixed, title):
    lines = ["# %s" % title, "",
             "MODEL ESTIMATE: kinematic model, the person walks at constant v_h on y = %+.2f m "
             "and does not react. Not measured data." % (
                 -conv.side_sign(fixed["side"]) * float(fixed["person_away"])),
             "",
             "Grid `%s`; side %s; corridor length Lc = %.2f m from the robot start "
             "(section end x = %.2f); min person clearance %.2f m; min wall clearance %.2f m." % (
                 fixed["grid"], fixed["side"], float(fixed["corridor_length"]),
                 float(fixed["robot_x0"]) + float(fixed["corridor_length"]),
                 float(fixed["min_person_clearance"]), float(fixed["min_wall_clearance"])),
             ""]
    return lines


def markdown_table(rows, fixed):
    lines = _header(fixed, "Feasibility sweep (%s grid)" % fixed["grid"])
    lines.append("| " + " | ".join(h for _, h in MD_COLUMNS) + " |")
    lines.append("|" + "|".join("---" for _ in MD_COLUMNS) + "|")
    for r in rows:
        lines.append("| " + " | ".join(_md_cell(r[k], k) for k, _ in MD_COLUMNS) + " |")
    lines.append("")
    lines.append("`never` = the pass never completes (outcome no_trigger or incomplete). "
                 "Full columns in the CSV.")
    return "\n".join(lines) + "\n"


def verdict(rows, fixed):
    """Per v_robot: max v_h that is feasible (all criteria) and max v_h that only fits in time
    (completes inside Lc with the B1 window inside). Returns a dict v_robot -> info."""
    out = {}
    for vr in sorted({r["v_robot"] for r in rows}):
        sub = [r for r in rows if r["v_robot"] == vr]
        feas = [r for r in sub if r["feasible"]]
        timing = [r for r in sub if r["fits_length"] and r["b1_inside"]]
        best = max(feas, key=lambda r: (r["v_h"], -(r["t_pass_complete"] or 0))) if feas else None
        best_t = (max(timing, key=lambda r: (r["v_h"], -(r["t_pass_complete"] or 0)))
                  if timing else None)
        out[vr] = {
            "max_v_h_feasible": None if best is None else best["v_h"],
            "example_feasible": best,
            "max_v_h_timing": None if best_t is None else best_t["v_h"],
            "example_timing": best_t,
            "n_rows": len(sub),
            "n_never_complete": sum(1 for r in sub if not r["completes"]),
            "over_v_limit": bool(sub and sub[0]["over_v_limit"]),
        }
    return out


def _combo(r):
    if r is None:
        return "-"
    return "gap %.2f, h0 %.1f, offset %.2f, width %.2f (t_pass %.1f s, person x %.2f m)" % (
        r["trigger_gap"], r["h0"], r["offset"], r["corridor_width"],
        r["t_pass_complete"], r["person_x_pass_complete"])


def verdict_markdown(rows, fixed):
    v = verdict(rows, fixed)
    lines = _header(fixed, "Feasibility verdict (%s grid)" % fixed["grid"])
    lines += ["## Max walking speed that still fits, per robot speed", "",
              "| v_robot | over v_robot_limit | max v_h, all criteria | example | "
              "max v_h, timing only | rows never completing |",
              "|---|---|---|---|---|---|"]
    for vr, d in v.items():
        lines.append("| %.2f | %s | %s | %s | %s | %d / %d |" % (
            vr, "yes" if d["over_v_limit"] else "no",
            "none" if d["max_v_h_feasible"] is None else "%.2f" % d["max_v_h_feasible"],
            _combo(d["example_feasible"]),
            "none" if d["max_v_h_timing"] is None else "%.2f" % d["max_v_h_timing"],
            d["n_never_complete"], d["n_rows"]))
    lines += ["", "\"timing only\" = completes with the person inside the section and the B1 "
              "window inside, ignoring clearances.", ""]

    # timing table: v_robot x (h0, gap) -> max v_h that fits in time
    h0s = sorted({r["h0"] for r in rows})
    gaps = sorted({r["trigger_gap"] for r in rows})
    lines += ["## Max v_h that fits in time, by h0 / trigger_gap", "",
              "| v_robot | " + " | ".join("h0 %.1f / gap %.2f" % (h, g)
                                          for h in h0s for g in gaps) + " |",
              "|---|" + "|".join("---" for _ in h0s for _ in gaps) + "|"]
    for vr in sorted({r["v_robot"] for r in rows}):
        cells = []
        for h in h0s:
            for g in gaps:
                ok = [r["v_h"] for r in rows if r["v_robot"] == vr and r["h0"] == h
                      and r["trigger_gap"] == g and r["fits_length"] and r["b1_inside"]]
                cells.append("%.2f" % max(ok) if ok else "none")
        lines.append("| %.2f | %s |" % (vr, " | ".join(cells)))
    lines.append("")

    # clearance table: (width, offset, v_robot)
    lines += ["## Clearances (person centred unless --person-away)", "",
              "| width | offset | v_robot | lateral person clr [m] | person shift needed [m] | "
              "min wall clr (swept) [m] | wall ok |",
              "|---|---|---|---|---|---|---|"]
    seen = set()
    for r in rows:
        key = (r["corridor_width"], r["offset"], r["v_robot"])
        if key in seen:
            continue
        seen.add(key)
        walls = [x["min_wall_clearance"] for x in rows
                 if (x["corridor_width"], x["offset"], x["v_robot"]) == key
                 and x["min_wall_clearance"] is not None]
        wmin = min(walls) if walls else None
        lines.append("| %.2f | %.2f | %.2f | %.3f | %.3f | %s | %s |" % (
            key[0], key[1], key[2], r["lateral_person_clearance"], r["person_shift_needed"],
            "-" if wmin is None else "%.3f" % wmin,
            "yes" if (wmin is not None and wmin >= fixed["min_wall_clearance"] - EPS) else "no"))
    lines.append("")
    n_feas = sum(1 for r in rows if r["feasible"])
    lines.append("Feasible rows: %d of %d." % (n_feas, len(rows)))
    return "\n".join(lines) + "\n"


# --------------------------------------------------------------------------- outputs

def write_outputs(rows, axes, fixed, out_dir, name=None, cfg_path=None, overrides=None):
    """Write CSV, markdown table, verdict and params JSON; returns dict of paths."""
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    stem = name or ("feasibility_%s" % fixed["grid"])
    paths = {
        "csv": os.path.join(out_dir, stem + ".csv"),
        "md": os.path.join(out_dir, stem + ".md"),
        "verdict": os.path.join(out_dir, stem + "_verdict.md"),
        "params": os.path.join(out_dir, stem + "_params.json"),
    }
    write_csv(paths["csv"], COLUMNS, rows)
    with open(paths["md"], "w", newline="\n") as f:
        f.write(markdown_table(rows, fixed))
    with open(paths["verdict"], "w", newline="\n") as f:
        f.write(verdict_markdown(rows, fixed))
    params = {"note": "MODEL ESTIMATE (kinematic, non-reacting person); not measured data",
              "config": cfg_path, "config_overrides": overrides or {},
              "axes": axes, "fixed": fixed, "n_rows": len(rows)}
    with open(paths["params"], "w", newline="\n") as f:
        json.dump(params, f, indent=2, sort_keys=True, default=str)
        f.write("\n")
    return paths


# --------------------------------------------------------------------------- CLI

def build_parser():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter,
                                epilog=__doc__.split("\n\n", 1)[1])
    p.add_argument("--grid", choices=GRIDS, default="task", help="grid preset (default task)")
    p.add_argument("--config", default=None, help="config file (default config/experiment.yaml)")
    p.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                   help="config override, e.g. --set robot.acc_v=0.4 (repeatable)")
    p.add_argument("--out", default="results/feasibility", help="output folder")
    p.add_argument("--name", default=None, help="file stem (default feasibility_<grid>)")
    g = p.add_argument_group("grid axes (comma list or start:stop:step)")
    g.add_argument("--v-h", type=parse_axis, default=None)
    g.add_argument("--v-robot", type=parse_axis, default=None)
    g.add_argument("--trigger-gap", type=parse_axis, default=None)
    g.add_argument("--offset", type=parse_axis, default=None)
    g.add_argument("--width", type=parse_axis, default=None, dest="corridor_width")
    g.add_argument("--h0", type=parse_axis, default=None)
    f = p.add_argument_group("fixed parameters (default: grid preset / config)")
    f.add_argument("--acc-v", type=float, default=None)
    f.add_argument("--dec-v", type=float, default=None)
    f.add_argument("--ahead-margin", type=float, default=None)
    f.add_argument("--shift-duration", type=float, default=None)
    f.add_argument("--return-duration", type=float, default=None)
    f.add_argument("--shift-start", type=_shift_start, default=None,
                   help="message_end | t0 | trigger | seconds after message onset")
    f.add_argument("--robot-length", type=float, default=None)
    f.add_argument("--robot-width", type=float, default=None)
    f.add_argument("--person-radius", type=float, default=None)
    f.add_argument("--robot-x0", type=float, default=None, help="robot start x")
    f.add_argument("--stop-x", type=_opt_float, default=_KEEP,
                   help="robot stop x (centre), or 'none' to brake after the return")
    f.add_argument("--chime-to-message", type=float, default=None, dest="chime_to_message_s")
    f.add_argument("--word-end", type=float, default=None, dest="word_end_s",
                   help="message onset -> end of direction word (s); default 0 (not given)")
    f.add_argument("--message-duration", type=float, default=None, dest="message_duration_s",
                   help="message length (s); default 0 (not given)")
    f.add_argument("--side", choices=conv.SIDES, default=None)
    f.add_argument("--person-away", type=float, default=None,
                   help="person's lateral position away from the robot's lane (m); default 0")
    f.add_argument("--dt", type=float, default=None)
    f.add_argument("--t-max", type=float, default=None)
    c = p.add_argument_group("feasibility criteria")
    c.add_argument("--corridor-length", type=float, default=None,
                   help="length from the robot start inside which the pass must complete "
                        "(default: corridor.goal_x - robot.start_x)")
    c.add_argument("--min-person-clearance", type=float, default=None,
                   help="default: safety.side")
    c.add_argument("--min-wall-clearance", type=float, default=None,
                   help="default: robot.wall_margin_min")
    c.add_argument("--require-stop-inside", action="store_true",
                   help="also require the robot front at rest inside the corridor length")
    c.add_argument("--b1-window", type=float, default=None, dest="b1_window_s")
    p.add_argument("--quiet", action="store_true")
    return p


FIXED_ARGS = ("acc_v", "dec_v", "ahead_margin", "shift_duration", "return_duration",
              "shift_start", "robot_length", "robot_width", "person_radius", "robot_x0",
              "chime_to_message_s", "word_end_s", "message_duration_s", "side", "person_away",
              "dt", "t_max", "corridor_length", "min_person_clearance", "min_wall_clearance",
              "b1_window_s")


def main(argv=None):
    args = build_parser().parse_args(argv)
    overrides = parse_set_args(args.set)
    cfg = load_config(args.config, overrides=overrides)
    axes = {k: getattr(args, k) for k in AXES}
    fixed = {k: getattr(args, k) for k in FIXED_ARGS if getattr(args, k) is not None}
    if args.stop_x is not _KEEP:
        fixed["stop_x"] = args.stop_x
    if args.require_stop_inside:
        fixed["require_stop_inside"] = True
    ax, fx = build_setup(cfg, args.grid, axes, fixed)
    rows = run_sweep(ax, fx)
    paths = write_outputs(rows, ax, fx, args.out, args.name,
                          cfg_path=getattr(cfg, "path", None), overrides=overrides)
    if not args.quiet:
        n_feas = sum(1 for r in rows if r["feasible"])
        n_never = sum(1 for r in rows if not r["completes"])
        print("%d rows (%d feasible, %d never complete) -> %s" % (
            len(rows), n_feas, n_never, paths["csv"]))
        for vr, d in verdict(rows, fx).items():
            print("  v_robot %.2f: max v_h feasible %s, timing only %s" % (
                vr, "none" if d["max_v_h_feasible"] is None else "%.2f" % d["max_v_h_feasible"],
                "none" if d["max_v_h_timing"] is None else "%.2f" % d["max_v_h_timing"]))
        print("verdict: %s" % paths["verdict"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
