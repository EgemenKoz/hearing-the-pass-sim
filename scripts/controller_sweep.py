#!/usr/bin/env python3
"""Controller-faithful feasibility sweep (T9; no ROS). MODEL ESTIMATE, not data.

scripts/feasibility_sweep.py (T1) uses the plan-following kinematic model: the person walks on at
a constant speed and never stops, and the robot never safety-stops. This script instead runs the
pass controller's own logic (``hearing_pass.trial_logic.PassStateMachine``, the code that runs on
the robot) against the SIM-ONLY reactive person (``hearing_pass.person_sim.PersonSim``, who stops
at the goal line and moves over after the message), with an ideal unicycle robot
(scripts/demo_offline_session.py). It reports, per robot speed x walking speed, the trial outcome
the controller would produce with the real stimulus manifest, so the team can see which
combinations give a usable pass inside the measurement section.

Cell code per walk (one letter per stimulus x seed):

  C  completed, and the person was still walking at t0 + analysis.b1_window_s (B1 measurable
     inside the section)
  g  completed, but the person had already stopped at the goal line before t0 + window
  S  safety_stop after t0 (B1 still measurable; flagged)      s  safety_stop before t0 (B1 NA)
  N  no_trigger (no message)                                    I  incomplete
  x  other outcome (abort / timeout / refused request)

Usage::

    python scripts/controller_sweep.py                                   # shipped config
    python scripts/controller_sweep.py --set trigger.shift_start=trigger --set trigger.trigger_gap=2.5
    python scripts/controller_sweep.py --v-robot 0.6,0.8,1.0 --v-h 0.3:1.2:0.1 --stimuli I_R,A_L,P_R --seeds 3
    python scripts/controller_sweep.py --out results/feasibility/controller_shipped.md

Options: ``--v-robot`` (comma list or start:stop:step; ``robot.v_robot_limit`` is raised to match
in the model only), ``--v-h`` (walking speed, the person model's v_h with v_h_sd 0),
``--stimuli`` (default I_R,A_L), ``--seeds`` (number of person seeds per stimulus, default 1),
``--p-wrong-side`` / ``--p-slow-down`` (default 0: an ideal mover), ``--set KEY=VALUE``
(config overrides, repeatable), ``--config``, ``--out FILE.md``.
"""
from __future__ import annotations

import argparse
import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(REPO, "src"))

from hearing_pass import conventions as conv                     # noqa: E402
from hearing_pass import person_sim as ps                        # noqa: E402
from hearing_pass.config import (apply_overrides, get, load_config,  # noqa: E402
                                 parse_set_args)
from hearing_pass.stimuli import load_manifest                   # noqa: E402
from hearing_pass.trial_logic import PassStateMachine, PersonEstimate   # noqa: E402

CODES = {"completed": "C", "safety_stop": "S", "no_trigger": "N", "incomplete": "I"}


def parse_axis(text):
    text = str(text).strip()
    if ":" in text:
        a, b, s = [float(v) for v in text.split(":")]
        n = int(round((b - a) / s)) + 1
        return [round(a + i * s, 6) for i in range(n)]
    return [float(v) for v in text.split(",") if v.strip()]


class IdealRobot(object):
    """Unicycle: speed = command, turn rate clipped to max_w."""

    def __init__(self, x, y, max_w):
        import math
        self._m = math
        self.x, self.y, self.yaw, self.v = float(x), float(y), 0.0, 0.0
        self.max_w = float(max_w)

    def apply(self, cmd, dt):
        m = self._m
        self.v = float(cmd.v)
        w = max(-self.max_w, min(self.max_w, float(cmd.w)))
        self.x += self.v * m.cos(self.yaw) * dt
        self.y += self.v * m.sin(self.yaw) * dt
        self.yaw += w * dt


def run_walk(cfg, manifest, sid, v_h, seed, person_over=None, t_max=60.0):
    """One robot walk; returns (code, outcome, info dict)."""
    msg, side = conv.parse_stimulus_id(sid)
    req = {"trial_id": "P900_B1_T01", "participant": 900, "block": 1, "trial": 1,
           "walk_index": 1, "type": "robot", "message": msg, "side": side, "stimulus_id": sid,
           "code": "1234", "out_dir": "unused", "repeat_of": None, "overrides": {}}
    sm = PassStateMachine(cfg, stimuli=list(manifest.stimuli.values()))
    sm.start(0.0, req, manifest.get(sid), placeholder=False)
    if not sm.running:
        return "x", sm.outcome or "refused", {}
    over = {"person_sim.v_h": v_h, "person_sim.v_h_sd": 0.0}
    over.update(person_over or {})
    p = ps.person_params(cfg, over, ignore_unknown=True)
    sim = ps.PersonSim(p, seed, message=msg, side=side)
    sim.start_walking(p["start_delay_s"])
    robot = IdealRobot(get(cfg, "robot.start_x"), get(cfg, "robot.start_y"), get(cfg, "robot.max_w"))
    dt = 1.0 / float(get(cfg, "robot.control_rate"))
    t, t0, t_stop, trig = 0.0, None, None, None
    while sm.active and t < t_max:
        t = round(t + dt, 6)
        x, y = sim.position(t)
        cmd, evs = sm.step(t, (robot.x, robot.y, robot.yaw), robot.v, PersonEstimate(x, y, t))
        for e in evs:
            if e["event"] == "message_onset":
                sim.on_message_onset(e["t"])
            elif e["event"] == "t0":
                t0 = e["t"]
            elif e["event"] == "safety_stop" and t_stop is None:
                t_stop = e["t"]
            elif e["event"] == "trigger":
                trig = e
        robot.apply(cmd, dt)
    out = sm.outcome or "timeout"
    code = CODES.get(out, "x")
    w = float(get(cfg, "analysis.b1_window_s"))
    t_goal = sim.t_end_walk()
    if out == "completed" and t0 is not None and t_goal is not None and t_goal <= t0 + w:
        code = "g"
    if out == "safety_stop" and (t0 is None or (t_stop is not None and t_stop <= t0)):
        code = "s"
    return code, out, {"t0": t0, "trigger_person_x": None if trig is None else trig.get("person_x")}


def sweep(cfg, manifest, v_robots, v_hs, stimuli, seeds, person_over=None):
    rows = []
    for vr in v_robots:
        c = apply_overrides(cfg, {"robot.v_robot": vr,
                                  "robot.v_robot_limit": max(vr, float(get(cfg, "robot.v_robot_limit")))})
        cells = []
        for vh in v_hs:
            codes = ""
            for sid in stimuli:
                for k in range(seeds):
                    codes += run_walk(c, manifest, sid, vh, 1 + k, person_over)[0]
            cells.append(codes)
        rows.append((vr, cells))
    return rows


def to_markdown(rows, v_hs, stimuli, seeds, overrides, cfg):
    lines = ["# Controller-faithful sweep (MODEL ESTIMATE, not data)", "",
             "PassStateMachine (pass controller logic) + ideal unicycle robot + SIM-ONLY PersonSim "
             "(stops at the goal line, moves over after the message). scripts/controller_sweep.py.",
             "",
             "Config overrides: %s. Fixed: robot.start_x %.2f, start_trigger_x %.2f, trigger_gap "
             "%.2f, shift_start %s, safety.front %.2f, offset %.2f, stop_x %.2f, goal_x %.2f." % (
                 ", ".join("%s=%s" % kv for kv in sorted(overrides.items())) or "none",
                 get(cfg, "robot.start_x"), get(cfg, "trigger.start_trigger_x"),
                 get(cfg, "trigger.trigger_gap"), get(cfg, "trigger.shift_start"),
                 get(cfg, "safety.front"), get(cfg, "robot.offset"), get(cfg, "robot.stop_x"),
                 get(cfg, "corridor.goal_x")),
             "",
             "Letters per cell: %s x %d seed(s). C completed with B1 window while walking; g "
             "completed after the person stopped at the goal; S / s safety stop after / before t0; "
             "N no_trigger; I incomplete; x other." % (",".join(stimuli), seeds), "",
             "| v_robot \\ v_h | " + " | ".join("%.2f" % v for v in v_hs) + " |",
             "|---|" + "---|" * len(v_hs)]
    for vr, cells in rows:
        lines.append("| %.2f | %s |" % (vr, " | ".join(cells)))
    lines.append("")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--config", default=None)
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    ap.add_argument("--v-robot", default="0.6,0.8,1.0,1.2,1.5")
    ap.add_argument("--v-h", default="0.3:1.2:0.1")
    ap.add_argument("--stimuli", default="I_R,A_L")
    ap.add_argument("--seeds", type=int, default=1)
    ap.add_argument("--p-wrong-side", type=float, default=0.0)
    ap.add_argument("--p-slow-down", type=float, default=0.0)
    ap.add_argument("--out", default=None, help="also write the markdown table to this file")
    a = ap.parse_args(argv)
    overrides = parse_set_args(a.set)
    cfg = load_config(a.config, overrides=overrides)
    man_path = str(get(cfg, "audio.manifest"))
    if not os.path.isabs(man_path):
        man_path = os.path.join(REPO, man_path)
    manifest = load_manifest(man_path)
    stimuli = [s.strip() for s in a.stimuli.split(",") if s.strip()]
    v_hs = parse_axis(a.v_h)
    rows = sweep(cfg, manifest, parse_axis(a.v_robot), v_hs, stimuli, a.seeds,
                 {"p_wrong_side": a.p_wrong_side, "p_slow_down": a.p_slow_down})
    md = to_markdown(rows, v_hs, stimuli, a.seeds, overrides, cfg)
    print(md)
    if a.out:
        d = os.path.dirname(os.path.abspath(a.out))
        if not os.path.isdir(d):
            os.makedirs(d)
        with open(a.out, "w", newline="\n") as f:
            f.write(md)
    return 0


if __name__ == "__main__":
    sys.exit(main())
