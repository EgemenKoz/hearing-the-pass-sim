#!/usr/bin/env python3
"""SYNTHETIC offline session generator (T9 demo; no ROS, no Gazebo).

Produces one complete SYNTHETIC session folder ``<data>/SYNTHETIC_P###/`` in exactly the file
formats of docs/INTERFACES.md section 4, so the analysis pipeline (analysis/compute_measures.py)
can be demonstrated on a laptop without ROS. It runs the SAME controller logic as the robot and
the Gazebo rehearsal, in a plain Python loop:

- the schedule comes from ``hearing_pass.schedule`` (as scripts/make_schedule.py --synthetic);
- each walk is one ``hearing_pass.trial_logic.PassStateMachine`` trial (the pass controller's
  logic), stepped at ``robot.control_rate`` with an IDEAL unicycle robot (the commanded speed is
  the robot speed, turn rate clipped to ``robot.max_w``; no drive lag, no odometry error);
- the person is ``hearing_pass.person_sim.PersonSim`` (the SIM-ONLY reactive person of
  scripts/person_model.py), seeded per trial exactly as the person model does;
- per-walk walking speeds are drawn as scripts/run_session.py --sim does;
- the controller's person estimate is the simulated person's true position (stamp = now);
- a SYNTHETIC "camera" track (``SYNTHETIC_person_track_log.csv``) is the simulated person's
  position at ``--camera-rate`` Hz plus Gaussian noise of ``--camera-noise`` m.

Everything written here is SYNTHETIC: the folder and every file name start with ``SYNTHETIC_``,
``session.json`` has ``synthetic: true`` and a ``label``; answers are ``NA``. Nothing here is a
measurement or a result. It is NOT a substitute for the Gazebo rehearsal (no physics, no sensor
noise, no ROS timing) nor for the dry run on the robot.

Usage::

    python scripts/demo_offline_session.py 901                   # shipped config
    python scripts/demo_offline_session.py 901 --set robot.v_robot=1.2 \\
        --set robot.v_robot_limit=1.2 --set trigger.shift_start=trigger --set person_sim.v_h=0.5
    python scripts/demo_offline_session.py 901 --data-dir data --force
    python analysis/compute_measures.py data/SYNTHETIC_P901 --out results/SYNTHETIC_demo

Options: ``--set KEY=VALUE`` (repeatable; config overrides applied to the base config, i.e. like
the controller's launch ``set:=``, and recorded in session.json), ``--config``, ``--data-dir``
(default ``session.data_dir``, relative to the repo root), ``--seed`` (schedule seed, default =
participant), ``--camera-noise`` (m, default 0.01), ``--camera-rate`` (Hz, default 30),
``--no-camera`` (no track file: the analysis then uses the controller's person estimate),
``--force`` (replace an existing SYNTHETIC session folder), ``--quiet``.
Exit code 0 when the session was written, 2 on a usage / config problem.
"""
from __future__ import annotations

import argparse
import math
import os
import shutil
import sys

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(REPO, "src"))

from hearing_pass import io_formats as iof                       # noqa: E402
from hearing_pass import person_sim as ps                        # noqa: E402
from hearing_pass import schedule as sch                         # noqa: E402
from hearing_pass import session as ses                          # noqa: E402
from hearing_pass.config import (ConfigError, get, load_config,  # noqa: E402
                                 parse_set_args, validate)
from hearing_pass.stimuli import load_manifest                   # noqa: E402
from hearing_pass.trial_logic import PassStateMachine, PersonEstimate   # noqa: E402

LABEL = ("SYNTHETIC: offline kinematic simulation (scripts/demo_offline_session.py: "
         "PassStateMachine + ideal unicycle robot + SIM-ONLY PersonSim); not experimental data")
T_SESSION_START = 100.0      # s, synthetic ROS clock at session start
GAP_BETWEEN_WALKS_S = 20.0   # s of synthetic clock between two walks (walk back, reset)
GAP_BETWEEN_BLOCKS_S = 60.0


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("participant", type=int, help="participant number (folder SYNTHETIC_P###)")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                    help="config override (repeatable), recorded in session.json")
    ap.add_argument("--config", default=None, help="config file (default config/experiment.yaml)")
    ap.add_argument("--data-dir", default=None,
                    help="data folder (default session.data_dir, relative to the repo root)")
    ap.add_argument("--seed", type=int, default=None, help="schedule seed (default participant)")
    ap.add_argument("--camera-noise", type=float, default=0.01,
                    help="SD of the synthetic camera position noise (m)")
    ap.add_argument("--camera-rate", type=float, default=30.0, help="synthetic camera rate (Hz)")
    ap.add_argument("--no-camera", action="store_true", help="write no camera track")
    ap.add_argument("--force", action="store_true", help="replace an existing session folder")
    ap.add_argument("--quiet", action="store_true")
    return ap.parse_args(argv)


class IdealRobot(object):
    """Unicycle that does what it is told (speed = command; turn rate clipped to max_w)."""

    def __init__(self, x, y, max_w):
        self.x, self.y, self.yaw, self.v = float(x), float(y), 0.0, 0.0
        self.max_w = float(max_w)

    def apply(self, cmd, dt):
        self.v = float(cmd.v)
        w = max(-self.max_w, min(self.max_w, float(cmd.w)))
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw += w * dt

    @property
    def pose(self):
        return (self.x, self.y, self.yaw)


def run_walk(cfg, manifest, walk, out_dir, t_start, request_overrides, log, cam_rows, rng,
             camera_noise, camera_rate):
    """One walk: trial request -> PassStateMachine + PersonSim until the zero tail is over.
    Returns (outcome, valid_auto, t_end_of_walk)."""
    req = ses.trial_request(walk, out_dir, overrides=request_overrides, synthetic=True)
    log.log(ses.runner_event(t_start, walk["trial_id"], "request_sent", request=req))
    entry = manifest.get(walk["stimulus_id"])
    placeholder = None if entry is None else manifest.is_placeholder(entry)
    sm = PassStateMachine(cfg, stimuli=list(manifest.stimuli.values()))
    extra = {"person_source": "offline_person_sim", "robot_pose_source": "offline_ideal",
             "audio_device": None, "synthetic": True, "manifest": manifest.path,
             "manifest_hash": manifest.hash(), "generator": "scripts/demo_offline_session.py"}
    events = sm.start(t_start, req, entry, placeholder=placeholder, extra_params=extra)
    for ev in events:
        log.log(ev)
    if not sm.running:                                   # request refused (request_invalid)
        return sm.outcome or "abort", False, t_start

    cfg_t = sm.cfg                                       # this trial's config (with overrides)
    p = ps.person_params(cfg_t, req["overrides"], ignore_unknown=True)
    sim = ps.PersonSim(p, ps.trial_seed(walk["trial_id"], 0), message=walk["message"],
                       side=walk["side"], trial_type=walk["type"], trial_id=walk["trial_id"])
    sim.start_walking(t_start + p["start_delay_s"])
    robot = IdealRobot(get(cfg_t, "robot.start_x"), get(cfg_t, "robot.start_y"),
                       get(cfg_t, "robot.max_w"))
    dt = 1.0 / float(get(cfg_t, "robot.control_rate"))
    t_limit = t_start + float(get(cfg_t, "trigger.trial_timeout_s")) + 10.0
    path = os.path.join(out_dir, iof.trial_csv_name(walk["walk_index"], True))
    writer = iof.CsvWriter(path, iof.TRIAL_COLUMNS)
    t = t_start
    t_trial_end = None
    try:
        while sm.active and t < t_limit:
            t = round(t + dt, 6)
            px, py = sim.position(t)
            cmd, evs = sm.step(t, robot.pose, robot.v, PersonEstimate(px, py, t))
            if sm.row is not None and not writer_closed(writer):
                writer.write_row(sm.row)
            for ev in evs:
                log.log(ev)
                if ev["event"] == "message_onset":
                    sim.on_message_onset(ev["t"])
                elif ev["event"] == "trial_end":
                    t_trial_end = ev["t"]
                    if not sim.reported:
                        log.log(iof.make_event(ev["t"], walk["trial_id"], "person_response",
                                               **sim.response_event(sim.response_due(ev["t"]))))
            if sim.response_due(t):
                log.log(iof.make_event(sim.t_response, walk["trial_id"], "person_response",
                                       **sim.response_event(True)))
            if sm.ended and not writer_closed(writer):
                writer.close()
            robot.apply(cmd, dt)
    finally:
        if not writer_closed(writer):
            writer.close()
    if t_trial_end is None:                              # never ended: like the runner's timeout
        log.log(ses.runner_event(t, walk["trial_id"], "trial_end_missing"))
    if camera_rate > 0:
        t_end_cam = (t_trial_end if t_trial_end is not None else t) + 2.0
        for tc in np.arange(t_start, t_end_cam, 1.0 / camera_rate):
            x, y = sim.position(float(tc))
            cam_rows.append({"t_ros": float(tc), "x": x + rng.normal(0.0, camera_noise),
                             "y": y + rng.normal(0.0, camera_noise), "confidence": 1.0})
    return sm.outcome or "timeout", bool(sm.valid_auto), t


def writer_closed(writer):
    f = getattr(writer, "_f", None)
    return f is None or f.closed


def main(argv=None):
    args = parse_args(argv)
    try:
        overrides = parse_set_args(args.set)
        cfg = load_config(args.config, overrides=overrides)
        warnings = validate(cfg)
        ses.check_speed_limit(cfg)
    except (ConfigError, ValueError, ses.SessionError) as e:
        print("config problem: %s" % e, file=sys.stderr)
        return 2
    say = (lambda *a: None) if args.quiet else print
    for w in warnings:
        say("config warning: %s" % w)
    participant = int(args.participant)
    seed = participant if args.seed is None else int(args.seed)
    data_dir = args.data_dir or str(get(cfg, "session.data_dir"))
    if not os.path.isabs(data_dir):
        data_dir = os.path.join(REPO, data_dir)
    out_dir = iof.session_dir(data_dir, participant, synthetic=True)
    if os.path.exists(out_dir):
        if not args.force:
            print("%s exists (use --force to replace it)" % out_dir, file=sys.stderr)
            return 2
        shutil.rmtree(out_dir)
    os.makedirs(out_dir)

    rows = sch.generate_schedule(participant, seed=seed, cfg=cfg)
    csv_path, _ = sch.write_schedule(rows, out_dir, participant, synthetic=True,
                                     meta=sch.schedule_meta(rows, cfg=cfg))
    walks = ses.load_schedule(csv_path, participant, cfg)
    manifest_path = str(get(cfg, "audio.manifest"))
    if not os.path.isabs(manifest_path):
        manifest_path = os.path.join(REPO, manifest_path)
    manifest = load_manifest(manifest_path)

    info = ses.build_session_info(participant, seed, "sim", cfg, REPO, csv_path,
                                  ses.manifest_info(manifest_path), overrides=overrides,
                                  human="offline_person_sim", max_repeats=0,
                                  argv=["scripts/demo_offline_session.py"] + list(argv or sys.argv[1:]))
    info["label"] = LABEL
    info["generator"] = {"script": "scripts/demo_offline_session.py", "robot": "ideal unicycle",
                         "person": "hearing_pass.person_sim.PersonSim (SIM-ONLY)",
                         "camera_noise_m": None if args.no_camera else args.camera_noise,
                         "camera_rate_hz": None if args.no_camera else args.camera_rate}
    info["config_warnings"] = list(warnings)
    sj_path = os.path.join(out_dir, iof.session_json_name(True))
    iof.write_json(sj_path, info)

    log = ses.EventLog(os.path.join(out_dir, iof.events_csv_name(True)), participant,
                       append=False)
    for w in walks:
        log.register(w)
    resp = iof.CsvWriter(os.path.join(out_dir, iof.responses_csv_name(True)),
                         iof.RESPONSES_COLUMNS)
    rng = np.random.RandomState(seed % (2 ** 32))
    cam_rows = []
    counts = {}
    t = T_SESSION_START
    log.log(ses.runner_event(t, "", "session_start", participant=participant, synthetic=True))
    block = None
    for w in walks:
        if w["block"] != block:
            if block is not None:
                log.log(ses.runner_event(t, "", "block_end", block=block))
                t += GAP_BETWEEN_BLOCKS_S
            block = w["block"]
            log.log(ses.runner_event(t, "", "block_start", block=block), block=block)
        req_ov = ses.merged_overrides(
            ses.SIM_DEFAULT_OVERRIDES,
            ses.sim_person_overrides(cfg, seed, w["walk_index"], "kinematic"))
        outcome, valid_auto, t_end = run_walk(
            cfg, manifest, w, out_dir, t, req_ov, log, cam_rows, rng, args.camera_noise,
            0.0 if args.no_camera else args.camera_rate)
        row = ses.response_row(w, ses.na_answers(valid=valid_auto, note="SYNTHETIC offline"),
                               outcome=outcome, valid_auto=valid_auto)
        resp.write_row(row)
        log.log(ses.runner_event(t_end, w["trial_id"], "response", **dict(
            (k, row[k]) for k in ("valid", "valid_auto", "outcome"))))
        key = "%s %s" % (w["type"], outcome)
        counts[key] = counts.get(key, 0) + 1
        say("walk %2d %-12s %-6s %-5s -> %s (valid_auto %s)" % (
            w["walk_index"], w["trial_id"], w["type"], w["stimulus_id"], outcome, valid_auto))
        t = t_end + GAP_BETWEEN_WALKS_S
    log.log(ses.runner_event(t, "", "block_end", block=block))
    log.log(ses.runner_event(t, "", "session_end", participant=participant))
    log.close()
    resp.close()
    if cam_rows:
        cam_rows.sort(key=lambda r: r["t_ros"])
        iof.write_csv(os.path.join(out_dir, iof.person_track_log_name(True)),
                      iof.PERSON_TRACK_LOG_COLUMNS, cam_rows)
    info["end_time"] = ses.now_iso()
    info["status"] = "completed"
    info["n_responses"] = len(walks)
    info["outcome_counts"] = counts
    iof.write_json(sj_path, info)
    with open(os.path.join(out_dir, iof.notes_name(True)), "w", newline="\n") as f:
        f.write("# SYNTHETIC session (offline)\n\n%s\n\nOverrides: %s\n\nOutcomes: %s\n"
                % (LABEL, overrides or "none (shipped config)", counts))
    say("SYNTHETIC session written to %s" % out_dir)
    say("outcomes: %s" % ", ".join("%s: %d" % kv for kv in sorted(counts.items())))
    return 0


if __name__ == "__main__":
    sys.exit(main())
