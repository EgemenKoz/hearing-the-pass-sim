#!/usr/bin/env python3
"""Session runner of the Hearing the Pass study (task T6): one participant, all walks.

Real robot (run it where the pass controller runs, i.e. inside the robot's ROS container, so
that out_dir paths and the USB speaker are the robot's):

    scripts/run_session.py 3                          # participant 3, schedule data/P003/...
    scripts/run_session.py 3 --resume                 # continue after a crash / Ctrl+C
    scripts/run_session.py 3 --set trigger.mode=manual    # Wizard-of-Oz trigger keys
    scripts/run_session.py 3 --dry-run                # print the plan, no ROS, writes nothing

Simulation rehearsal (Gazebo + pass controller + kinematic person already running):

    scripts/run_session.py 3 --sim --human kinematic  # unattended, data/SYNTHETIC_P003/

Per walk (robot mode): E2 presses Enter, the digit code is shown large for session.code_show_s
seconds and cleared, the trial request goes to the pass controller, every /hri/events message is
logged to events.csv, and after trial_end E2 enters: code correct (y/n), comfort (1-7), side
answer (R/L/N, robot walks only), valid (y/n, Enter = controller's valid_auto), note.

Keys while a trial runs: ``a`` = abort (publishes /hri/abort "operator"), Ctrl+C = abort, a
second Ctrl+C stops the session (resume later with --resume). With trigger.mode manual:
``t`` or space = /hri/manual_trigger (robot walk: 1st press robot start, 2nd message; catch
walk: one press ENDS the walk when the participant is at the goal line, needed when the
controller has no person estimate, person_source none; otherwise the catch walk also ends by
itself when the participant reaches the goal).
A robot session refuses to start when the controller plays on ALSA device 'default' (most
likely not the USB speaker) unless --allow-default-device.

Settings: after the pass controller connects, the runner reads its launch params
(``/pass_controller/config``, ``set``, ``audio_mode``, ``audio_device``) and uses the controller's
effective config (its config + launch ``set`` + this runner's ``--set``) for everything: the
manual-trigger keys, timeouts, session.json, and the sync chime (aplay on the controller's
device). So ``robot_session.sh launch set:="trigger.mode=manual"`` alone enables the trigger keys.
A robot session refuses to start when the sync chime cannot be played (use --no-sync to run
without it).

Between blocks a break prompt. Invalid robot walks can be repeated at the end of their block
(--max-repeats, default 1 on the robot, 0 in sim); repeats get the next walk_index after the
last walk and repeat_of = the original trial_id.

Files (docs/INTERFACES.md section 4): session.json, events.csv, responses.csv (this script),
trial_##.csv (pass controller), a copy of the schedule. Existing files are never overwritten:
a folder with data needs --resume.

Options: see --help. Python 3.8 compatible (robot container).
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
import time

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "src"))

from hearing_pass import config as hconfig  # noqa: E402
from hearing_pass import conventions as conv  # noqa: E402
from hearing_pass import io_formats as iof  # noqa: E402
from hearing_pass import session as hs  # noqa: E402


class UserStop(Exception):
    """E2 asked to stop the session (q, second Ctrl+C, ROS shutdown)."""


# --------------------------------------------------------------------------- arguments

def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("participant", type=int, help="participant ID (e.g. 3 -> P003)")
    ap.add_argument("--sim", action="store_true",
                    help="simulation: unattended, data/SYNTHETIC_P###/, answers NA")
    ap.add_argument("--human", choices=("kinematic", "actor"), default="kinematic",
                    help="sim person: kinematic (per-trial v_h via the trial request) or actor")
    ap.add_argument("--resume", action="store_true",
                    help="continue an existing session from the next unfinished walk")
    ap.add_argument("--dry-run", action="store_true", help="print the plan; no ROS, no files")
    ap.add_argument("--set", action="append", default=[], metavar="SECTION.KEY=VALUE",
                    help="config override (repeatable); also sent in every trial request")
    ap.add_argument("--config", default=None, help="config file (default config/experiment.yaml)")
    ap.add_argument("--schedule", default=None, help="schedule CSV/JSON (default: searched)")
    ap.add_argument("--data-dir", default=None,
                    help="data folder (default session.data_dir; relative = to the repo root)")
    ap.add_argument("--max-repeats", type=int, default=None,
                    help="repeats allowed per invalid robot walk (default 1 robot, 0 sim)")
    ap.add_argument("--f1", default=None, help="YAML/JSON file with F1 answers for session.json")
    ap.add_argument("--end-margin", type=float, default=15.0,
                    help="s to wait for trial_end beyond trigger.trial_timeout_s (default 15)")
    ap.add_argument("--controller-wait", type=float, default=20.0,
                    help="s to wait for the pass controller to subscribe (default 20)")
    ap.add_argument("--reset", choices=("simulation", "world", "none"), default="simulation",
                    help="sim: Gazebo reset before each trial (default /gazebo/reset_simulation)")
    ap.add_argument("--sim-settle", type=float, default=1.0,
                    help="sim: wall seconds to wait after the reset (default 1.0)")
    ap.add_argument("--no-sync", action="store_true",
                    help="robot: run without the block sync chime (the video then has no sync "
                         "anchor); without it a robot session refuses to start when the chime "
                         "cannot be played")
    ap.add_argument("--controller-node", default=hs.DEFAULT_CONTROLLER_NODE,
                    help="ROS name of the pass controller, whose launch params (config, set, "
                         "audio_mode, audio_device) are read (default %(default)s)")
    ap.add_argument("--allow-placeholder", action="store_true",
                    help="robot: run with PLACEHOLDER audio without asking (rehearsal only)")
    ap.add_argument("--allow-config-change", action="store_true",
                    help="resume although the resolved config differs (recorded in session.json)")
    ap.add_argument("--allow-default-device", action="store_true",
                    help="robot: accept the pass controller playing on ALSA device 'default' "
                         "(refused otherwise: on the Orin 'default' is most likely not the USB "
                         "speaker); only after checking that 'default' IS the speaker "
                         "(recorded in session.json)")
    return ap.parse_args(argv)


def resolve_data_dir(arg, cfg):
    d = arg if arg else hconfig.get(cfg, "session.data_dir", "data")
    d = os.path.expanduser(str(d))
    return d if os.path.isabs(d) else os.path.join(REPO_ROOT, d)


def manifest_path(cfg):
    try:
        from hearing_pass import stimuli
        return stimuli.manifest_path_from_config(cfg)
    except Exception:  # noqa: BLE001 - T3 module missing or broken: fall back to the config
        p = os.path.expanduser(str(hconfig.get(cfg, "audio.manifest", "stimuli/manifest.yaml")))
        return p if os.path.isabs(p) else os.path.join(REPO_ROOT, p)


def ask_yes_no(question, default=None):
    return hs.prompt_value(question, lambda s: hs.parse_yes_no(s, default=default))


# --------------------------------------------------------------------------- keys

class KeyReader(object):
    """Single keys from the terminal while a trial runs (POSIX cbreak mode, Ctrl+C still works).
    Without a tty it reads whole lines (type ``a`` + Enter). Leftover keys are flushed on exit so
    they do not leak into the answer prompts."""

    def __init__(self):
        self.fd = None
        self.old = None

    def __enter__(self):
        try:
            import termios
            import tty
            if sys.stdin.isatty():
                self.fd = sys.stdin.fileno()
                self.old = termios.tcgetattr(self.fd)
                tty.setcbreak(self.fd)
        except Exception:  # noqa: BLE001 - no termios (Windows) / not a tty
            self.fd = None
        return self

    def __exit__(self, *exc):
        if self.fd is not None and self.old is not None:
            import termios
            termios.tcflush(self.fd, termios.TCIFLUSH)
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
        return False

    def poll(self, timeout):
        try:
            import select
            r, _, _ = select.select([sys.stdin], [], [], timeout)
        except (ImportError, OSError, ValueError):
            time.sleep(timeout)
            return []
        if not r:
            return []
        if self.fd is not None:
            return list(os.read(self.fd, 64).decode("utf-8", "replace"))
        line = sys.stdin.readline()
        return list(line.strip()) or ["\n"]


# --------------------------------------------------------------------------- runner

class Runner(object):

    def __init__(self, args, cfg, state, paths, synthetic, set_overrides, sim_overrides,
                 manifest, schedule_path, warnings):
        self.args = args
        self.cfg = cfg
        self.state = state
        self.paths = paths
        self.sdir = paths["dir"]
        self.synthetic = synthetic
        self.sim = bool(args.sim)
        self.set_overrides = set_overrides
        self.sim_overrides = sim_overrides
        self.manifest = manifest
        self.schedule_path = schedule_path
        self.warnings = warnings
        self.manual = False                  # set from the controller's effective config
        self.audio_mode = str(hconfig.get(cfg, "audio.mode", "log"))
        self.audio_device = str(hconfig.get(cfg, "audio.aplay_device", "default"))
        self.controller = None               # resolve_controller_settings() result
        self.events_rows = hs.read_logged_events(paths["events_csv"])
        self.events = None
        self.reset_srv = None
        self.reset_warned = False
        self.rospy = None

    # -- ROS ------------------------------------------------------------------------------
    def start_ros(self):
        import rospy
        from std_msgs.msg import Empty, String
        self.rospy = rospy
        self.String = String
        self.Empty = Empty
        rospy.init_node("run_session", anonymous=False, disable_signals=True)
        self.pub_req = rospy.Publisher("/hri/trial_request", String, queue_size=1)
        self.pub_abort = rospy.Publisher("/hri/abort", String, queue_size=5)
        self.pub_trig = rospy.Publisher("/hri/manual_trigger", Empty, queue_size=5)
        self.pub_ev = rospy.Publisher("/hri/events", String, queue_size=50)
        self.sub = rospy.Subscriber("/hri/events", String, self._on_event, queue_size=500)
        # remote audio (laptop speaker): sync chime through the pass controller
        self.audio_status = {}
        self.pub_audio = rospy.Publisher("/hri/audio_request", String, queue_size=1)
        self.sub_audio = rospy.Subscriber("/hri/audio_status", String, self._on_audio_status,
                                          queue_size=5)

    def clock(self):
        return self.rospy.get_time()

    def _on_event(self, msg):
        ev = hs.parse_event_text(msg.data)
        if ev.get("by") == hs.RUNNER_SOURCE:
            return                                   # our own event: already logged
        if ev.get("t") is None:
            ev["t"] = self.clock()
        if self.events is not None:
            self.events.log(ev)

    def emit(self, name, trial_id="", block=None, t=None, **extra):
        ev = hs.runner_event(self.clock() if t is None else t, trial_id, name, **extra)
        self.events.log(ev, block=block)
        try:
            self.pub_ev.publish(self.String(iof.event_to_json(ev)))
        except Exception as e:  # noqa: BLE001 - logging must never stop a trial
            print("WARNING: could not publish event %s: %s" % (name, e))
        return ev

    def wait_controller(self):
        t_end = time.time() + self.args.controller_wait
        print("Waiting for the pass controller on /hri/trial_request ...")
        while time.time() < t_end and not self.rospy.is_shutdown():
            if self.pub_req.get_num_connections() > 0 and self.pub_abort.get_num_connections() > 0:
                time.sleep(0.5)                       # let the connections settle
                print("  pass controller connected.")
                return
            time.sleep(0.2)
        msg = "no subscriber on /hri/trial_request after %.0f s (is pass_controller.py running?)" \
            % self.args.controller_wait
        if self.sim:
            raise hs.SessionError(msg)
        print("WARNING: " + msg)
        if not ask_yes_no("Continue anyway? [y/N]: ", default=False):
            raise UserStop()

    def controller_params(self):
        """The pass controller's private ROS params (dict) or None when it has none."""
        name = "/" + str(self.args.controller_node).strip("/")
        try:
            p = self.rospy.get_param(name, None)
        except Exception as e:  # noqa: BLE001 - parameter server not reachable
            print("WARNING: could not read %s params: %s" % (name, e))
            return None
        return p if isinstance(p, dict) and p else None

    def request_overrides(self):
        if self.sim:
            return hs.merged_overrides(self.sim_overrides, self.set_overrides)
        return dict(self.set_overrides)

    def adopt_controller_settings(self):
        """Use what the pass controller really runs with (one source of truth): its config +
        launch ``set`` + our request overrides, and its audio player (mode, device)."""
        params = self.controller_params()
        node = "/" + str(self.args.controller_node).strip("/")
        if params is None:
            msg = ("no launch params found under %s: the controller's config, launch overrides "
                   "and audio device are unknown; assuming this runner's config" % node)
            print("WARNING: " + msg)
            if not self.sim and not ask_yes_no("Continue with this runner's config as the "
                                               "assumption? [y/N]: ", default=False):
                raise UserStop()
            self.warnings.append(msg)
        ctl = hs.resolve_controller_settings(params, self.request_overrides(), self.cfg)
        eff = ctl["config"]
        diff = hs.config_diff(self.cfg.to_dict(), eff.to_dict())
        if ctl["known"] and diff:
            print("The pass controller (%s) runs with settings that differ from this runner's "
                  "config; the session uses the controller's (what actually runs):" % node)
            for d in diff:
                print("  " + d)
        for n in ctl["notes"]:
            print("NOTE: " + n)
            self.warnings.append(n)
        if self.sim and hconfig.get(eff, "trigger.mode", "auto") == "manual":
            raise hs.SessionError("trigger.mode manual (from the controller's launch) needs an "
                                  "operator; not possible with --sim")
        old_manifest = os.path.abspath(manifest_path(self.cfg))
        new_manifest = os.path.abspath(manifest_path(eff))
        if old_manifest != new_manifest:
            raise hs.SessionError("the pass controller uses the manifest %s, this runner %s; start "
                                  "both with the same audio.manifest" % (new_manifest, old_manifest))
        ctl["diff_vs_runner"] = diff
        self.controller = ctl
        self.cfg = eff
        self.audio_mode = ctl["audio_mode"]
        self.audio_device = ctl["audio_device"]
        self.manual = (not self.sim) and hconfig.get(eff, "trigger.mode", "auto") == "manual"
        print("Controller settings (%s): trigger.mode %s, robot.v_robot %.2f m/s (limit %.2f), "
              "audio %s on %s"
              % ("from its launch params" if ctl["known"] else "ASSUMED",
                 hconfig.get(eff, "trigger.mode"), float(hconfig.get(eff, "robot.v_robot")),
                 float(hconfig.get(eff, "robot.v_robot_limit")), self.audio_mode,
                 self.audio_device))

    def check_audio_device(self):
        """Robot mode: refuse the controller's aplay device 'default' (not the USB speaker on the
        Orin; aplay exits 0 there and every chime / message would be logged as played)."""
        probs = hs.audio_device_problems(self.audio_mode, self.audio_device, not self.sim,
                                         self.args.allow_default_device)
        if probs:
            raise hs.SessionError("audio: " + "; ".join(probs))

    def check_sync_possible(self):
        """Robot mode: refuse to start when the sync chime cannot be played (unless --no-sync)."""
        if self.sim or self.args.no_sync:
            return
        probs = hs.sync_chime_problems(self.audio_mode, self.manifest.get("sync_chime_file"))
        if probs:
            raise hs.SessionError(
                "the block sync chime cannot be played, so the camera video could not be aligned "
                "with the log:\n  - " + "\n  - ".join(probs) + "\nFix the audio (launch "
                "audio_device:=..., the manifest) or run with --no-sync (no video sync anchor).")

    def controller_record(self):
        c = self.controller or {}
        return {"node": "/" + str(self.args.controller_node).strip("/"),
                "known": bool(c.get("known")), "params": c.get("params"),
                "config_path": c.get("config_path"), "launch_set": c.get("launch_set"),
                "audio_mode": self.audio_mode, "audio_device": self.audio_device,
                "config_diff_vs_runner": c.get("diff_vs_runner", [])}

    def reset_sim(self):
        if self.args.reset == "none":
            return
        name = "/gazebo/reset_simulation" if self.args.reset == "simulation" else \
            "/gazebo/reset_world"
        try:
            if self.reset_srv is None:
                from std_srvs.srv import Empty as EmptySrv
                self.rospy.wait_for_service(name, timeout=3.0)
                self.reset_srv = self.rospy.ServiceProxy(name, EmptySrv)
            self.reset_srv()
        except Exception as e:  # noqa: BLE001
            if not self.reset_warned:
                print("WARNING: %s not available (%s); trials start without a reset" % (name, e))
                self.reset_warned = True
        time.sleep(max(0.0, self.args.sim_settle))

    def abort(self, reason, trial_id):
        self.pub_abort.publish(self.String(reason))
        self.emit("abort_sent", trial_id, reason=reason)
        print("  >>> ABORT sent (%s)" % reason)

    # -- session.json ---------------------------------------------------------------------
    def open_session_json(self):
        path = self.paths["session_json"]
        f1 = None
        if self.args.f1:
            import yaml
            with open(self.args.f1, "r") as f:
                f1 = yaml.safe_load(f)
        argv = list(sys.argv)
        if self.args.resume and os.path.isfile(path):
            info = iof.read_json(path)
            diff = hs.config_diff(info.get("config"), self.cfg.to_dict())
            if diff and not self.args.allow_config_change:
                raise hs.SessionError(
                    "the resolved config differs from the one this session started with:\n  "
                    + "\n  ".join(diff) + "\nUse the same --set options, or "
                    "--allow-config-change (recorded in session.json).")
            sch = hs.sha256_file(self.schedule_path)
            if info.get("schedule_hash") and sch != info.get("schedule_hash"):
                raise hs.SessionError("schedule %s changed since the session started"
                                      % self.schedule_path)
            g = hs.git_info(REPO_ROOT)
            info.setdefault("resumes", []).append({
                "time": hs.now_iso(), "git_commit": g["commit"], "git_dirty": g["dirty"],
                "code_hash": hs.code_hash(REPO_ROOT), "config_diff": diff, "argv": argv,
                "n_responses": len(self.state.responses),
                "controller": self.controller_record(), "sync_chime": not self.args.no_sync,
                "allow_default_device": bool(self.args.allow_default_device)})
            if f1 is not None:
                info["f1"] = f1
            info["status"] = "running"
            info["end_time"] = None
        else:
            info = hs.build_session_info(
                self.state.participant, self.state.seed, "sim" if self.sim else "robot", self.cfg,
                REPO_ROOT, self.schedule_path, self.manifest, overrides=self.set_overrides,
                f1=f1, human=self.args.human if self.sim else None,
                max_repeats=self.state.max_repeats, argv=argv)
            info["config_warnings"] = list(self.warnings)
            info["controller"] = self.controller_record()
            info["trigger_mode"] = hconfig.get(self.cfg, "trigger.mode", None)
            info["allow_default_device"] = bool(self.args.allow_default_device)
            info["sync_chime"] = {"enabled": (not self.sim) and not self.args.no_sync,
                                  "file": self.manifest.get("sync_chime_file"),
                                  "audio_mode": self.audio_mode, "device": self.audio_device}
            if self.sim:
                info["sim_overrides"] = dict(self.sim_overrides)
        iof.write_json(path, info)
        return info

    def close_session_json(self, status):
        path = self.paths["session_json"]
        try:
            info = iof.read_json(path)
        except (OSError, ValueError):
            return
        info["end_time"] = hs.now_iso()
        info["status"] = status
        info["n_responses"] = len(self.state.responses)
        info["n_repeats"] = sum(1 for r in self.state.responses if r.get("repeat_of"))
        info["valid_per_stimulus"] = dict(
            (k, {"valid": v[0], "scheduled": v[1]}) for k, v in self.state.cell_summary().items())
        iof.write_json(path, info)

    # -- one walk -------------------------------------------------------------------------
    def trial_path(self, walk):
        return os.path.join(self.sdir, iof.trial_csv_name(walk["walk_index"], self.synthetic))

    def show_code(self, walk):
        secs = float(hconfig.get(self.cfg, "session.code_show_s"))
        sys.stdout.write(hs.CLEAR_SCREEN + "\n\n" + hs.big_text(walk["code"]) + "\n\n")
        sys.stdout.flush()
        self.emit("code_shown", walk["trial_id"], code=str(walk["code"]), show_s=secs)
        time.sleep(secs)
        sys.stdout.write(hs.CLEAR_SCREEN)
        sys.stdout.flush()

    def run_walk(self, walk):
        tid = walk["trial_id"]
        if os.path.exists(self.trial_path(walk)):
            raise hs.SessionError("%s already exists; refusing to overwrite it"
                                  % self.trial_path(walk))
        self.events.register(walk)
        print("\n" + "=" * 78)
        print(hs.walk_label(walk))
        if not self.sim:
            print("Check: robot at its start (x=%.2f m, y=%.2f m, facing +x), participant at the "
                  "start line, E3 on the e-stop, camera recording."
                  % (float(hconfig.get(self.cfg, "robot.start_x")),
                     float(hconfig.get(self.cfg, "robot.start_y"))))
            ans = input("Enter = show the code and start the walk, q = stop the session: "
                        ).strip().lower()
            if ans == "q":
                raise UserStop()
            self.show_code(walk)
        else:
            self.reset_sim()
        overrides = dict(self.set_overrides)
        if self.sim:
            overrides = hs.merged_overrides(
                self.sim_overrides, self.set_overrides,
                hs.sim_person_overrides(self.cfg, walk["seed"], walk["walk_index"],
                                        self.args.human))
        req = hs.trial_request(walk, self.sdir, overrides, self.synthetic)
        self.emit("request_sent", tid, request=req)
        self.pub_req.publish(self.String(json.dumps(req, sort_keys=True)))
        print("Trial %s running.%s" % (tid, "" if self.sim else "  Keys: a = abort%s"
                                       % hs.manual_key_hint(walk, self.manual)))
        outcome, valid_auto = self.wait_trial(walk)
        self.print_trial_summary(walk, outcome, valid_auto)
        if self.sim:
            answers = hs.na_answers(valid=valid_auto if isinstance(valid_auto, bool) else False,
                                    note="SYNTHETIC")
        else:
            answers = hs.collect_answers(walk, valid_auto)
        row = hs.response_row(walk, answers, outcome=outcome, valid_auto=valid_auto)
        errs = hs.check_response_row(row)
        if errs:
            raise hs.SessionError("bad response row for %s: %s" % (tid, errs))
        iof.append_csv_row(self.paths["responses_csv"], iof.RESPONSES_COLUMNS, row)
        self.state.record(row)
        self.emit("response", tid, valid=row["valid"], outcome=outcome,
                  code_correct=row["code_correct"], comfort=row["comfort"],
                  side_answer=row["side_answer"])
        if not os.path.isfile(self.trial_path(walk)):
            print("WARNING: the controller wrote no %s" % os.path.basename(self.trial_path(walk)))
        return row

    def wait_trial(self, walk):
        tid = walk["trial_id"]
        limit = float(hconfig.get(self.cfg, "trigger.trial_timeout_s")) + self.args.end_margin
        el = hs.ElapsedClock(self.clock)
        wall0 = time.time()
        n_trig = 0
        t_last_trig = 0.0
        timeout_sent_at = None
        echo_warned = False
        interrupts = 0
        with KeyReader() as kr:
            while True:
                try:
                    end = self.events.find(tid, "trial_end")
                    if end is not None:
                        return end.get("outcome"), end.get("valid_auto")
                    if self.rospy.is_shutdown():
                        raise UserStop()
                    for k in kr.poll(0.1):
                        if k in ("a", "A"):
                            self.abort("operator", tid)
                        elif self.manual and k in ("t", "T", " "):
                            if n_trig >= 2:
                                print("  (manual trigger: both presses already sent)")
                            elif time.time() - t_last_trig < 0.5:
                                pass                      # key bounce
                            else:
                                n_trig += 1
                                t_last_trig = time.time()
                                self.pub_trig.publish(self.Empty())
                                self.emit("manual_trigger_key", tid, n=n_trig)
                                print("  >>> MANUAL TRIGGER %d (%s)"
                                      % (n_trig, "robot start" if n_trig == 1 else "message"))
                    wall = time.time() - wall0
                    if not echo_warned and wall > 3.0 and self.events.find(
                            tid, "trial_request") is None:
                        print("  WARNING: no trial_request echo from the controller yet")
                        echo_warned = True
                    if timeout_sent_at is None and (el.update() > limit or wall > 5.0 * limit):
                        self.abort("timeout", tid)
                        timeout_sent_at = time.time()
                    if timeout_sent_at is not None and time.time() - timeout_sent_at > 5.0:
                        self.emit("trial_end_missing", tid, waited_s=time.time() - wall0)
                        print("  WARNING: no trial_end from the controller; outcome = timeout")
                        return "timeout", False
                except KeyboardInterrupt:
                    interrupts += 1
                    if interrupts == 1:
                        self.abort("operator", tid)
                        print("  (Ctrl+C again stops the session; resume later with --resume)")
                    else:
                        raise UserStop()

    def print_trial_summary(self, walk, outcome, valid_auto):
        tid = walk["trial_id"]
        parts = ["outcome=%s" % outcome, "valid_auto=%s" % valid_auto]
        trig = self.events.find(tid, "trigger")
        if trig is not None:
            parts.append("trigger gap=%s person_x=%s" % (trig.get("gap"), trig.get("person_x")))
        for ev in self.events.events(tid):
            if ev.get("event") in ("safety_stop", "abort"):
                parts.append("%s(%s)" % (ev["event"], ev.get("reason")))
        print("  " + "  ".join(str(p) for p in parts))

    # -- blocks ---------------------------------------------------------------------------
    def sync_chime(self, block):
        ans = input("Block %d: start the camera recording. Enter = play the SYNC CHIME (E1 claps "
                    "in front of the camera right after), s = skip: " % block).strip().lower()
        f = self.manifest.get("sync_chime_file")
        mode, dev = self.audio_mode, self.audio_device
        if ans == "s":
            print("WARNING: sync chime skipped: this block's video has no sync anchor")
            self.emit("sync_chime", "", block=block, file=f, played=False, skipped=True,
                      device=dev, mode=mode)
            return
        if f and mode == "remote":
            played, detail, t = self.remote_sync_chime(block)
            if t is None:
                t = self.clock()
            if not played:
                print("WARNING: sync chime NOT played on the laptop speaker (%s)" % detail)
            self.emit("sync_chime", "", block=block, t=t, file=f, played=played, device=dev,
                      mode=mode, detail=detail)
        elif f and mode == "aplay" and os.path.isfile(f):
            t = self.clock()
            played, detail = play_wav(dev, f)
            if not played:
                print("WARNING: sync chime NOT played (%s)" % detail)
            self.emit("sync_chime", "", block=block, t=t, file=f, played=played, device=dev,
                      mode=mode, detail=detail)
        else:
            print("WARNING: sync chime not played (audio mode %s, file %s); event logged only"
                  % (mode, f))
            self.emit("sync_chime", "", block=block, file=f, played=False, device=dev, mode=mode)

    def remote_sync_chime(self, block, timeout=5.0):
        """Remote audio: ask the pass controller to send the sync chime to the laptop player
        (/hri/audio_request) and wait for its answer on /hri/audio_status.
        Returns (played, detail, onset_t or None)."""
        rid = "sync_B%d_%d" % (block, int(time.time() * 1000))
        t_end = time.time() + 3.0
        while self.pub_audio.get_num_connections() == 0 and time.time() < t_end:
            time.sleep(0.05)
        self.audio_status.pop(rid, None)
        self.pub_audio.publish(self.String(data=json.dumps({"id": rid, "kind": "sync_chime"})))
        t_end = time.time() + timeout
        while rid not in self.audio_status and time.time() < t_end:
            time.sleep(0.05)
        d = self.audio_status.pop(rid, None)
        if d is None:
            return False, "no answer from the pass controller on /hri/audio_status", None
        # d["t"]: the controller's onset stamp (send time + audio.remote_latency_s), the same
        # convention as the trials' chime_onset (tracking/sync.py uses both as anchors)
        return bool(d.get("played")), d.get("detail"), d.get("t")

    def _on_audio_status(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(d, dict) and d.get("id") is not None:
            self.audio_status[d["id"]] = d

    def repeat_phase(self, block):
        while True:
            cands = self.state.repeat_candidates(block)
            if not cands:
                return
            print("\nInvalid robot walks in block %d: %s"
                  % (block, ", ".join("%s (%s)" % (c["trial_id"], c["stimulus_id"])
                                      for c in cands)))
            if not self.sim and not ask_yes_no("Repeat them now? [Y/n]: ", default=True):
                return
            for c in cands:
                self.run_walk(self.state.new_repeat(c))

    def run(self):
        self.start_ros()
        os.makedirs(self.sdir, exist_ok=True)
        status = "interrupted"
        opened = False
        try:
            self.wait_controller()
            self.adopt_controller_settings()    # may refuse: nothing written yet
            self.check_audio_device()
            self.check_sync_possible()
            # events before this point are dropped (no trial is running yet)
            self.events = hs.EventLog(self.paths["events_csv"], self.state.participant,
                                      append=True)
            info = self.open_session_json()     # may refuse (changed config): nothing touched
            opened = True
            self.emit("session_start", "", mode="sim" if self.sim else "robot",
                      resume=bool(self.args.resume), git_commit=info.get("git_commit"),
                      config_hash=hs.sha256_json(self.cfg.to_dict()))
            blocks = self.state.blocks_to_run()
            for i, b in enumerate(blocks):
                self.emit("block_start", "", block=b)
                print("\n" + "#" * 78 + "\nBLOCK %d" % b)
                if not self.sim and not self.args.no_sync:
                    self.sync_chime(b)
                for w in self.state.pending_scheduled(b):
                    if self.state.was_started(w):
                        row = hs.interrupted_row(w, self.events_rows, self.synthetic)
                        iof.append_csv_row(self.paths["responses_csv"], iof.RESPONSES_COLUMNS, row)
                        self.state.record(row)
                        print("%s was interrupted earlier: marked invalid, re-run as a repeat"
                              % w["trial_id"])
                        w = self.state.new_repeat(w)
                    self.run_walk(w)
                self.repeat_phase(b)
                self.emit("block_end", "", block=b)
                print(hs.format_cell_summary(self.state))
                if not self.sim and i < len(blocks) - 1:
                    ans = input("Block %d done. BREAK. Enter = start block %d, q = stop the "
                                "session: " % (b, blocks[i + 1])).strip().lower()
                    if ans == "q":
                        raise UserStop()
            status = "completed" if self.state.is_complete() else "stopped"
        except (UserStop, KeyboardInterrupt, EOFError):
            status = "interrupted"
            print("\nSession stopped. Continue later with: scripts/run_session.py %d%s --resume"
                  % (self.state.participant, " --sim" if self.sim else ""))
        finally:
            if opened:
                try:
                    self.emit("session_end", "", status=status)
                except Exception:  # noqa: BLE001
                    pass
                self.close_session_json(status)
                print(hs.format_cell_summary(self.state))
                print("Session folder: %s (status %s)" % (self.sdir, status))
            if self.events is not None:
                self.events.close()
            try:
                self.rospy.signal_shutdown("session %s" % status)
            except Exception:  # noqa: BLE001
                pass
        return 0 if status == "completed" else 1


# --------------------------------------------------------------------------- main

def play_wav(device, path, timeout=10.0):
    """Play ``path`` with ``aplay -q -D device`` and wait for it. Returns (played, detail);
    played is True only when aplay exited with 0 (a wrong device fails here, not silently)."""
    try:
        p = subprocess.Popen(["aplay", "-q", "-D", str(device), str(path)])
    except OSError as e:
        return False, "aplay could not start: %s" % e
    try:
        rc = p.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        return True, "aplay still running after %.0f s" % timeout
    if rc != 0:
        return False, "aplay exit code %d (device %s)" % (rc, device)
    return True, "ok"


def copy_schedule(schedule_path, sdir, participant, synthetic):
    """Keep a copy of the schedule in the session folder (never overwrite a different one)."""
    ext = ".json" if schedule_path.lower().endswith(".json") else ".csv"
    name = (iof.schedule_json_name if ext == ".json" else iof.schedule_csv_name)(
        participant, synthetic)
    target = os.path.join(sdir, name)
    if os.path.abspath(target) == os.path.abspath(schedule_path):
        return target
    if os.path.isfile(target):
        if hs.sha256_file(target) != hs.sha256_file(schedule_path):
            raise hs.SessionError("%s exists and differs from %s" % (target, schedule_path))
        return target
    shutil.copyfile(schedule_path, target)
    return target


def predict(cfg):
    """Kinematic prediction for both sides (person walks straight, does not react)."""
    try:
        from hearing_pass.kinematic_model import simulate_from_config
    except Exception as e:  # noqa: BLE001
        return ["(kinematic model not available: %s)" % e]
    out = []
    v_h = float(hconfig.get(cfg, "person_sim.v_h"))
    for side in conv.SIDES:
        try:
            s = simulate_from_config(cfg, v_h=v_h, side=side).summary
        except Exception as e:  # noqa: BLE001
            out.append("side %s: prediction failed: %s" % (side, e))
            continue
        out.append("side %s, v_h %.2f, v_robot %.2f: %s; person x at trigger %s, at pass "
                   "complete %s" % (side, v_h, float(hconfig.get(cfg, "robot.v_robot")),
                                    s["outcome"], _fmt(s.get("person_x_trigger")),
                                    _fmt(s.get("person_x_pass_complete"))))
    return out


def _fmt(v):
    return "-" if v is None else "%.2f m" % v


def main(argv=None):
    args = parse_args(argv)
    try:
        set_ov = hconfig.parse_set_args(args.set)
        sim_ov = dict(hs.SIM_DEFAULT_OVERRIDES) if args.sim else {}
        cfg = hconfig.load_config(args.config, overrides=hs.merged_overrides(sim_ov, set_ov))
        hs.check_speed_limit(cfg)               # same rule as the pass controller, also in sim
        warnings = hconfig.validate(cfg)
    except (hconfig.ConfigError, hs.SessionError) as e:
        print("CONFIG ERROR: %s" % e)
        return 2
    for w in warnings:
        print("WARNING (config): %s" % w)
    if args.sim and hconfig.get(cfg, "trigger.mode", "auto") == "manual":
        print("ERROR: trigger.mode manual needs an operator; not possible with --sim")
        return 2
    synthetic = bool(args.sim)
    data_dir = resolve_data_dir(args.data_dir, cfg)
    paths = iof.session_paths(data_dir, args.participant, synthetic)
    sdir = paths["dir"]
    try:
        has_data = any(os.path.isfile(paths[k]) for k in ("session_json", "responses_csv",
                                                          "events_csv")) \
            or bool(hs.trial_file_indices(sdir, synthetic))
        if has_data and not args.resume:
            raise hs.SessionError("%s already contains session data. Use --resume to continue "
                                  "it (nothing is ever overwritten)." % sdir)
        if args.resume and not has_data:
            raise hs.SessionError("--resume: no session data in %s" % sdir)
        schedule_path = hs.find_schedule(data_dir, args.participant, synthetic, args.schedule)
        schedule = hs.load_schedule(schedule_path, args.participant, cfg)
        responses = hs.read_responses(paths["responses_csv"])
        ev_rows = hs.read_logged_events(paths["events_csv"])
        tids, widx = hs.started_from_disk(sdir, ev_rows, synthetic)
        max_rep = args.max_repeats if args.max_repeats is not None else (0 if args.sim else 1)
        state = hs.SessionState(schedule, responses, tids, widx, max_repeats=max_rep)
    except hs.SessionError as e:
        print("ERROR: %s" % e)
        return 2

    manifest = hs.manifest_info(manifest_path(cfg))
    problems = []
    if manifest.get("stimulus_ids") is not None:
        missing = sorted(set(w["stimulus_id"] for w in schedule if w["type"] == "robot")
                         - set(manifest["stimulus_ids"]))
        if missing:
            problems.append("stimuli missing from the manifest: %s" % ", ".join(missing))
    if manifest.get("error"):
        problems.append("manifest: %s" % manifest["error"])

    print("%s session, participant %d -> %s" % ("SIM (SYNTHETIC)" if args.sim else "ROBOT",
                                                 args.participant, sdir))
    print("schedule: %s" % schedule_path)
    print("manifest: %s (hash %s)" % (manifest.get("path"), (manifest.get("hash") or "-")[:12]))
    print("runner config: trigger.mode %s, robot.v_robot %.2f m/s (limit %.2f), overrides: %s"
          "\n  (the pass controller's launch settings are read and used once it connects)"
          % (hconfig.get(cfg, "trigger.mode"), float(hconfig.get(cfg, "robot.v_robot")),
             float(hconfig.get(cfg, "robot.v_robot_limit")), set_ov or "none"))
    for p in problems:
        print("WARNING: %s" % p)
    if manifest.get("any_placeholder"):
        print("WARNING: PLACEHOLDER audio / timing in the manifest (%s). Not valid for the study."
              % ", ".join(manifest.get("placeholder_ids") or []))

    if args.dry_run:
        print("\nDRY RUN (no ROS, nothing written)")
        print("Kinematic prediction (person walks straight, does not react; not data):")
        for line in predict(cfg):
            print("  " + line)
        print(hs.format_plan(state, sim=args.sim, max_repeats=max_rep))
        return 0

    if not args.sim:
        if problems and not ask_yes_no("Continue despite the warnings above? [y/N]: ",
                                       default=False):
            return 2
        if manifest.get("any_placeholder") and not args.allow_placeholder and not ask_yes_no(
                "Run with PLACEHOLDER audio (rehearsal only, not study data)? [y/N]: ",
                default=False):
            return 2
    if state.is_complete() and not any(state.repeat_candidates(b) for b in state.blocks):
        print("Nothing to run: every scheduled walk has a response.")
        return 0
    os.makedirs(sdir, exist_ok=True)
    try:
        copy_schedule(schedule_path, sdir, args.participant, synthetic)
        runner = Runner(args, cfg, state, paths, synthetic, set_ov, sim_ov, manifest,
                        schedule_path, warnings)
        return runner.run()
    except hs.SessionError as e:
        print("ERROR: %s" % e)
        return 2


if __name__ == "__main__":
    sys.exit(main())
