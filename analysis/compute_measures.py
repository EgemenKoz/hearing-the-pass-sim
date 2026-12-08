#!/usr/bin/env python3
"""Compute the Hearing the Pass measures from one or more session folders (T7, no ROS).

Usage:
    python analysis/compute_measures.py data/P001 [data/P002 ...] [--out DIR]
    python analysis/compute_measures.py data            # every P###/SYNTHETIC_P### inside
    python analysis/compute_measures.py data/P001 --window 1.0 --person-source robot
    python analysis/compute_measures.py data --main-study   # + mixed model (statsmodels)

Inputs per session folder (docs/INTERFACES.md section 4; every name may carry SYNTHETIC_):
    session.json, trial_##.csv, events.csv, responses.csv, optional person_track_log.csv
    (camera track in log time, preferred when analysis.person_source = camera; otherwise or
    when it does not cover a walk, the person columns of trial_##.csv are used and the source
    is recorded per walk).

Outputs in --out (default ./analysis_output); prefixed SYNTHETIC_ when any input folder or
file name contains SYNTHETIC:
    measures_trials.csv                one row per walk (robot and catch)
    measures_participant_message.csv   per participant x message (+ catch rows)
    pilot_summary.md                   per-message means with seeded 95 % bootstrap CIs,
                                       Intent - Action, catch baseline, pilot success table
                                       (protocol section 11). No p-values in pilot mode.
    b1_intent_minus_action.png, b1_by_message.png
    mixed_model.txt                    only with --main-study and statsmodels installed

Options:
    --config PATH        experiment config for the analysis.* parameters and as a fallback for
                         physical parameters missing from session.json (default: repo config)
    --set KEY=VALUE      override any config key, e.g. --set analysis.b2_threshold_m=0.05
    --window S           B1 window (s) = analysis.b1_window_s
    --person-source camera|robot   = analysis.person_source
    --seed N             bootstrap seed (default 0)
    --max-gap-s S        longest track gap that is interpolated (default 0.3)
    --speed-window-s S   central-difference window for speeds (default 0.2)
    --min-confidence C   drop camera samples with confidence below C (default 0: keep all)
    --exclusion-policy measurement|valid_flag
                         measurement (default, pre-registered): a robot walk counts for B1
                         whenever the message was delivered (t0 exists) and the track covers
                         [t0, t0 + window], whatever the later pass outcome (safety stop,
                         incomplete pass, abort). Only measurement / technical problems exclude.
                         valid_flag: the old rule (valid / valid_auto must not be False); always
                         also reported as a sensitivity analysis.
    --include-invalid    also aggregate walks with a technical or manual invalid flag
    --include-placeholder  aggregate robot walks run with PLACEHOLDER stimuli in non-synthetic
                         sessions (default: excluded; synthetic sessions always include them)
    --baseline-speed P=V participant P's normal walking speed recorded by E2 (protocol section 6
                         step 3), e.g. --baseline-speed 1=1.05; repeatable. Used for B5 before
                         baseline / catch walks.
    --main-study         fit B1 ~ message + side + trial_order + (1|participant) (statsmodels)
    --no-plots           skip the figures

Exclusion rules (pre-registered, measurement policy; counts per message in pilot_summary.md):
    not a robot walk; bad message/side; PLACEHOLDER stimulus (non-synthetic sessions);
    technical invalid reason logged by the controller (audio error, no manifest entry);
    B1 not available (no t0, no track, tracking gap in [t0, t0 + window], stop before t0);
    E2 marked the walk invalid although the pass completed (E2 invalid flags on safety_stop /
    incomplete / abort / timeout walks follow protocol section 8 and are outcome-driven, so they
    are ignored and listed); a later attempt (repeat) of a scheduled trial whose earlier attempt
    is already analysed. Pass outcomes (safety stops, incomplete passes) are reported per message.
"""
from __future__ import annotations

import argparse
import datetime
import glob
import json
import math
import os
import re
import sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
for _p in (REPO, os.path.join(REPO, "src")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from analysis import measures as M  # noqa: E402
from hearing_pass import io_formats as iof  # noqa: E402
from hearing_pass.config import get as cfg_get  # noqa: E402
from hearing_pass.config import load_config, parse_set_args  # noqa: E402
from hearing_pass.conventions import MESSAGES, SIDES  # noqa: E402

NAN = float("nan")
SYN = "SYNTHETIC"

# Physical parameters read per trial (trial_start params -> session.json config -> --config).
PHYS_KEYS = ["robot.length", "robot.width", "robot.offset", "person.radius",
             "trigger.trigger_gap", "trigger.start_trigger_x", "corridor.start_x",
             "corridor.goal_x", "safety.max_person_age_s"]

# Pilot success criteria (docs/EXPERIMENT_PROTOCOL.md section 11 and section 5 dry run).
CRIT_SIDE_ACC = 0.90
CRIT_TRIGGER_S = 0.2
CRIT_TRIGGER_M = 0.15
CRIT_TRACK_LOSS = 0.10
CRIT_SESSION_MIN = 35.0
CRIT_CODE = (0.60, 0.95)
CRIT_NOTICED = 0.10
CRIT_KAPPA = 0.70

TRIAL_OUT_COLUMNS = [
    "session", "participant", "block", "trial", "walk_index", "trial_id", "type", "message",
    "side", "stimulus_id", "repeat_of", "outcome", "valid", "valid_auto", "included",
    "exclusion_reason", "person_source", "person_source_fallback",
    "t_trial_start", "t_trigger", "t_message_onset", "t0", "t_pass_complete", "t_trial_end",
    "scheduled_trial_id", "attempt", "included_measurement", "exclusion_reason_measurement",
    "included_valid_flag", "exclusion_reason_valid_flag",
    "stimulus_placeholder", "placeholder_reasons", "technical_invalid_reasons",
    "manual_invalid_ignored",
    "x_t0", "past_goal_at_b1_end", "stop_event", "stop_reason", "t_stop_rel_t0",
    "stop_in_window", "stop_in_b5_window", "stopped_after_window",
    "b1_window_s", "b1_m", "b1_na_reason",
    "b2_direction", "b2_t_s", "b2_wrong_side", "b2_na_reason",
    "b3_lane_entry", "b3_t_s", "b3_min_lane_dist_m", "b3_safety_stop", "b3_safety_reasons",
    "b3_na_reason",
    "b4_min_edge_m", "b4_t_s", "b4_contact", "b4_logged_min_edge_m", "b4_na_reason",
    "b5_drop_pct", "b5_min_speed_mps", "b5_stop", "b5_baseline_mps", "b5_baseline_source",
    "b5_na_reason",
    "b6_rt_s", "b6_moving_at_t0", "b6_na_reason",
    "trig_gap_logged_m", "trig_gap_err_log_m", "trig_time_err_log_s", "trig_gap_err_track_m",
    "trig_time_err_track_s", "chime_latency_s",
    "track_largest_gap_s", "track_loss", "lidar_track_loss",
    "walk_speed_mps", "baseline_walk_valid", "catch_x_match_m", "catch_dy_m",
    "code","code_correct", "comfort", "side_answer", "side_answer_correct",
]

PM_COLUMNS = [
    "participant", "message", "n_walks", "n_included",
    "b1_mean_m", "b1_sd_m", "b1_median_m", "b2_wrong_side_rate", "b2_away_rate",
    "b3_entry_rate", "b3_safety_stop_rate", "b4_min_edge_m", "b4_mean_edge_m",
    "b5_drop_mean_pct", "b5_stop_rate",
    "b6_rt_mean_s", "b6_rt_median_s", "side_answer_accuracy",
    "catch_sd_y_m", "catch_sd_dy_m", "catch_walk_speed_mps", "baseline_speed_mps",
    "baseline_source",
]

# Pass outcomes (INTERFACES section 3 trial_end) that depend on what the participant did after
# the message. They are results (reported per message), never exclusion reasons.
PASS_OUTCOMES = ("safety_stop", "incomplete", "abort", "timeout")
OK_OUTCOMES = ("completed", "catch_done")


# --------------------------------------------------------------------------- small helpers

def _nan(v) -> bool:
    try:
        return v is None or (isinstance(v, float) and math.isnan(v)) or \
            (not isinstance(v, (str, bool)) and math.isnan(float(v)))
    except (TypeError, ValueError):
        return False


def _bool(v):
    """'true'/'y'/'1' -> True, 'false'/'n'/'0' -> False, anything else (NA, '') -> None."""
    if isinstance(v, bool):
        return v
    if v is None:
        return None
    s = str(v).strip().lower()
    if s in ("true", "t", "y", "yes", "1"):
        return True
    if s in ("false", "f", "n", "no", "0"):
        return False
    return None


def _num(v):
    try:
        f = float(v)
        return f if math.isfinite(f) else NAN
    except (TypeError, ValueError):
        return NAN


def _str(v) -> str:
    return "" if v is None or _nan(v) else str(v)


def _find(d, name):
    for cand in (name, iof.SYNTHETIC_PREFIX + name):
        p = os.path.join(d, cand)
        if os.path.isfile(p):
            return p
    return None


def _lookup(src, key):
    """Value of dotted ``key`` in a flat dict ({'robot.width': ..}) or a nested dict."""
    if not isinstance(src, dict):
        return None
    if key in src:
        return src[key]
    v = cfg_get(src, key, None)
    return v


def _fmt(v, nd=3, pct=False):
    if v is None or _nan(v):
        return "NA"
    return ("%.1f %%" % (100.0 * v)) if pct else ("%.*f" % (nd, v))


def _fmt_ci(m, lo, hi, nd=3):
    if _nan(m):
        return "NA"
    if _nan(lo) or _nan(hi):
        return "%s [NA]" % _fmt(m, nd)
    return "%s [%s, %s]" % (_fmt(m, nd), _fmt(lo, nd), _fmt(hi, nd))


def _to_seconds(v):
    if v is None:
        return NAN
    if isinstance(v, (int, float)) and not isinstance(v, bool):
        return float(v)
    s = str(v).strip()
    try:
        return float(s)
    except ValueError:
        pass
    try:
        return datetime.datetime.fromisoformat(s.replace("Z", "+00:00")).timestamp()
    except ValueError:
        return NAN


def write_csv(df: pd.DataFrame, path: str) -> None:
    with open(path, "w", newline="") as f:
        df.to_csv(f, index=False, float_format="%.6f")


# --------------------------------------------------------------------------- loading

SESSION_FILE_RE = re.compile(r"^(?:SYNTHETIC_)?(?:events|responses|session)\.(?:csv|json)$|"
                             r"^(?:SYNTHETIC_)?trial_\d+\.csv$")
SESSION_DIR_RE = re.compile(r"^(?:SYNTHETIC_)?P\d+$")


def _is_session_dir(d) -> bool:
    return os.path.isdir(d) and any(SESSION_FILE_RE.match(n) for n in os.listdir(d))


def find_session_dirs(paths) -> list:
    out = []
    for p in paths:
        p = os.path.abspath(p)
        if _is_session_dir(p):
            out.append(p)
        elif os.path.isdir(p):
            subs = sorted(os.path.join(p, n) for n in os.listdir(p) if SESSION_DIR_RE.match(n))
            out.extend(s for s in subs if _is_session_dir(s))
        else:
            raise SystemExit("not a folder: %s" % p)
    seen, uniq = set(), []
    for d in out:
        if d not in seen:
            seen.add(d)
            uniq.append(d)
    if not uniq:
        raise SystemExit("no session folders found in %s" % ", ".join(paths))
    return uniq


class Session(object):
    """Everything read from one session folder."""

    def __init__(self, d, opts):
        self.dir = d
        self.name = os.path.basename(d)
        self.files = []
        sj = _find(d, "session.json")
        self.session_json = iof.read_json(sj) if sj else {}
        if sj:
            self.files.append(sj)
        self.session_cfg = self.session_json.get("config") if isinstance(
            self.session_json.get("config"), dict) else None
        self.participant = self._participant()

        ep = _find(d, "events.csv")
        self.events = iof.read_events(ep) if ep else []
        if ep:
            self.files.append(ep)
        rp = _find(d, "responses.csv")
        self.responses = iof.read_csv(rp) if rp else []
        if rp:
            self.files.append(rp)
        self.trial_files = {}
        for p in glob.glob(os.path.join(d, "*trial_*.csv")):
            m = re.match(r"^(?:SYNTHETIC_)?trial_(\d+)\.csv$", os.path.basename(p))
            if m:
                self.trial_files[int(m.group(1))] = p
                self.files.append(p)
        self.camera = None
        cp = _find(d, "person_track_log.csv")
        if cp:
            self.files.append(cp)
            cam = pd.read_csv(cp)
            for c in ("t_ros", "x", "y", "confidence"):
                if c not in cam.columns:
                    cam[c] = np.nan
                cam[c] = pd.to_numeric(cam[c], errors="coerce")
            conf = cam["confidence"].values
            keep = ~(np.isfinite(conf) & (conf < opts["min_confidence"]))
            cam = cam[keep]
            if len(cam):
                self.camera = M.Track(cam["t_ros"].values, cam["x"].values, cam["y"].values,
                                      "camera")
        self.synthetic = SYN in self.name.upper() or any(
            SYN in os.path.basename(f).upper() for f in self.files) or \
            self.session_json.get("synthetic") is True
        man = self.session_json.get("manifest")
        man = man if isinstance(man, dict) else {}
        self.manifest_any_placeholder = _bool(man.get("any_placeholder"))
        pids = man.get("placeholder_ids")
        self.manifest_placeholder_ids = [str(p) for p in pids] if isinstance(
            pids, (list, tuple)) else None

        # index events and responses by walk_index
        tid_to_walk = {}
        for r in self.responses:
            wi = _num(r.get("walk_index"))
            if not _nan(wi):
                tid_to_walk[r.get("trial_id")] = int(wi)
        self.events_by_walk = {}
        for ev in self.events:
            wi = ev.get("walk_index")
            wi = _num(wi)
            if _nan(wi):
                wi = tid_to_walk.get(ev.get("trial_id"), NAN)
            if _nan(wi):
                continue
            self.events_by_walk.setdefault(int(wi), []).append(ev)
        self.resp_by_walk = {}
        for r in self.responses:
            wi = _num(r.get("walk_index"))
            if not _nan(wi):
                self.resp_by_walk[int(wi)] = r  # last row wins
        self.walks = sorted(set(self.trial_files) | set(self.events_by_walk)
                            | set(self.resp_by_walk))

    def _participant(self):
        p = self.session_json.get("participant")
        if p is not None and not _nan(_num(p)):
            return int(_num(p))
        m = re.search(r"P(\d+)", self.name)
        return int(m.group(1)) if m else None

    def duration_min(self):
        """(minutes, source): session.json start/end time, else first..last event."""
        a = _to_seconds(self.session_json.get("start_time"))
        b = _to_seconds(self.session_json.get("end_time"))
        if not _nan(a) and not _nan(b) and b > a:
            return (b - a) / 60.0, "session.json"
        ts = [_num(e.get("t_ros")) for e in self.events]
        ts = [t for t in ts if not _nan(t)]
        if len(ts) >= 2:
            return (max(ts) - min(ts)) / 60.0, "events (first..last)"
        return NAN, "none"


# --------------------------------------------------------------------------- per walk

class Walk(object):
    """Events, tracks and meta data of one walk (before measures are computed)."""

    def __init__(self, sess: Session, wi: int, base_cfg, opts):
        self.sess = sess
        self.wi = wi
        evs = sorted(sess.events_by_walk.get(wi, []), key=lambda e: _num(e.get("t_ros")))
        self.events = evs
        resp = sess.resp_by_walk.get(wi, {})
        self.resp = resp

        def first(name):
            for e in evs:
                if e.get("event") == name:
                    return _num(e.get("t_ros")), (e.get("data") or {})
            return NAN, {}

        self.first = first
        t_start, d_start = first("trial_start")
        _, d_req = first("trial_request")
        self.params = d_start.get("params") if isinstance(d_start.get("params"), dict) else {}

        def meta(key):
            for src in (resp, d_start, d_req):
                v = src.get(key) if isinstance(src, dict) else None
                if v is not None and _str(v) != "" and _str(v).upper() != "NA":
                    return v
            return None

        self.trial_id = _str(meta("trial_id")) or _str(evs[0].get("trial_id") if evs else "")
        self.block = meta("block")
        self.trial = meta("trial")
        self.type = (_str(meta("type")) or "unknown").lower()
        self.message = _str(meta("message")).upper()
        self.side = _str(meta("side")).upper()
        self.stimulus_id = _str(meta("stimulus_id"))
        self.repeat_of = _str(resp.get("repeat_of")) if resp else ""
        if self.repeat_of.upper() in ("NA", "NONE", "NULL"):
            self.repeat_of = ""

        self.phys = {}
        self.phys_from_cli = []
        for k in PHYS_KEYS:
            v = _lookup(self.params, k)
            if v is None:
                v = _lookup(sess.session_cfg, k)
            if v is None:
                v = cfg_get(base_cfg, k)
                self.phys_from_cli.append(k)
            self.phys[k] = float(v)

        # trial log
        self.df = None
        if wi in sess.trial_files:
            df = pd.read_csv(sess.trial_files[wi])
            for c in iof.TRIAL_COLUMNS:
                if c not in df.columns:
                    df[c] = np.nan
                if c != "state":
                    df[c] = pd.to_numeric(df[c], errors="coerce")
            if df["t_ros"].isna().all() and not _nan(t_start):
                df["t_ros"] = df["t_trial"] + t_start
            df = df[np.isfinite(df["t_ros"].values)].sort_values("t_ros", kind="mergesort")
            self.df = df.reset_index(drop=True)

        t_end, d_end = first("trial_end")
        if _nan(t_start) and self.df is not None and len(self.df):
            t_start = float(self.df["t_ros"].iloc[0])
        if _nan(t_end) and self.df is not None and len(self.df):
            t_end = float(self.df["t_ros"].iloc[-1])
        self.t_start, self.t_end = t_start, t_end
        self.outcome = _str(d_end.get("outcome")) or _str(resp.get("outcome"))
        va = d_end.get("valid_auto") if "valid_auto" in d_end else resp.get("valid_auto")
        self.valid_auto = _bool(va)
        self.valid = _bool(resp.get("valid"))
        # Controller's invalid reasons: "outcome <x>" entries are the pass outcome (a result);
        # everything else (audio error, no manifest entry, placeholder on a real-audio run) is a
        # technical problem with the stimulus delivery.
        ir = d_end.get("invalid_reasons")
        self.placeholder_reasons = self._placeholder_reasons()
        if isinstance(ir, (list, tuple)):
            # placeholder / missing-entry reasons are handled by the placeholder rule
            self.technical_reasons = [str(x) for x in ir if not str(x).startswith(
                ("outcome ", "placeholder stimulus", "no stimulus manifest entry"))]
            if any(str(x).startswith(("placeholder stimulus", "no stimulus manifest entry"))
                   for x in ir) and not self.placeholder_reasons and self.type == "robot":
                self.placeholder_reasons = ["controller_invalid_reason"]
        elif self.valid_auto is False and self.outcome in OK_OUTCOMES:
            self.technical_reasons = ["valid_auto false (reason not logged)"]
        else:
            self.technical_reasons = []
        self.placeholder = bool(self.placeholder_reasons)
        self.scheduled_trial_id = self.repeat_of or self.trial_id or "walk%d" % wi

        # robot-related events (needed before the person track window)
        self.t_robot_start, _ = first("robot_start")
        self.t_trigger, self.d_trigger = first("trigger")
        self.t_chime, _ = first("chime_onset")
        self.t_msg, _ = first("message_onset")
        self.t0, _ = first("t0")
        self.t_pass, _ = first("pass_complete")

        # person tracks
        self.lidar = self._lidar_track(opts)
        cam = sess.camera
        cam_ok = (cam is not None and not _nan(t_start) and not _nan(t_end)
                  and len(cam.window(t_start, t_end)) >= 2)
        want = opts["person_source"]
        self.person_source_fallback = False
        if want == "camera" and cam_ok:
            # the camera keeps recording after an early trial_end (safety stop), so the
            # message-locked windows after t0 are covered whatever the pass outcome
            t_hi = t_end
            if not _nan(self.t0):
                t_hi = max(t_hi, self.t0 + max(opts["b1_window"], opts["b5_window"]))
            self.track, self.person_source = cam.window(t_start - 2.0, t_hi + 2.0), "camera"
        else:
            self.track, self.person_source = self.lidar, "robot"
            self.person_source_fallback = (want == "camera")
        if len(self.track) == 0:
            self.person_source = "none"

        stops =[e for e in evs if e.get("event") in ("safety_stop", "abort")]
        self.t_stop = _num(stops[0].get("t_ros")) if stops else NAN
        self.stop_event = stops[0].get("event") if stops else ""
        self.stop_reasons = sorted(set(_str((e.get("data") or {}).get("reason")) for e in stops))
        self.safety_reasons = sorted(set(_str((e.get("data") or {}).get("reason"))
                                         for e in evs if e.get("event") == "safety_stop"))

    def _placeholder_reasons(self):
        """Why this robot walk's stimulus timing (t0 = message_onset + word_end_s) is not
        measured: trial_start params first, else the session.json manifest info."""
        if self.type != "robot":
            return []
        p = self.params
        out = []
        if p.get("stimulus_placeholder") is True:
            out.append("stimulus_placeholder")
        stim = p.get("stimulus") if isinstance(p.get("stimulus"), dict) else {}
        wes = stim.get("word_end_status")
        if wes is not None and str(wes) != "measured":
            out.append("word_end_status=%s" % wes)
        if p.get("stimulus_fallback") is True:
            out.append("stimulus_fallback")
        if "stimulus_placeholder" not in p:          # older / partial logs: session level
            ids = self.sess.manifest_placeholder_ids
            if ids is not None:
                if self.stimulus_id and self.stimulus_id in ids:
                    out.append("manifest_placeholder_id")
            elif self.sess.manifest_any_placeholder:
                out.append("manifest_any_placeholder")
        return out

    def _lidar_track(self, opts):
        if self.df is None or not len(self.df):
            return M.Track([], [], [], "robot")
        df = self.df
        age = df["person_age"].values.astype(float)
        age_ok = ~(np.isfinite(age) & (age > self.phys["safety.max_person_age_s"] + 1e-9))
        t = df["t_ros"].values - np.where(np.isfinite(age), age, 0.0)
        x, y = df["person_x"].values, df["person_y"].values
        return M.Track(t[age_ok], x[age_ok], y[age_ok], "robot")


# --------------------------------------------------------------------------- measures

BASELINE_TYPES = ("baseline", "catch")


def baseline_walk_valid(w: Walk, A) -> bool:
    """A walk without the robot that may serve as a speed / noise baseline: not marked invalid
    (E2's flag, else valid_auto; --include-invalid ignores both), no safety stop / abort,
    outcome catch_done (or not logged), a track over the measurement section."""
    eff = w.valid if w.valid is not None else w.valid_auto
    if eff is False and not A["include_invalid"]:
        return False
    if w.stop_event:
        return False
    if w.outcome and w.outcome not in OK_OUTCOMES:
        return False
    return len(w.track) > 0


def participant_baselines(walks, A):
    """Per participant: the B5 baseline walking speed and the catch-walk noise baseline.

    Baseline speed, first available of (protocol section 6 step 3):
      ``manual``          --baseline-speed P=V (the speed E2 recorded);
      ``baseline_median`` median section speed of valid walks of type ``baseline`` (3 walks
                          without the robot, if the session runner logged them);
      ``catch_median``    median section speed of valid catch walks.
    Per walk the B5 code falls back to ``pre_message`` (own speed before the message).
    Only valid catch walks enter the catch SD / dy baseline. Also the median person x at t0 in
    robot walks (for the matched catch pseudo-B1)."""
    out = {}
    for w in walks:
        p = w.sess.participant
        o = out.setdefault(p, {"speeds": {"baseline": [], "catch": []}, "x_t0": [],
                               "catch_tracks": []})
        if w.type in BASELINE_TYPES:
            w.baseline_valid = baseline_walk_valid(w, A)
            if len(w.track):
                x0 = w.phys["trigger.start_trigger_x"]
                x1 = w.phys["corridor.goal_x"]
                w.walk_speed = M.section_speed(w.track, x0, x1, A["max_gap"])
            if w.baseline_valid:
                o["speeds"][w.type].append(getattr(w, "walk_speed", NAN))
                if w.type == "catch":
                    o["catch_tracks"].append(w.track)
        elif w.type == "robot" and not _nan(w.t0) and len(w.track):
            xt = w.track.x_at(w.t0, A["max_gap"])
            if not _nan(xt):
                o["x_t0"].append(xt)
    manual = A.get("baseline_speed") or {}
    for p, o in out.items():
        sp = {k: [s for s in v if not _nan(s)] for k, v in o["speeds"].items()}
        o["catch_speed"] = float(np.median(sp["catch"])) if sp["catch"] else NAN
        if p in manual:
            o["baseline"], o["baseline_source"] = float(manual[p]), "manual"
        elif sp["baseline"]:
            o["baseline"], o["baseline_source"] = float(np.median(sp["baseline"])), \
                "baseline_median"
        elif sp["catch"]:
            o["baseline"], o["baseline_source"] = o["catch_speed"], "catch_median"
        else:
            o["baseline"], o["baseline_source"] = NAN, ""
        o["x_match"] = float(np.median(o["x_t0"])) if o["x_t0"] else NAN
    return out


def robot_walk_measures(w: Walk, A, base) -> dict:
    r = {}
    g = A["max_gap"]
    tr = w.track
    win, b5w = A["b1_window"], A["b5_window"]
    side_ok = w.side in SIDES
    has_track = len(tr) > 0
    t0 = w.t0
    r["x_t0"] = tr.x_at(t0, g) if (has_track and not _nan(t0)) else NAN
    xe = tr.x_at(t0 + win, g) if (has_track and not _nan(t0)) else NAN
    r["past_goal_at_b1_end"] = None if _nan(xe) else bool(xe > w.phys["corridor.goal_x"])

    # Stops / aborts. Once the message has been delivered (t0 exists) the measures do not
    # depend on the later pass outcome: a stop inside the B1 / B5 window is flagged, not
    # gated (gating would drop exactly the walks in which the participant moved least).
    # Only a stop at or before t0 (direction word possibly not heard in full) gives NA.
    t_stop = w.t_stop
    r["stop_event"] = w.stop_event
    r["stop_reason"] = ";".join(w.stop_reasons)
    r["t_stop_rel_t0"] = (t_stop - t0) if not (_nan(t_stop) or _nan(t0)) else NAN
    has_stop = not _nan(t_stop)
    stop_before_t0 = has_stop and not _nan(t0) and t_stop <= t0
    r["stop_in_window"] = bool(has_stop and not _nan(t0) and t0 < t_stop <= t0 + win)
    r["stop_in_b5_window"] = bool(has_stop and not _nan(t0) and t0 < t_stop <= t0 + b5w)
    r["stopped_after_window"] = bool(has_stop and not _nan(t0) and t_stop > t0 + win)

    # common reason why message-locked measures are NA
    if not side_ok:
        pre = "bad_side"
    elif _nan(t0):
        pre = "no_t0" + ("_%s" % w.outcome if w.outcome else "")
    elif not has_track:
        pre = "no_track"
    elif stop_before_t0:
        pre = "%s_before_t0" % (w.stop_event or "stop")
    else:
        pre = ""

    # end of the response search window: the earliest of trial end, stop and pass complete,
    # but never before t0 + window (the B1 window is always searched in full)
    ends = [t for t in (w.t_end, t_stop, w.t_pass) if not _nan(t)]
    if _nan(t0):
        t_resp_end = NAN
    else:
        t_resp_end = max(min(ends), t0 + win) if ends else t0 + win

    def _na(reason, need=win):
        """Name a tracking gap that is really the end of the log (LiDAR rows stop at
        trial_end, e.g. shortly after a safety stop): outcome-dependent missingness."""
        if reason == "tracking_gap" and has_track and not _nan(t0) and \
                tr.t[-1] < t0 + need - 1e-9:
            return "track_ends_before_window" + ("_%s" % w.stop_event if w.stop_event else "")
        return reason

    r["b1_window_s"] = win
    if pre:
        r.update(b1_m=NAN, b1_na_reason=pre)
    else:
        b = M.b1(tr, t0, w.side, win, g)
        r.update(b1_m=b["value"], b1_na_reason=_na(b["reason"]))

    if pre:
        r.update(b2_direction="", b2_t_s=NAN, b2_wrong_side=None, b2_na_reason=pre)
    else:
        b = M.b2(tr, t0, t_resp_end, w.side, A["b2_threshold"], g)
        r.update(b2_direction=b["direction"], b2_t_s=b["t_rel"], b2_wrong_side=b["wrong_side"],
                 b2_na_reason=_na(b["reason"]))

    if pre:
        r.update(b6_rt_s=NAN, b6_moving_at_t0=None, b6_na_reason=pre)
    else:
        b = M.b6(tr, t0, t_resp_end, A["rt_threshold"], A["speed_window"], g)
        r.update(b6_rt_s=b["rt"], b6_moving_at_t0=b["moving_at_t0"],
                 b6_na_reason=_na(b["reason"]))

    # B3: lane entry from the message trigger to pass complete (or trial end) + safety stops
    t_from = next((t for t in (w.t_trigger, w.t_msg, t0) if not _nan(t)), NAN)
    t_to = w.t_pass if not _nan(w.t_pass) else w.t_end
    r["b3_safety_stop"] = bool(w.safety_reasons)
    r["b3_safety_reasons"] = ";".join(w.safety_reasons)
    if not side_ok or not has_track or _nan(t_from) or _nan(t_to):
        reason = ("bad_side" if not side_ok else "no_track" if not has_track
                  else "no_trigger" if _nan(t_from) else "no_end")
        r.update(b3_lane_entry=None, b3_t_s=NAN, b3_min_lane_dist_m=NAN, b3_na_reason=reason)
    else:
        b = M.b3(tr, t_from, t_to, w.side, w.phys["robot.offset"], A["lane_half_width"], g)
        r.update(b3_lane_entry=b["entered"],
                 b3_t_s=(b["t_entry"] - t0) if not (_nan(b["t_entry"]) or _nan(t0)) else NAN,
                 b3_min_lane_dist_m=b["min_lane_dist"], b3_na_reason=b["reason"])

    # B4 over the whole trial
    df = w.df
    if df is None or not len(df):
        r.update(b4_min_edge_m=NAN, b4_t_s=NAN, b4_contact=None, b4_logged_min_edge_m=NAN,
                 b4_na_reason="no_trial_log")
    elif not has_track:
        r.update(b4_min_edge_m=NAN, b4_t_s=NAN, b4_contact=None, b4_na_reason="no_track",
                 b4_logged_min_edge_m=_nanmin(df["edge_dist"].values))
    else:
        b = M.b4(df["t_ros"].values, df["robot_x"].values, df["robot_y"].values,
                 df["robot_yaw"].values, tr, w.phys["robot.length"], w.phys["robot.width"],
                 w.phys["person.radius"], g, w.t_start, w.t_end)
        r.update(b4_min_edge_m=b["min_edge"],
                 b4_t_s=(b["t_min"] - t0) if not (_nan(b["t_min"]) or _nan(t0)) else NAN,
                 b4_contact=None if _nan(b["min_edge"]) else bool(b["min_edge"] <= 1e-6),
                 b4_logged_min_edge_m=_nanmin(df["edge_dist"].values),
                 b4_na_reason=b["reason"])

    # B5
    p = base.get(w.sess.participant, {})
    baseline, bsrc = p.get("baseline", NAN), p.get("baseline_source", "")
    if _nan(baseline) and has_track:
        baseline = M.mean_speed_between(tr, w.t_robot_start, w.t_msg, g)
        bsrc = "pre_message"
    if _nan(baseline):
        bsrc = ""
    r["b5_baseline_mps"], r["b5_baseline_source"] = baseline, bsrc
    if pre:
        r.update(b5_drop_pct=NAN, b5_min_speed_mps=NAN, b5_stop=None, b5_na_reason=pre)
    else:
        b = M.b5(tr, t0, b5w, baseline, A["stop_speed"], A["stop_min_duration"],
                 A["speed_window"], g)
        r.update(b5_drop_pct=b["drop_pct"], b5_min_speed_mps=b["min_speed"], b5_stop=b["stop"],
                 b5_na_reason=_na(b["reason"], b5w))

    # trigger timing
    tg = w.phys["trigger.trigger_gap"]
    gl = _num(w.d_trigger.get("gap")) if w.d_trigger else NAN
    r["trig_gap_logged_m"] = gl
    t_from_trig = w.t_robot_start if not _nan(w.t_robot_start) else w.t_start
    if df is not None and len(df):
        tl = M.trigger_timing(w.t_trigger, df["t_ros"].values, df["gap_along"].values, tg,
                              t_from_trig, g)
        r["trig_time_err_log_s"] = tl["time_err"]
        r["trig_gap_err_log_m"] = (gl - tg) if not _nan(gl) else tl["gap_err"]
        if has_track and w.person_source == "camera":
            gap = tr.x_at(df["t_ros"].values, g) - df["robot_x"].values
            tt = M.trigger_timing(w.t_trigger, df["t_ros"].values, gap, tg, t_from_trig, g)
            r["trig_time_err_track_s"], r["trig_gap_err_track_m"] = tt["time_err"], tt["gap_err"]
        else:
            r["trig_time_err_track_s"], r["trig_gap_err_track_m"] = NAN, NAN
    else:
        r.update(trig_time_err_log_s=NAN, trig_gap_err_log_m=(gl - tg) if not _nan(gl) else NAN,
                 trig_time_err_track_s=NAN, trig_gap_err_track_m=NAN)
    r["chime_latency_s"] = (w.t_chime - w.t_trigger) if not (
        _nan(w.t_chime) or _nan(w.t_trigger)) else NAN

    # tracking loss in the window the measures need
    a = w.t_robot_start if not _nan(w.t_robot_start) else w.t_start
    b_ = min(w.t_end, t0 + max(win, b5w)) if not _nan(t0) else w.t_end
    r.update(_track_loss(w, a, b_, g))
    return r


def _nanmin(v):
    v = np.asarray(v, dtype=float)
    v = v[np.isfinite(v)]
    return float(v.min()) if len(v) else NAN


def _track_loss(w: Walk, a, b, g) -> dict:
    lost_reason = any(rr in ("person_lost", "person_stale") for rr in w.safety_reasons)
    out = {}
    if _nan(a) or _nan(b):
        out["track_largest_gap_s"] = NAN
        out["track_loss"] = True if lost_reason else None
        out["lidar_track_loss"] = True if lost_reason else None
        return out
    gap = w.track.largest_gap(a, b) if len(w.track) else float("inf")
    out["track_largest_gap_s"] = gap if math.isfinite(gap) else NAN
    out["track_loss"] = bool(gap > g or lost_reason)
    lg = w.lidar.largest_gap(a, b) if len(w.lidar) else float("inf")
    out["lidar_track_loss"] = bool(lg > g or lost_reason) if w.df is not None else None
    return out


def catch_walk_measures(w: Walk, A, base) -> dict:
    r = {}
    g = A["max_gap"]
    p = base.get(w.sess.participant, {})
    r["walk_speed_mps"] = getattr(w, "walk_speed", NAN)
    r["catch_x_match_m"] = p.get("x_match", NAN)
    if len(w.track):
        c = M.catch_dy(w.track, r["catch_x_match_m"], A["b1_window"], g)
        r["catch_dy_m"] = c["dy"]
    else:
        r["catch_dy_m"] = NAN
    # tracking loss over the measurement section (start_trigger_x .. goal_x), else the trial
    a, b = w.t_start, w.t_end
    if len(w.track):
        ta = M.crossing_time(w.track.t, w.track.x, w.phys["trigger.start_trigger_x"], max_gap=g)
        tb = M.crossing_time(w.track.t, w.track.x, w.phys["corridor.goal_x"], max_gap=g)
        if not _nan(ta) and not _nan(tb) and tb > ta:
            a, b = ta, tb
    r.update(_track_loss(w, a, b, g))
    r["stop_event"] = w.stop_event
    r["stop_reason"] = ";".join(w.stop_reasons)
    r["baseline_walk_valid"] = getattr(w, "baseline_valid", None)
    return r


def walk_row(w: Walk, A, base) -> dict:
    row = {k: None for k in TRIAL_OUT_COLUMNS}
    resp = w.resp
    row.update(
        session=w.sess.name, participant=w.sess.participant, block=_num(w.block),
        trial=_num(w.trial), walk_index=w.wi, trial_id=w.trial_id, type=w.type,
        message=w.message, side=w.side, stimulus_id=w.stimulus_id, repeat_of=w.repeat_of,
        outcome=w.outcome, valid=w.valid, valid_auto=w.valid_auto,
        person_source=w.person_source, person_source_fallback=w.person_source_fallback,
        t_trial_start=w.t_start, t_trigger=w.t_trigger, t_message_onset=w.t_msg, t0=w.t0,
        t_pass_complete=w.t_pass, t_trial_end=w.t_end,
        code=_str(resp.get("code")), code_correct=_bool(resp.get("code_correct")),
        comfort=_num(resp.get("comfort")),
    )
    sa = _str(resp.get("side_answer")).upper()
    row["side_answer"] = sa if sa in ("L", "R", "N") else ""
    if w.type == "robot":
        row.update(robot_walk_measures(w, A, base))
        row["side_answer_correct"] = (sa == w.side) if sa in ("L", "R", "N") else None
    elif w.type == "catch":
        row.update(catch_walk_measures(w, A, base))
    elif w.type == "baseline":
        row["walk_speed_mps"] = getattr(w, "walk_speed", NAN)
        row["baseline_walk_valid"] = getattr(w, "baseline_valid", None)
        row["stop_event"] = w.stop_event
    row.update(scheduled_trial_id=w.scheduled_trial_id,
               stimulus_placeholder=w.placeholder if w.type == "robot" else None,
               placeholder_reasons=";".join(w.placeholder_reasons),
               technical_invalid_reasons=";".join(w.technical_reasons))
    manual_outcome_driven = (w.valid is False and w.outcome in PASS_OUTCOMES)
    row["manual_invalid_ignored"] = bool(w.type == "robot" and manual_outcome_driven
                                         and A["exclusion_policy"] == "measurement"
                                         and not _nan(row.get("b1_m")))
    row["_elig_measurement"] = eligibility(w, row, A, "measurement")
    row["_elig_valid_flag"] = eligibility(w, row, A, "valid_flag")
    return row


def eligibility(w: Walk, row, A, policy) -> str:
    """Exclusion reason of one walk before the one-attempt-per-scheduled-trial rule; '' =
    eligible. ``measurement`` (pre-registered): only measurement / technical problems exclude;
    the pass outcome after the message never does. ``valid_flag``: the old rule (E2's valid,
    else valid_auto, must not be False); kept as a sensitivity analysis."""
    if w.type != "robot":
        return "not_robot"
    if w.message not in MESSAGES or w.side not in SIDES:
        return "bad_message_or_side"
    if w.placeholder and not (w.sess.synthetic or A["include_placeholder"]):
        return "placeholder_stimulus"
    if policy == "valid_flag":
        if _nan(row.get("b1_m")):
            return "b1_na"
        eff = w.valid if w.valid is not None else w.valid_auto
        if eff is False and not A["include_invalid"]:
            return "invalid"
        return ""
    if w.technical_reasons and not A["include_invalid"]:
        return "technical_invalid"
    if _nan(row.get("b1_m")):
        return "b1_na"
    if w.valid is False and w.outcome not in PASS_OUTCOMES and not A["include_invalid"]:
        return "invalid_manual"
    return ""


def select_attempts(rows, policy, col_inc, col_reason) -> None:
    """One analysed attempt per scheduled trial (root trial_id; repeats carry repeat_of): the
    first eligible attempt (under ``policy``) in walk order. Later eligible attempts get
    ``later_attempt``. Sets ``attempt``, ``col_inc`` and ``col_reason``."""
    key_in = "_elig_%s" % policy
    groups = {}
    for r in rows:
        groups.setdefault((r["session"], r["scheduled_trial_id"]), []).append(r)
    for _, grp in sorted(groups.items(), key=lambda kv: (str(kv[0][0]), str(kv[0][1]))):
        grp.sort(key=lambda r: r["walk_index"])
        taken = False
        for k, r in enumerate(grp):
            r["attempt"] = k + 1
            reason = r[key_in]
            if reason == "" and taken:
                reason = "later_attempt"
            if reason == "":
                taken = True
            r[col_inc] = reason == ""
            r[col_reason] = reason


# --------------------------------------------------------------------------- aggregation

def _mean(v):
    v = [x for x in v if not _nan(x)]
    return float(np.mean(v)) if v else NAN


def _rate(v):
    v = [bool(x) for x in v if x is not None and not _nan(x)]
    return float(np.mean(v)) if v else NAN


def participant_message_table(trials: pd.DataFrame, base, A) -> pd.DataFrame:
    rows = []
    for p in sorted(trials["participant"].dropna().unique()):
        tp = trials[trials["participant"] == p]
        for msg in MESSAGES:
            tm = tp[(tp["type"] == "robot") & (tp["message"] == msg)]
            ti = tm[tm["included"] == True]  # noqa: E712
            b1 = ti["b1_m"].astype(float).values
            rows.append({
                "participant": p, "message": msg, "n_walks": len(tm), "n_included": len(ti),
                "b1_mean_m": _mean(b1),
                "b1_sd_m": float(np.std(b1, ddof=1)) if len(b1) >= 2 else NAN,
                "b1_median_m": float(np.median(b1)) if len(b1) else NAN,
                "b2_wrong_side_rate": _rate(ti["b2_wrong_side"]),
                "b2_away_rate": _rate([d == "away" for d in ti["b2_direction"]
                                       if d in ("away", "toward", "none")]),
                "b3_entry_rate": _rate(ti["b3_lane_entry"]),
                "b3_safety_stop_rate": _rate(ti["b3_safety_stop"]),
                "b4_min_edge_m": _nanmin(ti["b4_min_edge_m"].astype(float).values),
                "b4_mean_edge_m": _mean(ti["b4_min_edge_m"]),
                "b5_drop_mean_pct": _mean(ti["b5_drop_pct"]),
                "b5_stop_rate": _rate(ti["b5_stop"]),
                "b6_rt_mean_s": _mean(ti["b6_rt_s"]),
                "b6_rt_median_s": float(np.nanmedian(ti["b6_rt_s"].astype(float)))
                if ti["b6_rt_s"].astype(float).notna().any() else NAN,
                "side_answer_accuracy": _rate(tm["side_answer_correct"]),
            })
        tc = tp[tp["type"] == "catch"]
        tcv = tc[tc["baseline_walk_valid"] == True]  # noqa: E712
        o = base.get(p, {})
        x_grid = np.arange(A["catch_x0"], A["catch_x1"] + 1e-9, A["catch_grid_step"])
        _, sd_mean, _ = M.catch_sd_profile(o.get("catch_tracks", []), x_grid, A["max_gap"])
        dys = tcv["catch_dy_m"].astype(float).dropna().values
        rows.append({
            "participant": p, "message": "catch", "n_walks": len(tc),
            "n_included": int(tcv["catch_dy_m"].astype(float).notna().sum()),
            "catch_sd_y_m": sd_mean,
            "catch_sd_dy_m": float(np.std(dys, ddof=1)) if len(dys) >= 2 else NAN,
            "catch_walk_speed_mps": o.get("catch_speed", NAN),
            "baseline_speed_mps": o.get("baseline", NAN),
            "baseline_source": o.get("baseline_source", ""),
        })
    return pd.DataFrame(rows, columns=PM_COLUMNS)


def message_summary(trials, pm, A, seed):
    """Per message: mean [CI] of participant means (bootstrap over participants when there are
    >= 2, else over trials)."""
    inc = trials[(trials["type"] == "robot") & (trials["included"] == True)]  # noqa: E712
    parts = sorted(inc["participant"].dropna().unique())
    by_participant = len(parts) >= 2
    out = {}
    spec = [("b1_m", "b1_mean_m", None), ("b4_min_edge_m", "b4_mean_edge_m", None),
            ("b5_drop_pct", "b5_drop_mean_pct", None), ("b6_rt_s", "b6_rt_mean_s", None),
            ("b2_wrong_side", "b2_wrong_side_rate", "rate"),
            ("b3_lane_entry", "b3_entry_rate", "rate"), ("b5_stop", "b5_stop_rate", "rate"),
            ("b3_safety_stop", "b3_safety_stop_rate", "rate")]
    for msg in MESSAGES:
        tm = inc[inc["message"] == msg]
        pmm = pm[pm["message"] == msg]
        res = {"n_trials": len(tm), "n_participants": int(tm["participant"].nunique())}
        for i, (col, pcol, kind) in enumerate(spec):
            if by_participant:
                vals = pmm[pcol].astype(float).values
            elif kind == "rate":
                vals = [float(bool(x)) for x in tm[col] if x is not None and not _nan(x)]
            else:
                vals = tm[col].astype(float).values
            res[col] = M.bootstrap_mean_ci(vals, A["bootstrap_n"], A["ci"], seed + i)
        out[msg] = res
    return out, by_participant


def intent_minus_action(trials, pm, A, seed):
    """Per-person I - A (B1) and the group mean with a bootstrap CI."""
    per = []
    for p in sorted(pm["participant"].dropna().unique()):
        i = pm[(pm["participant"] == p) & (pm["message"] == "I")]["b1_mean_m"]
        a = pm[(pm["participant"] == p) & (pm["message"] == "A")]["b1_mean_m"]
        d = (float(i.iloc[0]) - float(a.iloc[0])) if len(i) and len(a) else NAN
        per.append((p, d))
    vals = [d for _, d in per if not _nan(d)]
    if len(vals) >= 2:
        m, lo, hi, n = M.bootstrap_mean_ci(vals, A["bootstrap_n"], A["ci"], seed)
        unit = "participants"
    else:
        inc = trials[(trials["type"] == "robot") & (trials["included"] == True)]  # noqa: E712
        ia = inc[inc["message"] == "I"]["b1_m"].astype(float).values
        aa = inc[inc["message"] == "A"]["b1_m"].astype(float).values
        m, lo, hi, _, _ = M.bootstrap_diff_ci(ia, aa, A["bootstrap_n"], A["ci"], seed)
        n, unit = len(vals), "trials"
    return per, (m, lo, hi, n), unit


def pilot_table(trials: pd.DataFrame, sessions) -> list:
    """Rows (criterion, value, target, met) for protocol section 11 + dry-run timing."""
    rob = trials[trials["type"] == "robot"]
    rows = []

    sa = [x for x in rob["side_answer_correct"] if x is not None and not _nan(x)]
    acc = float(np.mean(sa)) if sa else NAN
    rows.append(("Side answer accuracy (robot walks, 'not sure' = wrong)",
                 "%s (n=%d)" % (_fmt(acc, pct=True), len(sa)), ">= 90 %",
                 _met(not _nan(acc), acc >= CRIT_SIDE_ACC)))
    rows.append(("Robot noticed before the chime", "not computed (video coding)", "<= 10 %",
                 "manual"))

    # Trigger accuracy needs an independent person position (the camera track). The robot log
    # (gap_along, logged gap) is the very signal the controller triggered on, so its error is
    # bounded by one control period by construction: shown as a consistency check only, and
    # the criterion is then NA, never "yes".
    trig = rob[pd.notna(rob["t_trigger"].astype(float))]
    for col_cam, col_log, crit, unit, label, target in (
            ("trig_time_err_track_s", "trig_time_err_log_s", CRIT_TRIGGER_S, "s",
             "Trigger timing error vs time", "all within +-0.2 s (camera track)"),
            ("trig_gap_err_track_m", "trig_gap_err_log_m", CRIT_TRIGGER_M, "m",
             "Trigger gap error vs trigger_gap", "all within +-0.15 m (camera track)")):
        e = trig[col_cam].astype(float).dropna()
        el = trig[col_log].astype(float).dropna()
        cons = "robot-log consistency check (not independent): max abs %s %s (n=%d)" % (
            _fmt(np.max(np.abs(el.values)) if len(el) else NAN), unit, len(el))
        if len(e):
            w_ = float(np.mean(np.abs(e.values) <= crit))
            val = "%s within +-%g %s; max abs error %s %s (n=%d of %d triggered)" % (
                _fmt(w_, pct=True), crit, unit, _fmt(np.max(np.abs(e.values))), unit, len(e),
                len(trig))
            met = _met(True, w_ == 1.0)
            if len(e) < len(trig):
                met += " (camera n=%d of %d)" % (len(e), len(trig))
            rows.append(("%s (camera track)" % label, val + "; " + cons, target, met))
        else:
            rows.append(("%s (no camera track)" % label,
                         "not measured independently; " + cons, target,
                         "NA (needs camera track)"))
    n_rob = len(rob)
    n_trig = len(trig)
    rows.append(("Robot walks that reached the trigger", "%d / %d" % (n_trig, n_rob), "info",
                 ""))

    tl = [x for x in trials[trials["type"].isin(["robot", "catch"])]["track_loss"]
          if x is not None and not _nan(x)]
    loss = float(np.mean(tl)) if tl else NAN
    rows.append(("Tracking loss (walks with a gap > max_gap in the measured window)",
                 "%s (n=%d)" % (_fmt(loss, pct=True), len(tl)), "<= 10 %",
                 _met(not _nan(loss), loss <= CRIT_TRACK_LOSS)))
    contacts = int(sum(1 for x in rob["b4_contact"] if x is True))
    n_b4 = int(rob["b4_min_edge_m"].astype(float).notna().sum())
    n_ss = int(sum(1 for x in rob["b3_safety_stop"] if x is True))
    rows.append(("Contacts (B4 edge distance = 0)", "%d (B4 available n=%d; safety stops %d)" % (
        contacts, n_b4, n_ss), "0", _met(n_b4 > 0, contacts == 0)))
    rows.append(("Inter-coder kappa", "not computed (video coding)", ">= 0.70", "manual"))

    durs = [(s.name,) + s.duration_min() for s in sessions]
    dvals = [d for _, d, _ in durs if not _nan(d)]
    srcs = sorted(set(sr for _, d, sr in durs if not _nan(d)))
    rows.append(("Session duration (%s)" % (", ".join(srcs) or "none"),
                 "max %s min (n=%d)" % (_fmt(max(dvals) if dvals else NAN, 1), len(dvals)),
                 "<= 35 min", _met(bool(dvals), bool(dvals) and max(dvals) <= CRIT_SESSION_MIN)))
    cc = [x for x in trials["code_correct"] if x is not None and not _nan(x)]
    rec = float(np.mean(cc)) if cc else NAN
    rows.append(("Code recall (all walks)", "%s (n=%d)" % (_fmt(rec, pct=True), len(cc)),
                 "60-95 %", _met(not _nan(rec), CRIT_CODE[0] <= rec <= CRIT_CODE[1])))
    return rows


def _met(available, ok):
    if not available:
        return "NA"
    return "yes" if ok else "NO"


# --------------------------------------------------------------------------- figures

COL_SERIES = "#257de0"
COL_TEXT = "#191919"
COL_MUTED = "#666666"


def _style_axes(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(COL_MUTED)
    ax.tick_params(colors=COL_MUTED)
    ax.yaxis.grid(True, color="#e6e6e6", linewidth=0.8)
    ax.set_axisbelow(True)


def plot_intent_minus_action(per, group, unit, path, title_prefix, window):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6.0, 4.0), dpi=150)
    labels = ["P%03d" % int(p) for p, _ in per]
    vals = [d for _, d in per]
    xs = np.arange(len(per))
    ax.axhline(0.0, color=COL_MUTED, linewidth=1.0)
    ax.plot(xs, vals, "o", color=COL_SERIES, markersize=8, label="participant I - A")
    m, lo, hi, _ = group
    if not _nan(m):
        xg = len(per) + 0.6
        if not (_nan(lo) or _nan(hi)):
            ax.errorbar([xg], [m], yerr=[[m - lo], [hi - m]], fmt="s", color=COL_TEXT,
                        markersize=8, capsize=4, linewidth=2, label="mean, 95%% CI (%s)" % unit)
        else:
            ax.plot([xg], [m], "s", color=COL_TEXT, markersize=8, label="mean")
        labels = labels + ["mean"]
        xs = np.concatenate((xs, [xg]))
    ax.set_xticks(xs)
    ax.set_xticklabels(labels, color=COL_TEXT)
    ax.set_ylabel("B1 Intent - Action (m), %.1f s window" % window, color=COL_TEXT)
    ax.set_title(title_prefix + "B1 difference Intent - Action per participant", color=COL_TEXT)
    _style_axes(ax)
    ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_b1_by_message(trials, summ, path, title_prefix, window, seed):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    inc = trials[(trials["type"] == "robot") & (trials["included"] == True)]  # noqa: E712
    fig, ax = plt.subplots(figsize=(6.0, 4.0), dpi=150)
    rs = np.random.RandomState(seed)
    ax.axhline(0.0, color=COL_MUTED, linewidth=1.0)
    for i, msg in enumerate(MESSAGES):
        v = inc[inc["message"] == msg]["b1_m"].astype(float).values
        ax.plot(i + rs.uniform(-0.12, 0.12, len(v)), v, "o", color=COL_SERIES, alpha=0.45,
                markersize=5, markeredgewidth=0)
        m, lo, hi, _ = summ[msg]["b1_m"]
        if not _nan(m):
            if not (_nan(lo) or _nan(hi)):
                ax.errorbar([i + 0.3], [m], yerr=[[m - lo], [hi - m]], fmt="s", color=COL_TEXT,
                            markersize=7, capsize=4, linewidth=2)
            else:
                ax.plot([i + 0.3], [m], "s", color=COL_TEXT, markersize=7)
    ax.set_xticks(range(len(MESSAGES)))
    ax.set_xticklabels(["P (presence)", "I (intent)", "A (action)"], color=COL_TEXT)
    ax.set_ylabel("B1 (m), + = away from robot, %.1f s" % window, color=COL_TEXT)
    ax.set_title(title_prefix + "B1 by message (dots: trials; squares: mean, 95 % CI)",
                 color=COL_TEXT, fontsize=10)
    _style_axes(ax)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


# --------------------------------------------------------------------------- main study

def mixed_model(trials: pd.DataFrame, path: str):
    """B1 ~ message + side + trial_order + (1|participant). Returns (ok, text)."""
    try:
        import statsmodels.formula.api as smf
    except ImportError:
        return False, ("Mixed model skipped: statsmodels is not installed "
                       "(pip install statsmodels).")
    d = trials[(trials["type"] == "robot") & (trials["included"] == True)].copy()  # noqa: E712
    d = d[["b1_m", "message", "side", "walk_index", "participant"]].dropna()
    d["b1_m"] = d["b1_m"].astype(float)
    d["trial_order"] = d["walk_index"].astype(float)
    d["participant"] = d["participant"].astype(int).astype(str)
    if d["participant"].nunique() < 2:
        return False, "Mixed model skipped: needs at least 2 participants."
    model = smf.mixedlm("b1_m ~ C(message, Treatment('A')) + C(side) + trial_order", d,
                        groups=d["participant"])
    fit = model.fit(reml=True)
    text = str(fit.summary())
    with open(path, "w", newline="\n") as f:
        f.write(text + "\n")
    return True, text


# --------------------------------------------------------------------------- main

def parse_baseline_speeds(items) -> dict:
    """['1=1.05', 'P002=0.98'] -> {1: 1.05, 2: 0.98}."""
    out = {}
    for it in items or []:
        if "=" not in it:
            raise SystemExit("--baseline-speed expects P=V, got %r" % it)
        k, v = it.split("=", 1)
        m = re.search(r"(\d+)", k)
        sp = _num(v)
        if not m or _nan(sp) or sp <= 0:
            raise SystemExit("--baseline-speed expects P=V with V > 0, got %r" % it)
        out[int(m.group(1))] = sp
    return out


def placeholder_info(walks, sessions, trials) -> dict:
    """Which robot walks / sessions used PLACEHOLDER stimuli (audio or word_end_s timing)."""
    rob = [w for w in walks if w.type == "robot"]
    ph_walks = [w for w in rob if w.placeholder]
    ph_sess = [s.name for s in sessions if s.manifest_any_placeholder]
    inc = trials[(trials["type"] == "robot") & (trials["included"] == True)  # noqa: E712
                 & (trials["stimulus_placeholder"] == True)]  # noqa: E712
    return {"any": bool(ph_walks or ph_sess), "n_walks": len(ph_walks), "n_robot": len(rob),
            "sessions": ph_sess, "n_included": len(inc),
            "reasons": sorted(set(r for w in ph_walks for r in w.placeholder_reasons))}


def outcome_table(trials) -> list:
    """Per message over all robot walks: attempts, message delivered (t0), pass outcomes and
    the exclusion counts (pre-registered rules), as markdown rows."""
    rob = trials[trials["type"] == "robot"]
    outcomes = ["completed", "safety_stop", "incomplete", "abort", "timeout", "no_trigger"]
    reasons = sorted(set(r for r in rob["exclusion_reason"] if r))
    L = ["| message | walks | t0 reached | %s | other | stop in B1 window | included | %s |"
         % (" | ".join(outcomes), " | ".join("excl. %s" % r for r in reasons) or "excluded"),
         "|---" * (6 + len(outcomes) + max(1, len(reasons))) + "|"]
    for msg in list(MESSAGES) + ["all"]:
        t = rob if msg == "all" else rob[rob["message"] == msg]
        oc = t["outcome"].fillna("").astype(str)
        cells = [str(int((oc == o).sum())) for o in outcomes]
        other = int((~oc.isin(outcomes)).sum())
        ex = [str(int((t["exclusion_reason"] == r).sum())) for r in reasons] or ["0"]
        L.append("| %s | %d | %d | %s | %d | %d | %d | %s |" % (
            msg, len(t), int(pd.notna(t["t0"].astype(float)).sum()), " | ".join(cells), other,
            int((t["stop_in_window"] == True).sum()),  # noqa: E712
            int((t["included"] == True).sum()), " | ".join(ex)))  # noqa: E712
    return L


def analysis_options(cfg, args) -> dict:
    a = lambda k: cfg_get(cfg, "analysis." + k)  # noqa: E731
    return {
        "person_source": args.person_source or a("person_source"),
        "b1_window": float(args.window if args.window is not None else a("b1_window_s")),
        "b2_threshold": float(a("b2_threshold_m")),
        "rt_threshold": float(a("rt_speed_threshold")),
        "b5_window": float(a("b5_window_s")),
        "stop_speed": float(a("stop_speed")),
        "stop_min_duration": float(a("stop_min_duration_s")),
        "lane_half_width": float(a("lane_half_width")),
        "bootstrap_n": int(a("bootstrap_n")),
        "ci": float(a("ci")),
        "max_gap": float(args.max_gap_s),
        "speed_window": float(args.speed_window_s),
        "min_confidence": float(args.min_confidence),
        "include_invalid": bool(args.include_invalid),
        "include_placeholder": bool(args.include_placeholder),
        "exclusion_policy": args.exclusion_policy,
        "baseline_speed": parse_baseline_speeds(args.baseline_speed),
        "catch_grid_step": float(args.catch_grid_step),
        "catch_x0": float(cfg_get(cfg, "trigger.start_trigger_x")),
        "catch_x1": float(cfg_get(cfg, "corridor.goal_x")),
    }


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("inputs", nargs="+", help="session folders (or a folder of P### folders)")
    ap.add_argument("--out", default="analysis_output", help="output folder")
    ap.add_argument("--config", default=None, help="experiment config (default: repo config)")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    ap.add_argument("--window", type=float, default=None, help="B1 window (s)")
    ap.add_argument("--person-source", choices=("camera", "robot"), default=None)
    ap.add_argument("--seed", type=int, default=0, help="bootstrap seed")
    ap.add_argument("--max-gap-s", type=float, default=M.DEFAULT_MAX_GAP_S)
    ap.add_argument("--speed-window-s", type=float, default=M.DEFAULT_SPEED_WINDOW_S)
    ap.add_argument("--min-confidence", type=float, default=0.0)
    ap.add_argument("--catch-grid-step", type=float, default=0.25,
                    help="x step (m) of the matched positions for the catch SD")
    ap.add_argument("--include-invalid", action="store_true",
                    help="ignore technical / manual invalid flags in the aggregates")
    ap.add_argument("--include-placeholder", action="store_true",
                    help="aggregate PLACEHOLDER-stimulus robot walks of non-synthetic sessions")
    ap.add_argument("--exclusion-policy", choices=("measurement", "valid_flag"),
                    default="measurement",
                    help="measurement (default, pre-registered) or valid_flag (old rule)")
    ap.add_argument("--baseline-speed", action="append", default=[], metavar="P=V",
                    help="E2-recorded normal walking speed (m/s) of participant P")
    ap.add_argument("--main-study", action="store_true")
    ap.add_argument("--no-plots", action="store_true")
    return ap


def run(argv=None) -> dict:
    args = build_parser().parse_args(argv)
    cfg = load_config(args.config, overrides=parse_set_args(args.set))
    A = analysis_options(cfg, args)
    dirs = find_session_dirs(args.inputs)
    sessions = [Session(d, A) for d in dirs]
    synthetic = any(s.synthetic for s in sessions)
    prefix = iof.SYNTHETIC_PREFIX if synthetic else ""
    tprefix = "SYNTHETIC - " if synthetic else ""
    os.makedirs(args.out, exist_ok=True)

    walks = [Walk(s, wi, cfg, A) for s in sessions for wi in s.walks]
    base = participant_baselines(walks, A)
    rows = [walk_row(w, A, base) for w in walks]
    for pol in ("measurement", "valid_flag"):
        select_attempts(rows, pol, "included_" + pol, "exclusion_reason_" + pol)
    for r in rows:
        r["included"] = r["included_" + A["exclusion_policy"]]
        r["exclusion_reason"] = r["exclusion_reason_" + A["exclusion_policy"]]
    trials = pd.DataFrame(rows, columns=TRIAL_OUT_COLUMNS)
    ph = placeholder_info(walks, sessions, trials)
    if ph["any"]:
        tprefix = tprefix + "PLACEHOLDER STIMULI - "
    pm = participant_message_table(trials, base, A)

    out = {"trials": os.path.join(args.out, prefix + "measures_trials.csv"),
           "pm": os.path.join(args.out, prefix + "measures_participant_message.csv"),
           "summary": os.path.join(args.out, prefix + "pilot_summary.md"),
           "fig_ia": os.path.join(args.out, prefix + "b1_intent_minus_action.png"),
           "fig_b1": os.path.join(args.out, prefix + "b1_by_message.png"),
           "model": os.path.join(args.out, prefix + "mixed_model.txt")}
    write_csv(trials, out["trials"])
    write_csv(pm, out["pm"])

    summ, by_part = message_summary(trials, pm, A, args.seed)
    per, group, unit = intent_minus_action(trials, pm, A, args.seed)
    if not args.no_plots:
        plot_intent_minus_action(per, group, unit, out["fig_ia"], tprefix, A["b1_window"])
        plot_b1_by_message(trials, summ, out["fig_b1"], tprefix, A["b1_window"], args.seed)

    model_note = None
    if args.main_study:
        ok, text = mixed_model(trials, out["model"])
        model_note = text if ok else text
        if not ok:
            print(text, file=sys.stderr)

    phys_cli = sorted(set(k for w in walks for k in w.phys_from_cli))
    write_summary(out, trials, pm, sessions, A, args, summ, by_part, per, group, unit,
                  synthetic, phys_cli, model_note, cfg, ph)
    print("wrote %s" % ", ".join(os.path.basename(v) for k, v in out.items()
                                 if os.path.isfile(v)))
    out["synthetic"] = synthetic
    out["placeholder"] = ph["any"]
    return out


def write_summary(out, trials, pm, sessions, A, args, summ, by_part, per, group, unit,
                  synthetic, phys_cli, model_note, cfg, ph):
    L = []
    mode = "Main study" if args.main_study else "Pilot"
    if synthetic:
        L.append("# SYNTHETIC - %s summary (simulated data, not results)" % mode)
        L.append("")
        L.append("**SYNTHETIC**: at least one input folder or file is synthetic. Nothing here "
                 "is an experimental result.")
    else:
        L.append("# %s summary%s" % (mode, " (PLACEHOLDER STIMULI - rehearsal, not study data)"
                                     if ph["any"] else ""))
    L.append("")
    if ph["any"]:
        L.append("**PLACEHOLDER STIMULI**: %d of %d robot walks used placeholder audio or a "
                 "placeholder `word_end_s`%s%s. Their t0 (= message_onset + word_end_s) and every "
                 "t0-locked measure (B1, B2, B5, B6) rest on invented timing. %s" % (
                     ph["n_walks"], ph["n_robot"],
                     " (%s)" % ", ".join(ph["reasons"]) if ph["reasons"] else "",
                     "; session manifest flags a placeholder in %s" % ", ".join(
                         "`%s`" % s for s in ph["sessions"]) if ph["sessions"] else "",
                     ("%d of them are in the aggregates (%s)." % (
                         ph["n_included"], "SYNTHETIC session" if synthetic
                         else "--include-placeholder")) if ph["n_included"] else
                     "They are excluded from the aggregates (reason `placeholder_stimulus`)."))
        L.append("")
    L.append("Generated by `analysis/compute_measures.py`. Sessions: %s." % ", ".join(
        "`%s`" % s.name for s in sessions))
    L.append("")
    L.append("## Analysis parameters")
    L.append("")
    L.append("| parameter | value |")
    L.append("|---|---|")
    for k in ("person_source", "b1_window", "b2_threshold", "rt_threshold", "b5_window",
              "stop_speed", "stop_min_duration", "lane_half_width", "bootstrap_n", "ci",
              "max_gap", "speed_window", "min_confidence", "exclusion_policy",
              "include_invalid", "include_placeholder"):
        L.append("| %s | %s |" % (k, A[k]))
    L.append("| bootstrap seed | %d |" % args.seed)
    L.append("| config | %s |" % (getattr(cfg, "path", None) or "default"))
    if args.set:
        L.append("| overrides | %s |" % "; ".join(args.set))
    L.append("")
    if phys_cli:
        L.append("Physical parameters not found in the trial params or session.json, taken "
                 "from the analysis config instead: %s." % ", ".join(phys_cli))
        L.append("")

    rob = trials[trials["type"] == "robot"]
    cat = trials[trials["type"] == "catch"]
    L.append("## Walks")
    L.append("")
    L.append("- Walks: %d (robot %d, catch %d, other %d); robot walks included in the "
             "aggregates: %d." % (len(trials), len(rob), len(cat),
                                  len(trials) - len(rob) - len(cat),
                                  int((rob["included"] == True).sum())))  # noqa: E712
    oc = rob["outcome"].fillna("").replace("", "unknown").value_counts()
    L.append("- Robot outcomes: %s." % ", ".join("%s %d" % (k, v) for k, v in oc.items()))
    ex = rob[rob["included"] != True]["exclusion_reason"].value_counts()  # noqa: E712
    if len(ex):
        L.append("- Excluded robot walks: %s." % ", ".join("%s %d" % (k, v) for k, v in
                                                             ex.items()))
    na = rob["b1_na_reason"].fillna("").astype(str)
    na = na[na != ""].value_counts()
    if len(na):
        L.append("- B1 not available: %s." % ", ".join("%s %d" % (k, v) for k, v in na.items()))
    src = trials["person_source"].value_counts()
    L.append("- Person position source per walk: %s; fallbacks from camera: %d." % (
        ", ".join("%s %d" % (k, v) for k, v in src.items()),
        int((trials["person_source_fallback"] == True).sum())))  # noqa: E712
    for col, label in (("stop_in_window", "inside the B1 window"),
                       ("stopped_after_window", "after t0 + window")):
        n_ = int((rob[col] == True).sum())  # noqa: E712
        ni = int(((rob[col] == True) & (rob["included"] == True)).sum())  # noqa: E712
        if n_:
            L.append("- Robot walks with a safety stop / abort %s: %d (B1/B2/B5/B6 computed and "
                     "flagged; %d included)." % (label, n_, ni))
    mi = rob[rob["manual_invalid_ignored"] == True]  # noqa: E712
    if len(mi):
        L.append("- E2 marked %d walk(s) invalid whose outcome was a pass outcome (safety stop "
                 "/ incomplete / abort / timeout); the measurement policy keeps them (outcome-"
                 "driven flag, protocol section 8). Check their notes: %s." % (
                     len(mi), ", ".join("`%s`" % t for t in mi["trial_id"])))
    pg = int((rob["past_goal_at_b1_end"] == True).sum())  # noqa: E712
    if pg:
        L.append("- Robot walks where the person was past the goal line at t0 + window: %d."
                 % pg)
    bs = rob["b5_baseline_source"].fillna("").replace("", "none").value_counts()
    if len(bs):
        L.append("- B5 baseline speed source (robot walks): %s." % ", ".join(
            "%s %d" % (k, v) for k, v in bs.items()))
    bw = trials[trials["type"].isin(BASELINE_TYPES)]
    if len(bw):
        nv = int((bw["baseline_walk_valid"] == True).sum())  # noqa: E712
        L.append("- Walks without the robot (catch / baseline) usable as a baseline: %d of %d."
                 % (nv, len(bw)))
    L.append("")

    L.append("## Outcomes and exclusions per message (robot walks)")
    L.append("")
    L.append("Exclusion policy: `%s`. %s A scheduled trial contributes at most one attempt (the "
             "first eligible one; repeats otherwise `later_attempt`)." % (
                 A["exclusion_policy"],
                 "Pass outcomes after the message (safety stop, incomplete pass, abort) are "
                 "results, not exclusions: B1 is used whenever t0 exists and the track covers "
                 "[t0, t0 + window]." if A["exclusion_policy"] == "measurement" else
                 "Walks marked invalid (E2, else valid_auto) are excluded (old rule; B1 is then "
                 "selected on the pass outcome)."))
    L.append("")
    L.extend(outcome_table(trials))
    L.append("")

    L.append("## Per message (mean [%d %% bootstrap CI])" % int(round(100 * A["ci"])))
    L.append("")
    L.append("CI unit: %s. %s" % (
        "participant means (resampled participants)" if by_part else
        "trials (only one participant with data)",
        "Inference only in the mixed-model section." if args.main_study
        else "No p-values (pilot mode)."))
    L.append("")
    L.append("| message | participants | trials | B1 (m) | B2 wrong side | B3 lane entry | "
             "B3 safety stop | B4 min edge (m) | B5 drop (%) | B5 stop | B6 RT (s) |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|")
    for msg in MESSAGES:
        s = summ[msg]
        L.append("| %s | %d | %d | %s | %s | %s | %s | %s | %s | %s | %s |" % (
            msg, s["n_participants"], s["n_trials"], _fmt_ci(*s["b1_m"][:3]),
            _fmt_ci(*s["b2_wrong_side"][:3], nd=2), _fmt_ci(*s["b3_lane_entry"][:3], nd=2),
            _fmt_ci(*s["b3_safety_stop"][:3], nd=2),
            _fmt_ci(*s["b4_min_edge_m"][:3]), _fmt_ci(*s["b5_drop_pct"][:3], nd=1),
            _fmt_ci(*s["b5_stop"][:3], nd=2), _fmt_ci(*s["b6_rt_s"][:3])))
    L.append("")
    L.append("Rates (B2, B3, B5 stop) are proportions 0..1.")
    L.append("")
    L.append("Sensitivity (B1 mean, trials pooled, no CI): exclusion policy `measurement` vs "
             "`valid_flag` (completed passes only). A large difference means the pass outcome "
             "depends on the response, so the valid_flag numbers are selection-biased.")
    L.append("")
    L.append("| message | measurement: n | measurement: B1 (m) | valid_flag: n | "
             "valid_flag: B1 (m) |")
    L.append("|---|---|---|---|---|")
    for msg in MESSAGES:
        cells = []
        for pol in ("measurement", "valid_flag"):
            t = rob[(rob["message"] == msg) & (rob["included_" + pol] == True)]  # noqa: E712
            cells += [str(len(t)), _fmt(_mean(t["b1_m"].astype(float)))]
        L.append("| %s | %s |" % (msg, " | ".join(cells)))
    L.append("")

    L.append("## Intent - Action (B1, primary contrast)")
    L.append("")
    m, lo, hi, n = group
    L.append("Mean I - A: %s m (CI unit: %s, n=%d)." % (_fmt_ci(m, lo, hi), unit, n))
    L.append("")
    L.append("| participant | I - A (m) |")
    L.append("|---|---|")
    for p, d in per:
        L.append("| P%03d | %s |" % (int(p), _fmt(d)))
    L.append("")
    if not args.no_plots:
        L.append("![I - A](%s)  ![B1 by message](%s)" % (os.path.basename(out["fig_ia"]),
                                                       os.path.basename(out["fig_b1"])))
        L.append("")

    L.append("## Catch trials (measurement-noise baseline)")
    L.append("")
    L.append("`catch_sd_y`: mean over x = %.2f..%.2f m (step %.2f) of the across-walk SD of y "
             "at the same x. `catch_sd_dy`: SD of the lateral change over the B1 window from "
             "the x where t0 falls in that participant's robot walks." % (
                 A["catch_x0"], A["catch_x1"], A["catch_grid_step"]))
    L.append("")
    L.append("Only valid catch walks (not marked invalid, no stop / abort, outcome catch_done) "
             "enter the SD baseline and the catch walking speed.")
    L.append("")
    L.append("| participant | catch walks | SD y (m) | SD dy (m) | catch walking speed (m/s) | "
             "B5 baseline speed (m/s) | baseline source |")
    L.append("|---|---|---|---|---|---|---|")
    for _, r in pm[pm["message"] == "catch"].iterrows():
        L.append("| P%03d | %d | %s | %s | %s | %s | %s |" % (
            int(r["participant"]), int(r["n_walks"]), _fmt(r["catch_sd_y_m"]),
            _fmt(r["catch_sd_dy_m"]), _fmt(r["catch_walk_speed_mps"], 2),
            _fmt(r["baseline_speed_mps"], 2), _str(r["baseline_source"]) or "none"))
    L.append("")

    L.append("## Pilot success criteria (protocol section 11)")
    L.append("")
    L.append("| criterion | value | target | met |")
    L.append("|---|---|---|---|")
    for row in pilot_table(trials, sessions):
        L.append("| %s | %s | %s | %s |" % row)
    L.append("")
    if args.main_study:
        L.append("## Mixed model (B1 ~ message + side + trial_order + (1|participant))")
        L.append("")
        L.append("```")
        L.append(model_note or "")
        L.append("```")
        L.append("")
    with open(out["summary"], "w", newline="\n") as f:
        f.write("\n".join(L))


def main(argv=None):
    run(argv)
    return 0


if __name__ == "__main__":
    sys.exit(main())
