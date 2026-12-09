"""Tests of the FINAL-FIX changes (docs/sections/FINAL-FIX.md), no ROS: per-trial safety
envelope and the runner's pre-flight check, wall-fix latency compensation and monitoring,
wall_margin braking, the walk-over / stopped-person halt, the swept-footprint check, tracker
identity checks, event vocabulary, /hri/abort reasons, audio device and Wizard-of-Oz hints.
Every scenario here is a test input, not a result."""
import importlib.util
import json
import math
import os
import sys
import types

import pytest

from hearing_pass import conventions as conv
from hearing_pass import io_formats as iof
from hearing_pass import lidar
from hearing_pass import session as hs
from hearing_pass.config import ConfigError, apply_overrides, load_config, validate
from hearing_pass.trial_logic import (OdomPoseTracker, PassStateMachine, PersonEstimate,
                                      PoseHistory, PROTECTED_KEYS, external_abort,
                                      follower_wall_clearance, trial_config, wrap_angle)

import test_trial_logic as ttl

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
CFG_PATH = os.path.join(REPO, "config", "experiment.yaml")


def _names(events):
    return [e["event"] for e in events]


def _first(events, name):
    return ttl.first(events, name)


# ------------------------------------------------------------------ safety envelope per trial

@pytest.mark.parametrize("override", [{"robot.start_x": -2.15}, {"robot.dec_v": 1.5},
                                      {"robot.acc_v": 1.0}, {"robot.start_y": 0.02},
                                      {"robot.offset": 0.45}, {"robot.max_w": 1.5},
                                      {"robot.shift_duration": 3.0},
                                      {"robot.actuation_lag_s": 0.0}])
def test_request_may_not_change_where_the_robot_stops(cfg, override):
    for key in override:
        assert key in PROTECTED_KEYS
    sm = PassStateMachine(cfg)
    ev = sm.start(0.0, ttl.request(overrides=override), ttl.entry_for("I_R"))
    ab = _first(ev, "abort")
    assert ab is not None and ab["reason"] == "request_invalid"
    assert list(override)[0] in ab["detail"]
    assert sm.outcome == "abort"
    # the controller may allow it explicitly (sim tests only)
    sm2 = PassStateMachine(cfg, allow_safety_overrides=True)
    sm2.start(0.0, ttl.request(overrides=override), ttl.entry_for("I_R"))
    assert sm2.running


def test_trial_config_is_the_controllers_rule(cfg):
    c, problems, _ = trial_config(cfg, {"robot.v_robot": 0.6})
    assert problems == [] and c.get_path("robot.v_robot") == 0.6
    _, problems, _ = trial_config(cfg, {"robot.v_robot": 1.2, "robot.v_robot_limit": 1.2})
    assert any("robot.v_robot_limit" in p for p in problems)
    _, problems, _ = trial_config(cfg, {"safety.front": 0.5})
    assert any("safety.*" in p for p in problems)
    _, problems, _ = trial_config(cfg, {"robot.no_such_key": 1})
    assert problems and problems[0].startswith("config:")


def test_runner_preflight_refuses_what_the_controller_refuses(repo_root):
    runner_cfg = load_config(CFG_PATH)
    params = {"config": "", "set": "", "audio_mode": "log"}
    # the hint of check_speed_limit, followed on run_session only: refused before any walk
    with pytest.raises(hs.SessionError) as e:
        hs.resolve_controller_settings(params, {"robot.v_robot": 1.2,
                                                "robot.v_robot_limit": 1.2}, None)
    assert "robot.v_robot_limit" in str(e.value) and "controller launch" in str(e.value)
    # the controller agrees: every request of that session would be request_invalid
    sm = PassStateMachine(load_config())
    ev = sm.start(0.0, ttl.request(overrides={"robot.v_robot": 1.2,
                                              "robot.v_robot_limit": 1.2}), ttl.entry_for("I_R"))
    assert _first(ev, "abort")["reason"] == "request_invalid"
    with pytest.raises(hs.SessionError):
        hs.resolve_controller_settings(params, {"safety.front": 0.5}, runner_cfg)
    # raised on the controller launch instead: accepted
    r = hs.resolve_controller_settings(
        {"config": "", "set": "robot.v_robot_limit=1.2", "audio_mode": "log"},
        {"robot.v_robot": 1.2}, runner_cfg)
    assert r["known"] and r["config"].get_path("robot.v_robot") == 1.2
    # a controller launched with allow_safety_overrides accepts request overrides
    r = hs.resolve_controller_settings(dict(params, allow_safety_overrides=True),
                                       {"safety.front": 0.5}, runner_cfg)
    assert r["config"].get_path("safety.front") == 0.5


def test_speed_limit_hint_points_at_the_controller_launch(cfg):
    c = apply_overrides(cfg, {"robot.v_robot": 1.2})
    with pytest.raises(hs.SessionError) as e:
        hs.check_speed_limit(c)
    assert "CONTROLLER launch" in str(e.value)


# ------------------------------------------------------------------ /hri/abort reason

def test_external_abort_reason_mapping():
    assert external_abort("timeout") == ("timeout", None)
    assert external_abort("operator") == ("operator", None)
    assert external_abort("E2 pressed stop") == ("operator", "E2 pressed stop")
    assert external_abort("") == ("operator", None)
    assert external_abort("request_invalid") == ("operator", "request_invalid")


def test_runner_timeout_abort_ends_with_outcome_timeout(cfg):
    def act(t, sm):
        if abs(t - 4.0) < 1e-6:
            return sm.abort(t, *external_abort("timeout"))
        return []
    sm, events, _, _, _ = ttl.simulate(cfg, ttl.PASS_OK, v_h=0.3, actions=act)
    ab = _first(events, "abort")
    assert ab["reason"] == "timeout" and "detail" not in ab
    assert sm.outcome == "timeout"


# ------------------------------------------------------------------ event vocabulary

def test_event_vocabulary_matches_the_contract():
    for name in ("audio_error", "trial_end", "safety_stop"):
        assert name in conv.EVENTS
    for r in ("pose_lost", "pose_unverified", "wall_margin", "protected_zone"):
        assert r in conv.SAFETY_REASONS
    assert "controller_error" in conv.ABORT_REASONS
    assert "no_trigger" not in conv.ABORT_REASONS and "no_trigger" in conv.OUTCOMES
    with open(os.path.join(REPO, "docs", "INTERFACES.md"), encoding="utf-8") as f:
        text = f.read()
    for word in ("audio_error", "pose_lost", "pose_unverified", "controller_error"):
        assert "`%s`" % word in text


def test_emitted_reasons_are_in_the_vocabulary(cfg):
    sm, events, _, _, _ = ttl.simulate(cfg, ttl.PASS_OK, v_h=0.3,
                                       sm_kwargs={"wall_fix_timeout_s": 1.0})
    for ev in events:
        assert ev["event"] in conv.EVENTS
        if ev["event"] == "safety_stop":
            assert ev["reason"] in conv.SAFETY_REASONS
        if ev["event"] == "abort":
            assert ev["reason"] in conv.ABORT_REASONS
    sm = PassStateMachine(cfg)
    sm.start(0.0, ttl.request(), ttl.entry_for("I_R"))
    ev = sm.fail(0.1, "boom")
    assert ev[0]["reason"] == "controller_error" and ev[0]["reason"] in conv.ABORT_REASONS


# ------------------------------------------------------------------ wall fixes

def test_no_wall_fix_stops_the_robot_pose_unverified(cfg):
    sm, events, _, _, _ = ttl.simulate(cfg, ttl.PASS_OK, v_h=0.3,
                                       sm_kwargs={"wall_fix_timeout_s": 1.0})
    st = _first(events, "safety_stop")
    assert st is not None and st["reason"] == "pose_unverified"
    assert _first(events, "trigger") is None            # stopped right after robot_start
    end = _first(events, "trial_end")
    assert end["outcome"] == "safety_stop" and end["wall_fixes"]["n"] == 0


def test_regular_wall_fixes_keep_the_trial_going(cfg):
    def fixes(t, sm):
        if abs(t * 10 - round(t * 10)) < 1e-6:          # 10 Hz, measured 0.15 s ago
            sm.note_wall_fix(t - 0.15, 0.001, -0.0005)
        return []
    sm, events, _, _, _ = ttl.simulate(cfg, ttl.PASS_OK, v_h=0.3, actions=fixes,
                                       sm_kwargs={"wall_fix_timeout_s": 1.0})
    assert sm.outcome == "completed", _names(events)
    wf = _first(events, "trial_end")["wall_fixes"]
    assert wf["n"] > 50 and wf["last_correction"] == [0.001, -0.0005]
    assert wf["max_abs_dy"] == pytest.approx(0.001)
    assert _first(events, "trial_start")["params"]["controller"]["wall_fix_timeout_s"] == 1.0


def test_wall_fixes_that_stop_arriving_stop_the_robot(cfg):
    def fixes(t, sm):
        if t < 8.0:
            sm.note_wall_fix(t, 0.0, 0.0)
        return []
    sm, events, _, _, _ = ttl.simulate(cfg, ttl.PASS_OK, v_h=0.3, actions=fixes,
                                       sm_kwargs={"wall_fix_timeout_s": 1.0})
    st = _first(events, "safety_stop")
    assert st["reason"] == "pose_unverified" and 9.0 - 1e-6 <= st["t"] <= 9.0 + 0.1


def test_pose_history_shift_and_referenced_fusion():
    h = PoseHistory()
    h.add(0.0, (0.0, 0.0, 0.0))
    h.add(1.0, (1.0, 0.1, 0.2))
    h.shift(0.05, -0.1)
    assert h.at(1.0) == pytest.approx((1.0, 0.15, 0.1))
    tr = OdomPoseTracker()
    tr.reset((0.0, 0.0, 0.3), (0.0, 0.0, 0.0))
    d = tr.fuse_wall(0.0, 0.25, 0.5, ref_pose=(0.0, 0.0, 0.2))
    assert d == pytest.approx((0.0, 0.025))
    assert tr.pose[2] == pytest.approx(0.325)          # (0.25 - 0.2) / 2 added to the current yaw


def _turning_run(compensate, lat=0.2, w=0.8, gain=0.2, bias=0.05):
    """Robot turning at w; odometry perfect but the start yaw is off by ``bias``; wall fits at
    10 Hz report the TRUE pose ``lat`` s earlier. Returns the final yaw error (rad)."""
    tr = OdomPoseTracker()
    tr.reset((0.0, 0.0, bias), (0.0, 0.0, 0.0))
    hist = PoseHistory(keep_s=1.0, max_back_s=0.5)
    dt = 0.01
    t = 0.0
    hist.add(t, tr.pose)
    for k in range(1, 301):
        t = k * dt
        tr.update((0.0, 0.0, w * t))
        hist.add(t, tr.pose)
        if k % 10 == 0 and t > lat:
            true_yaw = w * (t - lat)
            ref = hist.at(t - lat) if compensate else None
            d = tr.fuse_wall(0.0, true_yaw, gain, ref_pose=ref)
            if compensate:
                hist.shift(d[0], d[1])
    return wrap_angle(tr.pose[2] - w * t)


def test_wall_fusion_compensates_the_scan_latency():
    naive = _turning_run(False)
    comp = _turning_run(True)
    assert abs(naive) > 0.1                 # dragged towards a heading 0.2 s old (w * lat)
    assert abs(comp) < 0.01                 # the start bias is removed, no lag


# ------------------------------------------------------------------ wall_margin braking

def test_wall_margin_stop_turns_parallel_to_the_walls(cfg):
    sm = PassStateMachine(cfg)
    sm.start(0.0, ttl.request(side="L"), ttl.entry_for("I_L"))
    sm.step(0.05, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(1.2, 0.0, 0.05))   # robot_start
    assert sm.state == "APPROACH"
    sm.v_cmd = 0.8
    # robot near the LEFT wall heading towards it
    half = 1.75 / 2
    y = half - 0.225 - 0.15 * math.sin(0.3) - 0.02
    cmd, ev = sm.step(0.10, (1.0, y, 0.3), 0.8, PersonEstimate(4.0, -0.3, 0.10))
    assert _first(ev, "safety_stop")["reason"] == "wall_margin"
    assert cmd.v < 0.8 and cmd.w < 0.0                  # braking AND turning back to yaw 0
    cmd, _ = sm.step(0.15, (1.04, y, 0.25), cmd.v, PersonEstimate(4.0, -0.3, 0.15))
    assert cmd.w < 0.0
    # a person-caused stop brakes STRAIGHT: straightening swings the inner front corner towards
    # the person (review 2026-12-09)
    sm = PassStateMachine(cfg)
    sm.start(0.0, ttl.request(side="L"), ttl.entry_for("I_L"))
    sm.step(0.05, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(1.2, 0.0, 0.05))
    sm.v_cmd = 0.8
    cmd, ev = sm.step(0.10, (1.0, 0.0, 0.2), 0.8, PersonEstimate(1.6, 0.0, 0.10))
    assert _first(ev, "safety_stop")["reason"] == "protected_zone"
    assert cmd.v < 0.8


def test_braking_turn_never_brings_the_robot_closer_to_the_person(cfg):
    """Review 2026-12-09: a full straightening turn while braking swings the inner front corner
    6-16 cm towards the person. The chosen turn keeps the person clearance at least as large as
    braking straight (up to 0.2 m); angled towards a wall with nobody near it still turns back."""
    from hearing_pass.geometry import rect_circle_distance
    L, W = float(cfg.get_path("robot.length")), float(cfg.get_path("robot.width"))
    for yaw in (0.17, 0.44):                             # 10 and 25 deg, mid-shift to the left
        for px, py in ((1.9, -0.45), (2.1, -0.35), (6.0, -0.5)):
            res = {}
            for mode in ("chosen", "straight"):
                sm = PassStateMachine(cfg)
                sm.start(0.0, ttl.request(side="L"), ttl.entry_for("I_L"))
                sm.step(0.05, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(1.2, 0.0, 0.05))
                sm.v_cmd = 0.8
                sm.abort(0.08, "operator")
                pose, t, worst = [1.0, 0.25, yaw], 0.10, 9.0
                v = 0.8
                for _ in range(40):
                    cmd, _ = sm.step(t, tuple(pose), v, PersonEstimate(px, py, t))
                    w = cmd.w if mode == "chosen" else 0.0
                    pose[2] += w * 0.05
                    pose[0] += cmd.v * math.cos(pose[2]) * 0.05
                    pose[1] += cmd.v * math.sin(pose[2]) * 0.05
                    v, t = cmd.v, t + 0.05
                    worst = min(worst, rect_circle_distance(pose[0], pose[1], pose[2], L, W,
                                                            px, py, 0.275))
                res[mode] = (worst, pose[2])
            assert res["chosen"][0] >= min(res["straight"][0], 0.2) - 0.005, (yaw, px, py, res)
            if px > 5.0 and yaw > 0.4:
                assert res["chosen"][1] < yaw - 0.05, res          # turned back towards parallel


class _StaleAfterShift(object):
    """Walker whose estimate freezes (old stamp) ``after`` s after shift_start: the LiDAR
    loses the person while the robot is angled towards a wall in the middle of the shift."""

    def __init__(self, side, after):
        self.walker = ttl.Walker(0.3, side, aside=0.35)
        self.after, self.t_shift, self.last = after, None, None

    def __call__(self, t, events):
        for e in events:
            if e["event"] == "shift_start":
                self.t_shift = e["t"]
        p = self.walker(t, events)
        if self.t_shift is not None and t > self.t_shift + self.after and self.last is not None:
            return self.last
        self.last = p
        return p


@pytest.mark.parametrize("side", ["R", "L"])
@pytest.mark.parametrize("after", [0.8, 1.2, 1.6])
def test_stop_during_the_shift_keeps_off_the_wall(cfg, side, after):
    """Bench test 2026-12-09 (tools/robot_bench.py, scenario lidar_lost): a person_stale
    stop in the middle of the lateral shift braked with w = 0 and slid to 0.011 m from the wall."""
    from hearing_pass.geometry import rect_circle_distance  # noqa: F401  (same footprint model)
    over = {"trigger.shift_start": "trigger", "trigger.trigger_gap": 2.5}
    sm, events, _, _, states = ttl.simulate(cfg, over, side=side,
                                            person=_StaleAfterShift(side, after), lag=0.2)
    assert _first(events, "safety_stop")["reason"] == "person_stale"
    half = float(cfg.get_path("corridor.width")) / 2
    L, W = float(cfg.get_path("robot.length")), float(cfg.get_path("robot.width"))
    gap = min(half - max(abs(y + sx * L * math.sin(yaw) + sy * W * math.cos(yaw))
                         for sx in (-0.5, 0.5) for sy in (-0.5, 0.5))
              for _, _, y, yaw, _ in states)
    assert gap >= float(cfg.get_path("robot.wall_margin_min")), gap   # was 0.028 m at after=1.6


# ------------------------------------------------------------------ walk over / stopped person

@pytest.mark.parametrize("stop_at", [4.95, 4.85, 4.70])
def test_participant_standing_short_of_the_goal_gets_no_message(cfg, stop_at):
    sm, events, _, _, states = ttl.simulate(cfg, person=ttl.GoalStopper(1.0, stop_at=stop_at),
                                            t_max=60.0)
    n = _names(events)
    assert "trigger" not in n and "safety_stop" not in n
    assert sm.outcome == "no_trigger"
    assert states[-1][1] + 0.35 < stop_at - 0.275 - 1.0     # robot front stays far behind


def test_stopped_person_halts_the_approach(cfg):
    c = apply_overrides(cfg, {"trigger.trigger_gap": 1.5})
    walker = ttl.GoalStopper(0.6, stop_at=4.2)
    sm, events, _, _, _ = ttl.simulate(c, person=walker, t_max=60.0)
    assert "trigger" not in _names(events) and "safety_stop" not in _names(events)
    assert sm.outcome == "no_trigger"
    assert any("stopped" in r for r in sm.invalid_reasons)
    # the same walker with the stopped check off: the robot drives up and plays the message
    c2 = apply_overrides(c, {"trigger.stopped_halt_x": None})
    sm2, events2, _, _, _ = ttl.simulate(c2, person=ttl.GoalStopper(0.6, stop_at=4.2),
                                         t_max=60.0)
    assert "trigger" in _names(events2)


def test_walking_person_is_not_taken_for_stopped(cfg):
    sm, events, _, _, _ = ttl.simulate(cfg, ttl.PASS_OK, v_h=0.3)
    assert sm.outcome == "completed"
    assert not any("stopped" in r for r in sm.invalid_reasons)


# ------------------------------------------------------------------ swept footprint

def test_shipped_path_durations_and_follower_check(cfg):
    assert cfg.get_path("robot.shift_duration") >= 2.5
    assert cfg.get_path("robot.return_duration") >= 2.5
    ideal = follower_wall_clearance(cfg, 0.0)
    assert ideal >= cfg.get_path("robot.wall_margin_min")
    lagged = follower_wall_clearance(cfg, cfg.get_path("robot.actuation_lag_s"))
    assert lagged < ideal
    validate(cfg)                                        # usable (warnings only)


def test_too_sharp_path_is_refused(cfg):
    # a slower robot on the same durations: shorter, steeper path
    c = apply_overrides(cfg, {"robot.v_robot": 0.5, "robot.shift_duration": 2.0,
                              "robot.return_duration": 2.0})
    with pytest.raises(ConfigError) as e:
        validate(c)
    assert "too sharp" in str(e.value)
    c = apply_overrides(cfg, {"robot.v_robot": 0.5, "robot.shift_duration": 2.0,
                              "robot.return_duration": 3.0})
    with pytest.raises(ConfigError):
        validate(c)
    # long enough for that speed: accepted, with a warning below wall_margin_min
    c = apply_overrides(cfg, {"robot.v_robot": 0.5, "robot.shift_duration": 3.0,
                              "robot.return_duration": 3.0})
    assert any("path follower" in w for w in validate(c))
    # the return duration enters the check (ideal follower: the rear corner in the return)
    short_ret = apply_overrides(cfg, {"robot.return_duration": 1.5})
    assert follower_wall_clearance(short_ret, 0.0) < follower_wall_clearance(cfg, 0.0) - 0.02


def test_actuation_lag_is_required(cfg):
    c = cfg.copy()
    del c["robot"]["actuation_lag_s"]
    with pytest.raises(ConfigError):
        validate(c)


# ------------------------------------------------------------------ LiDAR tracker

def _params(cfg, **kw):
    return lidar.TrackerParams.from_config(cfg, **kw)


def test_track_is_not_handed_to_an_ambiguous_or_farther_cluster(cfg):
    p = _params(cfg)
    track = {"x": 2.0, "y": 0.0, "vx": 0.0, "vy": 0.0, "t": 0.0, "t_match": 0.0}
    # participant missed; a static object 0.45 m further away inside the gate: rejected
    rej = []
    assert lidar.select_person([{"x": 2.45, "y": 0.1}], track, 0.1, p, reject=rej) is None
    assert rej == ["jump_away"]
    # an object nearer to the robot is accepted (the safety layer then stops earlier)
    f, how = lidar.select_person([{"x": 1.6, "y": 0.1}], track, 0.1, p)
    assert how == "track"
    # two candidates at almost the same distance from the prediction: ambiguous
    rej = []
    assert lidar.select_person([{"x": 2.1, "y": 0.0}, {"x": 1.95, "y": 0.2}], track, 0.1, p,
                               reject=rej) is None
    assert rej == ["ambiguous"]
    # a clear best match next to a farther clutter object is kept
    f, how = lidar.select_person([{"x": 2.03, "y": 0.0}, {"x": 2.0, "y": 0.5}], track, 0.1, p)
    assert f["x"] == 2.03


def test_wall_yaw_search_covers_the_pass_heading(cfg):
    p = _params(cfg)
    v = cfg.get_path("robot.v_robot")
    T = min(cfg.get_path("robot.shift_duration"), cfg.get_path("robot.return_duration"))
    head = math.atan(1.875 * cfg.get_path("robot.offset") / (v * T))
    assert p.wall_yaw_search >= head + math.radians(10) - 1e-9
    assert p.wall_yaw_search > math.radians(20)
    # a robot at 27 deg in the corridor: the fit with the widened search finds the heading
    xyz = lidar.synthetic_scene(1.75, robot_y=0.3, robot_yaw=math.radians(27.0), noise_sd=0.0)
    pts = xyz[(xyz[:, 2] > -0.3)]                  # sensor frame, z relative to the sensor
    tr = lidar.PersonTracker(p)
    res = tr.process(xyz, 1.0)
    w = res["wall"]
    assert w.ok and abs(w.yaw - math.radians(27.0)) < math.radians(1.0)
    assert abs(w.y - 0.3) < 0.03
    assert pts.shape[0] > 0


def test_tracker_reacquires_between_trials(cfg):
    p = _params(cfg)
    tr = lidar.PersonTracker(p)
    tr.track = {"x": 1.0, "y": 0.6, "vx": 0.0, "vy": 0.0, "t": 0.9, "t_match": 0.9}
    xyz = lidar.synthetic_scene(1.75, person_xy=(2.0, 0.0), person_radius=0.275)
    res = tr.process(xyz, 1.0, reacquire=True)
    assert res["person"] is not None and res["person_info"]["how"] == "acquire"
    assert abs(res["person"][0] - 2.0) < 0.1


def test_wall_pose_json_round_trip():
    text = iof.wall_pose_json(12.5, 0.1, -0.02, 0.8, 1.74)
    d = iof.parse_wall_pose(text)
    assert d == {"stamp": 12.5, "y": 0.1, "yaw": -0.02, "quality": 0.8, "width": 1.74}
    assert iof.parse_wall_pose("not json") is None
    assert iof.parse_wall_pose(json.dumps({"y": 0.1})) is None
    assert iof.parse_wall_pose(iof.wall_pose_json(0.0, 0.1, 0.0, 0.8)) is None   # no stamp


def test_tracker_node_publishes_stamped_wall_fit(monkeypatch, cfg):
    import test_lidar_node as tln
    mod, published, _ = tln._load_node(monkeypatch, {"lidar_z": 0.57})
    node = mod.TrackerNode()
    xyz = lidar.synthetic_scene(1.75, robot_y=0.1, robot_yaw=0.05, person_xy=(2.0, 0.1),
                                person_radius=0.275)
    node.on_cloud(tln._cloud_msg(xyz, 7.25))
    walls = [m for t, m in published if t == "/hri/wall_pose"]
    assert len(walls) == 1
    d = iof.parse_wall_pose(walls[0].data)
    assert d["stamp"] == 7.25 and abs(d["y"] - 0.1) < 0.03 and abs(d["yaw"] - 0.05) < 0.02


# ------------------------------------------------------------------ runner: audio, WoZ hints

def test_default_audio_device_refused_on_the_robot():
    assert hs.audio_device_problems("aplay", "default", robot_mode=True)
    assert hs.audio_device_problems("aplay", "", robot_mode=True)
    assert hs.audio_device_problems("aplay", "default", robot_mode=True,
                                    allow_default=True) == []
    assert hs.audio_device_problems("aplay", "plughw:CARD=Device,DEV=0", robot_mode=True) == []
    assert hs.audio_device_problems("log", "default", robot_mode=False) == []


def test_manual_key_hint_for_catch_walks():
    assert hs.manual_key_hint({"type": "robot"}, False) == ""
    assert "MANUAL TRIGGER" in hs.manual_key_hint({"type": "robot"}, True)
    assert "END this CATCH walk" in hs.manual_key_hint({"type": "catch"}, True)


def test_no_dangling_robot_doc_pointer(repo_root):
    for rel in ("launch/experiment_robot.launch", "scripts/robot_session.sh",
                "scripts/deploy_to_orin.ps1"):
        with open(os.path.join(repo_root, rel), encoding="utf-8") as f:
            text = f.read()
        assert "docs/reference/ROBOT.md" not in text
        assert "docs/ROBOT_SETUP.md" in text
    assert os.path.isfile(os.path.join(repo_root, "docs", "ROBOT_SETUP.md"))


# ------------------------------------------------------------------ pass_controller node (stub ROS)

class _Ns(types.SimpleNamespace):
    pass


def _stamp(t):
    return _Ns(to_sec=lambda: float(t))


def _load_controller(monkeypatch, params, clock):
    published = []

    class Publisher(object):
        def __init__(self, topic, cls, queue_size=None):
            self.topic = topic

        def publish(self, msg):
            published.append((self.topic, msg))

    rospy = types.ModuleType("rospy")
    rospy.get_param = lambda name, default=None: params.get(name.lstrip("~"), default)
    rospy.Publisher = Publisher
    rospy.Subscriber = lambda *a, **k: None
    rospy.get_time = lambda: clock[0]
    for n in ("loginfo", "logwarn", "logerr", "logfatal"):
        setattr(rospy, n, lambda *a, **k: None)
    rospy.logerr_throttle = rospy.logwarn_throttle = lambda *a, **k: None
    exc = types.ModuleType("rospy.exceptions")
    exc.ROSTimeMovedBackwardsException = type("ROSTimeMovedBackwardsException", (Exception,), {})
    rospy.exceptions = exc
    mods = {"rospy": rospy, "rospy.exceptions": exc}

    def msg_cls(name):
        def init(self, **kw):
            self.__dict__.update(kw)
        return type(name, (object,), {"__init__": init})

    class Twist(object):
        def __init__(self):
            self.linear = _Ns(x=0.0, y=0.0, z=0.0)
            self.angular = _Ns(x=0.0, y=0.0, z=0.0)

    for pkg, names in (("geometry_msgs", ("PointStamped", "Twist")),
                       ("nav_msgs", ("Odometry",)), ("sensor_msgs", ("Joy",)),
                       ("std_msgs", ("Empty", "String"))):
        top, msg = types.ModuleType(pkg), types.ModuleType(pkg + ".msg")
        for n in names:
            setattr(msg, n, Twist if n == "Twist" else msg_cls(n))
        top.msg = msg
        mods[pkg], mods[pkg + ".msg"] = top, msg
    for k, v in mods.items():
        monkeypatch.setitem(sys.modules, k, v)
    spec = importlib.util.spec_from_file_location(
        "pass_controller_t", os.path.join(REPO, "scripts", "pass_controller.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod, published, mods


def _odom(t, x, y, yaw, v=0.0):
    q = _Ns(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    return _Ns(header=_Ns(stamp=_stamp(t)),
               pose=_Ns(pose=_Ns(position=_Ns(x=x, y=y), orientation=q)),
               twist=_Ns(twist=_Ns(linear=_Ns(x=v))))


def _person_msg(t, x, y):
    return _Ns(header=_Ns(stamp=_stamp(t), frame_id="base_link"), point=_Ns(x=x, y=y, z=0.0))


def _events(published):
    return [json.loads(m.data) for t, m in published if t == "/hri/events"]


def test_controller_node_wall_fix_rules_and_abort_reason(monkeypatch, tmp_path):
    clock = [100.0]
    mod, published, mods = _load_controller(
        monkeypatch, {"person_source": "topic", "robot_pose_source": "odom",
                      "audio_mode": "log", "events_backup": False}, clock)
    String = mods["std_msgs.msg"].String
    node = mod.PassControllerNode()
    assert node.wall_fix_timeout == 1.0 and node.sm.wall_fix_timeout_s == 1.0
    assert node.odom_timeout == 0.25 and node.start_check_tol == 0.15
    assert node.sm.brake_lookahead_s == pytest.approx(0.2)        # robot.actuation_lag_s
    node.on_odom(_odom(clock[0], 5.0, 3.0, 0.4))
    node.on_person(_person_msg(clock[0], 2.0, 0.0))
    req = ttl.request(out_dir=str(tmp_path))
    # no wall fix yet: refused
    node.on_request(String(data=json.dumps(req)))
    node.step_once(clock[0], -1e9)
    ev = _events(published)
    ab = [e for e in ev if e["event"] == "abort"]
    assert ab and ab[-1]["reason"] == "request_invalid" and "wall fix" in ab[-1]["detail"]
    # a fresh fix: accepted
    clock[0] += 1.0
    node.step_once(clock[0], -1e9)                               # zero tail -> IDLE
    clock[0] += 1.0
    node.step_once(clock[0], -1e9)
    node.on_wall(String(data=iof.wall_pose_json(clock[0] - 0.1, 0.0, 0.0, 0.9)))
    node.on_odom(_odom(clock[0], 5.0, 3.0, 0.4))
    node.on_person(_person_msg(clock[0], 2.0, 0.0))
    req2 = ttl.request(out_dir=str(tmp_path), walk_index=2)
    node.on_request(String(data=json.dumps(req2)))
    node.step_once(clock[0], -1e9)
    assert node.sm.running, [e for e in _events(published) if e["event"] == "abort"]
    # odometry turns the robot in place; a fix measured 0.2 s ago is applied against the pose
    # AT the scan time (yaw 0 then), not against the current yaw
    t0 = clock[0]
    for k in range(1, 11):
        clock[0] = t0 + 0.05 * k
        node.on_odom(_odom(clock[0], 5.0, 3.0, 0.4 + 0.8 * 0.05 * k))
    yaw_now = node.tracker.pose[2]
    assert yaw_now == pytest.approx(0.4, abs=1e-6)
    t_scan = clock[0] - 0.2
    ref_yaw = node.pose_hist.at(t_scan)[2]
    node.on_wall(String(data=iof.wall_pose_json(t_scan, 0.0, ref_yaw + 0.05, 0.9)))
    assert node.tracker.pose[2] == pytest.approx(yaw_now + 0.2 * 0.05, abs=1e-9)
    node.step_once(clock[0], -1e9)
    assert node.sm.n_wall_fixes == 1
    # /hri/abort "timeout" from the runner -> reason timeout, outcome timeout
    node.on_abort(String(data="timeout"))
    assert node.aborts == [("timeout", None)]
    node.step_once(clock[0], -1e9)
    ev = _events(published)
    assert [e for e in ev if e["event"] == "abort"][-1]["reason"] == "timeout"
    for _ in range(40):
        clock[0] += 0.05
        node.on_odom(_odom(clock[0], 5.0, 3.0, 0.8))
        node.step_once(clock[0], -1e9)
        if node.sm.ended:
            break
    end = [e for e in _events(published) if e["event"] == "trial_end"][-1]
    assert end["outcome"] == "timeout" and end["wall_fixes"]["n"] == 1
