"""Tests of the pass-controller state machine (hearing_pass.trial_logic), no ROS.

The state machine is driven by a simple simulated robot (ideal unicycle that executes the
commanded v / w; optional first-order speed lag) and a simulated person (constant speed along
the corridor, optional sideways step after the message onset). Speeds and scenarios are test
inputs, not results.
"""
import ast
import math
import os

import pytest

from hearing_pass import conventions as conv
from hearing_pass import io_formats as iof
from hearing_pass.audio import AudioPlayer
from hearing_pass.trial_logic import (Command, JoyAbortMonitor, OdomPoseTracker,
                                      PassStateMachine, PersonEstimate, PoseHistory,
                                      joy_abort_pressed, person_to_corridor, shift_delay,
                                      start_placement_problem, wrap_angle)

DT = 0.05
ENTRY = {"chime_file": "chime.wav", "chime_to_message_s": 0.6, "word_end_s": 1.2,
         "duration_s": 1.6}
# scenarios in which the pass completes (see docs/reference/T4.md: with shift_start
# message_end the robot's front zone reaches a slow walker before the shift starts)
# The logic tests use the short 1.5 s shift / return of the earlier config (the test robot is
# an ideal unicycle without turn lag, so actuation_lag_s 0): with the shipped 2.5 s the robot's
# front zone reaches these slow walkers in the middle of the shift (a TEAM DECISION, §3).
SHORT_PATH = {"robot.shift_duration": 1.5, "robot.return_duration": 1.5,
              "robot.actuation_lag_s": 0.0}
PASS_OK = dict(SHORT_PATH, **{"trigger.shift_start": "trigger"})
FAST_SIM = dict(SHORT_PATH, **{"robot.v_robot_limit": 1.2, "robot.v_robot": 1.2,
                               "robot.acc_v": 1.0, "trigger.shift_start": "trigger"})


def entry_for(sid):
    e = dict(ENTRY)
    e["id"] = sid
    e["file"] = "%s.wav" % sid
    return e


def request(side="R", message="I", trial_type="robot", walk_index=1, **kw):
    try:
        sid = conv.stimulus_id(message, side)
    except ValueError:
        sid = None
    r = {"trial_id": "P001_B1_T01", "participant": 1, "block": 1, "trial": 1,
         "walk_index": walk_index, "type": trial_type, "message": message, "side": side,
         "stimulus_id": sid, "code": "4719", "out_dir": "/tmp/P001", "repeat_of": None,
         "overrides": {}}
    r.update(kw)
    return r


class Walker(object):
    """Person at constant speed from corridor x = 0; after message onset + latency it moves
    sideways by ``aside`` (positive = away from the robot's side) at ``lat_speed``."""

    def __init__(self, v_h, side="R", aside=0.15, latency=0.5, lat_speed=0.3, x0=0.0,
                 react_to="message_onset"):
        self.v_h, self.aside, self.latency, self.lat_speed = v_h, aside, latency, lat_speed
        self.react_to = react_to
        self.sign = conv.away_sign(side)
        self.x0 = x0
        self.t_onset = None
        self.y = 0.0

    def __call__(self, t, events):
        for e in events:
            if e["event"] == self.react_to:
                self.t_onset = e["t"]
        if self.t_onset is not None and t > self.t_onset + self.latency:
            target = self.sign * self.aside
            step = self.lat_speed * DT
            if abs(target - self.y) <= step:
                self.y = target
            else:
                self.y += step if target > self.y else -step
        return PersonEstimate(self.x0 + self.v_h * t, self.y, t)


def simulate(cfg, overrides=None, side="R", message="I", trial_type="robot", person=None,
             v_h=0.3, t_max=90.0, lag=0.0, sm_kwargs=None, actions=None, entry="auto",
             req_kw=None):
    """Run one trial; returns (sm, events, rows, cmds, robot_states)."""
    if overrides:
        from hearing_pass.config import apply_overrides
        cfg = apply_overrides(cfg, overrides)
    sm = PassStateMachine(cfg, **(sm_kwargs or {}))
    req = request(side=side, message=message, trial_type=trial_type, **(req_kw or {}))
    if entry == "auto":
        entry = entry_for(req["stimulus_id"])
    person = person if person is not None else Walker(v_h, side)
    t = 0.0
    x, y, yaw, v = (float(cfg.get_path("robot.start_x")), float(cfg.get_path("robot.start_y")),
                    0.0, 0.0)
    events = sm.start(t, req, entry)
    rows, cmds, states = [], [], []
    last = list(events)
    while sm.active and t < t_max:
        t = round(t + DT, 10)
        if actions is not None:
            acted = actions(t, sm) or []
            events += acted
            last = list(last) + acted
        p = person(t, last)
        cmd, ev = sm.step(t, (x, y, yaw), v, p)
        events += ev
        last = ev
        cmds.append((t, cmd))
        if sm.row is not None:
            rows.append(dict(sm.row))
        v = cmd.v if lag <= 0 else v + (cmd.v - v) * min(1.0, DT / lag)
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw += cmd.w * DT
        states.append((t, x, y, yaw, v))
    return sm, events, rows, cmds, states


def names(events):
    return [e["event"] for e in events]


def first(events, name):
    for e in events:
        if e["event"] == name:
            return e
    return None


# ------------------------------------------------------------------ normal pass

@pytest.mark.parametrize("overrides,v_h", [(PASS_OK, 0.2), (PASS_OK, 0.3), (FAST_SIM, 0.4),
                                           (FAST_SIM, 0.5)])
@pytest.mark.parametrize("side", ["R", "L"])
def test_normal_pass_completes(cfg, overrides, v_h, side):
    sm, events, rows, cmds, _ = simulate(cfg, overrides, side=side, v_h=v_h)
    assert sm.outcome == "completed", (names(events), sm.invalid_reasons)
    assert sm.valid_auto is True
    order = ["trial_request", "trial_start", "robot_start", "trigger", "chime_onset",
             "message_onset", "t0", "message_end", "pass_complete", "stop", "trial_end"]
    seq = [n for n in names(events) if n in order]
    assert [n for n in order if n in seq] == order
    pos = [seq.index(n) for n in order]
    assert pos == sorted(pos)
    # 'clear' (back on the centre line) only when the return finished before stop_x
    n = names(events)
    assert first(events, "trial_end")["return_complete"] == ("clear" in n)
    if "clear" in n:
        assert n.index("pass_complete") < n.index("clear") < n.index("trial_end")
    if overrides is PASS_OK:
        assert "clear" in n
    assert first(events, "shift_start")["side"] == side
    assert "safety_stop" not in names(events)
    end = first(events, "trial_end")
    assert end["outcome"] == "completed" and end["valid_auto"] is True
    # robot drove in its lane on the scheduled side
    lane = conv.lane_y(side, cfg.get_path("robot.offset"))
    assert any(abs(r["robot_y"] - lane) < 0.05 for r in rows)
    # every row has exactly the trial CSV columns
    assert all(list(r.keys()) == iof.TRIAL_COLUMNS for r in rows)


def test_event_timeline_matches_entry(cfg):
    sm, events, _, _, _ = simulate(cfg, PASS_OK, v_h=0.3)
    trig = first(events, "trigger")
    chime = first(events, "chime_onset")
    onset = first(events, "message_onset")
    t0 = first(events, "t0")
    end = first(events, "message_end")
    assert chime["t"] == pytest.approx(trig["t"])
    assert onset["t"] - chime["t"] == pytest.approx(ENTRY["chime_to_message_s"])
    assert t0["t"] - onset["t"] == pytest.approx(ENTRY["word_end_s"])
    assert end["t"] - onset["t"] == pytest.approx(ENTRY["duration_s"])
    assert t0["word_end_s"] == ENTRY["word_end_s"] and end["duration_s"] == ENTRY["duration_s"]
    assert onset["stimulus_id"] == "I_R"
    assert trig["mode"] == "auto"
    ts = first(events, "trial_start")
    for key in ("type", "message", "side", "stimulus_id", "params"):
        assert key in ts
    assert ts["params"]["v_cruise"] == pytest.approx(0.8)
    for ev in events:
        assert set(("t", "trial_id", "event")) <= set(ev)
        assert ev["event"] in conv.EVENTS


def test_shift_start_message_end_waits_for_audio(cfg):
    # robot just faster than the walker; the shift starts at the (longest) message end
    # (max_person_x = goal_x so that this late trigger still happens)
    sm, events, _, _, _ = simulate(cfg, {"trigger.shift_start": "message_end",
                                         "trigger.max_person_x": None}, v_h=0.55)
    ss = first(events, "shift_start")
    assert ss is not None
    assert ss["t"] == pytest.approx(first(events, "message_end")["t"], abs=DT + 1e-9)
    assert ss["t"] - first(events, "trigger")["t"] == pytest.approx(
        ENTRY["chime_to_message_s"] + ENTRY["duration_s"], abs=DT + 1e-9)


# ------------------------------------------------------------------ slower robot

@pytest.mark.parametrize("v_h", [0.8, 0.9, 1.0, 1.1, 1.2, 1.4])
def test_robot_not_faster_than_person_no_trigger(cfg, v_h):
    sm, events, rows, _, _ = simulate(cfg, v_h=v_h)
    assert sm.outcome == "no_trigger"
    assert "trigger" not in names(events) and "chime_onset" not in names(events)
    assert "stop" in names(events)
    assert sm.valid_auto is False
    assert max(r["robot_x"] for r in rows) <= cfg.get_path("robot.stop_x") + 1e-9


def test_slightly_faster_robot_incomplete(cfg):
    sm, events, rows, _, _ = simulate(cfg, PASS_OK, v_h=0.5)
    assert "trigger" in names(events)
    assert sm.outcome == "incomplete"
    assert "pass_complete" not in names(events)
    assert max(r["robot_x"] for r in rows) <= cfg.get_path("robot.stop_x") + 1e-9


# ------------------------------------------------------------------ safety

@pytest.mark.parametrize("side", ["R", "L"])
def test_person_steps_into_robot_path_safety_stop(cfg, side):
    # the person moves TOWARDS the robot's lane after the message
    walker = Walker(0.3, side, aside=-0.45, latency=0.3, lat_speed=0.6)
    sm, events, rows, cmds, states = simulate(cfg, PASS_OK, side=side, person=walker)
    ss = first(events, "safety_stop")
    assert ss is not None and ss["reason"] == "protected_zone"
    assert ss["edge_dist"] is not None
    assert sm.outcome == "safety_stop" and sm.valid_auto is False
    # emergency deceleration: speed falls by about dec_emergency * DT per step, then zero
    t_ss = ss["t"]
    after = [c.v for t, c in cmds if t >= t_ss - 1e-9]
    dec = cfg.get_path("robot.dec_emergency")
    for a, b in zip(after, after[1:]):
        assert b <= a + 1e-12
        assert a - b <= dec * DT + 1e-9
    assert after[-1] == 0.0
    # while braking the heading is only turned back parallel to the walls (w opposes yaw), never
    # further towards a wall; at rest w = 0 (bench test 2026-12-09, test_final_fix)
    yaw_at = {round(t, 6): yaw for t, _, _, yaw, _ in states}
    for t, c in cmds:
        if t >= t_ss - 1e-9:
            yaw = yaw_at.get(round(t - DT, 6), 0.0)
            assert c.w * yaw <= 1e-12, (t, c.w, yaw)
            if c.v == 0.0:
                assert c.w == 0.0
    # stimulus stopped: no audio marks after the safety stop
    for e in events:
        if e["event"] in ("message_onset", "t0", "message_end"):
            assert e["t"] <= t_ss + 1e-9


def test_stale_person_safety_stop(cfg):
    walker = Walker(0.3, "R")

    def frozen(t, events):
        p = walker(t, events)
        if t > 4.0:                    # tracker stops updating while the robot drives
            return PersonEstimate(walker.v_h * 4.0, 0.0, 4.0)
        return p

    sm, events, _, _, _ = simulate(cfg, PASS_OK, person=frozen)
    ss = first(events, "safety_stop")
    assert ss is not None and ss["reason"] == "person_stale"
    assert ss["t"] - 4.0 > cfg.get_path("safety.max_person_age_s") - 1e-9
    assert ss["t"] - 4.0 <= cfg.get_path("safety.max_person_age_s") + DT + 1e-9
    assert sm.outcome == "safety_stop"


def test_person_lost_safety_stop(cfg):
    walker = Walker(0.3, "R")
    sm, events, _, _, _ = simulate(cfg, PASS_OK, person=lambda t, ev: walker(t, ev)
                                   if t < 5.0 else None)
    assert first(events, "robot_start")["t"] < 5.0
    # None = no new estimate: the last one ages -> person_stale first
    ss = first(events, "safety_stop")
    assert ss is not None and ss["reason"] in ("person_stale", "person_lost")
    # never any estimate while moving -> person_lost
    cfg2 = cfg.copy()
    sm = PassStateMachine(cfg2, require_person=True)
    sm.start(0.0, request(), entry_for("I_R"))
    sm.step(0.05, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(1.2, 0.0, 0.05))   # robot_start
    assert sm.state == "APPROACH"
    sm._person = None                                                        # estimate gone
    _, ev = sm.step(0.10, (-2.0, 0.0, 0.0), 0.0, None)
    assert first(ev, "safety_stop")["reason"] == "person_lost"


def test_pose_lost_safety_stop(cfg):
    sm = PassStateMachine(cfg)
    sm.start(0.0, request(), entry_for("I_R"))
    sm.step(0.05, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(1.2, 0.0, 0.05))
    _, ev = sm.step(0.10, None, None, PersonEstimate(1.25, 0.0, 0.10))
    assert first(ev, "safety_stop")["reason"] == "pose_lost"


def test_wall_margin_safety_stop(cfg):
    sm = PassStateMachine(cfg)
    sm.start(0.0, request(), entry_for("I_R"))
    sm.step(0.05, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(1.2, 0.0, 0.05))
    half = cfg.get_path("corridor.width") / 2.0
    y = -(half - cfg.get_path("robot.width") / 2.0 - 0.01)     # 1 cm from the right wall
    _, ev = sm.step(0.10, (-1.9, y, 0.0), 0.5, PersonEstimate(1.25, 0.0, 0.10))
    assert first(ev, "safety_stop")["reason"] == "wall_margin"


# ------------------------------------------------------------------ catch trial

def test_catch_trial_robot_never_moves(cfg):
    sm, events, rows, cmds, states = simulate(cfg, trial_type="catch", v_h=1.0, message="A",
                                              side="L")
    assert sm.outcome == "catch_done" and sm.valid_auto is True
    assert all(c.v == 0.0 and c.w == 0.0 for _, c in cmds)
    assert all(s[1] == cfg.get_path("robot.start_x") for s in states)
    marks = sorted(e["x"] for e in events if e["event"] == "person_cross")
    assert marks == [0.0, 1.0, 2.0, 3.0, 4.0, 5.0] or marks == [1.0, 2.0, 3.0, 4.0, 5.0]
    for e in events:
        if e["event"] == "person_cross":
            assert e["t"] == pytest.approx(e["x"] / 1.0, abs=1e-6)
    for n in ("robot_start", "trigger", "chime_onset", "message_onset", "shift_start"):
        assert n not in names(events)
    assert first(events, "trial_start")["type"] == "catch"
    assert all(r["ref_y"] is None for r in rows)


def test_person_cross_marks_in_robot_trial(cfg):
    sm, events, _, _, _ = simulate(cfg, PASS_OK, v_h=0.3)
    marks = [e["x"] for e in events if e["event"] == "person_cross"]
    assert len(marks) == len(set(marks))
    assert 1.0 in marks and 2.0 in marks
    rs = first(events, "robot_start")
    assert rs["person_x"] >= cfg.get_path("trigger.start_trigger_x")
    assert rs["person_x"] - cfg.get_path("trigger.start_trigger_x") <= 0.3 * DT + 1e-9


# ------------------------------------------------------------------ geometry of the path

@pytest.mark.parametrize("overrides,v_h", [(PASS_OK, 0.3), (FAST_SIM, 0.5), ({}, 0.6)])
def test_left_right_mirror_images(cfg, overrides, v_h):
    _, ev_r, rows_r, _, st_r = simulate(cfg, overrides, side="R", v_h=v_h)
    _, ev_l, rows_l, _, st_l = simulate(cfg, overrides, side="L", v_h=v_h)
    assert len(rows_r) == len(rows_l)
    for a, b in zip(rows_r, rows_l):
        assert a["robot_x"] == pytest.approx(b["robot_x"], abs=1e-9)
        assert a["robot_y"] == pytest.approx(-b["robot_y"], abs=1e-9)
        assert a["robot_yaw"] == pytest.approx(-b["robot_yaw"], abs=1e-9)
        if a["ref_y"] is not None:
            assert a["ref_y"] == pytest.approx(-b["ref_y"], abs=1e-9)
    assert names(ev_r) == names(ev_l)


def test_path_repeatable_and_tracked(cfg):
    """Same inputs -> identical path; tracking error bounded (w limited to robot.max_w)."""
    runs = [simulate(cfg, PASS_OK, v_h=0.3)[2] for _ in range(3)]
    for rows in runs[1:]:
        assert [r["robot_y"] for r in rows] == [r["robot_y"] for r in runs[0]]
    rows = runs[0]
    max_w = cfg.get_path("robot.max_w")
    assert max(abs(r["cmd_w"]) for r in rows) <= max_w + 1e-12
    dev = max(abs(r["robot_y"] - r["ref_y"]) for r in rows if r["ref_y"] is not None)
    assert dev < 0.08
    offset = cfg.get_path("robot.offset")
    assert max(abs(r["robot_y"]) for r in rows) < offset + 0.03


def test_path_tracking_tight_when_turn_rate_suffices(cfg):
    sm, _, rows, _, _ = simulate(cfg, dict(PASS_OK, **{"robot.shift_duration": 2.5,
                                                       "robot.return_duration": 2.5}), v_h=0.25)
    dev = max(abs(r["robot_y"] - r["ref_y"]) for r in rows if r["ref_y"] is not None)
    assert dev < 0.02


# ------------------------------------------------------------------ trigger accuracy, limits

SWEEP = [({}, vh) for vh in (0.3, 0.4, 0.5, 0.6, 0.65)] + \
        [(PASS_OK, vh) for vh in (0.2, 0.3, 0.45, 0.6)] + \
        [(FAST_SIM, vh) for vh in (0.3, 0.5, 0.7, 0.9, 1.0)] + \
        [({"robot.v_robot": 0.6}, vh) for vh in (0.2, 0.35, 0.5)] + \
        [({"robot.v_robot_limit": 1.5, "robot.v_robot": 1.5, "robot.acc_v": 1.0}, vh)
         for vh in (0.6, 1.0, 1.3)]


@pytest.mark.parametrize("overrides,v_h", SWEEP)
def test_trigger_accuracy_speed_limit_and_stop_x(cfg, overrides, v_h):
    sm, events, rows, cmds, states = simulate(cfg, overrides, v_h=v_h)
    trig = first(events, "trigger")
    gap = sm.trigger_gap
    if trig is not None:
        assert gap - 0.15 <= trig["gap"] <= gap + 1e-9
        assert trig["person_x"] < sm.max_person_x       # never after the walk is over
    limit = sm.v_limit
    assert max(c.v for _, c in cmds) <= limit + 1e-12
    assert max(c.v for _, c in cmds) <= sm.v_cruise + 1e-12
    stop_x = sm.stop_x
    assert max(s[1] for s in states) <= stop_x + 1e-9
    assert sm.outcome in ("completed", "incomplete", "no_trigger", "safety_stop")
    assert first(events, "trial_end")["outcome"] == sm.outcome


@pytest.mark.parametrize("lag,tol", [(0.1, 0.02), (0.2, 0.02), (0.3, 0.04), (0.5, 0.08)])
def test_stop_x_with_lagging_robot(cfg, lag, tol):
    """A robot that follows the command with a first-order lag: the stop_x cap plans with the
    MEASURED speed when it is above the command, so the overshoot stays small even without a
    look-ahead (before: 0.10 m at lag 0.3 s, 0.25 m at 0.5 s); the look-ahead reduces it more."""
    _, _, _, _, st0 = simulate(cfg, PASS_OK, v_h=0.3, lag=lag)
    _, _, _, _, st1 = simulate(cfg, PASS_OK, v_h=0.3, lag=lag,
                               sm_kwargs={"brake_lookahead_s": lag})
    stop_x = cfg.get_path("robot.stop_x")
    assert max(s[1] for s in st0) <= stop_x + tol
    assert max(s[1] for s in st1) <= max(s[1] for s in st0) + 1e-9


def test_v_robot_above_limit_is_refused(cfg):
    sm = PassStateMachine(cfg)
    ev = sm.start(0.0, request(overrides={"robot.v_robot": 0.95}), entry_for("I_R"))
    assert names(ev) == ["trial_request", "abort", "trial_end"]
    assert ev[1]["reason"] == "request_invalid"
    assert ev[2]["outcome"] == "abort" and ev[2]["valid_auto"] is False


@pytest.mark.parametrize("bad", [
    {"side": "X"}, {"message": "Q"}, {"walk_index": None}, {"walk_index": 0},
    {"stimulus_id": "A_L"}, {"type": "other"}, {"trial_id": ""},
    {"overrides": {"robot.no_such_key": 1}}, {"overrides": "robot.v_robot=1"}])
def test_invalid_requests(cfg, bad):
    sm = PassStateMachine(cfg)
    ev = sm.start(0.0, request(**bad), entry_for("I_R"))
    assert "abort" in names(ev) and first(ev, "abort")["reason"] == "request_invalid"
    assert sm.outcome == "abort" and sm.ended
    cmd, _ = sm.step(0.1, (-2.0, 0.0, 0.0), 0.0, None)
    assert cmd == Command(0.0, 0.0, True)


def test_missing_entry_in_log_mode_falls_back_but_is_invalid(cfg):
    sm, events, _, _, _ = simulate(cfg, PASS_OK, v_h=0.3, entry=None)
    assert sm.outcome == "completed"
    assert sm.valid_auto is False
    assert first(events, "trial_start")["params"]["stimulus_fallback"] is True


def test_override_is_applied_per_trial(cfg):
    sm, events, _, cmds, _ = simulate(cfg, v_h=0.3,
                                      req_kw={"overrides": {"robot.v_robot": 0.5}})
    assert max(c.v for _, c in cmds) <= 0.5 + 1e-12
    assert first(events, "trial_start")["params"]["v_cruise"] == pytest.approx(0.5)
    assert cfg.get_path("robot.v_robot") == pytest.approx(0.8)   # base config untouched


# ------------------------------------------------------------------ operator, manual, timeout

def test_operator_abort_and_zero_tail(cfg):
    def act(t, sm):
        if abs(t - 6.0) < 1e-6:
            return sm.abort(t, "joystick", "joy buttons")
        return []

    sm, events, rows, cmds, _ = simulate(cfg, PASS_OK, v_h=0.3, actions=act)
    ab = first(events, "abort")
    assert ab["reason"] == "joystick"
    assert sm.outcome == "abort" and sm.valid_auto is False
    t_end = first(events, "trial_end")["t"]
    tail = [(t, c) for t, c in cmds if t > t_end]
    assert tail, "no zero tail"
    assert all(c.v == 0.0 and c.w == 0.0 for _, c in tail)
    pub = [t for t, c in tail if c.publish]
    assert pub and max(pub) - t_end < 0.5 + 1e-9
    assert tail[-1][1].publish is False and sm.state == "IDLE"


def test_idle_does_not_publish(cfg):
    sm = PassStateMachine(cfg)
    cmd, ev = sm.step(1.0, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(0.0, 0.0, 1.0))
    assert cmd.publish is False and ev == []
    assert sm.abort(1.0) == [] and sm.manual_trigger(1.0) == []


@pytest.mark.parametrize("with_person", [True, False])
def test_manual_wizard_of_oz_trigger(cfg, with_person):
    over = dict(PASS_OK, **{"trigger.mode": "manual"})
    presses = {3.0: "start", 5.0: "message"}

    def act(t, sm):
        for tp in presses:
            if abs(t - tp) < 1e-6:
                return sm.manual_trigger(t)
        return []

    walker = Walker(0.3, "R")
    person = walker if with_person else (lambda t, ev: walker(t, ev) if False else None)
    sm, events, rows, cmds, _ = simulate(cfg, over, v_h=0.3, actions=act, person=person,
                                         sm_kwargs={"require_person": with_person})
    rs = first(events, "robot_start")
    tr = first(events, "trigger")
    assert rs["t"] == pytest.approx(3.0) and tr["t"] == pytest.approx(5.0)
    assert tr["mode"] == "manual"
    if with_person:
        assert tr["gap"] is not None
    else:
        assert tr["gap"] is None
        assert first(events, "trial_start")["params"]["controller"]["require_person"] is False
    assert sm.outcome in ("incomplete", "completed")


def test_manual_trigger_ignored_in_auto_mode(cfg):
    sm = PassStateMachine(cfg)
    sm.start(0.0, request(), entry_for("I_R"))
    sm.step(0.05, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(0.0, 0.0, 0.05))
    assert sm.manual_trigger(0.1) == []
    assert sm.state == "WAIT_PERSON"


def test_wait_person_timeout_without_person(cfg):
    sm, events, _, cmds, _ = simulate(cfg, person=lambda t, ev: None)
    ab = first(events, "abort")
    assert ab["reason"] == "timeout" and ab.get("detail") == "person_lost"
    assert sm.outcome == "timeout"
    assert ab["t"] == pytest.approx(cfg.get_path("trigger.person_lost_timeout_s"), abs=DT + 1e-9)
    assert all(c.v == 0.0 for _, c in cmds)


def test_trial_timeout(cfg):
    # person never reaches start_trigger_x (stands at 0.5) -> whole-trial timeout
    sm, events, _, _, _ = simulate(cfg, person=lambda t, ev: PersonEstimate(0.5, 0.0, t))
    assert sm.outcome == "timeout"
    assert first(events, "abort")["reason"] == "timeout"
    assert first(events, "trial_end")["t"] == pytest.approx(
        cfg.get_path("trigger.trial_timeout_s"), abs=1.5)


# ------------------------------------------------------------------ audio inside the machine

class RaisingPlayer(object):
    mode = "aplay"

    def play_stimulus(self, entry):
        raise OSError("no such device")

    def timing(self):
        return None

    def stop(self):
        pass


def test_audio_failure_logged_trial_continues_invalid(cfg):
    walker = Walker(0.3, "R", react_to="trigger", latency=1.1)
    sm, events, _, _, _ = simulate(cfg, PASS_OK, v_h=0.3, person=walker,
                                   sm_kwargs={"audio": RaisingPlayer()})
    err = first(events, "audio_error")
    assert err is not None and "no such device" in err["reason"]
    assert first(events, "shift_start") is not None        # robot path unchanged
    assert sm.outcome == "completed" and sm.valid_auto is False
    assert "audio error" in sm.invalid_reasons


def test_placeholder_on_real_audio_is_invalid(cfg):
    class LogAsAplay(object):
        mode = "aplay"

        def __init__(self, sm_ref):
            self.sm_ref = sm_ref
            self.inner = None

        def play_stimulus(self, entry):
            self.inner = AudioPlayer("log", clock=lambda: self.sm_ref[0]._now)
            return self.inner.play_stimulus(entry)

        def timing(self):
            return self.inner.timing() if self.inner else None

        def stop(self):
            pass

    ref = [None]
    player = LogAsAplay(ref)
    sm = PassStateMachine(cfg, audio=player)
    ref[0] = sm
    ev = sm.start(0.0, request(), entry_for("I_R"), placeholder=True)
    assert first(ev, "trial_start")["params"]["stimulus_placeholder"] is True
    assert any("placeholder" in r for r in sm.invalid_reasons)


# ------------------------------------------------------------------ helpers

def test_odom_pose_tracker_rotated_odom_frame():
    tr = OdomPoseTracker()
    # odom frame rotated by 90 deg and shifted; robot drives 1 m forward and turns 0.1 rad
    tr.reset((-2.0, 0.0, 0.0), (5.0, 3.0, math.pi / 2))
    p = tr.update((5.0, 4.0, math.pi / 2 + 0.1))
    assert p[0] == pytest.approx(-1.0) and p[1] == pytest.approx(0.0, abs=1e-12)
    assert p[2] == pytest.approx(0.1)
    p = tr.update((5.0 - math.sin(0.1), 4.0 + math.cos(0.1), math.pi / 2 + 0.1))
    assert p[0] == pytest.approx(-1.0 + math.cos(0.1))
    assert p[1] == pytest.approx(math.sin(0.1))
    d = tr.fuse_wall(0.0, 0.0, 0.5)
    assert d[0] == pytest.approx(-math.sin(0.1) / 2) and d[1] == pytest.approx(-0.05)
    p = tr.pose
    assert p[1] == pytest.approx(math.sin(0.1) / 2) and p[2] == pytest.approx(0.05)


def test_odom_tracker_without_reset_returns_none():
    tr = OdomPoseTracker()
    assert tr.update((0.0, 0.0, 0.0)) is None
    assert tr.fuse_wall(0.0, 0.0, 0.2) is None


def test_person_to_corridor_and_wrap():
    x, y = person_to_corridor(2.0, 0.5, (1.0, -0.5, math.pi / 2))
    assert x == pytest.approx(0.5) and y == pytest.approx(1.5)
    assert wrap_angle(3 * math.pi) == pytest.approx(-math.pi)
    assert wrap_angle(0.3) == pytest.approx(0.3)


def test_state_message(cfg):
    sm = PassStateMachine(cfg)
    sm.start(0.0, request(), entry_for("I_R"))
    sm.step(0.05, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(0.1, 0.02, 0.0))
    msg = sm.state_message(0.05)
    assert msg["state"] == "WAIT_PERSON" and msg["trial_id"] == "P001_B1_T01"
    assert msg["robot"][:3] == [-2.0, 0.0, 0.0]
    assert msg["person"][2] == pytest.approx(0.05)


def test_robot_runtime_sources_are_python38_compatible(repo_root):
    for rel in ("src/hearing_pass/trial_logic.py", "src/hearing_pass/audio.py",
                "scripts/pass_controller.py"):
        path = os.path.join(repo_root, rel)
        with open(path, "rb") as f:
            src = f.read()
        assert b"\r\n" not in src, rel
        text = src.decode("utf-8")
        tree = ast.parse(text, feature_version=(3, 8))
        if hasattr(ast, "Match"):
            assert not any(isinstance(n, ast.Match) for n in ast.walk(tree)), rel
        for bad in ("removeprefix", "removesuffix", "np.random.default_rng",
                    "| None", "list[", "dict[", "tuple["):
            assert bad not in text, (rel, bad)
    with open(os.path.join(repo_root, "scripts/pass_controller.py")) as f:
        assert f.readline().startswith("#!/usr/bin/env python3")


# ------------------------------------------------------------------ review fixes (FIX-T4)

def _manifest():
    stimuli = pytest.importorskip("hearing_pass.stimuli")
    try:
        return stimuli.load_manifest(check_files=True)
    except Exception as exc:  # manifest owned by T3
        pytest.skip("manifest not loadable: %s" % exc)


class GoalStopper(object):
    """Walker that stops at the goal line and stays there; ``bias`` = LiDAR estimate offset
    along x (negative: the estimate is the participant's back, short of the true centre)."""

    def __init__(self, v_h, goal=5.0, bias=0.0, stop_at=None):
        self.v_h, self.goal, self.bias = v_h, goal, bias
        self.stop_at = goal if stop_at is None else stop_at

    def __call__(self, t, events):
        return PersonEstimate(min(self.v_h * t, self.stop_at) + self.bias, 0.0, t)


def test_catch_trial_ends_when_estimate_stays_short_of_goal(cfg):
    # participant stops AT the goal line; the estimate is 0.1 m short (cluster = their back)
    sm, events, _, _, _ = simulate(cfg, trial_type="catch", message="A", side="L",
                                   person=GoalStopper(1.0, bias=-0.1))
    assert sm.outcome == "catch_done" and sm.valid_auto is True
    end = first(events, "trial_end")["t"]
    margin = 0.3                                     # default trigger.catch_end_margin
    t_zone = 5.0 - margin + 0.1                      # estimate reaches goal - margin
    assert end == pytest.approx(t_zone + sm.catch_settle_s, abs=DT + 1e-9)
    assert end < 10.0                                # not the 40 s trial timeout
    assert first(events, "abort") is None


def test_catch_trial_does_not_end_early_when_person_walks_on(cfg):
    sm, events, _, _, _ = simulate(cfg, trial_type="catch", message="P", side="R", v_h=1.0)
    assert first(events, "trial_end")["t"] == pytest.approx(5.0, abs=DT + 1e-9)
    assert 5.0 in [e["x"] for e in events if e["event"] == "person_cross"]


def test_catch_trial_person_stopping_far_from_goal_is_not_done(cfg):
    sm = PassStateMachine(cfg)
    sm.start(0.0, request(trial_type="catch", message="A", side="L"), None)
    for k in range(1, 80):                           # stands at 4.0 for 4 s
        t = k * DT
        _, ev = sm.step(t, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(4.0, 0.0, t))
        assert "trial_end" not in names(ev)


def test_no_message_after_the_person_reached_the_goal(cfg):
    """Person (1.0 m/s) faster than the robot stops at the goal and waits: the robot stops
    approaching, never plays the message, never drives up to the standing participant."""
    sm, events, rows, cmds, states = simulate(cfg, person=GoalStopper(1.0), t_max=60.0)
    n = names(events)
    assert "trigger" not in n and "chime_onset" not in n and "safety_stop" not in n
    assert sm.outcome == "no_trigger" and sm.valid_auto is False
    assert any("max_person_x" in r for r in sm.invalid_reasons)
    t_halt = float(cfg.get_path("trigger.max_person_x")) / 1.0     # person crosses max_person_x
    after = [st for st in states if st[0] >= t_halt + 1.2]
    assert after and all(abs(st[4]) < 1e-9 for st in after)       # at rest ~1 s after the halt
    gap_end = 5.0 - states[-1][1]
    assert gap_end > 3.0                                           # stayed far behind


def test_max_person_x_from_config(cfg):
    c = cfg.copy()
    c.set_path("trigger.max_person_x", 2.5, create=True)
    sm, events, _, _, _ = simulate(c, PASS_OK, v_h=0.4)
    tr = first(events, "trigger")
    assert tr is None or tr["person_x"] < 2.5
    assert first(events, "trial_start")["params"]["max_person_x"] == 2.5


def test_manual_trigger_refused_after_goal(cfg):
    over = {"trigger.mode": "manual"}

    def act(t, sm):
        if abs(t - 1.0) < 1e-6 or abs(t - 6.0) < 1e-6:
            return sm.manual_trigger(t)
        return []

    sm, events, _, _, _ = simulate(cfg, over, person=GoalStopper(1.0), actions=act)
    assert "robot_start" in names(events) and "trigger" not in names(events)
    assert sm.outcome == "no_trigger"


def test_pose_lost_in_stop_with_zero_command_does_not_crash(cfg):
    """STOP, command already 0, robot still rolling (drive lag), odometry gone -> no exception;
    zero commands until the settle timer ends the trial."""
    sm = PassStateMachine(cfg)
    sm.start(0.0, request(), entry_for("I_R"))
    x, v, t = -2.0, 0.0, 0.0
    lag = 0.3
    walker = Walker(1.0, "R")
    while sm.running and not (sm.state == "STOP" and sm.v_cmd == 0.0) and t < 30:
        t = round(t + DT, 10)
        cmd, _ = sm.step(t, (x, 0.0, 0.0), v, walker(t, []))
        v += (cmd.v - v) * min(1.0, DT / lag)
        x += v * DT
    assert sm.state == "STOP" and sm.v_cmd == 0.0 and v > 0.05
    out = []
    for k in range(1, 40):
        cmd, ev = sm.step(t + k * DT, None, None, walker(t + k * DT, []))
        out += ev
        assert cmd.v == 0.0 and cmd.w == 0.0
        if not sm.running:
            break
    assert first(out, "trial_end")["outcome"] == "no_trigger"
    assert first(out, "stop")["robot_x"] is None


@pytest.mark.parametrize("ov", [
    {"robot.v_robot_limit": 1.5, "robot.v_robot": 1.5},
    {"robot.v_robot_limit": 1.5},
    {"safety.front": 0.0, "safety.side": 0.0},
    {"safety.max_person_age_s": 100.0},
    {"safety": {"side": 0.0}},
    {"robot.dec_emergency": 0.05},
    {"robot.stop_x": 7.0},
    {"robot.wall_margin_min": 0.0},
    {"corridor.width": 3.0},
])
def test_request_cannot_change_the_safety_envelope(cfg, ov):
    sm = PassStateMachine(cfg)
    ev = sm.start(0.0, request(overrides=ov), entry_for("I_R"))
    assert names(ev) == ["trial_request", "abort", "trial_end"], ev
    assert ev[1]["reason"] == "request_invalid"


def test_safety_overrides_need_node_permission_and_ceiling_is_base(cfg):
    sm = PassStateMachine(cfg, allow_safety_overrides=True)
    ev = sm.start(0.0, request(overrides={"safety.front": 0.9}), entry_for("I_R"))
    assert "trial_start" in names(ev)
    sm = PassStateMachine(cfg, allow_safety_overrides=True)
    ev = sm.start(0.0, request(overrides={"robot.v_robot_limit": 1.5, "robot.v_robot": 1.5}),
                  entry_for("I_R"))
    assert first(ev, "abort")["reason"] == "request_invalid"
    assert "0.800" in first(ev, "abort")["detail"]
    # a node-level (base config) change is the way to raise the ceiling
    from hearing_pass.config import apply_overrides
    base = apply_overrides(cfg, {"robot.v_robot_limit": 1.0})
    sm = PassStateMachine(base)
    ev = sm.start(0.0, request(overrides={"robot.v_robot": 1.0}), entry_for("I_R"))
    assert "trial_start" in names(ev) and sm.v_cruise == pytest.approx(1.0)


def test_dec_emergency_below_dec_v_refused(cfg):
    from hearing_pass.config import apply_overrides
    base = apply_overrides(cfg, {"robot.dec_emergency": 0.5})
    sm = PassStateMachine(base)
    ev = sm.start(0.0, request(), entry_for("I_R"))
    assert first(ev, "abort")["reason"] == "request_invalid"
    assert "dec_emergency" in first(ev, "abort")["detail"]


@pytest.mark.parametrize("third_press", [False, True])
def test_wizard_of_oz_without_person_completes_the_pass(cfg, third_press):
    presses = [1.0, 3.0] + ([7.0] if third_press else [])

    def act(t, sm):
        for tp in presses:
            if abs(t - tp) < 1e-6:
                return sm.manual_trigger(t)
        return []

    sm, events, rows, _, states = simulate(cfg, {"trigger.mode": "manual"},
                                           person=lambda t, ev: None, actions=act,
                                           sm_kwargs={"require_person": False})
    pc = first(events, "pass_complete")
    assert pc is not None and sm.outcome == "completed" and sm.valid_auto is True
    if third_press:
        assert pc["mode"] == "manual" and pc["t"] == pytest.approx(7.0)
    else:
        assert pc["mode"] == "fixed_x"
        assert pc["robot_x"] >= cfg.get_path("corridor.goal_x") + \
            cfg.get_path("robot.ahead_margin") - 1e-9
    # the robot left the wall lane: it is returning to the centre line at the end
    lane = abs(conv.lane_y("R", cfg.get_path("robot.offset")))
    assert abs(states[-1][2]) < lane - 0.1
    assert max(st[1] for st in states) <= cfg.get_path("robot.stop_x") + 1e-9


def test_person_estimates_from_before_the_trial_are_ignored(cfg):
    sm = PassStateMachine(cfg, person_holdoff_s=0.15)
    sm.start(10.0, request(), entry_for("I_R"))
    # last pre-trial estimate, still 'fresh', already past start_trigger_x
    _, ev = sm.step(10.05, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(1.5, 0.0, 9.95))
    assert "robot_start" not in names(ev) and sm.state == "WAIT_PERSON"
    _, ev = sm.step(10.10, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(1.5, 0.0, 10.10))  # in holdoff
    assert "robot_start" not in names(ev)
    _, ev = sm.step(10.20, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(1.5, 0.0, 10.20))
    assert "robot_start" in names(ev)
    assert sm.n_rejected_early == 2


def test_future_stamped_person_is_rejected_and_stops_the_robot(cfg):
    walker = Walker(0.3, "R")

    def ahead(t, ev):
        p = walker(t, ev)
        return p if t < 4.0 else PersonEstimate(p.x, p.y, t + 0.5)   # clock jumps ahead

    sm, events, _, _, _ = simulate(cfg, PASS_OK, person=ahead)
    ss = first(events, "safety_stop")
    assert ss is not None and ss["reason"] == "person_stale"
    assert ss["t"] <= 4.0 + cfg.get_path("safety.max_person_age_s") + DT + 1e-9
    assert first(events, "trial_end")["rejected_person_estimates"]["future_stamp"] > 0


def test_fail_ends_the_trial_at_once_with_zero_tail(cfg):
    sm = PassStateMachine(cfg)
    sm.start(0.0, request(), entry_for("I_R"))
    sm.step(0.05, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(1.2, 0.0, 0.05))
    sm.step(0.10, (-1.99, 0.0, 0.0), 0.05, PersonEstimate(1.25, 0.0, 0.10))
    ev = sm.fail(0.12, "IOError: disk full")
    assert names(ev) == ["abort", "trial_end"]
    assert ev[0]["reason"] == "controller_error" and ev[1]["outcome"] == "abort"
    assert sm.fail(0.13, "again") == []
    cmd, _ = sm.step(0.15, None, None, None)
    assert cmd == Command(0.0, 0.0, True)
    cmd, _ = sm.step(0.7, None, None, None)
    assert cmd.publish is False and sm.state == "IDLE"
    # an abort already in progress keeps its outcome, no second abort event
    sm = PassStateMachine(cfg)
    sm.start(0.0, request(), entry_for("I_R"))
    sm.abort(0.05, "joystick")
    ev = sm.fail(0.06, "shutdown", "operator")
    assert names(ev) == ["trial_end"] and ev[0]["outcome"] == "abort"


# ---- path identity across stimuli (the robot path must not depend on the message)

def _path_signature(rows):
    return [(round(r["robot_x"], 9), round(abs(r["robot_y"]), 9)) for r in rows]


@pytest.mark.parametrize("overrides,v_h", [({}, 0.55), ({}, 0.4), (PASS_OK, 0.3),
                                           ({"trigger.shift_start": "t0"}, 0.5),
                                           ({"trigger.shift_start": 0.3}, 0.5)])
def test_robot_path_identical_for_every_stimulus(cfg, overrides, v_h):
    m = _manifest()
    entries = list(m.stimuli.values())
    sigs, delays, outcomes = {}, set(), set()
    for sid, e in m.stimuli.items():
        msg, side = sid.split("_")
        # a walker that does not react: only the robot is compared
        sm, events, rows, _, _ = simulate(cfg, overrides, side=side, message=msg, entry=e,
                                          person=Walker(v_h, side, aside=0.0),
                                          sm_kwargs={"stimuli": entries})
        sigs[sid] = _path_signature(rows)
        outcomes.add(sm.outcome)
        tr, ss = first(events, "trigger"), first(events, "shift_start")
        if tr is not None and ss is not None:
            delays.add(round(ss["t"] - tr["t"], 9))
    ref = sigs["P_R"]
    for sid, sig in sigs.items():
        assert sig == ref, sid
    assert len(outcomes) == 1 and len(delays) <= 1


def test_shift_delay_uses_the_whole_stimulus_set():
    ents = [{"chime_to_message_s": 0.6, "word_end_s": 1.2, "duration_s": 1.4},
            {"chime_to_message_s": 0.6, "word_end_s": 1.5, "duration_s": 1.6}]
    assert shift_delay("trigger", ents[0], ents)[0] == 0.0
    assert shift_delay("t0", ents[0], ents)[0] == pytest.approx(2.1)
    assert shift_delay("message_end", ents[0], ents)[0] == pytest.approx(2.2)
    assert shift_delay(0.25, ents[0], ents)[0] == pytest.approx(0.85)
    d, notes = shift_delay("message_end", ents[0], None)
    assert d == pytest.approx(2.0) and notes


@pytest.mark.xfail(strict=False, reason=(
    "shipped geometry (robot.v_robot 0.8 <= person_sim.v_h 1.0, 5 m section, stop_x 6.8) "
    "cannot overtake a normal walker: team decision pending after the robot speed is measured "
    "(docs/reference/T4.md, finding 1)"))
def test_shipped_config_gives_a_valid_pass_for_every_stimulus(cfg):
    """T4 acceptance under the SHIPPED config and manifest: every stimulus at person_sim.v_h
    completes the pass, and t0 + analysis.b1_window_s falls inside the walk (before goal_x)."""
    m = _manifest()
    entries = list(m.stimuli.values())
    v_h = cfg.get_path("person_sim.v_h")
    goal = cfg.get_path("corridor.goal_x")
    b1w = cfg.get_path("analysis.b1_window_s")
    for sid, e in m.stimuli.items():
        msg, side = sid.split("_")
        sm, events, _, _, _ = simulate(cfg, None, side=side, message=msg, entry=e, v_h=v_h,
                                       sm_kwargs={"stimuli": entries})
        assert sm.outcome == "completed", (sid, sm.outcome)
        t0 = first(events, "t0")["t"]
        assert v_h * (t0 + b1w) < goal, sid


# ---- helpers added by the review

def test_pose_history_interpolates_at_the_measurement_time():
    h = PoseHistory(keep_s=1.0, max_back_s=0.5)
    assert h.at(1.0) is None
    h.add(10.0, (0.0, 0.0, 0.0))
    h.add(10.1, (0.08, 0.02, 0.1))
    h.add(10.2, (0.16, 0.06, 0.2))
    p = h.at(10.15)
    assert p[0] == pytest.approx(0.12) and p[1] == pytest.approx(0.04)
    assert p[2] == pytest.approx(0.15)
    assert h.at(10.5) == (0.16, 0.06, 0.2)           # newer than the newest -> newest
    assert h.at(9.7) == (0.0, 0.0, 0.0)              # within max_back of the oldest
    assert h.at(9.0) is None
    h.add(5.0, (1.0, 1.0, 1.0))                      # time went backwards: restart
    assert len(h) == 1
    g = PoseHistory()
    g.add(0.0, (0.0, 0.0, math.pi - 0.05))
    g.add(1.0, (0.0, 0.0, -math.pi + 0.05))
    assert abs(wrap_angle(g.at(0.5)[2] - math.pi)) < 1e-9   # yaw interpolated across +-pi
    for k in range(40):                              # old samples are dropped (keep_s)
        g.add(1.0 + 0.1 * (k + 1), (0.0, 0.0, 0.0))
    assert len(g) <= 12


def test_base_link_person_transformed_with_pose_at_stamp():
    """Robot at 0.8 m/s, scan 0.2 s old: the stamp-time pose gives the true person x, the
    current pose would be 0.16 m off."""
    h = PoseHistory()
    for k in range(11):
        t = 10.0 + 0.05 * k
        h.add(t, (0.8 * 0.05 * k, 0.0, 0.0))
    person_true_x = 2.0
    stamp = 10.3
    rel = person_true_x - h.at(stamp)[0]             # what the LiDAR measured at the stamp
    x_stamp, _ = person_to_corridor(rel, 0.0, h.at(stamp))
    x_now, _ = person_to_corridor(rel, 0.0, h.at(10.5))
    assert x_stamp == pytest.approx(person_true_x)
    assert x_now - person_true_x == pytest.approx(0.16)


def test_joystick_monitor_held_button_and_edges():
    j = JoyAbortMonitor()
    assert joy_abort_pressed([0, 0, 0, 0, 1]) and not joy_abort_pressed([0, 0, 0, 0, 0, 1])
    assert not joy_abort_pressed([])
    assert j.update([0, 0, 0, 0, 1]) is True and j.held
    assert j.update([0, 0, 0, 0, 1]) is False and j.held      # still held: no new edge
    assert j.update([0, 0, 0, 0, 0]) is False and not j.held
    assert j.update([1]) is True


def test_start_placement_check(cfg):
    expected = cfg.get_path("corridor.start_x") - cfg.get_path("robot.start_x")
    assert start_placement_problem(expected, cfg, 0.3) is None
    assert start_placement_problem(expected + 1.0, cfg, 0.3) is None   # behind its mark: safe
    prob = start_placement_problem(expected - 0.5, cfg, 0.3)
    assert prob and "ahead of its start mark" in prob
    assert "no fresh person" in start_placement_problem(None, cfg, 0.3)


def test_pass_controller_is_executable_in_git(repo_root):
    import subprocess
    try:
        out = subprocess.check_output(["git", "ls-files", "-s", "scripts/pass_controller.py"],
                                      cwd=repo_root).decode().strip()
    except Exception as exc:
        pytest.skip("git not available: %s" % exc)
    if not out:
        pytest.skip("scripts/pass_controller.py is not in the git index yet")
    assert out.split()[0] == "100755", out
