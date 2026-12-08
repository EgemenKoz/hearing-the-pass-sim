"""Tests of hearing_pass.kinematic_model (acceptance of IMPLEMENTATION_TASKS T1 with EXPLICIT
parameters, plus slow-robot and corridor-frame cases)."""
import inspect
import math

import numpy as np
import pytest

from hearing_pass import conventions as conv
from hearing_pass.config import apply_overrides
from hearing_pass.kinematic_model import (message_times, shift_start_time, simulate_from_config,
                                          simulate_pass)

# Explicit acceptance parameters (protocol section 3 / T1), not config defaults.
ACCEPT = dict(h0=3.0, acc_v=1.0, v_robot=1.5, trigger_gap=2.0, ahead_margin=1.1,
              robot_length=0.70, robot_width=0.47, person_radius=0.25,
              offset=0.95, shift_duration=1.5, return_duration=1.5, dec_v=0.8,
              corridor_width=2.7)


# stimulus timing used with the config (test input, same as tests/test_trial_logic.py)
ENTRY = {"id": "I_R", "file": "I_R.wav", "chime_file": "chime.wav", "chime_to_message_s": 0.6,
         "word_end_s": 1.2, "duration_s": 1.6}


def run(**kw):
    p = dict(ACCEPT)
    p.update(kw)
    return simulate_pass(**p)


def test_acceptance_v_h_1_0():
    s = run(v_h=1.0).summary
    assert s["outcome"] == "completed"
    assert s["t_pass_complete"] == pytest.approx(10.4, abs=0.2)
    assert s["person_x_pass_complete"] == pytest.approx(13.4, abs=0.2)
    assert s["message_to_pass_s"] == pytest.approx(6.2, abs=0.1)     # protocol table
    assert s["person_walked_pass_complete"] == pytest.approx(10.4, abs=0.2)


def test_acceptance_v_h_1_2():
    s = run(v_h=1.2).summary
    assert s["outcome"] == "completed"
    assert s["t_pass_complete"] == pytest.approx(17.4, abs=0.2)
    assert s["message_to_pass_s"] == pytest.approx(10.3, abs=0.1)


@pytest.mark.parametrize("v_h,t_exp,walk_exp", [(0.8, 7.5, 6.0), (1.3, 26.1, 33.9)])
def test_protocol_table_rows(v_h, t_exp, walk_exp):
    s = run(v_h=v_h).summary
    assert s["t_pass_complete"] == pytest.approx(t_exp, abs=0.1)
    assert s["person_walked_pass_complete"] == pytest.approx(walk_exp, abs=0.2)


def test_acceptance_slow_robot_never_completes():
    r = run(v_h=1.0, v_robot=0.8)
    s = r.summary
    assert s["completed"] is False
    assert s["t_pass_complete"] is None and s["person_x_pass_complete"] is None
    assert s["message_to_pass_s"] is None
    assert s["outcome"] == "no_trigger"        # h0 = 3 > trigger_gap and the gap only grows
    assert "robot_not_faster" in s["flags"]
    assert s["required_length"] is None        # never stops without stop_x


def test_equal_speed_never_completes():
    s = run(v_h=1.5, v_robot=1.5).summary
    assert s["completed"] is False and s["t_pass_complete"] is None


def test_slow_robot_triggered_but_incomplete():
    # person starts within the trigger gap, robot slower: trigger at t = 0, never completes
    s = run(v_h=1.0, v_robot=0.8, h0=1.5).summary
    assert s["triggered"] is True and s["t_trigger"] == 0.0
    assert s["outcome"] == "incomplete"


def test_trigger_gap_exact():
    r = run(v_h=1.0)
    s = r.summary
    assert s["person_x_trigger"] - s["robot_x_trigger"] == pytest.approx(2.0, abs=1e-9)
    assert s["t_trigger"] == pytest.approx(4.25, abs=1e-9)


def test_lateral_and_clearances():
    r = run(v_h=1.0, side="R")
    a, s = r.arrays, r.summary
    # holds the lane at the pass, back on the centre line at the end
    i = int(np.argmin(np.abs(a["t"] - s["t_pass_complete"])))
    assert a["robot_y"][i] == pytest.approx(-0.95, abs=1e-6)
    assert a["robot_y"][-1] == pytest.approx(0.0, abs=1e-9)
    # person on the centre line, robot at 0.95: 0.95 - 0.235 - 0.25 = 0.465
    assert s["min_edge_dist"] == pytest.approx(0.465, abs=0.01)
    # wall: static 1.35 - 0.95 - 0.235 = 0.165, heading swing makes it smaller but positive
    assert 0.0 < s["min_wall_clearance"] <= 0.165 + 1e-9
    assert s["return_complete"] is True
    assert s["required_length"] == pytest.approx(s["robot_x_stop"] + 0.70)
    assert s["robot_x_stop"] >= s["x_shift_end"]


def test_mirror_L_R():
    rr = run(v_h=1.0, side="R")
    rl = run(v_h=1.0, side="L")
    assert np.allclose(rr.arrays["robot_y"], -rl.arrays["robot_y"])
    assert np.allclose(rr.arrays["robot_x"], rl.arrays["robot_x"])
    assert rr.summary["min_edge_dist"] == pytest.approx(rl.summary["min_edge_dist"])


def test_robot_speed_stays_v_robot_during_shift():
    r = run(v_h=1.0)
    a, s = r.arrays, r.summary
    m = (a["robot_x"] >= s["x_shift_start"]) & (a["robot_x"] <= s["x_shift_end"])
    assert m.any()
    assert np.allclose(a["robot_v"][m], 1.5)


def test_shift_start_options():
    t = message_times(4.0, chime_to_message_s=0.6, word_end_s=1.1, message_duration_s=1.6)
    assert t["message_onset"] == pytest.approx(4.6)
    assert shift_start_time("trigger", t) == 4.0
    assert shift_start_time("t0", t) == pytest.approx(5.7)
    assert shift_start_time("message_end", t) == pytest.approx(6.2)
    assert shift_start_time(0.5, t) == pytest.approx(5.1)
    with pytest.raises(ValueError):
        shift_start_time("later", t)
    s = run(v_h=1.0, shift_start="message_end", chime_to_message_s=0.6, word_end_s=1.1,
            message_duration_s=1.6).summary
    assert s["t_shift_start"] == pytest.approx(s["t_trigger"] + 2.2)
    assert s["t_t0"] == pytest.approx(s["t_trigger"] + 1.7)
    # along-x timing does not depend on the lateral options
    assert s["t_pass_complete"] == pytest.approx(run(v_h=1.0).summary["t_pass_complete"])


def test_stop_x_makes_pass_incomplete():
    # same pass but the robot must stop at x = 8 m: completion needs ~14.8 m -> incomplete
    s = run(v_h=1.0, stop_x=8.0).summary
    assert s["outcome"] == "incomplete"
    assert s["robot_x_stop"] == pytest.approx(8.0)
    assert s["t_pass_complete"] is None


def test_real_config_slow_robot_cases_plan_only(cfg):
    """Team corridor (config), bare plan-following model (no safety layer, person walks on):
    v_robot 0.80; person speed decides the outcome."""
    c = apply_overrides(cfg, {"robot.v_robot": 0.80, "robot.v_robot_limit": 0.80})
    bare = dict(safety=False, person_stop=False, max_person_x=None)
    s_fast = simulate_from_config(c, v_h=1.0, **bare).summary
    assert s_fast["outcome"] == "no_trigger"
    assert s_fast["robot_x_stop"] == pytest.approx(c.get_path("robot.stop_x"))
    assert s_fast["safety_checked"] is False and s_fast["safety_stop"] is False
    s_mid = simulate_from_config(c, v_h=0.5, **bare).summary
    assert s_mid["outcome"] == "incomplete"           # message, but stop_x before the pass
    s_slow = simulate_from_config(c, v_h=0.3, **bare).summary
    assert s_slow["outcome"] == "completed"
    assert s_slow["robot_x_stop"] <= c.get_path("robot.stop_x") + 1e-9
    # corridor-frame values: person starts at start_trigger_x when the robot starts
    assert s_slow["person_x_trigger"] == pytest.approx(
        c.get_path("trigger.start_trigger_x") + 0.3 * s_slow["t_trigger"])


def test_config_default_matches_controller_safety_stop(cfg):
    """Review finding: with the config, a centred non-reacting person at v_h 0.3 is inside the
    protected zone (offset 0.50: robot side 0.0 m from the person), so the controller
    safety-stops; the default config model must say so too, not 'completed'."""
    s = simulate_from_config(cfg, v_h=0.3, side="R", manifest_entry=ENTRY).summary
    assert s["outcome"] == "safety_stop"
    assert s["safety_checked"] is True and s["safety_stop"] is True
    assert s["safety_reason"] == "protected_zone"
    assert s["safety_zone_part"] in ("front", "side", "body")
    assert s["completed"] is False and s["t_pass_complete"] is None
    assert s["min_zone_dist"] == 0.0
    assert s["min_edge_dist"] > 0.0                   # stopped before touching the person
    # plan_only is the same as switching the three parts off
    po = simulate_from_config(cfg, v_h=0.3, side="R", manifest_entry=ENTRY, plan_only=True)
    assert po.summary["outcome"] == "completed" and po.summary["safety_checked"] is False
    assert po.summary["person_end_x"] is None
    # the same robot with the plan-only model 'completes' through the person
    bare = simulate_from_config(cfg, v_h=0.3, side="R", manifest_entry=ENTRY, safety=False,
                                person_stop=False, max_person_x=None).summary
    assert bare["outcome"] == "completed" and bare["min_edge_dist"] == 0.0


def test_config_faster_robot_completes(cfg):
    # person moved over by 0.2 m (away from the robot), shift at the trigger
    c = apply_overrides(cfg, {"robot.v_robot": 1.5, "robot.v_robot_limit": 1.5,
                              "robot.acc_v": 1.0, "trigger.shift_start": "trigger",
                              "robot.shift_duration": 1.5, "robot.return_duration": 1.5})
    s = simulate_from_config(c, v_h=0.6, side="R", person_y=0.2).summary
    assert s["outcome"] == "completed", s["flags"]
    assert s["safety_stop"] is False and s["min_zone_dist"] > 0.0
    assert "completed_before_goal" in s


# --------------------------------------------------------------------------- person stop

def test_person_stops_at_end_x():
    r = run(v_h=1.0, person_end_x=6.0, dt=0.05)
    a, s = r.arrays, r.summary
    assert s["person_end_x"] == pytest.approx(6.0)
    assert s["t_person_stop"] == pytest.approx(3.0)           # from x = 3 at 1 m/s
    assert a["person_x"].max() == pytest.approx(6.0)
    assert np.all(np.diff(a["person_x"]) >= -1e-12)
    # robot reaches the trigger gap only after the person stopped: gap exact to a standing person
    assert s["t_trigger"] == pytest.approx(1.5 + (4.0 - 1.125) / 1.5)
    assert s["person_x_trigger"] == pytest.approx(6.0)
    assert s["person_x_trigger"] - s["robot_x_trigger"] == pytest.approx(2.0, abs=1e-9)
    assert s["outcome"] == "completed"
    assert s["person_x_pass_complete"] == pytest.approx(6.0)
    assert s["robot_x_pass_complete"] == pytest.approx(7.1, abs=1e-9)
    assert s["person_walked_pass_complete"] == pytest.approx(3.0)
    # without the stop the person walks on (T1 acceptance numbers unchanged)
    assert run(v_h=1.0).summary["t_pass_complete"] == pytest.approx(10.4, abs=0.2)


def test_person_already_past_end_x_stands_still():
    r = run(v_h=1.0, person_end_x=1.0, dt=0.05)
    assert np.allclose(r.arrays["person_x"], 3.0)
    assert r.summary["t_person_stop"] == 0.0


def test_person_stop_before_trigger_moving_crossing_kept():
    # trigger happens while the person still walks: same as without the stop
    s1 = run(v_h=1.0, person_end_x=20.0).summary
    s0 = run(v_h=1.0).summary
    assert s1["t_trigger"] == pytest.approx(s0["t_trigger"])
    assert s1["t_pass_complete"] == pytest.approx(s0["t_pass_complete"])


# --------------------------------------------------------------------------- safety layer

def test_safety_stop_braking_and_voided_events():
    # wide side zone: a centred person is in it as soon as the robot is beside / behind it
    r = run(v_h=1.0, safety=(0.8, 0.6, 0.0), dec_emergency=1.5, dt=0.01)
    a, s = r.arrays, r.summary
    assert s["outcome"] == "safety_stop" and s["safety_reason"] == "protected_zone"
    t_s = s["t_safety_stop"]
    # the hit happens before the pass completes; nothing after it happens
    assert s["t_pass_complete"] is None and s["completed"] is False
    for k in ("t_trigger", "t_shift_start"):
        assert s[k] is None or s[k] <= t_s + 1e-9
    # braking at dec_emergency along the heading: robot at rest at the end, x monotone
    assert a["robot_v"][-1] == pytest.approx(0.0, abs=1e-9)
    assert np.all(np.diff(a["robot_x"]) >= -1e-12)
    assert s["t_robot_stop"] == pytest.approx(a["t"][-1])
    assert s["robot_x_stop"] == pytest.approx(a["robot_x"][-1], abs=1e-9)
    assert r.motion.x_final == pytest.approx(s["robot_x_stop"])
    i = int(np.argmin(np.abs(a["t"] - t_s)))
    yaw_s = a["robot_yaw"][i]
    v_head = a["robot_v"][i] / np.cos(yaw_s)
    d_brake = v_head ** 2 / (2 * 1.5)
    assert s["robot_x_stop"] == pytest.approx(a["robot_x"][i] + d_brake * np.cos(yaw_s), abs=1e-6)
    assert s["t_robot_stop"] == pytest.approx(t_s + v_head / 1.5, abs=1e-9)
    assert np.allclose(a["robot_yaw"][i:], yaw_s)          # w = 0 while braking
    assert s["robot_x_safety_stop"] == pytest.approx(a["robot_x"][i])
    # same run without the safety layer completes (through the person)
    assert run(v_h=1.0).summary["outcome"] == "completed"


def test_safety_zone_clear_pass_unchanged():
    # T1 acceptance geometry: person 0.465 m from the robot side; a 0.10 m side zone is clear
    s_safe = run(v_h=1.0, safety=(0.8, 0.10, 0.0)).summary
    s_bare = run(v_h=1.0).summary
    assert s_safe["outcome"] == "completed" and s_safe["safety_stop"] is False
    assert s_safe["t_pass_complete"] == pytest.approx(s_bare["t_pass_complete"])
    assert s_safe["min_zone_dist"] > 0.0


def test_front_zone_hits_standing_person():
    # robot faster, shift far too late (5 s after onset), person stands at the end line:
    # the front zone fires on the centre line
    r = run(v_h=1.0, person_end_x=6.0, shift_start=5.0, safety=(0.8, 0.10, 0.0),
            dec_emergency=3.0)
    s = r.summary
    assert s["outcome"] == "safety_stop" and s["safety_zone_part"] == "front"
    # front zone: robot front edge + 0.8 + person radius 0.25 = 1.4 m centre gap
    assert s["person_x_safety_stop"] - s["robot_x_safety_stop"] == pytest.approx(1.4, abs=0.02)
    # edge gap at the stop 0.8 m, braking from 1.5 m/s at 3 m/s^2 takes 0.375 m
    assert s["min_edge_dist"] == pytest.approx(0.8 - 0.375, abs=0.02)
    assert s["robot_x_stop"] == pytest.approx(s["robot_x_safety_stop"] + 0.375, abs=0.02)


def test_wall_stop():
    r = run(v_h=1.0, wall_stop_clearance=0.5)
    s = r.summary
    assert s["outcome"] == "safety_stop" and s["safety_reason"] == "wall_margin"
    assert s["safety_zone_part"] is None
    # no corridor -> no wall check
    s2 = run(v_h=1.0, wall_stop_clearance=0.5, corridor_width=None).summary
    assert s2["safety_checked"] is False and s2["outcome"] == "completed"


def test_safety_not_checked_after_rest():
    # robot slower, stops at stop_x; the person standing in front of it later is not a stop
    s = run(v_h=1.0, v_robot=0.8, h0=1.5, stop_x=3.0, safety=(0.8, 0.1, 0.0)).summary
    assert s["outcome"] == "incomplete" and s["safety_stop"] is False


def test_wall_stop_fraction_matches_controller_default():
    from hearing_pass.kinematic_model import WALL_STOP_FRACTION
    from hearing_pass.trial_logic import PassStateMachine
    sig = inspect.signature(PassStateMachine.__init__)
    assert sig.parameters["wall_stop_fraction"].default == WALL_STOP_FRACTION


# --------------------------------------------------------------------------- vs the controller

def _controller_run(cfg, v_h, side, person_y, person_goal, stimuli=None):
    """Drive the real PassStateMachine with an ideal unicycle robot and a non-reacting person
    who starts at the start line at t = 0 (stops at corridor.goal_x if person_goal).
    Returns (outcome, events)."""
    from hearing_pass.trial_logic import PassStateMachine, PersonEstimate
    dt = 0.05
    sm = PassStateMachine(cfg, stimuli=stimuli)
    sid = conv.stimulus_id("I", side)
    entry = dict(ENTRY, id=sid, file="%s.wav" % sid)
    req = {"trial_id": "P001_B1_T01", "participant": 1, "block": 1, "trial": 1,
           "walk_index": 1, "type": "robot", "message": "I", "side": side,
           "stimulus_id": sid, "code": "4719", "out_dir": "unused", "repeat_of": None,
           "overrides": {}}
    goal = float(cfg.get_path("corridor.goal_x"))
    x, y, yaw, v = float(cfg.get_path("robot.start_x")), 0.0, 0.0, 0.0
    t = 0.0
    events = list(sm.start(t, req, entry))
    while sm.active and t < 90.0:
        t = round(t + dt, 10)
        px = v_h * t
        if person_goal:
            px = min(px, goal)
        cmd, ev = sm.step(t, (x, y, yaw), v, PersonEstimate(px, person_y, t))
        events += ev
        v = cmd.v
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += cmd.w * dt
    return sm.outcome, events


# (overrides, v_h, aside, person stops at goal, expected outcome); away from the boundaries
SLOW = {}
SLOW_SHIFT_AT_TRIGGER = {"trigger.shift_start": "trigger"}
FAST = {"robot.v_robot": 1.2, "robot.v_robot_limit": 1.2, "robot.acc_v": 1.0,
        "trigger.shift_start": "trigger"}
CASES = [
    (SLOW, 0.3, 0.0, True, "safety_stop"),            # the review finding
    (SLOW, 1.0, 0.3, True, "no_trigger"),             # person at the goal before the trigger
    (SLOW_SHIFT_AT_TRIGGER, 0.3, 0.0, True, "safety_stop"),
    (SLOW_SHIFT_AT_TRIGGER, 0.3, 0.2, True, "completed"),
    (SLOW_SHIFT_AT_TRIGGER, 0.5, 0.2, True, "completed"),
    (SLOW_SHIFT_AT_TRIGGER, 1.0, 0.2, True, "no_trigger"),
    (SLOW_SHIFT_AT_TRIGGER, 0.5, 0.2, False, "incomplete"),
    (SLOW_SHIFT_AT_TRIGGER, 1.0, 0.2, False, "no_trigger"),
    (FAST, 0.5, 0.2, False, "completed"),
    (FAST, 0.7, 0.2, False, "incomplete"),
    (FAST, 0.5, 0.0, True, "safety_stop"),
]


@pytest.mark.parametrize("side", ["R", "L"])
@pytest.mark.parametrize("ov,v_h,aside,goal,expected", CASES)
def test_model_outcome_matches_pass_controller(cfg, ov, v_h, aside, goal, expected, side):
    """simulate_from_config (defaults: safety layer on) must give the same outcome as the pass
    controller state machine for a non-reacting person; scenarios are test inputs."""
    c = apply_overrides(cfg, ov)
    person_y = -conv.side_sign(side) * aside            # moved away from the robot's side
    s = simulate_from_config(c, v_h=v_h, side=side, manifest_entry=ENTRY, person_y=person_y,
                             person_stop=goal).summary
    assert s["outcome"] == expected, s["flags"]
    assert _controller_run(c, v_h, side, person_y, goal)[0] == expected


def _event_t(events, name):
    for e in events:
        if e["event"] == name:
            return e["t"]
    return None


def test_shift_delay_from_stimulus_set_matches_controller(cfg):
    """The shift starts a fixed delay after the trigger, computed over the whole stimulus set
    (trial_logic.shift_delay); model and controller use the same delay."""
    longer = dict(ENTRY, id="A_R", file="A_R.wav", word_end_s=1.5, duration_s=2.4)
    stimuli = [ENTRY, longer]
    c = apply_overrides(cfg, {"trigger.shift_start": "message_end"})
    s = simulate_from_config(c, v_h=0.3, side="R", manifest_entry=ENTRY, stimuli=stimuli,
                             safety=False).summary
    assert s["t_shift_start"] - s["t_trigger"] == pytest.approx(0.6 + 2.4)
    # dict form (id -> entry) is accepted like the controller does
    s2 = simulate_from_config(c, v_h=0.3, side="R", manifest_entry=ENTRY,
                              stimuli={"I_R": ENTRY, "A_R": longer}, safety=False).summary
    assert s2["t_shift_start"] == pytest.approx(s["t_shift_start"])
    # only the trial's entry -> its own duration
    s1 = simulate_from_config(c, v_h=0.3, side="R", manifest_entry=ENTRY, safety=False).summary
    assert s1["t_shift_start"] - s1["t_trigger"] == pytest.approx(0.6 + 1.6)
    # controller, same set: same delay (to one control period). Short front zone and a person
    # moved over, so that neither run safety-stops before the shift (test inputs)
    c = apply_overrides(c, {"safety.front": 0.1})
    s = simulate_from_config(c, v_h=0.5, side="R", manifest_entry=ENTRY, stimuli=stimuli,
                             person_y=0.2).summary
    assert s["t_shift_start"] - s["t_trigger"] == pytest.approx(0.6 + 2.4)
    out, events = _controller_run(c, 0.5, "R", 0.2, True, stimuli=stimuli)
    assert out == s["outcome"]
    d_ctrl = _event_t(events, "shift_start") - _event_t(events, "trigger")
    assert d_ctrl == pytest.approx(0.6 + 2.4, abs=0.051)
    # and the same trigger instant relative to the robot start
    t_ctrl = _event_t(events, "trigger") - _event_t(events, "robot_start")
    assert t_ctrl == pytest.approx(s["t_trigger"], abs=0.11)


def test_halt_when_person_past_max_person_x():
    # person at 5 m after 2 s, trigger would be at 4.25 s -> no trigger, robot brakes at dec_v
    r = run(v_h=1.0, max_person_x=5.0, dt=0.01)
    s = r.summary
    assert s["outcome"] == "no_trigger" and s["triggered"] is False
    assert "halted_person_past_max_person_x" in s["flags"]
    assert s["t_trigger"] is None and s["t_message_onset"] is None
    assert s["t_robot_stop"] == pytest.approx(2.0 + 1.5 / 0.8)
    assert s["robot_x_stop"] == pytest.approx(1.875 + 1.5 ** 2 / (2 * 0.8))
    assert np.allclose(r.arrays["robot_y"], 0.0)
    # trigger before the person reaches max_person_x: unchanged
    s2 = run(v_h=1.0, max_person_x=20.0).summary
    assert s2["outcome"] == "completed"
    assert s2["t_trigger"] == pytest.approx(4.25)


def test_shift_delay_s_overrides_shift_start():
    s = run(v_h=1.0, shift_start="message_end", message_duration_s=1.6,
            shift_delay_s=0.7).summary
    assert s["t_shift_start"] == pytest.approx(s["t_trigger"] + 0.7)


# --------------------------------------------------------------------------- arrays

def test_arrays_shapes_and_columns():
    r = run(v_h=1.0, dt=0.05)
    n = len(r.arrays["t"])
    for k in ("robot_x", "robot_y", "robot_yaw", "robot_v", "ref_y", "person_x", "person_y",
              "gap_along", "edge_dist", "wall_clearance"):
        assert len(r.arrays[k]) == n
    assert r.arrays["t"][-1] == pytest.approx(r.summary["t_end"])
    assert np.all(np.diff(r.arrays["robot_x"]) >= -1e-12)
