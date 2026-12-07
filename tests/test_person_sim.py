"""Tests of the SIM-ONLY kinematic person (task T5): hearing_pass.person_sim, the world generator
scripts/make_corridor.py (--from-config, --human kinematic) and launch/experiment_sim.launch.

No ROS: scripts/person_model.py is only checked for Python 3.8 syntax.
"""
import ast
import math
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from hearing_pass import conventions as conv
from hearing_pass import person_sim as ps
from hearing_pass.config import ConfigError
from hearing_pass.geometry import in_protected_zone
from hearing_pass.kinematic_model import simulate_from_config

N_STAT = 3000   # trials (seeds 0..N_STAT-1) for the statistics tests


def _sim(cfg, overrides=None, seed=1, message="I", side="R", t_walk=0.0, t_onset=None):
    p = ps.person_params(cfg, overrides)
    s = ps.PersonSim(p, seed, message=message, side=side)
    s.start_walking(t_walk)
    if t_onset is not None:
        s.on_message_onset(t_onset)
    return s


# --------------------------------------------------------------------------- parameters

def test_params_from_config(cfg):
    p = ps.person_params(cfg)
    for k in ("v_h", "v_h_sd", "start_x", "start_y", "noise_y_sd", "latency_mean_s",
              "latency_sd_s", "shift_duration_s", "p_wrong_side", "p_slow_down",
              "slow_down_factor"):
        assert p[k] == pytest.approx(float(cfg.get_path("person_sim." + k)))
    for m in conv.MESSAGES:
        assert p["response"][m]["mean"] == pytest.approx(cfg.get_path("person_sim.response.%s.mean" % m))
    assert p["radius"] == pytest.approx(cfg.get_path("person.radius"))
    assert p["end_x"] == pytest.approx(cfg.get_path("corridor.goal_x"))
    assert p["mode"] == "normal"


def test_params_overrides_forms(cfg):
    p = ps.person_params(cfg, {"person_sim.v_h": 0.7, "latency_mean_s": 0.3,
                               "response": {"I": {"mean": 0.4}}, "person_sim.mode": "step_into_path",
                               "step_at_x": 3, "robot.offset": 0.45})
    assert p["v_h"] == pytest.approx(0.7)
    assert p["latency_mean_s"] == pytest.approx(0.3)
    assert p["response"]["I"]["mean"] == pytest.approx(0.4)
    assert p["response"]["I"]["sd"] == pytest.approx(cfg.get_path("person_sim.response.I.sd"))
    assert p["mode"] == "step_into_path" and p["step_at_x"] == 3.0
    assert p["offset"] == pytest.approx(0.45)
    # the config object itself is not modified
    assert cfg.get_path("person_sim.v_h") == pytest.approx(1.0)


def test_params_errors(cfg):
    with pytest.raises(ConfigError):
        ps.person_params(cfg, {"person_sim.not_a_key": 1})
    with pytest.raises(ConfigError):
        ps.person_params(cfg, {"mode": "dance"})
    with pytest.raises(ConfigError):
        ps.person_params(cfg, {"p_wrong_side": 1.5})
    p = ps.person_params(cfg, {"person_sim.not_a_key": 1, "v_h": 0.9}, ignore_unknown=True)
    assert p["ignored_overrides"] == ["person_sim.not_a_key"] and p["v_h"] == pytest.approx(0.9)


def test_runner_overrides_are_accepted(cfg):
    # run_session.py sends {"person_sim.v_h": v, "person_sim.v_h_sd": 0.0} per trial
    p = ps.person_params(cfg, {"person_sim.v_h": 0.8312, "person_sim.v_h_sd": 0.0})
    s = ps.PersonSim(p, 5, "A", "L")
    assert s.v_h == pytest.approx(0.8312)


def test_trial_seed():
    assert ps.trial_seed("P003_B1_T04") == ps.trial_seed("P003_B1_T04")
    assert ps.trial_seed("P003_B1_T04") != ps.trial_seed("P003_B1_T05")
    assert ps.trial_seed("P003_B1_T04", 1) != ps.trial_seed("P003_B1_T04", 0)
    assert 0 <= ps.trial_seed("x", 10 ** 9) < 2 ** 32


# --------------------------------------------------------------------------- kinematics

def test_reproducible_and_rate_independent(cfg):
    a = _sim(cfg, seed=42, t_walk=1.0, t_onset=3.0)
    b = _sim(cfg, seed=42, t_walk=1.0, t_onset=3.0)
    ts = np.arange(0.0, 12.0, 0.02)
    sa = [a.state(t) for t in ts]
    sb = [b.state(t) for t in reversed(ts)][::-1]      # other order: same values
    assert sa == sb
    c = _sim(cfg, seed=43, t_walk=1.0, t_onset=3.0)
    assert [c.state(t) for t in ts] != sa


def test_walk_stand_and_stop(cfg):
    s = _sim(cfg, {"v_h_sd": 0.0, "noise_y_sd": 0.0}, t_walk=2.0)
    assert s.state(0.0) == (0.0, 0.0, 0.0, 0.0)
    assert s.state(2.0)[0] == 0.0
    x, y, vx, vy = s.state(4.0)
    assert x == pytest.approx(2.0 * 1.0) and vx == pytest.approx(1.0) and y == 0.0
    goal = cfg.get_path("corridor.goal_x")
    assert s.state(100.0)[:3] == (goal, 0.0, 0.0)          # stops at the goal line
    assert s.t_end_walk() == pytest.approx(2.0 + goal / 1.0, abs=1e-6)
    xs = [s.state(t)[0] for t in np.arange(0, 12, 0.05)]
    assert all(b >= a for a, b in zip(xs, xs[1:]))


@pytest.mark.parametrize("message,side,expected_sign", [("I", "R", +1), ("I", "L", -1),
                                                        ("A", "R", +1), ("A", "L", -1)])
def test_shift_direction_and_b1(cfg, message, side, expected_sign):
    """I and A move away from the robot's pass side (+y when the robot passes on the right);
    B1 (positive = away) then equals the shift size."""
    ov = {"noise_y_sd": 0.0, "p_wrong_side": 0.0, "p_slow_down": 0.0}
    s = _sim(cfg, ov, seed=7, message=message, side=side, t_walk=0.0, t_onset=2.0)
    ev = s.response_event()
    T = s.p["shift_duration_s"]
    assert ev["latency_s"] == pytest.approx(s.latency)
    t_resp = 2.0 + s.latency
    assert s.state(t_resp - 1e-6)[1] == pytest.approx(0.0, abs=1e-9)
    y_end = s.state(t_resp + T + 0.01)[1]
    assert np.sign(y_end) == expected_sign
    assert abs(y_end) == pytest.approx(ev["shift_m"], abs=1e-6)     # event rounds to 1 um
    assert ev["direction"] == ("left" if expected_sign > 0 else "right")
    assert ev["wrong_side"] is False
    assert expected_sign == conv.away_sign(side)
    t0 = 2.0          # t0 before the response, window long enough to contain it
    w = s.latency + T + 0.01
    b1 = conv.b1_value(side, s.state(t0)[1], s.state(t0 + w)[1])
    assert b1 == pytest.approx(ev["shift_m"], abs=1e-6)


def test_stays_inside_corridor(cfg):
    s = _sim(cfg, {"response.A.mean": 3.0, "response.A.sd": 0.0, "p_wrong_side": 0.0},
             message="A", side="L", t_onset=1.0)
    limit = cfg.get_path("corridor.width") / 2 - cfg.get_path("person.radius")
    ys = [s.state(t)[1] for t in np.arange(0, 10, 0.01)]
    assert max(abs(y) for y in ys) <= limit
    assert min(ys) < -limit + 0.05          # it went to the right wall (as told), not further


def test_slow_down(cfg):
    s = _sim(cfg, {"p_slow_down": 1.0, "v_h_sd": 0.0, "end_x": 100.0}, t_onset=2.0)
    T = s.p["shift_duration_s"]
    t_resp = 2.0 + s.latency
    assert s.state(t_resp - 0.01)[2] == pytest.approx(1.0)
    assert s.state(t_resp + T + 0.01)[2] == pytest.approx(s.p["slow_down_factor"])
    # x is the integral of vx
    ts = np.arange(0.0, 8.0, 0.001)
    vx = np.array([s.state(t)[2] for t in ts])
    x_num = float(np.sum(0.5 * (vx[1:] + vx[:-1])) * 0.001)
    assert s.state(ts[-1])[0] == pytest.approx(x_num, abs=1e-3)
    assert s.response_event()["slow_down"] is True


def test_catch_trial_no_response(cfg):
    p = ps.person_params(cfg)
    s = ps.PersonSim(p, 3, message="P", side="L", trial_type="catch")
    s.start_walking(0.0)
    assert not s.response_due(100.0)
    ev = s.response_event(responded=False)
    assert ev["responded"] is False and ev["latency_s"] is None and ev["direction"] == "none"
    for k in ("latency_s", "shift_m", "direction", "wrong_side", "slow_down", "seed", "v_h"):
        assert k in ev


def test_response_due_once(cfg):
    s = _sim(cfg, t_onset=1.0)
    assert not s.response_due(1.0)
    assert s.response_due(1.0 + s.latency + 1e-9)
    s.response_event()
    assert not s.response_due(50.0)


# --------------------------------------------------------------------------- statistics

def _draw(cfg, message, side="R", n=N_STAT, overrides=None):
    p = ps.person_params(cfg, overrides)
    rows = []
    for seed in range(n):
        s = ps.PersonSim(p, seed, message=message, side=side)
        s.start_walking(0.0)
        s.on_message_onset(1.0)
        rows.append((s.latency, s.response["dy"], s.response["wrong_side"],
                     s.response["slow_down"], s.v_h))
    return np.array(rows, dtype=float), p


def test_latency_and_speed_statistics(cfg):
    a, p = _draw(cfg, "I")
    assert a[:, 0].min() >= 0.0
    assert a[:, 0].mean() == pytest.approx(p["latency_mean_s"], abs=0.015)
    assert a[:, 0].std() == pytest.approx(p["latency_sd_s"], abs=0.01)
    assert a[:, 4].mean() == pytest.approx(p["v_h"], abs=0.005)
    assert a[:, 4].std() == pytest.approx(p["v_h_sd"], abs=0.005)


@pytest.mark.parametrize("message", ["I", "A"])
def test_shift_statistics_away(cfg, message):
    a, p = _draw(cfg, message, side="R")
    r = p["response"][message]
    away = conv.away_sign("R")
    dy, wrong = a[:, 1], a[:, 2].astype(bool)
    # wrong side = moved toward the robot's side
    assert np.all(np.sign(dy[~wrong & (dy != 0)]) == away)
    assert np.all(np.sign(dy[wrong]) == -away)
    assert wrong.mean() == pytest.approx(p["p_wrong_side"], abs=0.015)
    assert np.abs(dy).mean() == pytest.approx(r["mean"], abs=0.01)
    assert np.abs(dy).std() == pytest.approx(r["sd"], abs=0.008)
    assert a[:, 3].mean() == pytest.approx(p["p_slow_down"], abs=0.02)


def test_shift_statistics_presence_random(cfg):
    a, p = _draw(cfg, "P", side="L")
    dy = a[:, 1]
    left = (dy > 0).mean()
    assert left == pytest.approx(0.5, abs=0.04)
    assert np.abs(dy).mean() == pytest.approx(p["response"]["P"]["mean"], abs=0.01)


def test_same_seed_same_draws_for_all_messages(cfg):
    """The random stream does not depend on the message: a seed gives the same latency and
    walking speed whatever is played."""
    p = ps.person_params(cfg)
    a = ps.PersonSim(p, 11, message="P", side="R")
    b = ps.PersonSim(p, 11, message="A", side="L")
    assert (a.latency, a.v_h) == (b.latency, b.v_h)


# --------------------------------------------------------------------------- safety acceptance

def _zone_hits(cfg, mode, v_robot, v_h, message="I", side="R", seed=1, end_x=100.0, **ov):
    """Person (PersonSim) against a robot that follows the pass plan of the kinematic model
    (robot at robot.start_x starts when the person crosses start_trigger_x)."""
    over = {"person_sim.v_h": v_h, "person_sim.v_h_sd": 0.0, "mode": mode, "end_x": end_x}
    over.update(ov)
    # bare plan-following robot (plan_only: no safety stop of its own, its model person walks
    # on, no trigger cut-off at trigger.max_person_x): the protected-zone check below is done
    # against the SIM-ONLY person instead
    res = simulate_from_config(cfg, v_h=v_h, v_robot=v_robot, side=side, stop_x=None, t_max=30.0,
                               plan_only=True)
    a, summ = res.arrays, res.summary
    sim = ps.PersonSim(ps.person_params(cfg, over), seed, message=message, side=side)
    sim.start_walking(-(cfg.get_path("trigger.start_trigger_x") - sim.x0) / v_h)
    if summ["t_message_onset"] is not None:
        sim.on_message_onset(summ["t_message_onset"])
    hits = []
    for i, t in enumerate(a["t"]):
        inside, reason = in_protected_zone((a["robot_x"][i], a["robot_y"][i], a["robot_yaw"][i]),
                                           sim.position(t), cfg)
        if inside:
            hits.append((float(t), reason))
    return hits, summ, sim


@pytest.mark.parametrize("v_robot,v_h", [(0.8, 0.6), (1.2, 0.8)])
@pytest.mark.parametrize("message", ["I", "A"])
@pytest.mark.parametrize("side", ["R", "L"])
def test_step_into_path_enters_protected_zone(cfg, v_robot, v_h, message, side):
    """T5 acceptance: with 'step_into_path' the person enters the robot's protected zone, while
    the same trial with a normal (away) response does not."""
    hits, summ, sim = _zone_hits(cfg, "step_into_path", v_robot, v_h, message, side)
    assert summ["t_message_onset"] is not None
    assert hits, "step_into_path never entered the protected zone"
    assert hits[0][0] > summ["t_message_onset"]
    lane = conv.lane_y(side, cfg.get_path("robot.offset"))
    assert sim.position(30.0)[1] == pytest.approx(lane, abs=0.05)
    ev = sim.response_event()
    assert ev["rule"] == "step_into_path" and ev["wrong_side"] is True
    normal, _, _ = _zone_hits(cfg, "normal", v_robot, v_h, message, side,
                              p_wrong_side=0.0, p_slow_down=0.0)
    assert normal == []


def test_step_at_x_without_message(cfg):
    """With the config robot speed the robot may never trigger (no message); step_at_x still
    puts the person into the robot's path."""
    hits, summ, sim = _zone_hits(cfg, "step_into_path", cfg.get_path("robot.v_robot"), 1.0,
                                 step_at_x=3.0)
    assert summ["outcome"] == "no_trigger" and summ["t_message_onset"] is None
    assert hits and hits[0][1] in ("front", "body", "side")
    ev = sim.response_event()
    assert ev["cause"] == "step_at_x" and ev["latency_s"] is None


# --------------------------------------------------------------------------- Python 3.8

@pytest.mark.parametrize("rel", ["src/hearing_pass/person_sim.py", "scripts/person_model.py",
                                 "scripts/make_corridor.py"])
def test_py38_source(repo_root, rel):
    with open(os.path.join(repo_root, rel), "rb") as f:
        raw = f.read()
    assert b"\r\n" not in raw
    src = raw.decode("utf-8")
    ast.parse(src, feature_version=(3, 8))
    for pat in (r"\.removeprefix\(", r"\.removesuffix\(", r"^\s*match\s+\S+\s*:\s*$",
                r"default_rng", r"import pandas"):
        assert not re.search(pat, src, flags=re.M), "%s uses %s" % (rel, pat)
    if rel.startswith("scripts/"):
        assert src.startswith("#!/usr/bin/env python3\n")


def test_person_sim_has_no_ros(repo_root):
    with open(os.path.join(repo_root, "src", "hearing_pass", "person_sim.py")) as f:
        src = f.read()
    assert "rospy" not in src and "from __future__ import annotations" in src


# --------------------------------------------------------------------------- world + launch

def _run_make_corridor(repo_root, *args):
    cmd = [sys.executable, os.path.join(repo_root, "scripts", "make_corridor.py")] + list(args)
    return subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          universal_newlines=True, check=True)


def _links(model):
    return {l.get("name"): l for l in model.findall("link")}


def test_world_from_config_kinematic(repo_root, cfg, tmp_path):
    out = str(tmp_path / "exp.world")
    _run_make_corridor(repo_root, "--from-config", "--human", "kinematic", "--out", out)
    root = ET.parse(out).getroot()
    world = root.find("world")
    models = {m.get("name"): m for m in world.findall("model")}
    assert world.find("actor") is None and "human_body" not in models
    # person: collision cylinder of person.radius, origin on the floor at the start position
    pk = models["person_kinematic"]
    assert [float(v) for v in pk.find("pose").text.split()[:2]] == [
        cfg.get_path("person_sim.start_x"), cfg.get_path("person_sim.start_y")]
    body = pk.find("link")
    assert body.find("kinematic").text == "true"
    r = float(body.find("collision/geometry/cylinder/radius").text)
    assert r == pytest.approx(cfg.get_path("person.radius"))
    # walls: inner faces at +-width/2, from -behind to length - behind
    W, L, B = (cfg.get_path("corridor.width"), cfg.get_path("corridor.length"),
               cfg.get_path("corridor.behind"))
    walls = _links(models["corridor"])
    pose = [float(v) for v in walls["wall_left"].find("pose").text.split()]
    size = [float(v) for v in walls["wall_left"].find("collision/geometry/box/size").text.split()]
    assert pose[1] - size[1] / 2 == pytest.approx(W / 2)
    assert pose[0] - size[0] / 2 == pytest.approx(-B) and pose[0] + size[0] / 2 == pytest.approx(L - B)
    # tape: start / goal lines and 1 m cross lines
    tape = _links(models["tape"])
    xs = lambda name: float(tape[name].find("pose").text.split()[0])  # noqa: E731
    assert xs("tape_start_line") == pytest.approx(cfg.get_path("corridor.start_x"))
    assert xs("tape_goal_line") == pytest.approx(cfg.get_path("corridor.goal_x"))
    cross = sorted(xs(n) for n in tape if n.startswith("tape_x_"))
    assert cross == [-2.0, -1.0, 1.0, 2.0, 3.0, 4.0, 6.0, 7.0]
    assert not any(n.startswith("mark_") for n in walls)
    # meta yaml
    meta = yaml.safe_load(open(str(tmp_path / "exp.yaml")))
    assert meta["human"]["mode"] == "none" and meta["human_mode"] == "kinematic"
    assert meta["person_kinematic"]["radius"] == pytest.approx(cfg.get_path("person.radius"))
    assert meta["robot_spawn"]["x"] == pytest.approx(cfg.get_path("robot.start_x"))
    assert meta["frame"] == "corridor" and meta["width"] == pytest.approx(W)
    assert meta["length"] == pytest.approx(L - B) and meta["behind"] == pytest.approx(B)


def test_launch_wrapper_matches_experiment_launch(repo_root, cfg, tmp_path):
    out = str(tmp_path / "exp.world")
    _run_make_corridor(repo_root, "--from-config", "--human", "kinematic", "--set",
                       "corridor.width=2.0", "--out", out)
    wrapper = ET.parse(str(tmp_path / "exp_from_config.launch")).getroot()
    inc = wrapper.find("include")
    passed = {a.get("name"): a.get("value") for a in inc.findall("arg")}
    assert float(passed["robot_x"]) == pytest.approx(cfg.get_path("robot.start_x"))
    assert float(passed["max_v"]) == pytest.approx(cfg.get_path("robot.v_robot_limit"))
    assert float(passed["dec_v"]) == pytest.approx(cfg.get_path("robot.dec_emergency"))
    assert passed["human"] == "kinematic"
    assert wrapper.find("arg[@name='set']").get("default") == "corridor.width=2.0"
    launch = ET.parse(os.path.join(repo_root, "launch", "experiment_sim.launch")).getroot()
    declared = {a.get("name") for a in launch.findall("arg")}
    assert set(passed) <= declared
    world = ET.parse(out).getroot().find("world")
    left = [m for m in world.findall("model") if m.get("name") == "corridor"][0].find("link")
    pose = [float(v) for v in left.find("pose").text.split()]
    assert pose[1] - 0.05 == pytest.approx(1.0)      # --set corridor.width=2.0 applied


def test_experiment_launch_structure(repo_root):
    root = ET.parse(os.path.join(repo_root, "launch", "experiment_sim.launch")).getroot()
    inc = root.find("include")
    assert inc.get("file").endswith("/launch/corridor.launch")
    corridor = ET.parse(os.path.join(repo_root, "launch", "corridor.launch")).getroot()
    corridor_args = {a.get("name") for a in corridor.findall("arg")}
    assert {a.get("name") for a in inc.findall("arg")} <= corridor_args
    nodes = {n.get("name"): n for n in root.findall("node")}
    assert nodes["person_model"].get("type") == "person_model.py"
    assert "kinematic" in nodes["person_model"].get("if")
    pc = {p.get("name"): p.get("value") for p in nodes["pass_controller"].findall("param")}
    assert pc["robot_pose_source"] == "$(arg robot_pose_source)"
    defaults = {a.get("name"): a.get("default") for a in root.findall("arg")}
    assert defaults["robot_pose_source"] == "sim_truth" and defaults["audio_mode"] == "log"


def test_legacy_world_unchanged_defaults(repo_root, tmp_path):
    out = str(tmp_path / "legacy.world")
    r = _run_make_corridor(repo_root, "--out", out)
    assert "2.7" in r.stdout or "1.350" in r.stdout
    world = ET.parse(out).getroot().find("world")
    assert world.find("actor").get("name") == "human"
    names = {m.get("name") for m in world.findall("model")}
    assert names == {"corridor", "human_body"}
    corridor = [m for m in world.findall("model") if m.get("name") == "corridor"][0]
    marks = [l.get("name") for l in corridor.findall("link") if l.get("name").startswith("mark_")]
    assert len(marks) == 11
    meta = yaml.safe_load(open(str(tmp_path / "legacy.yaml")))
    assert meta["width"] == 2.7 and meta["behind"] == 1.5 and meta["human"]["mode"] == "walking"
    assert meta["human"]["radius"] == 0.25 and meta["human"]["x"] == 4.0
    assert set(meta) == {"width", "length", "behind", "wall_height", "wall_thickness",
                         "close_start", "close_end", "human"}
    assert not os.path.exists(str(tmp_path / "legacy_from_config.launch"))


# --------------------------------------------------------------------------- config drift guards

def test_experiment_launch_fallback_defaults_match_config(repo_root, cfg):
    """launch/experiment_sim.launch duplicates config values as arg defaults (roslaunch cannot
    read YAML). If this fails, the config changed: update those defaults (or always launch the
    generated worlds/experiment_from_config.launch)."""
    root = ET.parse(os.path.join(repo_root, "launch", "experiment_sim.launch")).getroot()
    defaults = {a.get("name"): a.get("default") for a in root.findall("arg")}
    stale = []
    for arg, key in ps.SIM_LAUNCH_FROM_CONFIG:
        want = float(cfg.get_path(key))
        if float(defaults[arg]) != pytest.approx(want):
            stale.append("%s default %s != %s %g" % (arg, defaults[arg], key, want))
    assert not stale, "experiment_sim.launch defaults are stale: " + "; ".join(stale)
    # every limiter arg is checked at run time and passed on to corridor.launch
    inc = {a.get("name"): a.get("value") for a in root.find("include").findall("arg")}
    for arg in ps.LIMITER_ARGS + ("robot_x", "robot_y"):
        assert inc[arg] == "$(arg %s)" % arg


def test_sim_setup_mismatches(cfg):
    good = {k: v for k, v in ps.sim_launch_values(cfg)}
    lim = {k: good[k] for k in ps.LIMITER_ARGS}
    assert ps.sim_setup_mismatches(cfg) == []
    assert ps.sim_setup_mismatches(cfg, robot_xy=(good["robot_x"], good["robot_y"]),
                                   limiter=lim) == []
    # roslaunch may hand over strings; partial dicts are fine
    assert ps.sim_setup_mismatches(cfg, limiter={"max_v": "%g" % good["max_v"]}) == []
    # a stale max_v (team raised robot.v_robot_limit after measuring, launch default still 0.80)
    cfg.set_path("robot.v_robot_limit", good["max_v"] + 0.4)
    out = ps.sim_setup_mismatches(cfg, limiter=lim)
    assert len(out) == 1 and "max_v" in out[0] and "robot.v_robot_limit" in out[0]
    assert "capped below" in out[0]
    # every limiter key is checked
    for arg, key in ps.SIM_LAUNCH_FROM_CONFIG:
        if arg in ps.LIMITER_ARGS:
            bad = dict(lim, **{arg: lim[arg] + 0.3})
            if arg == "max_v":
                bad["max_v"] = good["max_v"] + 0.4 + 0.3
            msgs = ps.sim_setup_mismatches(cfg, limiter=bad)
            assert any(key in m for m in msgs), (arg, msgs)
    assert "not a number" in ps.sim_setup_mismatches(cfg, limiter={"acc_v": "fast"})[0]
    # spawn
    out = ps.sim_setup_mismatches(cfg, robot_xy=(good["robot_x"] + 0.5, good["robot_y"]))
    assert len(out) == 1 and "robot.start_x/y" in out[0]
    assert ps.sim_setup_mismatches(cfg, robot_xy=(good["robot_x"] + 0.05, good["robot_y"])) == []


class _FakeRospy(object):
    """Just enough of rospy for PersonModelNode.__init__ / on_model_states (no ROS needed)."""

    class ROSInterruptException(Exception):
        pass

    class ROSTimeMovedBackwardsException(Exception):
        pass

    def __init__(self, params):
        self.params = dict(params)
        self.warnings = []
        self.infos = []

    def _key(self, name):
        return name[1:] if name.startswith("~") else name

    def get_param(self, name, default=None):
        return self.params.get(self._key(name), default)

    def has_param(self, name):
        return self._key(name) in self.params

    def logwarn(self, fmt, *a):
        self.warnings.append(fmt % a if a else fmt)

    def loginfo(self, fmt, *a):
        self.infos.append(fmt % a if a else fmt)

    logerr = logfatal = logwarn

    def Publisher(self, *a, **k):
        return None

    def Subscriber(self, *a, **k):
        return None


def _load_person_model(repo_root, monkeypatch, params):
    import importlib.util
    import types
    fake = _FakeRospy(params)
    msg_mods = {"gazebo_msgs": ("ModelState", "ModelStates"), "geometry_msgs": ("PointStamped",),
                "std_msgs": ("String",)}
    monkeypatch.setitem(sys.modules, "rospy", fake)
    for pkg, names in msg_mods.items():
        m = types.ModuleType(pkg + ".msg")
        for n in names:
            setattr(m, n, type(n, (object,), {}))
        monkeypatch.setitem(sys.modules, pkg, types.ModuleType(pkg))
        monkeypatch.setitem(sys.modules, pkg + ".msg", m)
    spec = importlib.util.spec_from_file_location(
        "person_model_under_test", os.path.join(repo_root, "scripts", "person_model.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod, fake


def test_person_model_warns_on_stale_limiter_and_spawn(repo_root, cfg, monkeypatch):
    vals = dict(ps.sim_launch_values(cfg))
    lim = {"cmd_vel_limiter/" + k: vals[k] for k in ps.LIMITER_ARGS}
    # limits as in the config: no warning
    mod, fake = _load_person_model(repo_root, monkeypatch, dict(lim))
    mod.PersonModelNode()
    assert not [w for w in fake.warnings if "CONFIG MISMATCH" in w]
    # stale launch default: limiter at 0.5 m/s below robot.v_robot_limit
    stale = dict(lim)
    stale["cmd_vel_limiter/max_v"] = vals["max_v"] - 0.3
    mod, fake = _load_person_model(repo_root, monkeypatch, stale)
    node = mod.PersonModelNode()
    hits = [w for w in fake.warnings if "CONFIG MISMATCH" in w]
    assert len(hits) == 1 and "max_v" in hits[0] and "robot.v_robot_limit" in hits[0]
    # spawn away from robot.start_x/y
    pose = type("P", (), {})()
    pose.position = type("Pt", (), {"x": vals["robot_x"] + 1.0, "y": vals["robot_y"]})()
    msg = type("M", (), {"name": ["moborobo"], "pose": [pose]})()
    node.on_model_states(msg)
    assert len([w for w in fake.warnings if "robot.start_x/y" in w]) == 1
    # check disabled
    mod, fake = _load_person_model(repo_root, monkeypatch, dict(stale, limiter_node=""))
    mod.PersonModelNode()
    assert not [w for w in fake.warnings if "CONFIG MISMATCH" in w]


def test_person_model_is_executable_in_git(repo_root):
    """roslaunch starts type="person_model.py": the git index must record mode 100755."""
    r = subprocess.run(["git", "ls-files", "-s", "scripts/person_model.py"], cwd=repo_root,
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    if r.returncode != 0:
        pytest.skip("not a git checkout")
    if not r.stdout.strip():
        pytest.fail("scripts/person_model.py is not in the git index; add it with "
                    "git update-index --add --chmod=+x scripts/person_model.py")
    assert r.stdout.split()[0] == "100755", r.stdout
