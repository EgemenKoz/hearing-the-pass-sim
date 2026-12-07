"""Tests of hearing_pass.config and hearing_pass.conventions (and a Python 3.8 syntax check of
the library modules owned by LIB)."""
import ast
import json
import os
import re

import pytest
import yaml

from hearing_pass import conventions as conv
from hearing_pass.config import (Config, ConfigError, apply_overrides, load_config,
                                 parse_set_args, swept_wall_clearance, validate)

LIB_MODULES = ["__init__.py", "config.py", "conventions.py", "geometry.py", "profiles.py",
               "kinematic_model.py", "io_formats.py"]


# --------------------------------------------------------------------------- loading

def test_load_default_config(cfg, config_path):
    assert isinstance(cfg, Config) and isinstance(cfg, dict)
    assert os.path.samefile(cfg.path, config_path)
    assert cfg.get_path("robot.v_robot") == cfg["robot"]["v_robot"]
    assert cfg.get_path("person_sim.response.I.direction") == "away"
    assert cfg.get_path("robot.nope", None) is None
    with pytest.raises(KeyError):
        cfg.get_path("robot.nope")
    assert cfg.has_path("trigger.trigger_gap") and not cfg.has_path("trigger.zzz")


def test_to_dict_is_plain_and_serialisable(cfg):
    d = cfg.to_dict()
    assert type(d) is dict
    yaml.safe_dump(d)
    json.dumps(cfg)


def test_copy_is_deep(cfg):
    c2 = cfg.copy()
    c2.set_path("robot.v_robot", 0.1)
    assert cfg.get_path("robot.v_robot") != 0.1


def test_missing_file_raises(tmp_path):
    with pytest.raises(ConfigError):
        load_config(str(tmp_path / "nope.yaml"))


# --------------------------------------------------------------------------- overrides

def test_parse_set_args_yaml_types():
    out = parse_set_args(["robot.v_robot=1.2", "trigger.mode=manual", "safety.joystick_abort=false",
                          "trigger.shift_start=0.5", "audio.aplay_device=plughw:CARD=Device,DEV=0",
                          "x.list=[1, 2]", "--set=a.b=3", "notes.empty="])
    assert out["robot.v_robot"] == 1.2 and isinstance(out["robot.v_robot"], float)
    assert out["trigger.mode"] == "manual"
    assert out["safety.joystick_abort"] is False
    assert out["trigger.shift_start"] == 0.5
    assert out["audio.aplay_device"] == "plughw:CARD=Device,DEV=0"
    assert out["x.list"] == [1, 2]
    assert out["a.b"] == 3
    assert out["notes.empty"] == ""
    assert parse_set_args(None) == {}


@pytest.mark.parametrize("bad", ["robot.v_robot", "=1", ".a=1", "a..b=1"])
def test_parse_set_args_rejects(bad):
    with pytest.raises(ConfigError):
        parse_set_args([bad])


def test_overrides_flat_nested_and_list(config_path):
    a = load_config(config_path, overrides={"robot.v_robot": 0.7})
    b = load_config(config_path, overrides={"robot": {"v_robot": 0.7}})
    c = load_config(config_path, overrides=["robot.v_robot=0.7"])
    assert a.get_path("robot.v_robot") == b.get_path("robot.v_robot") == \
        c.get_path("robot.v_robot") == 0.7
    assert a.path == config_path or os.path.samefile(a.path, config_path)


def test_override_int_becomes_float(cfg):
    c = apply_overrides(cfg, {"robot.offset": 1})
    assert isinstance(c.get_path("robot.offset"), float)
    assert cfg.get_path("robot.offset") == 0.50   # original unchanged


def test_override_unknown_key_is_error(cfg):
    with pytest.raises(ConfigError):
        apply_overrides(cfg, {"robot.v_robott": 1.0})
    c = apply_overrides(cfg, {"robot.extra_key": 1.0}, allow_new=True)
    assert c.get_path("robot.extra_key") == 1.0


def test_override_section_with_scalar_is_error(cfg):
    with pytest.raises(ConfigError):
        apply_overrides(cfg, {"robot": 3})


# --------------------------------------------------------------------------- validation

def test_repo_config_is_valid(cfg):
    warnings = validate(cfg)
    assert isinstance(warnings, list)


def _expect_error(cfg, overrides, needle, **kw):
    c = apply_overrides(cfg, overrides)
    with pytest.raises(ConfigError) as ei:
        validate(c, **kw)
    assert needle in str(ei.value), str(ei.value)


def test_wall_margin_error(cfg):
    # 1.75 m corridor, robot 0.45 wide: offset 0.60 -> wall gap 0.05 < 0.08
    _expect_error(cfg, {"robot.offset": 0.60}, "wall_margin_min")


def test_robot_outside_corridor(cfg):
    _expect_error(cfg, {"robot.offset": 0.80}, "outside the corridor")


def test_speed_over_limit_and_allow(cfg):
    c = apply_overrides(cfg, {"robot.v_robot": 1.5})
    with pytest.raises(ConfigError) as ei:
        validate(c)
    assert "v_robot_limit" in str(ei.value)
    warnings = validate(c, allow_over_limit=True)
    assert any("v_robot_limit" in w for w in warnings)


def test_stop_x_beyond_corridor(cfg):
    _expect_error(cfg, {"robot.stop_x": 7.3}, "stop_x")


def test_goal_beyond_corridor(cfg):
    _expect_error(cfg, {"corridor.goal_x": 8.0}, "goal_x")


def test_robot_start_behind_corridor(cfg):
    _expect_error(cfg, {"robot.start_x": -2.4}, "robot start")


def test_bad_options(cfg):
    _expect_error(cfg, {"trigger.mode": "wizard"}, "trigger.mode")
    _expect_error(cfg, {"trigger.shift_start": "later"}, "shift_start")
    _expect_error(cfg, {"audio.mode": "speaker"}, "audio.mode")
    _expect_error(cfg, {"robot.acc_v": 0.0}, "robot.acc_v")
    _expect_error(cfg, {"robot.v_robot": "fast"}, "robot.v_robot")


def test_missing_key(cfg):
    c = cfg.copy()
    del c["robot"]["offset"]
    with pytest.raises(ConfigError) as ei:
        validate(c)
    assert "robot.offset" in str(ei.value)


def test_errors_are_all_listed(cfg):
    c = apply_overrides(cfg, {"robot.offset": 0.60, "robot.stop_x": 7.4})
    with pytest.raises(ConfigError) as ei:
        validate(c)
    assert "wall_margin_min" in str(ei.value) and "stop_x" in str(ei.value)


def test_warnings_slow_robot_and_side_zone(cfg):
    c = apply_overrides(cfg, {"robot.v_robot": 0.8, "person_sim.v_h": 1.0,
                              "robot.offset": 0.50, "safety.side": 0.10})
    w = validate(c)
    assert any("never overtaken" in s for s in w)
    assert any("safety.side" in s for s in w)


def test_shift_start_numeric_ok(cfg):
    validate(apply_overrides(cfg, {"trigger.shift_start": 0.4}))


def test_swept_wall_clearance_below_static(cfg):
    static = cfg.get_path("corridor.width") / 2 - cfg.get_path("robot.offset") \
        - cfg.get_path("robot.width") / 2
    swept = swept_wall_clearance(cfg)
    assert swept <= static + 1e-9
    # a straight-line (very long) shift has no heading swing
    c = apply_overrides(cfg, {"robot.shift_duration": 1000.0, "robot.return_duration": 1000.0})
    assert swept_wall_clearance(c) == pytest.approx(static, abs=1e-3)


# --------------------------------------------------------------------------- conventions

def test_conventions():
    assert conv.side_sign("R") == -1 and conv.side_sign("L") == 1
    assert conv.b1_sign("R") == 1 and conv.b1_sign("L") == -1
    assert conv.lane_y("R", 0.5) == -0.5 and conv.lane_y("L", 0.5) == 0.5
    # robot on the right (y < 0): moving left (+y) is away -> positive B1
    assert conv.b1_value("R", 0.0, 0.2) == pytest.approx(0.2)
    assert conv.b1_value("L", 0.0, 0.2) == pytest.approx(-0.2)
    assert conv.stimulus_id("i", "r") == "I_R"
    assert conv.parse_stimulus_id("A_L") == ("A", "L")
    assert sorted(conv.STIMULUS_IDS) == sorted(["P_R", "P_L", "I_R", "I_L", "A_R", "A_L"])
    assert conv.message_text("I", "R") == "Passing on your right."
    assert conv.message_text("A", "R") == "Please move to your left."
    assert conv.message_text("A", "L") == "Please move to your right."
    assert conv.instructed_direction("A", "R") == 1 and conv.instructed_direction("I", "R") is None
    for bad in ("X", "", None):
        with pytest.raises(ValueError):
            conv.side_sign(bad)
    with pytest.raises(ValueError):
        conv.stimulus_id("Q", "R")
    assert "incomplete" in conv.OUTCOMES and "trial_end" in conv.EVENTS


# --------------------------------------------------------------------------- Python 3.8

@pytest.mark.parametrize("name", LIB_MODULES)
def test_py38_compatible_source(repo_root, name):
    path = os.path.join(repo_root, "src", "hearing_pass", name)
    with open(path, "rb") as f:
        raw = f.read()
    assert b"\r\n" not in raw, "CRLF line endings in %s" % name
    src = raw.decode("utf-8")
    ast.parse(src, filename=name, feature_version=(3, 8))
    for pat in (r"\.removeprefix\(", r"\.removesuffix\(", r"\bmatch\s+\S+\s*:\s*$",
                r"default_rng", r"from typing import .*\b(TypeAlias|ParamSpec)\b",
                r"import pandas", r"import rospy"):
        assert not re.search(pat, src, flags=re.M), "%s uses %s" % (name, pat)
    tree = ast.parse(src)
    if any(isinstance(n, (ast.FunctionDef, ast.AnnAssign)) and
           (getattr(n, "returns", None) is not None or isinstance(n, ast.AnnAssign))
           for n in ast.walk(tree)):
        assert "from __future__ import annotations" in src, name
