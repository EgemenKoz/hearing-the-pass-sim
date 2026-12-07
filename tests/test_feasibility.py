"""Tests of scripts/feasibility_sweep.py (IMPLEMENTATION_TASKS T1): acceptance numbers through
the script's own functions, grid shapes, CSV columns, feasibility logic and the CLI."""
import ast
import csv
import importlib.util
import os

import pytest

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
SCRIPT = os.path.join(REPO, "scripts", "feasibility_sweep.py")


def _load():
    spec = importlib.util.spec_from_file_location("feasibility_sweep", SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


fs = _load()

# T1 acceptance parameters (explicit, so a config change cannot hide a regression).
ACCEPT_FIXED = {"acc_v": 1.0, "ahead_margin": 1.1, "robot_length": 0.70, "robot_width": 0.47,
                "person_radius": 0.25, "robot_x0": 0.0, "stop_x": None}


def accept_row(cfg, v_h):
    axes, fixed = fs.build_setup(cfg, "task", fixed=ACCEPT_FIXED)
    point = {"v_h": v_h, "v_robot": 1.5, "trigger_gap": 2.0, "offset": 0.95,
             "corridor_width": 2.7, "h0": 3.0}
    return fs.evaluate_point(point, fixed)


def test_acceptance_v_h_1_0(cfg):
    r = accept_row(cfg, 1.0)
    assert r["outcome"] == "completed" and r["completes"] is True
    assert r["t_pass_complete"] == pytest.approx(10.4, abs=0.2)
    assert r["person_x_pass_complete"] == pytest.approx(13.4, abs=0.2)
    assert r["message_to_pass_s"] == pytest.approx(6.2, abs=0.1)


def test_acceptance_v_h_1_2(cfg):
    r = accept_row(cfg, 1.2)
    assert r["outcome"] == "completed"
    assert r["t_pass_complete"] == pytest.approx(17.4, abs=0.2)


def test_task_preset_matches_t1_values(cfg):
    axes, fixed = fs.build_setup(cfg, "task")
    assert fixed["acc_v"] == 1.0 and fixed["robot_width"] == 0.47
    assert fixed["robot_length"] == 0.70 and fixed["person_radius"] == 0.25
    assert fixed["robot_x0"] == 0.0 and fixed["stop_x"] is None
    assert axes["v_h"] == pytest.approx([0.7, 0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4])
    assert axes["v_robot"] == [1.2, 1.35, 1.5]
    assert axes["trigger_gap"] == [1.5, 2.0, 2.5, 3.0]
    assert axes["offset"] == [0.8, 0.95, 1.1]
    assert axes["corridor_width"] == [2.0, 2.7, 3.2]
    assert axes["h0"] == [2.0, 3.0, 4.0]


def test_task_grid_shape(cfg):
    axes, _ = fs.build_setup(cfg, "task")
    pts = fs.grid_points(axes)
    assert len(pts) == 8 * 3 * 4 * 3 * 3 * 3 == 2592
    assert len({tuple(sorted(p.items())) for p in pts}) == len(pts)


def test_real_grid_from_config(cfg):
    axes, fixed = fs.build_setup(cfg, "real")
    assert axes["corridor_width"] == [float(cfg["corridor"]["width"])] == [1.75]
    assert 0.8 in axes["v_robot"] and max(axes["v_robot"]) >= 1.5
    assert axes["v_h"][0] == pytest.approx(0.6) and axes["v_h"][-1] == pytest.approx(1.4)
    assert axes["trigger_gap"] == [1.5, 2.0, 2.5] and axes["h0"] == [2.0, 3.0, 4.0]
    assert axes["offset"] == [0.40, 0.45, 0.50]
    assert fixed["robot_width"] == cfg["robot"]["width"]
    assert fixed["person_radius"] == cfg["person"]["radius"]
    assert fixed["stop_x"] == cfg["robot"]["stop_x"]
    assert fixed["robot_x0"] == cfg["robot"]["start_x"]
    assert fixed["corridor_length"] == pytest.approx(
        cfg["corridor"]["goal_x"] - cfg["robot"]["start_x"])
    assert len(fs.grid_points(axes)) == 9 * 4 * 3 * 3 * 1 * 3


def test_axis_override_and_parse():
    assert fs.parse_axis("0.6:1.4:0.1") == pytest.approx([0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2,
                                                          1.3, 1.4])
    assert fs.parse_axis("0.8,1.0") == [0.8, 1.0]
    with pytest.raises(Exception):
        fs.parse_axis("1.4:0.6:0.1")


def test_unknown_axis_rejected(cfg):
    with pytest.raises(ValueError):
        fs.build_setup(cfg, "real", axes={"speed": [1.0]})
    with pytest.raises(ValueError):
        fs.build_setup(cfg, "real", fixed={"nonsense": 1})


def test_slow_robot_never_completes(cfg):
    axes, fixed = fs.build_setup(cfg, "real", axes={"v_h": [1.0], "v_robot": [0.8],
                                                     "trigger_gap": [2.0], "offset": [0.45],
                                                     "h0": [3.0]})
    (r,) = fs.run_sweep(axes, fixed)
    assert r["outcome"] in ("no_trigger", "incomplete")
    assert r["completes"] is False and r["feasible"] is False
    assert r["robot_not_faster"] is True
    assert r["t_pass_complete"] is None
    assert "never_completes" in r["flags"]


def test_feasible_depends_on_corridor_length_and_clearance(cfg):
    pt = {"v_h": 0.7, "v_robot": 1.5, "trigger_gap": 2.0, "offset": 0.95,
          "corridor_width": 2.7, "h0": 3.0}
    _, fixed = fs.build_setup(cfg, "task", fixed=dict(ACCEPT_FIXED, corridor_length=30.0))
    r = fs.evaluate_point(pt, fixed)
    assert r["completes"] and r["fits_length"] and r["feasible"]
    _, short = fs.build_setup(cfg, "task", fixed=dict(ACCEPT_FIXED, corridor_length=3.0))
    r2 = fs.evaluate_point(pt, short)
    assert r2["completes"] and not r2["fits_length"] and not r2["feasible"]
    # offset that leaves the robot too close to the wall in a 2.0 m corridor
    r3 = fs.evaluate_point(dict(pt, offset=1.1, corridor_width=2.0), fixed)
    assert r3["wall_clear_ok"] is False and r3["feasible"] is False


def test_real_corridor_centred_person_needs_shift(cfg):
    axes, fixed = fs.build_setup(cfg, "real", axes={"v_h": [0.6], "v_robot": [1.5],
                                                     "trigger_gap": [2.0], "offset": [0.45],
                                                     "h0": [2.0]})
    (r,) = fs.run_sweep(axes, fixed)
    # 0.45 - 0.225 - 0.275 = -0.05 m: a centred person overlaps the pass lane
    assert r["lateral_person_clearance"] == pytest.approx(-0.05, abs=1e-6)
    assert r["person_shift_needed"] == pytest.approx(0.05 + fixed["min_person_clearance"])
    assert r["person_clear_ok"] is False and r["feasible"] is False


def test_verdict_lists_each_v_robot(cfg):
    axes, fixed = fs.build_setup(cfg, "task", axes={"v_h": [0.7, 0.8, 1.2], "h0": [3.0],
                                                     "corridor_width": [2.7],
                                                     "offset": [0.95], "trigger_gap": [2.0]},
                                 fixed=dict(ACCEPT_FIXED, corridor_length=12.0))
    rows = fs.run_sweep(axes, fixed)
    v = fs.verdict(rows, fixed)
    assert sorted(v) == [1.2, 1.35, 1.5]
    assert v[1.5]["max_v_h_feasible"] == pytest.approx(0.8)
    assert v[1.2]["n_never_complete"] >= 1           # v_h 1.2 = v_robot 1.2
    text = fs.verdict_markdown(rows, fixed)
    assert "MODEL ESTIMATE" in text and "| 1.50 |" in text


def test_cli_writes_outputs_with_columns(tmp_path):
    rc = fs.main(["--grid", "real", "--out", str(tmp_path), "--v-h", "0.6,1.0",
                  "--v-robot", "0.8,1.5", "--trigger-gap", "2.0", "--offset", "0.45",
                  "--h0", "2,3", "--quiet"])
    assert rc == 0
    names = sorted(os.listdir(str(tmp_path)))
    assert names == ["feasibility_real.csv", "feasibility_real.md",
                     "feasibility_real_params.json", "feasibility_real_verdict.md"]
    with open(str(tmp_path / "feasibility_real.csv"), newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        body = list(reader)
    assert header == fs.COLUMNS
    for col in ("t_pass_complete", "person_x_pass_complete", "required_length",
                "message_to_pass_s", "min_person_clearance", "min_wall_clearance", "feasible"):
        assert col in header
    assert len(body) == 2 * 2 * 1 * 1 * 1 * 2
    md = (tmp_path / "feasibility_real.md").read_text()
    assert "never" in md                      # the 0.8 m/s robot never passes a 1.0 m/s walker
    assert b"\r\n" not in (tmp_path / "feasibility_real.md").read_bytes()


def test_script_is_python38_syntax():
    with open(SCRIPT) as f:
        src = f.read()
    ast.parse(src, feature_version=(3, 8))
    assert src.startswith("#!/usr/bin/env python3")
