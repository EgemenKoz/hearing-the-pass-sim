"""Tests of the trial schedule generator (task T2): hearing_pass.schedule and
scripts/make_schedule.py. No ROS."""
import ast
import hashlib
import io
import json
import os
import re
import subprocess
import sys

import pytest

from hearing_pass import conventions as conv
from hearing_pass import io_formats as iof
from hearing_pass import schedule as sch

PARTICIPANTS = list(range(1, 101))


@pytest.fixture(scope="module")
def schedules():
    return {p: sch.generate_schedule(p) for p in PARTICIPANTS}


def _max_run(values):
    best = run = 0
    prev = None
    for v in values:
        run = run + 1 if v == prev else 1
        prev = v
        best = max(best, run)
    return best


# --------------------------------------------------------------------------- counts / constraints

def test_shape_and_columns(schedules, cfg):
    nb = cfg.get_path("session.n_blocks")
    r = cfg.get_path("session.robot_per_block")
    c = cfg.get_path("session.catch_per_block")
    for p, rows in schedules.items():
        assert len(rows) == nb * (r + c) == 30
        assert [list(row.keys()) for row in rows] == [iof.SCHEDULE_COLUMNS] * len(rows)
        assert [row["walk_index"] for row in rows] == list(range(1, 31))
        assert [row["block"] for row in rows] == [b for b in (1, 2, 3) for _ in range(10)]
        assert [row["trial"] for row in rows] == list(range(1, 11)) * 3
        assert all(row["participant"] == p and row["seed"] == p for row in rows)
        for row in rows:
            assert row["stimulus_id"] == "%s_%s" % (row["message"], row["side"])
            assert row["type"] in ("robot", "catch")


def test_session_cell_counts(schedules):
    for rows in schedules.values():
        robot = [r for r in rows if r["type"] == "robot"]
        assert len(robot) == 24
        for m in conv.MESSAGES:
            for s in conv.SIDES:
                assert sum(1 for r in robot if r["message"] == m and r["side"] == s) == 4


def test_block_counts(schedules):
    for rows in schedules.values():
        for b in (1, 2, 3):
            blk = [r for r in rows if r["block"] == b]
            robot = [r for r in blk if r["type"] == "robot"]
            assert len(robot) == 8
            assert sum(1 for r in blk if r["type"] == "catch") == 2
            for m in conv.MESSAGES:
                assert sum(1 for r in robot if r["message"] == m) in (2, 3)
            for s in conv.SIDES:
                assert sum(1 for r in robot if r["side"] == s) == 4


def test_runs_across_blocks(schedules):
    for rows in schedules.values():
        robot = [r for r in rows if r["type"] == "robot"]  # catch walks are transparent
        assert _max_run([r["message"] for r in robot]) <= 2
        assert _max_run([r["side"] for r in robot]) <= 3
        # consequently also true with catch walks breaking runs, and within each block
        assert _max_run([r["message"] for r in rows if r["type"] == "robot"]) <= 2


def test_catch_positions(schedules):
    for rows in schedules.values():
        for row in rows:
            if row["type"] == "catch":
                assert row["trial"] != 1
        types = [r["type"] for r in rows]
        for a, b in zip(types, types[1:]):
            assert not (a == "catch" and b == "catch")


def test_catch_logging_cells(schedules):
    for rows in schedules.values():
        catch = [r for r in rows if r["type"] == "catch"]
        cells = sorted(r["stimulus_id"] for r in catch)
        assert cells == sorted(conv.STIMULUS_IDS)  # 6 catch walks: every cell once


def test_codes(schedules):
    for rows in schedules.values():
        codes = [r["code"] for r in rows]
        assert len(set(codes)) == len(codes)
        for code in codes:
            assert isinstance(code, str)
            assert re.match(r"^[1-9][0-9]{3,4}$", code)
            assert all(code[i] != code[i + 1] for i in range(len(code) - 1))
        # mixed: each robot cell 2 x 4-digit + 2 x 5-digit, catch 3 + 3
        for sid in conv.STIMULUS_IDS:
            lens = sorted(len(r["code"]) for r in rows
                          if r["type"] == "robot" and r["stimulus_id"] == sid)
            assert lens == [4, 4, 5, 5]
        lens = sorted(len(r["code"]) for r in rows if r["type"] == "catch")
        assert lens == [4, 4, 4, 5, 5, 5]


def test_check_schedule_accepts_all(schedules):
    for rows in schedules.values():
        assert sch.check_schedule(rows) == []


def test_schedules_differ_between_participants(schedules):
    orders = set(tuple(r["stimulus_id"] + r["type"] for r in rows) for rows in schedules.values())
    assert len(orders) == len(schedules)


def test_fixed_code_digits():
    for d in ("4", "5"):
        rows = sch.generate_schedule(5, code_digits=d)
        assert all(len(r["code"]) == int(d) for r in rows)
        assert sch.check_schedule(rows) == []


# --------------------------------------------------------------------------- violations detected

def test_check_detects_violations():
    rows = sch.generate_schedule(1)
    assert sch.check_schedule(rows) == []
    # catch first in block
    bad = [dict(r) for r in rows]
    bad[0]["type"], bad[1]["type"] = "catch", bad[1]["type"]
    assert sch.check_schedule(bad)
    # duplicate code
    bad = [dict(r) for r in rows]
    bad[5]["code"] = bad[4]["code"]
    assert any("unique" in e for e in sch.check_schedule(bad))
    # repeated adjacent digit
    bad = [dict(r) for r in rows]
    bad[3]["code"] = "11234"
    assert any("bad code" in e for e in sch.check_schedule(bad))
    # leading zero
    bad = [dict(r) for r in rows]
    bad[3]["code"] = "0123"
    assert any("bad code" in e for e in sch.check_schedule(bad))
    # wrong stimulus id
    bad = [dict(r) for r in rows]
    bad[2]["stimulus_id"] = "X_Y"
    assert any("stimulus_id" in e for e in sch.check_schedule(bad))
    # wrong length
    assert sch.check_schedule(rows[:-1])


def _rows_from_tokens(blocks, participant=1):
    codes = [str(c) for c in range(1000, 2000) if sch.code_ok(c)]
    rows, w = [], 0
    for b, toks in enumerate(blocks, 1):
        for t, (m, s) in enumerate(toks, 1):
            w += 1
            rows.append({"participant": participant, "seed": participant, "block": b,
                         "trial": t, "walk_index": w, "type": "robot", "message": m,
                         "side": s, "stimulus_id": "%s_%s" % (m, s),
                         "code": codes[w]})
    return rows


def test_side_run_across_block_boundary_detected():
    """Each block is valid on its own; the side run L L L | L spans the boundary."""
    b1 = [("P", "R"), ("I", "R"), ("A", "R"), ("P", "L"), ("I", "L"), ("A", "L")]
    b2 = [("P", "L"), ("I", "R"), ("A", "R"), ("P", "R"), ("I", "L"), ("A", "L")]
    sizes = dict(n_blocks=2, robot_per_block=6, catch_per_block=0)
    for blk in (b1, b2):
        assert sch.check_schedule(_rows_from_tokens([blk]), n_blocks=1, robot_per_block=6,
                                  catch_per_block=0) == []
    errs = sch.check_schedule(_rows_from_tokens([b1, b2]), **sizes)
    assert any("side repeats 4" in e for e in errs), errs
    assert not sch._robot_order_ok(b1 + b2, 2, 6)


def test_message_run_across_block_boundary_detected():
    b1 = [("P", "R"), ("I", "L"), ("A", "R"), ("P", "L"), ("I", "R"), ("A", "L")]
    b2 = [("A", "R"), ("A", "L"), ("P", "R"), ("I", "L"), ("P", "L"), ("I", "R")]
    errs = sch.check_schedule(_rows_from_tokens([b1, b2]), n_blocks=2, robot_per_block=6,
                              catch_per_block=0)
    assert any("message repeats 3" in e for e in errs), errs


def test_runs_count_through_catch_walks():
    """Catch walks are transparent: L L [catch] L L is a side run of 4."""
    rows = sch.generate_schedule(1)
    robot = [r for r in rows if r["type"] == "robot"]
    assert sch._max_run([r["side"] for r in robot]) <= 3
    assert not sch._robot_order_ok([("P", "L"), ("I", "L"), ("A", "L"), ("P", "L")], 1, 4)


def test_catch_back_to_back_across_blocks_detected():
    rows = [dict(r) for r in sch.generate_schedule(2)]
    # put a catch at the last walk of block 1 and the first of block 2
    rows[9]["type"] = "catch"
    rows[10]["type"] = "catch"
    errs = sch.check_schedule(rows)
    assert any("back to back" in e for e in errs)
    assert any("first" in e for e in errs)


def test_catch_position_sets():
    sets = sch._catch_position_sets(10, 2)
    assert len(sets) == 28  # C(9,2) - 8 adjacent pairs, position 1 excluded
    for a, b in sets:
        assert 2 <= a < b <= 10 and b - a >= 2


# --------------------------------------------------------------------------- determinism

GOLDEN_SHA256 = {
    # sha256 of schedule_csv_text(generate_schedule(p)); pins the exact output so a change of
    # the algorithm, the RNG usage or the Python version cannot pass unnoticed. If the algorithm
    # is changed on purpose: bump SCHEDULE_VERSION and update these values.
    1: "9e7249432853428bb80ff6cf12c7235813a2f00f32c6738b6ceb397eb131dd69",
    42: "b95828b8b9e12a7c0a0bfb45e489b5f226e1310e10d9fe598e5a4cc1c97e8376",
    999: "2f4c428c6ebd584995a277b3622d3d2ad9d63db89fcf061bdfaed1a3e711f560",
}


@pytest.mark.parametrize("p", sorted(GOLDEN_SHA256))
def test_golden_output(p):
    text = sch.schedule_csv_text(sch.generate_schedule(p))
    assert hashlib.sha256(text.encode("utf-8")).hexdigest() == GOLDEN_SHA256[p]


def test_same_id_same_schedule(schedules):
    for p in (1, 17, 100):
        assert sch.generate_schedule(p) == schedules[p]
        assert sch.generate_schedule(p, seed=p) == schedules[p]


def test_seed_changes_schedule():
    a = sch.generate_schedule(7)
    b = sch.generate_schedule(7, seed=1007)
    assert a != b
    assert all(r["seed"] == 1007 and r["participant"] == 7 for r in b)
    assert sch.generate_schedule(7, seed=1007) == b


def test_independent_of_global_random_state():
    import random
    random.seed(123)
    a = sch.generate_schedule(11)
    random.seed(456)
    random.random()
    b = sch.generate_schedule(11)
    assert a == b


def test_deterministic_in_fresh_interpreter(repo_root):
    """Same schedule in a new process (no state shared with this one, different hash seed)."""
    code = ("import sys, hashlib; sys.path.insert(0, %r); from hearing_pass import schedule as s;"
            "print(hashlib.sha256(s.schedule_csv_text(s.generate_schedule(42)).encode())"
            ".hexdigest())" % os.path.join(repo_root, "src"))
    env = dict(os.environ, PYTHONHASHSEED="987")
    out = subprocess.check_output([sys.executable, "-c", code], env=env).decode().strip()
    assert out == GOLDEN_SHA256[42]


def test_bad_arguments():
    with pytest.raises(sch.ScheduleError):
        sch.generate_schedule(0)
    with pytest.raises(sch.ScheduleError):
        sch.generate_schedule(1000)
    with pytest.raises(sch.ScheduleError):
        sch.generate_schedule(1, seed=-1)
    with pytest.raises(sch.ScheduleError):
        sch.generate_schedule(1, code_digits="6")
    with pytest.raises(sch.ScheduleError):
        sch.generate_schedule(1, robot_per_block=7)  # odd: sides cannot be balanced
    with pytest.raises(sch.ScheduleError):
        sch.generate_schedule(1, n_blocks=1, robot_per_block=8)  # 8 not a multiple of 6


def test_sizes_from_config(cfg):
    cfg.set_path("session.n_blocks", 2)
    cfg.set_path("session.robot_per_block", 6)
    cfg.set_path("session.catch_per_block", 1)
    rows = sch.schedule_from_config(cfg, 4)
    assert len(rows) == 14
    assert sch.check_schedule(rows, cfg=cfg) == []
    robot = [r for r in rows if r["type"] == "robot"]
    for sid in conv.STIMULUS_IDS:
        assert sum(1 for r in robot if r["stimulus_id"] == sid) == 2


# --------------------------------------------------------------------------- files

def test_csv_json_round_trip(tmp_path):
    rows = sch.generate_schedule(3)
    csv_path, json_path = sch.write_schedule(rows, str(tmp_path / "P003"))
    assert os.path.basename(csv_path) == "schedule_P003.csv"
    assert os.path.basename(json_path) == "schedule_P003.json"
    assert sch.read_schedule(csv_path) == rows
    assert sch.read_schedule(json_path) == rows
    assert iof.check_columns(csv_path, "schedule")
    for path in (csv_path, json_path):
        with open(path, "rb") as f:
            raw = f.read()
        assert b"\r\n" not in raw
    with io.open(csv_path, "r", encoding="utf-8", newline="") as f:
        assert f.read() == sch.schedule_csv_text(rows)
    obj = json.load(open(json_path))
    assert obj["participant"] == 3 and obj["seed"] == 3
    assert obj["columns"] == iof.SCHEDULE_COLUMNS
    assert obj["schedule_version"] == sch.SCHEDULE_VERSION
    assert obj["walks"] == rows


def test_round_trip_keeps_code_text(tmp_path):
    rows = sch.generate_schedule(9)
    rows[0]["code"] = "0473"  # a leading zero must survive the round trip as text
    csv_path, json_path = sch.write_schedule(rows, str(tmp_path))
    assert sch.read_schedule(csv_path)[0]["code"] == "0473"
    assert sch.read_schedule(json_path)[0]["code"] == "0473"


def test_synthetic_names(tmp_path):
    rows = sch.generate_schedule(12)
    csv_path, json_path = sch.write_schedule(rows, str(tmp_path), synthetic=True)
    assert os.path.basename(csv_path) == "SYNTHETIC_schedule_P012.csv"
    assert os.path.basename(json_path) == "SYNTHETIC_schedule_P012.json"
    assert json.load(open(json_path))["synthetic"] is True


def _run_cli(repo_root, *args):
    script = os.path.join(repo_root, "scripts", "make_schedule.py")
    p = subprocess.run([sys.executable, script] + list(args), stdout=subprocess.PIPE,
                       stderr=subprocess.PIPE)
    return p.returncode, p.stdout.decode(), p.stderr.decode()


def test_cli_write_check_and_refuse(repo_root, tmp_path):
    out = str(tmp_path / "P005")
    rc, so, se = _run_cli(repo_root, "5", "--out", out)
    assert rc == 0, se
    csv_path = os.path.join(out, "schedule_P005.csv")
    assert sch.read_schedule(csv_path) == sch.generate_schedule(5)
    rc, so, _ = _run_cli(repo_root, "5", "--out", out)          # identical -> unchanged
    assert rc == 0 and "unchanged" in so
    rc, _, se = _run_cli(repo_root, "5", "--seed", "77", "--out", out)  # different -> refused
    assert rc == 2 and "REFUSED" in se
    assert sch.read_schedule(csv_path) == sch.generate_schedule(5)
    rc, _, _ = _run_cli(repo_root, "5", "--seed", "77", "--out", out, "--force")
    assert rc == 0 and sch.read_schedule(csv_path) == sch.generate_schedule(5, seed=77)
    rc, so, _ = _run_cli(repo_root, "--check", csv_path)
    assert rc == 0 and so.startswith("OK")
    rc, so, _ = _run_cli(repo_root, "--check", os.path.join(out, "schedule_P005.json"))
    assert rc == 0
    # tamper -> invalid
    rows = sch.read_schedule(csv_path)
    rows[1]["code"] = rows[0]["code"]
    bad_dir = str(tmp_path / "bad")
    bad_csv, _ = sch.write_schedule(rows, bad_dir)
    rc, so, _ = _run_cli(repo_root, "--check", bad_csv)
    assert rc == 1 and "INVALID" in so


def test_cli_dry_run_writes_nothing(repo_root, tmp_path):
    out = str(tmp_path / "none")
    rc, so, _ = _run_cli(repo_root, "8", "--out", out, "--dry-run")
    assert rc == 0 and "dry run" in so
    assert not os.path.exists(out)


# --------------------------------------------------------------------------- Python 3.8

@pytest.mark.parametrize("rel", ["src/hearing_pass/schedule.py", "scripts/make_schedule.py"])
def test_py38_compatible_source(repo_root, rel):
    path = os.path.join(repo_root, rel)
    with open(path, "rb") as f:
        raw = f.read()
    assert b"\r\n" not in raw
    src = raw.decode("utf-8")
    ast.parse(src, filename=rel, feature_version=(3, 8))
    for pat in (r"\.removeprefix\(", r"\.removesuffix\(", r"import numpy", r"import pandas",
                r"import rospy"):
        assert not re.search(pat, src), "%s uses %s" % (rel, pat)
    calls = [n.func.id for n in ast.walk(ast.parse(src))
             if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)]
    assert "hash" not in calls  # hash() of a str is salted per process
    assert "from __future__ import annotations" in src


# --------------------------------------------------------------------------- git file modes

# Scripts that are meant to be run directly (shebang). A clone on Windows has
# core.filemode=false, so a new file would be added as 100644 unless the mode is
# set with "git update-index --chmod=+x". On the robot it must be executable
# (rosrun / ./script.py).
_EXEC_SCRIPTS = ["scripts/make_schedule.py", "scripts/stimuli_check.py",
                 "scripts/feasibility_sweep.py", "scripts/make_placeholder_stimuli.py"]


def _git_index_modes(repo_root):
    """Return {path: mode} for scripts/ in the git index, or None without git."""
    try:
        out = subprocess.run(["git", "-C", repo_root, "ls-files", "-s", "--", "scripts"],
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=30)
    except (OSError, subprocess.SubprocessError):
        return None
    if out.returncode != 0:
        return None
    modes = {}
    for line in out.stdout.decode("utf-8", "replace").splitlines():
        meta, _, path = line.partition("\t")
        if meta:
            modes[path] = meta.split()[0]
    return modes


@pytest.mark.parametrize("rel", _EXEC_SCRIPTS)
def test_script_has_lf_shebang(repo_root, rel):
    with open(os.path.join(repo_root, rel), "rb") as f:
        first = f.readline()
    assert first == b"#!/usr/bin/env python3\n", "%s: bad shebang line %r" % (rel, first)


@pytest.mark.parametrize("rel", _EXEC_SCRIPTS)
def test_script_is_executable_in_git_index(repo_root, rel):
    modes = _git_index_modes(repo_root)
    if modes is None:
        pytest.skip("not a git work tree or git not available")
    assert rel in modes, ("%s is not in the git index; add it with "
                          "'git update-index --add --chmod=+x %s'" % (rel, rel))
    assert modes[rel] == "100755", ("%s has mode %s in the git index; run "
                                    "'git update-index --chmod=+x %s'" % (rel, modes[rel], rel))


def test_indexed_shebang_scripts_are_executable(repo_root):
    """Every script under scripts/ that is in the index and starts with '#!'
    must be 100755 (catches the next new script added from a Windows clone)."""
    modes = _git_index_modes(repo_root)
    if modes is None:
        pytest.skip("not a git work tree or git not available")
    bad = []
    for path, mode in sorted(modes.items()):
        full = os.path.join(repo_root, path)
        if not os.path.isfile(full):
            continue
        with open(full, "rb") as f:
            if f.read(2) != b"#!":
                continue
        if mode != "100755":
            bad.append("%s (%s)" % (path, mode))
    assert not bad, "shebang scripts not executable in the git index: %s" % ", ".join(bad)
