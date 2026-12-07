"""T9 (integration / documentation) tests, no ROS:

- scripts/demo_offline_session.py writes a complete SYNTHETIC session in the INTERFACES section 4
  formats, deterministically, and analysis/compute_measures.py turns it into a SYNTHETIC summary;
- scripts/demo_synthetic.sh, the Makefile, CMakeLists.txt and package.xml are consistent with the
  repo (files exist, ROS deps declared, recipes use tabs, LF);
- every key of config/experiment.yaml carries a comment (T9: "document every config parameter").
"""
from __future__ import annotations

import ast
import csv
import importlib.util
import json
import os
import re
import shutil
import subprocess
import sys

import pytest

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
DEMO_SET = ["robot.v_robot=1.2", "robot.v_robot_limit=1.2", "trigger.shift_start=trigger",
            "trigger.trigger_gap=2.5", "person_sim.v_h=0.5"]


def _load_demo():
    path = os.path.join(REPO, "scripts", "demo_offline_session.py")
    spec = importlib.util.spec_from_file_location("demo_offline_session", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _set_args(items):
    out = []
    for kv in items:
        out += ["--set", kv]
    return out


@pytest.fixture(scope="module")
def demo_session(tmp_path_factory):
    data = tmp_path_factory.mktemp("data")
    demo = _load_demo()
    rc = demo.main(["901", "--data-dir", str(data), "--quiet"] + _set_args(DEMO_SET))
    assert rc == 0
    return os.path.join(str(data), "SYNTHETIC_P901")


def _rows(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def test_demo_session_files_and_labels(demo_session):
    from hearing_pass import io_formats as iof
    names = sorted(os.listdir(demo_session))
    assert names and all(n.startswith("SYNTHETIC_") for n in names), names
    for wi in range(1, 31):
        assert iof.trial_csv_name(wi, True) in names
    for kind, name in (("events", "SYNTHETIC_events.csv"), ("responses", "SYNTHETIC_responses.csv"),
                       ("trial", "SYNTHETIC_trial_01.csv"),
                       ("person_track_log", "SYNTHETIC_person_track_log.csv")):
        assert iof.check_columns(os.path.join(demo_session, name), kind), name
    sj = json.load(open(os.path.join(demo_session, "SYNTHETIC_session.json")))
    assert sj["synthetic"] is True and sj["mode"] == "sim" and "SYNTHETIC" in sj["label"]
    assert sj["overrides"]["robot.v_robot"] == 1.2 and sj["status"] == "completed"
    for n in names:
        if n.endswith((".csv", ".json", ".md")):
            assert b"\r\n" not in open(os.path.join(demo_session, n), "rb").read(), n


def test_demo_session_content(demo_session):
    resp = _rows(os.path.join(demo_session, "SYNTHETIC_responses.csv"))
    assert len(resp) == 30
    assert sum(r["type"] == "catch" for r in resp) == 6
    assert all(r["outcome"] == "catch_done" for r in resp if r["type"] == "catch")
    robot = [r for r in resp if r["type"] == "robot"]
    assert sum(r["outcome"] == "completed" for r in robot) >= 10   # the demo config passes
    assert all(r["code_correct"] == "NA" and r["side_answer"] == "NA" for r in resp)
    ev = _rows(os.path.join(demo_session, "SYNTHETIC_events.csv"))
    names = [e["event"] for e in ev]
    assert names.count("trial_start") == 30 and names.count("trial_end") == 30
    assert names.count("person_response") == 30
    completed = set(r["trial_id"] for r in robot if r["outcome"] == "completed")
    t0_trials = set(e["trial_id"] for e in ev if e["event"] == "t0")
    assert completed <= t0_trials


def test_demo_session_is_deterministic(demo_session, tmp_path):
    demo = _load_demo()
    assert demo.main(["901", "--data-dir", str(tmp_path), "--quiet"] + _set_args(DEMO_SET)) == 0
    other = os.path.join(str(tmp_path), "SYNTHETIC_P901")
    for name in ("SYNTHETIC_responses.csv", "SYNTHETIC_trial_07.csv",
                 "SYNTHETIC_person_track_log.csv", "SYNTHETIC_schedule_P901.csv"):
        assert open(os.path.join(other, name), "rb").read() == \
            open(os.path.join(demo_session, name), "rb").read(), name
    ev_a = [(e["event"], e["t_ros"]) for e in _rows(os.path.join(other, "SYNTHETIC_events.csv"))]
    ev_b = [(e["event"], e["t_ros"]) for e in _rows(os.path.join(demo_session,
                                                                  "SYNTHETIC_events.csv"))]
    assert ev_a == ev_b


def test_demo_refuses_existing_folder_and_bad_config(demo_session, capsys):
    demo = _load_demo()
    data = os.path.dirname(demo_session)
    assert demo.main(["901", "--data-dir", data, "--quiet"]) == 2
    assert demo.main(["902", "--data-dir", data, "--quiet", "--set", "robot.v_robot=1.2"]) == 2
    assert not os.path.exists(os.path.join(data, "SYNTHETIC_P902"))


def test_demo_with_shipped_config_runs(tmp_path):
    """The shipped config is infeasible (protocol section 3): every robot walk ends without a
    message at person_sim.v_h 1.0 > v_robot 0.80; the generator still writes a full session."""
    demo = _load_demo()
    assert demo.main(["903", "--data-dir", str(tmp_path), "--quiet", "--no-camera"]) == 0
    d = os.path.join(str(tmp_path), "SYNTHETIC_P903")
    resp = _rows(os.path.join(d, "SYNTHETIC_responses.csv"))
    assert len(resp) == 30
    assert not os.path.exists(os.path.join(d, "SYNTHETIC_person_track_log.csv"))
    from hearing_pass.config import load_config
    cfg = load_config()
    if cfg.get_path("robot.v_robot") <= cfg.get_path("person_sim.v_h"):
        assert all(r["outcome"] == "no_trigger" for r in resp if r["type"] == "robot")


def test_analysis_on_demo_session_is_labelled_synthetic(demo_session, tmp_path):
    pytest.importorskip("pandas")
    pytest.importorskip("matplotlib")
    out = str(tmp_path / "out")
    r = subprocess.run([sys.executable, os.path.join(REPO, "analysis", "compute_measures.py"),
                        demo_session, "--out", out], capture_output=True, text=True, timeout=300)
    assert r.returncode == 0, r.stderr
    summary = os.path.join(out, "SYNTHETIC_pilot_summary.md")
    head = open(summary, encoding="utf-8").readline()
    assert "SYNTHETIC" in head
    assert os.path.isfile(os.path.join(out, "SYNTHETIC_measures_trials.csv"))
    assert any(n.startswith("SYNTHETIC_") and n.endswith(".png") for n in os.listdir(out))
    assert not [n for n in os.listdir(out) if not n.startswith("SYNTHETIC_")]


# --------------------------------------------------------------------------- files of T9

def _text(rel):
    with open(os.path.join(REPO, rel), "rb") as f:
        raw = f.read()
    return raw


@pytest.mark.parametrize("rel", ["scripts/demo_offline_session.py", "scripts/demo_synthetic.sh",
                                 "Makefile", "README.md", "requirements.txt", "CMakeLists.txt",
                                 "package.xml", "config/experiment.yaml",
                                 "docs/EXPERIMENT_PROTOCOL.md", "docs/IMPLEMENTATION_TASKS.md",
                                 "docs/INTERFACES.md", "docs/ROBOT_SETUP.md"])
def test_lf_line_endings(rel):
    assert b"\r\n" not in _text(rel), rel


def test_demo_offline_is_python38_and_has_shebang():
    src = _text("scripts/demo_offline_session.py").decode("utf-8")
    assert src.startswith("#!/usr/bin/env python3\n")
    ast.parse(src, feature_version=(3, 8))
    for pat in (r"\.removeprefix\(", r"default_rng", r"^\s*match\s+\S+\s*:\s*$"):
        assert not re.search(pat, src, flags=re.M), pat


def test_demo_script_syntax():
    src = _text("scripts/demo_synthetic.sh").decode("utf-8")
    assert src.startswith("#!/usr/bin/env bash\n")
    bash = shutil.which("bash")
    if bash is None:
        pytest.skip("no bash")
    r = subprocess.run([bash, "-n", os.path.join(REPO, "scripts", "demo_synthetic.sh")],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_makefile_targets_and_tabs():
    text = _text("Makefile").decode("utf-8")
    targets = set(re.findall(r"^([a-z][a-z-]*):", text, flags=re.M))
    for t in ("test", "feasibility", "schedule", "demo", "demo-offline", "analysis"):
        assert t in targets, t
    lines = text.split("\n")
    for i, line in enumerate(lines):
        if re.match(r"^[a-z][a-z-]*:", line):        # recipe lines after a target use tabs
            j = i + 1
            while j < len(lines) and lines[j].strip():
                assert lines[j].startswith("\t"), "Makefile line %d: %r" % (j + 1, lines[j])
                j += 1
    for rel in re.findall(r"((?:scripts|analysis)/[\w./]+\.(?:py|sh))", text):
        assert os.path.isfile(os.path.join(REPO, rel)), rel


def _rospy_scripts():
    out = []
    for n in sorted(os.listdir(os.path.join(REPO, "scripts"))):
        if n.endswith(".py"):
            src = _text("scripts/" + n).decode("utf-8")
            if re.search(r"^\s*import rospy", src, flags=re.M):
                out.append(n)
    return out


def test_cmakelists_installs_existing_scripts_and_all_nodes():
    text = _text("CMakeLists.txt").decode("utf-8")
    listed = re.findall(r"scripts/([\w.]+)", text)
    for n in listed:
        assert os.path.isfile(os.path.join(REPO, "scripts", n)), n
    for n in _rospy_scripts():
        assert n in listed, "rospy script %s not installed" % n


def test_package_xml_declares_imported_ros_packages():
    text = _text("package.xml").decode("utf-8")
    deps = set(re.findall(r"<exec_depend>([\w-]+)</exec_depend>", text))
    used = set()
    for n in os.listdir(os.path.join(REPO, "scripts")):
        if n.endswith(".py"):
            src = _text("scripts/" + n).decode("utf-8")
            used |= set(re.findall(r"^\s*from (\w+_(?:msgs|srvs))\.(?:msg|srv) import",
                                   src, flags=re.M))
            if re.search(r"^\s*import rospy", src, flags=re.M):
                used.add("rospy")
    assert used, "no ROS imports found"
    assert used <= deps, "missing exec_depend: %s" % sorted(used - deps)


def test_every_config_key_has_a_comment():
    text = _text("config/experiment.yaml").decode("utf-8")
    missing = []
    for i, line in enumerate(text.split("\n"), 1):
        if re.match(r"^\s*[A-Za-z_][A-Za-z_0-9]*:\s*[^\s#]", line) and "#" not in line:
            missing.append("%d: %s" % (i, line))
    assert not missing, missing


def test_readme_links_exist():
    text = _text("README.md").decode("utf-8")
    for rel in re.findall(r"\]\(((?:docs|tracking|stimuli)/[^)#\s]+)\)", text):
        assert os.path.exists(os.path.join(REPO, rel)), rel
