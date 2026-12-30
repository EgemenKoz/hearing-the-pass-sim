"""Tests of hearing_pass.log_check on SYNTHETIC logs written here (participant code TEST01).

Nothing in these files is pilot data. Columns and event fields follow what run_session.py and
trial_logic.py write; the participant cell holds TEST01 where a real log has an integer.
"""
import os
import subprocess
import sys

import pytest

from hearing_pass import conventions as conv
from hearing_pass import io_formats as iof
from hearing_pass import log_check as lc

WALKS = [("P", "R"), ("I", "L"), ("I", "R"), ("A", "L"), ("A", "R")]


def write_session(root, walks=WALKS, shift_side=None):
    """SYNTHETIC session folder. ``shift_side``: {walk_index: side the robot really took}."""
    d = root / "SYNTHETIC_TEST01"
    d.mkdir()
    events, responses = [], []
    for wi, (message, side) in enumerate(walks, 1):
        tid = "TEST01_B1_T%02d" % wi
        sid = conv.stimulus_id(message, side)
        driven = (shift_side or {}).get(wi, side)
        common = {"participant": "TEST01", "block": 1, "trial": wi, "walk_index": wi,
                  "trial_id": tid}
        start = {"type": "robot", "message": message, "side": side, "stimulus_id": sid,
                 "params": {"audio_mode": "aplay", "stimulus_placeholder": False,
                            "stimulus": {"id": sid, "text": conv.message_text(message, side)}}}
        for name, data in (("trial_start", start), ("message_onset", {"stimulus_id": sid}),
                           ("shift_start", {"side": driven}), ("pass_complete", {}),
                           ("trial_end", {"outcome": "completed", "valid_auto": True})):
            events.append(dict(common, event=name, data=data))
        responses.append(dict(common, type="robot", message=message, side=side,
                              stimulus_id=sid, valid=True, outcome="completed", note="SYNTHETIC"))
        iof.write_csv(str(d / iof.trial_csv_name(wi, True)), iof.TRIAL_COLUMNS,
                      [{"t_trial": 0.0, "robot_y": 0.0},
                       {"t_trial": 1.0, "robot_y": conv.lane_y(driven, 0.5)}])
    iof.write_csv(str(d / iof.events_csv_name(True)), iof.EVENTS_COLUMNS, events)
    iof.write_csv(str(d / iof.responses_csv_name(True)), iof.RESPONSES_COLUMNS, responses)
    return d


def run_cli(repo_root, session, plan="pilot5"):
    script = os.path.join(repo_root, "scripts", "check_session_log.py")
    p = subprocess.run([sys.executable, script, str(session), "--plan", plan],
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    return p.returncode, p.stdout + p.stderr


def test_complete_synthetic_session(tmp_path, repo_root):
    code, out = run_cli(repo_root, write_session(tmp_path))
    assert code == 0, out
    assert "RESULT: complete" in out and "PROBLEM" not in out


def test_missing_walk(tmp_path, repo_root):
    d = write_session(tmp_path, walks=WALKS[:-1])
    result = lc.check_session(d, lc.parse_plan("pilot5"))
    assert result["missing"] == ["A_R"] and not result["complete"]
    assert run_cli(repo_root, d)[0] == 1


def test_mismatched_side(tmp_path, repo_root):
    d = write_session(tmp_path, shift_side={2: "R"})      # message for L, robot went R
    result = lc.check_session(d, lc.parse_plan("pilot5"))
    assert result["missing"] == ["I_L"] and not result["complete"]
    assert any("robot moved to side R" in p for p in result["walks"][1]["problems"])
    assert run_cli(repo_root, d)[0] == 1


def test_wrong_wording_for_the_side(tmp_path):
    d = write_session(tmp_path)
    path = str(d / iof.events_csv_name(True))
    rows = iof.read_events(path)
    for r in rows:
        if r["trial_id"].endswith("T04") and r["event"] == "trial_start":
            r["data"]["params"]["stimulus"]["text"] = conv.message_text("A", "R")
    iof.write_csv(path, iof.EVENTS_COLUMNS, rows)
    result = lc.check_session(d, lc.parse_plan("pilot5"))
    assert result["missing"] == ["A_L"]
    assert any("logged text" in p for p in result["walks"][3]["problems"])


def test_empty_log(tmp_path, repo_root):
    d = tmp_path / "SYNTHETIC_TEST01"
    d.mkdir()
    (d / iof.events_csv_name(True)).write_text("")
    result = lc.check_session(d, lc.parse_plan("pilot5"))
    assert sorted(result["missing"]) == sorted(lc.PILOT_PLAN) and not result["complete"]
    assert run_cli(repo_root, d)[0] == 1


def test_unreadable_input_and_bad_plan(tmp_path, repo_root):
    assert run_cli(repo_root, tmp_path / "no_such_folder")[0] == 2
    with pytest.raises(lc.LogCheckError):
        lc.parse_plan("I_X")
    d = write_session(tmp_path)
    (d / iof.events_csv_name(True)).write_text("a,b\n1,2\n")
    assert run_cli(repo_root, d)[0] == 2
