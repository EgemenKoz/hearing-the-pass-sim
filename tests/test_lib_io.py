"""Tests of hearing_pass.io_formats."""
import json
import math
import os

import numpy as np
import pytest

from hearing_pass import io_formats as iof


def test_names_and_dirs(tmp_path):
    assert iof.participant_tag(3) == "P003"
    assert iof.participant_tag(3, synthetic=True) == "SYNTHETIC_P003"
    d = iof.session_dir(str(tmp_path), 3)
    assert d == os.path.join(str(tmp_path), "P003") and not os.path.exists(d)
    ds = iof.session_dir(str(tmp_path), 12, synthetic=True, create=True)
    assert os.path.isdir(ds) and os.path.basename(ds) == "SYNTHETIC_P012"
    assert iof.trial_csv_name(4) == "trial_04.csv"
    assert iof.trial_csv_name(31, synthetic=True) == "SYNTHETIC_trial_31.csv"
    assert iof.trial_csv_name(123) == "trial_123.csv"
    assert iof.schedule_csv_name(7) == "schedule_P007.csv"
    assert iof.schedule_json_name(7, True) == "SYNTHETIC_schedule_P007.json"
    assert iof.events_csv_name(True) == "SYNTHETIC_events.csv"
    assert iof.responses_csv_name() == "responses.csv"
    assert iof.session_json_name(True) == "SYNTHETIC_session.json"
    assert iof.synthetic_name("SYNTHETIC_x.csv", True) == "SYNTHETIC_x.csv"
    assert iof.is_synthetic_name(os.path.join(ds, "trial_01.csv"))
    assert iof.is_synthetic_name("SYNTHETIC_events.csv")
    assert not iof.is_synthetic_name(os.path.join(d, "events.csv"))


def test_session_paths_all_synthetic(tmp_path):
    paths = iof.session_paths(str(tmp_path), 5, synthetic=True)
    for key, p in paths.items():
        if key == "dir":
            assert os.path.basename(p) == "SYNTHETIC_P005"
        else:
            assert os.path.basename(p).startswith("SYNTHETIC_"), key


def test_trial_id_roundtrip():
    tid = iof.trial_id(3, 1, 4)
    assert tid == "P003_B1_T04"
    assert iof.parse_trial_id(tid) == (3, 1, 4)
    assert iof.parse_trial_id("P003_B2_T10_R1") == (3, 2, 10)
    with pytest.raises(ValueError):
        iof.parse_trial_id("trial4")


def test_column_lists_match_contract():
    assert iof.TRIAL_COLUMNS == ["t_trial", "t_ros", "state", "robot_x", "robot_y", "robot_yaw",
                                 "robot_v", "cmd_v", "cmd_w", "ref_y", "person_x", "person_y",
                                 "person_age", "gap_along", "edge_dist"]
    assert iof.SCHEDULE_COLUMNS[:5] == ["participant", "seed", "block", "trial", "walk_index"]
    assert iof.EVENTS_COLUMNS[-1] == "data"
    assert "valid_auto" in iof.RESPONSES_COLUMNS and "repeat_of" in iof.RESPONSES_COLUMNS
    assert iof.PERSON_TRACK_LOG_COLUMNS == ["t_ros", "x", "y", "confidence"]
    for name, cols in iof.COLUMNS.items():
        assert len(cols) == len(set(cols)), name


def test_format_and_parse_values():
    assert iof.format_value(None) == ""
    assert iof.format_value(float("nan")) == ""
    assert iof.format_value(True) == "true" and iof.format_value(np.bool_(False)) == "false"
    assert iof.format_value(1.5) == "1.500000"
    assert iof.format_value(np.float32(0.25)) == "0.250000"
    assert iof.format_value(np.int64(7)) == "7"
    assert iof.format_value(1733580000.123456) == "1733580000.123456"
    assert iof.format_value({"b": 1, "a": [1, 2]}) == '{"a":[1,2],"b":1}'
    assert iof.format_value("I_R") == "I_R"
    assert iof.parse_value("") is None
    assert iof.parse_value("true") is True and iof.parse_value("False") is False
    assert iof.parse_value("12") == 12 and iof.parse_value("-0.5") == -0.5
    assert iof.parse_value("0472") == "0472"           # digit codes keep the leading zero
    assert iof.parse_value("0.25") == 0.25
    assert iof.parse_value("APPROACH") == "APPROACH"


def test_trial_csv_roundtrip(tmp_path):
    p = str(tmp_path / iof.trial_csv_name(1, synthetic=True))
    with iof.CsvWriter(p, iof.TRIAL_COLUMNS) as w:
        w.write_row({"t_trial": 0.0, "t_ros": 100.05, "state": "WAIT_PERSON", "robot_x": -2.0,
                     "person_x": None})
        w.write_row({"t_trial": 0.05, "t_ros": 100.1, "state": "APPROACH", "robot_x": -1.99,
                     "person_x": 1.02, "person_age": 0.04, "edge_dist": float("nan")})
    assert iof.check_columns(p, "trial")
    rows = iof.read_csv(p, columns=iof.TRIAL_COLUMNS, typed=True)
    assert len(rows) == 2
    assert rows[0]["person_x"] is None and rows[0]["state"] == "WAIT_PERSON"
    assert rows[1]["robot_x"] == pytest.approx(-1.99) and rows[1]["edge_dist"] is None
    raw = open(p, "rb").read()
    assert b"\r\n" not in raw


def test_writer_rejects_unknown_columns_and_bad_rows(tmp_path):
    p = str(tmp_path / "x.csv")
    with iof.CsvWriter(p, iof.PERSON_TRACK_LOG_COLUMNS) as w:
        with pytest.raises(ValueError):
            w.write_row({"t_ros": 1.0, "z": 3})
        with pytest.raises(ValueError):
            w.write_row([1.0, 2.0])
        w.write_row([1.0, 0.5, -0.1, 0.9])
    assert iof.read_csv(p, typed=True)[0]["confidence"] == pytest.approx(0.9)


def test_append_resume_and_header_check(tmp_path):
    p = str(tmp_path / "responses.csv")
    row = {"participant": 3, "block": 1, "trial": 1, "walk_index": 1, "trial_id": "P003_B1_T01",
           "type": "robot", "message": "I", "side": "R", "stimulus_id": "I_R", "code": "0472",
           "valid": True, "valid_auto": True, "outcome": "completed", "repeat_of": None,
           "note": "ok, \"quoted\""}
    iof.append_csv_row(p, iof.RESPONSES_COLUMNS, row)
    row2 = dict(row, trial=2, walk_index=2, trial_id="P003_B1_T02", valid=False)
    iof.append_csv_row(p, iof.RESPONSES_COLUMNS, row2)
    rows = iof.read_csv(p, columns=iof.RESPONSES_COLUMNS, typed=True)
    assert [r["walk_index"] for r in rows] == [1, 2]
    assert rows[0]["code"] == "0472" and rows[0]["note"] == 'ok, "quoted"'
    assert rows[1]["valid"] is False and rows[0]["repeat_of"] is None
    with pytest.raises(ValueError):
        iof.CsvWriter(p, iof.EVENTS_COLUMNS, append=True)
    with pytest.raises(ValueError):
        iof.read_csv(p, columns=iof.EVENTS_COLUMNS)


def test_events_roundtrip(tmp_path):
    ev = iof.make_event(105.5, "P003_B1_T04", "trigger", gap=2.01, person_x=3.2, robot_x=1.19,
                        mode="auto")
    text = iof.event_to_json(ev)
    back = iof.event_from_json(text)
    assert back == ev
    assert iof.event_extra(ev) == {"gap": 2.01, "person_x": 3.2, "robot_x": 1.19, "mode": "auto"}
    with pytest.raises(ValueError):
        iof.make_event(1.0, "x", "trigger", trial_id="y")
    with pytest.raises(ValueError):
        iof.event_from_json('{"t": 1}')
    p = str(tmp_path / iof.events_csv_name())
    with iof.CsvWriter(p, iof.EVENTS_COLUMNS) as w:
        w.write_row(iof.event_csv_row(ev, 3, 1, 4, 4, t_trial_start=100.0))
        w.write_row(iof.event_csv_row(iof.make_event(106.0, "P003_B1_T04", "clear"), 3, 1, 4, 4))
    rows = iof.read_events(p)
    assert rows[0]["event"] == "trigger" and rows[0]["t_trial"] == pytest.approx(5.5)
    assert rows[0]["data"]["gap"] == pytest.approx(2.01)
    assert rows[0]["t_ros"] == pytest.approx(105.5)
    assert rows[1]["data"] == {} and rows[1]["t_trial"] is None


def test_json_helpers(tmp_path):
    p = str(tmp_path / "session.json")
    obj = {"participant": 3, "config": {"robot": {"v_robot": np.float64(0.8)}},
           "arr": np.array([1.0, 2.0])}
    iof.write_json(p, obj)
    back = iof.read_json(p)
    assert back["config"]["robot"]["v_robot"] == 0.8 and back["arr"] == [1.0, 2.0]
    assert not os.path.exists(p + ".tmp")
    assert json.loads(open(p).read())["participant"] == 3
    assert not math.isnan(back["config"]["robot"]["v_robot"])
