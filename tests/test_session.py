"""Tests of the session runner (T6): hearing_pass.session and scripts/run_session.py, without ROS.

The end-to-end tests drive ``scripts/run_session.py`` with a fake rospy and a fake pass
controller (it answers every trial request with trial_request / trial_start / trial_end events
and writes the trial file), so the whole sim and robot flows, resume and repeats are exercised
without ROS. All data written here is test data in pytest's tmp folders.
"""
import ast
import builtins
import importlib.util
import json
import os
import random
import re
import threading
import time

import pytest

from hearing_pass import conventions as conv
from hearing_pass import io_formats as iof
from hearing_pass import session as hs

N_BLOCKS, PER_BLOCK, CATCH_AT = 3, 10, (5, 9)


# --------------------------------------------------------------------------- helpers

def make_rows(participant=3, seed=3):
    """30-walk schedule rows in the INTERFACES section 4 format (not T2's algorithm)."""
    rng = random.Random(seed)
    rows, wi, codes = [], 0, set()
    for b in range(1, N_BLOCKS + 1):
        for t in range(1, PER_BLOCK + 1):
            wi += 1
            sid = conv.STIMULUS_IDS[wi % 6]
            m, s = conv.parse_stimulus_id(sid)
            code = hs.draw_code(rng, 4 + (wi % 2), codes)
            codes.add(code)
            rows.append({"participant": participant, "seed": seed, "block": b, "trial": t,
                         "walk_index": wi, "type": "catch" if t in CATCH_AT else "robot",
                         "message": m, "side": s, "stimulus_id": sid, "code": code})
    return rows


def write_schedule(dirpath, participant=3, synthetic=False, rows=None):
    os.makedirs(dirpath, exist_ok=True)
    p = os.path.join(dirpath, iof.schedule_csv_name(participant, synthetic))
    iof.write_csv(p, iof.SCHEDULE_COLUMNS, rows or make_rows(participant))
    return p


def schedule(participant=3):
    return [hs.normalise_walk(r) for r in make_rows(participant)]


def answered(walk, valid=True, outcome="completed"):
    a = hs.na_answers(valid=valid)
    return hs.response_row(walk, a, outcome=outcome, valid_auto=valid)


# --------------------------------------------------------------------------- schedule

def test_load_schedule_csv_and_checks(tmp_path, cfg):
    p = write_schedule(str(tmp_path))
    walks = hs.load_schedule(p, participant=3, cfg=cfg)
    assert [w["walk_index"] for w in walks] == list(range(1, 31))
    assert walks[3]["trial_id"] == "P003_B1_T04"
    assert all(w["repeat_of"] is None for w in walks)
    assert isinstance(walks[0]["code"], str)
    with pytest.raises(hs.SessionError):
        hs.load_schedule(p, participant=4)
    cfg2 = cfg.copy()
    cfg2.set_path("session.robot_per_block", 6)
    with pytest.raises(hs.SessionError):
        hs.load_schedule(p, cfg=cfg2)


def test_load_schedule_leading_zero_code_and_json(tmp_path):
    rows = make_rows()
    rows[0]["code"] = "0472"
    p = write_schedule(str(tmp_path), rows=rows)
    assert hs.load_schedule(p)[0]["code"] == "0472"
    pj = os.path.join(str(tmp_path), "s.json")
    with open(pj, "w") as f:
        json.dump({"walks": make_rows()}, f)
    assert len(hs.load_schedule(pj)) == 30


def test_load_schedule_rejects_bad_rows(tmp_path):
    rows = make_rows()
    rows[2]["stimulus_id"] = "A_L" if rows[2]["stimulus_id"] != "A_L" else "A_R"
    with pytest.raises(hs.SessionError):
        hs.load_schedule(write_schedule(str(tmp_path / "a"), rows=rows))
    rows = make_rows()
    rows[5]["walk_index"] = 40
    with pytest.raises(hs.SessionError):
        hs.load_schedule(write_schedule(str(tmp_path / "b"), rows=rows))
    rows = make_rows()
    rows[1]["type"] = "ghost"
    with pytest.raises(hs.SessionError):
        hs.load_schedule(write_schedule(str(tmp_path / "c"), rows=rows))


def test_find_schedule_order_and_error(tmp_path):
    d = str(tmp_path)
    with pytest.raises(hs.SessionError) as e:
        hs.find_schedule(d, 3)
    assert "make_schedule.py" in str(e.value)
    real = write_schedule(os.path.join(d, "P003"))
    assert hs.find_schedule(d, 3) == os.path.abspath(real)
    # sim falls back to the real participant's schedule, but prefers a synthetic one
    assert hs.find_schedule(d, 3, synthetic=True) == os.path.abspath(real)
    syn = write_schedule(os.path.join(d, "SYNTHETIC_P003"), synthetic=True)
    assert hs.find_schedule(d, 3, synthetic=True) == os.path.abspath(syn)
    assert os.path.basename(syn) == "SYNTHETIC_schedule_P003.csv"


# --------------------------------------------------------------------------- resume

def test_fresh_state():
    st = hs.SessionState(schedule())
    assert st.resume_block() == 1
    assert st.blocks_to_run() == [1, 2, 3]
    assert [w["walk_index"] for w in st.pending_scheduled(1)] == list(range(1, 11))
    assert not st.is_complete()


def test_resume_from_next_unfinished_walk():
    walks = schedule()
    resp = [answered(w) for w in walks[:13]]
    st = hs.SessionState(walks, resp)
    assert st.pending_scheduled()[0]["walk_index"] == 14
    assert st.resume_block() == 2
    assert st.blocks_to_run() == [2, 3]
    assert st.pending_scheduled(1) == []
    # an earlier gap is still run
    st2 = hs.SessionState(walks, resp[:4] + resp[5:])
    assert st2.pending_scheduled()[0]["walk_index"] == 5
    assert 1 in st2.blocks_to_run()


def test_resume_reads_responses_file(tmp_path):
    walks = schedule()
    p = os.path.join(str(tmp_path), "responses.csv")
    for w in walks[:7]:
        iof.append_csv_row(p, iof.RESPONSES_COLUMNS, answered(w))
    rows = hs.read_responses(p)
    assert [r["walk_index"] for r in rows] == list(range(1, 8))
    assert rows[0]["valid"] is True and rows[0]["repeat_of"] is None
    st = hs.SessionState(walks, rows)
    assert st.pending_scheduled()[0]["walk_index"] == 8


def test_interrupted_walk_is_rerun_under_a_new_index(tmp_path):
    walks = schedule()
    resp = [answered(w) for w in walks[:3]]
    st = hs.SessionState(walks, resp, started_trial_ids={"P003_B1_T04"},
                         started_walk_indices={4})
    w4 = st.pending_scheduled()[0]
    assert w4["walk_index"] == 4 and st.was_started(w4)
    row = hs.interrupted_row(w4, [], synthetic=False)
    assert row["outcome"] == hs.OUTCOME_INTERRUPTED and row["valid"] is False
    assert hs.check_response_row(row) == []
    st.record(row)
    rep = st.new_repeat(w4)
    assert rep["walk_index"] == 31 and rep["repeat_of"] == "P003_B1_T04"
    assert rep["trial_id"] == "P003_B1_T11"


def test_interrupted_row_uses_logged_trial_end():
    w = schedule()[0]
    ev = [{"trial_id": w["trial_id"], "event": "trial_end",
           "data": {"outcome": "safety_stop", "valid_auto": False}}]
    row = hs.interrupted_row(w, ev, synthetic=True)
    assert row["outcome"] == "safety_stop" and row["valid_auto"] is False
    assert row["note"].startswith("SYNTHETIC")


def test_started_from_disk(tmp_path):
    d = str(tmp_path)
    open(os.path.join(d, "trial_04.csv"), "w").close()
    open(os.path.join(d, "SYNTHETIC_trial_07.csv"), "w").close()
    assert hs.trial_file_indices(d) == {4}
    assert hs.trial_file_indices(d, synthetic=True) == {7}
    tids, idx = hs.started_from_disk(d, [{"trial_id": "P003_B1_T05", "event": "trial_start"},
                                         {"trial_id": "", "event": "block_start"}])
    assert tids == {"P003_B1_T05"} and idx == {4}


# --------------------------------------------------------------------------- repeats

def test_repeat_numbering_and_candidates():
    walks = schedule()
    st = hs.SessionState(walks, max_repeats=1)
    for w in walks[:10]:
        st.record(answered(w, valid=w["walk_index"] not in (2, 5, 7)))  # 5 = catch
    cands = st.repeat_candidates(1)
    assert [c["walk_index"] for c in cands] == [2, 7]      # catch walk 5 is never repeated
    r1 = st.new_repeat(cands[0])
    r2 = st.new_repeat(cands[1])
    assert (r1["walk_index"], r2["walk_index"]) == (31, 32)
    assert (r1["trial_id"], r2["trial_id"]) == ("P003_B1_T11", "P003_B1_T12")
    assert r1["repeat_of"] == "P003_B1_T02" and r2["repeat_of"] == "P003_B1_T07"
    assert (r1["stimulus_id"], r1["side"], r1["type"]) == (walks[1]["stimulus_id"],
                                                          walks[1]["side"], "robot")
    assert r1["code"] != walks[1]["code"] and hs.code_ok(r1["code"])
    assert len(r1["code"]) == len(walks[1]["code"])
    st.record(answered(r1, valid=False))
    st.record(answered(r2, valid=True))
    assert st.repeat_candidates(1) == []                   # max_repeats reached / valid now
    st.max_repeats = 2
    assert [c["walk_index"] for c in st.repeat_candidates(1)] == [2]
    r3 = st.new_repeat(r1)                                 # repeat of a repeat -> root
    assert r3["repeat_of"] == "P003_B1_T02" and r3["walk_index"] == 33
    assert r3["trial_id"] == "P003_B1_T13"
    # block 2 repeats continue the global walk numbering, trial numbers per block
    for w in walks[10:20]:
        st.record(answered(w, valid=w["walk_index"] != 11))
    r4 = st.new_repeat(st.repeat_candidates(2)[0])
    assert r4["walk_index"] == 34 and r4["trial_id"] == "P003_B2_T11"


def test_repeat_numbering_skips_traces_on_disk():
    walks = schedule()
    st = hs.SessionState(walks, [answered(w) for w in walks[:10]],
                         started_trial_ids={"P003_B1_T11"}, started_walk_indices={31})
    rep = st.new_repeat(walks[1])
    assert rep["walk_index"] == 32 and rep["trial_id"] == "P003_B1_T12"


def test_repeat_rebuilt_from_responses():
    walks = schedule()
    st = hs.SessionState(walks)
    for w in walks[:10]:
        st.record(answered(w, valid=w["walk_index"] != 3))
    rep = st.new_repeat(walks[2])
    st.record(answered(rep, valid=True))
    rows = st.responses
    st2 = hs.SessionState(walks, rows)
    assert st2.n_repeats("P003_B1_T03") == 1
    assert st2.repeat_candidates(1) == []
    assert st2.cell_summary()[walks[2]["stimulus_id"]][0] >= 1
    assert max(st2.used_walk_indices) == 31


def test_repeat_codes_deterministic():
    a = hs.repeat_code(3, 31, 4)
    assert a == hs.repeat_code(3, 31, 4) and hs.code_ok(a) and len(a) == 4
    assert hs.code_ok(hs.repeat_code(3, 32, 5)) and len(hs.repeat_code(3, 32, 5)) == 5
    assert hs.repeat_code(3, 31, 4, avoid={a}) != a


# --------------------------------------------------------------------------- answers

def test_parse_yes_no():
    assert hs.parse_yes_no("y") is True and hs.parse_yes_no(" Yes ") is True
    assert hs.parse_yes_no("evet") is True and hs.parse_yes_no("h") is False
    assert hs.parse_yes_no("n") is False
    assert hs.parse_yes_no("", default=True) is True
    assert hs.parse_yes_no("na", allow_na=True) == hs.NA
    for bad in ("", "maybe", "na"):
        with pytest.raises(hs.AnswerError):
            hs.parse_yes_no(bad)


def test_parse_comfort_and_side():
    assert [hs.parse_comfort(str(i)) for i in range(1, 8)] == list(range(1, 8))
    assert hs.parse_comfort("na") == hs.NA
    for bad in ("0", "8", "3.5", "", "x"):
        with pytest.raises(hs.AnswerError):
            hs.parse_comfort(bad)
    assert hs.parse_side_answer("r") == "R" and hs.parse_side_answer("Left") == "L"
    assert hs.parse_side_answer("sağ") == "R" and hs.parse_side_answer("sol") == "L"
    assert hs.parse_side_answer("N") == "N" and hs.parse_side_answer("?") == "N"
    assert hs.parse_side_answer("-") == hs.NA
    with pytest.raises(hs.AnswerError):
        hs.parse_side_answer("up")
    assert hs.parse_note("a,\n b  c") == "a, b c"


def scripted(answers):
    it = iter(answers)
    asked = []

    def fn(prompt=""):
        asked.append(prompt)
        return next(it)
    return fn, asked


def test_prompt_value_retries_until_valid():
    fn, asked = scripted(["9", "x", "4"])
    out = []
    assert hs.prompt_value("Comfort: ", hs.parse_comfort, fn, out.append) == 4
    assert len(asked) == 3 and len(out) == 2


def test_collect_answers_robot_walk_with_reentry():
    w = schedule()[0]
    assert w["type"] == "robot"
    fn, asked = scripted(["y", "5", "L", "", "late start", "n",       # re-enter
                          "n", "6", "R", "", "", ""])
    a = hs.collect_answers(w, valid_auto=False, input_fn=fn, print_fn=lambda *x: None)
    assert a == {"code_correct": False, "comfort": 6, "side_answer": "R", "valid": False,
                 "note": ""}
    assert any("y/N" in q for q in asked)                  # default shown from valid_auto


def test_collect_answers_catch_walk_has_no_side_question():
    w = [x for x in schedule() if x["type"] == "catch"][0]
    fn, asked = scripted(["y", "7", "", "ok", ""])
    a = hs.collect_answers(w, valid_auto=True, input_fn=fn, print_fn=lambda *x: None)
    assert a["side_answer"] == hs.NA and a["valid"] is True and a["note"] == "ok"
    assert not any("Side" in q for q in asked)


def test_response_row_columns_and_validation(tmp_path):
    w = schedule()[0]
    row = hs.response_row(w, {"code_correct": True, "comfort": 3, "side_answer": "R",
                              "valid": True, "note": "x"}, "completed", True)
    assert list(row.keys()) == iof.RESPONSES_COLUMNS
    assert hs.check_response_row(row) == []
    sim = hs.response_row(w, hs.na_answers(valid=None), "no_trigger", False)
    assert sim["code_correct"] == sim["comfort"] == sim["side_answer"] == hs.NA
    assert sim["valid"] is False and hs.check_response_row(sim) == []
    bad = dict(row, comfort=9, side_answer="X", valid="maybe")
    assert len(hs.check_response_row(bad)) == 3
    p = os.path.join(str(tmp_path), "responses.csv")
    iof.append_csv_row(p, iof.RESPONSES_COLUMNS, row)
    iof.append_csv_row(p, iof.RESPONSES_COLUMNS, sim)
    assert iof.check_columns(p, "responses")
    back = iof.read_csv(p)
    assert back[0]["valid"] == "true" and back[1]["comfort"] == "NA"
    assert back[0]["repeat_of"] == ""


# --------------------------------------------------------------------------- events

def test_event_log_rows_and_wait(tmp_path):
    p = os.path.join(str(tmp_path), "events.csv")
    log = hs.EventLog(p, 3, append=True)
    w = schedule()[3]
    log.register(w)
    log.log(iof.make_event(100.0, w["trial_id"], "trial_request"))
    log.log(iof.make_event(100.5, w["trial_id"], "trial_start", type="robot"))
    log.log(iof.make_event(103.0, w["trial_id"], "trigger", gap=2.0))
    log.log(hs.runner_event(99.0, "", "block_start"), block=1)
    log.log(iof.make_event(1.0, "P009_B1_T01", "stray"))

    def later():
        time.sleep(0.2)
        log.log(iof.make_event(110.0, w["trial_id"], "trial_end", outcome="completed",
                               valid_auto=True))
    th = threading.Thread(target=later)
    th.start()
    ev = log.wait_for(w["trial_id"], "trial_end", 5.0)
    th.join()
    assert ev["outcome"] == "completed"
    assert log.wait_for(w["trial_id"], "nothing", 0.05) is None
    log.close()
    assert iof.check_columns(p, "events")
    rows = iof.read_events(p)
    assert [r["event"] for r in rows] == ["trial_request", "trial_start", "trigger",
                                          "block_start", "stray", "trial_end"]
    assert rows[0]["t_trial"] is None and rows[1]["t_trial"] == 0.0
    assert abs(rows[2]["t_trial"] - 2.5) < 1e-9 and rows[2]["data"] == {"gap": 2.0}
    assert rows[2]["walk_index"] == 4 and rows[2]["block"] == 1 and rows[2]["trial"] == 4
    assert rows[3]["block"] == 1 and rows[3]["data"]["by"] == hs.RUNNER_SOURCE
    assert rows[4]["walk_index"] is None
    # append keeps the header once
    log2 = hs.EventLog(p, 3, append=True)
    log2.log(iof.make_event(1.0, "", "session_end"))
    log2.close()
    assert len(iof.read_events(p)) == 7


def test_parse_event_text_malformed():
    ev = hs.parse_event_text("{not json")
    assert ev["event"] == "malformed_event" and ev["raw"] == "{not json"
    ok = hs.parse_event_text('{"t": 1.0, "trial_id": "x", "event": "clear"}')
    assert ok["event"] == "clear"


def test_elapsed_clock_ignores_backward_jumps():
    ts = iter([10.0, 12.0, 0.5, 1.5, 1.0])
    c = hs.ElapsedClock(lambda: next(ts))
    assert c.update() == 2.0
    assert c.update() == 2.0           # reset_simulation: time jumped back
    assert c.update() == 3.0
    assert c.update() == 3.0


# --------------------------------------------------------------------------- requests, sim

def test_trial_request_matches_contract(tmp_path):
    w = schedule()[3]
    req = hs.trial_request(w, str(tmp_path), {"robot.v_robot": 0.7})
    keys = ["trial_id", "participant", "block", "trial", "walk_index", "type", "message", "side",
            "stimulus_id", "code", "out_dir", "repeat_of", "overrides"]
    assert sorted(req) == sorted(keys)
    assert os.path.isabs(req["out_dir"]) and req["repeat_of"] is None
    assert req["overrides"] == {"robot.v_robot": 0.7}
    json.loads(json.dumps(req))
    assert hs.trial_request(w, ".", synthetic=True)["synthetic"] is True


def test_sim_person_overrides(cfg):
    a = hs.sim_person_overrides(cfg, 3, 4)
    assert a == hs.sim_person_overrides(cfg, 3, 4)
    assert a["person_sim.v_h_sd"] == 0.0 and a["person_sim.v_h"] > 0
    vals = [hs.sim_person_overrides(cfg, 3, i)["person_sim.v_h"] for i in range(1, 31)]
    assert len(set(vals)) > 1
    assert hs.sim_person_overrides(cfg, 3, 4, human="actor") == {}
    cfg.set_path("person_sim.v_h_sd", 0.0)
    assert hs.sim_person_overrides(cfg, 3, 4)["person_sim.v_h"] == cfg.get_path("person_sim.v_h")


def test_synthetic_naming(tmp_path):
    paths = iof.session_paths(str(tmp_path), 3, synthetic=True)
    assert os.path.basename(paths["dir"]) == "SYNTHETIC_P003"
    for k in ("session_json", "events_csv", "responses_csv"):
        assert os.path.basename(paths[k]).startswith("SYNTHETIC_")
    assert iof.trial_csv_name(31, synthetic=True) == "SYNTHETIC_trial_31.csv"


# --------------------------------------------------------------------------- session.json

def test_build_session_info(tmp_path, cfg, repo_root):
    sp = write_schedule(str(tmp_path))
    man = hs.manifest_info(os.path.join(str(tmp_path), "missing.yaml"))
    assert man["hash"] is None and man["error"]
    info = hs.build_session_info(3, 3, "sim", cfg, repo_root, sp, man,
                                 overrides={"robot.v_robot": 0.7}, human="kinematic")
    for k in iof.SESSION_JSON_KEYS:
        assert k in info
    assert info["synthetic"] is True and "SYNTHETIC" in info["label"]
    assert info["config_hash"] == hs.sha256_json(cfg.to_dict())
    assert info["schedule_hash"] == hs.sha256_file(sp)
    assert len(info["code_hash"]) == 64
    json.dumps(info)
    real = hs.build_session_info(3, 3, "robot", cfg, repo_root, sp, man)
    assert real["synthetic"] is False and "label" not in real


def test_manifest_info_hashes_file(tmp_path):
    p = os.path.join(str(tmp_path), "m.yaml")
    with open(p, "w") as f:
        f.write("not: a manifest\n")
    info = hs.manifest_info(p)
    assert info["hash"] == hs.sha256_file(p)


def test_config_diff(cfg):
    other = cfg.to_dict()
    other["robot"]["v_robot"] = 0.5
    assert hs.config_diff(cfg.to_dict(), cfg.to_dict()) == []
    d = hs.config_diff(cfg.to_dict(), other)
    assert len(d) == 1 and d[0].startswith("robot.v_robot")


def test_big_text():
    t = hs.big_text("4719")
    lines = t.split("\n")
    assert len(lines) == 7 and all(set(l) <= {"#", " "} for l in lines)
    assert max(len(l) for l in lines) > 30


# --------------------------------------------------------------------------- Python 3.8

@pytest.mark.parametrize("rel", ["src/hearing_pass/session.py", "scripts/run_session.py"])
def test_py38_compatible(repo_root, rel):
    with open(os.path.join(repo_root, rel), "rb") as f:
        raw = f.read()
    assert b"\r\n" not in raw
    src = raw.decode("utf-8")
    ast.parse(src, feature_version=(3, 8))
    for pat in (r"\.removeprefix\(", r"\.removesuffix\(", r"^\s*match\s+\S+.*:\s*$",
                r"default_rng", r"import pandas"):
        assert not re.search(pat, src, flags=re.M), pat
    assert "from __future__ import annotations" in src
    if rel.startswith("src/"):
        assert "rospy" not in src
    else:
        assert raw.startswith(b"#!/usr/bin/env python3")
        tree = ast.parse(src)
        top = [n for n in tree.body if isinstance(n, (ast.Import, ast.ImportFrom))]
        assert not any("rospy" in ast.dump(n) for n in top)   # rospy only imported lazily


# --------------------------------------------------------------------------- end to end

def load_runner_module(repo_root):
    spec = importlib.util.spec_from_file_location(
        "run_session_t6", os.path.join(repo_root, "scripts", "run_session.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class FakeMsg(object):
    def __init__(self, data=""):
        self.data = data


class FakePub(object):
    def __init__(self, on_publish=None):
        self.msgs = []
        self.on_publish = on_publish

    def publish(self, msg):
        self.msgs.append(msg)
        if self.on_publish:
            self.on_publish(msg)

    def get_num_connections(self):
        return 1


class FakeRospy(object):
    def __init__(self, params=None):
        self.t = 1000.0
        self.params = params or {}          # {"/pass_controller": {...launch params...}}

    def get_param(self, name, default=None):
        return self.params.get(name, default)

    def get_time(self):
        self.t += 0.01
        return self.t

    def is_shutdown(self):
        return False

    def signal_shutdown(self, reason):
        pass


class FakeController(object):
    """Answers every trial request like the pass controller would (events + trial file)."""

    def __init__(self, invalid=(), interrupt_at=None, params=None):
        self.params = params                    # the controller's launch params (or None)
        self.invalid = set(invalid)            # walk_index values that end invalid
        self.interrupt_at = interrupt_at        # walk_index whose run is cut by Ctrl+C
        self.requests = []
        self.runner = None

    def install(self, mod, monkeypatch):
        ctl = self

        def start_ros(runner):
            ctl.runner = runner
            runner.rospy = FakeRospy(
                {"/pass_controller": ctl.params} if ctl.params is not None else None)
            runner.String = FakeMsg
            runner.Empty = FakeMsg
            runner.pub_req = FakePub(ctl.on_request)
            runner.pub_abort = FakePub()
            runner.pub_trig = FakePub()
            runner.pub_ev = FakePub()
        monkeypatch.setattr(mod.Runner, "start_ros", start_ros)

    def send(self, tid, name, **extra):
        r = self.runner
        r._on_event(FakeMsg(iof.event_to_json(iof.make_event(r.clock(), tid, name, **extra))))

    def on_request(self, msg):
        req = json.loads(msg.data)
        self.requests.append(req)
        tid, wi = req["trial_id"], req["walk_index"]
        self.send(tid, "trial_request", **{k: v for k, v in req.items() if k != "trial_id"})
        self.send(tid, "trial_start", type=req["type"], message=req["message"],
                  side=req["side"], stimulus_id=req["stimulus_id"], params={})
        name = iof.trial_csv_name(wi, synthetic=bool(req.get("synthetic")))
        with iof.CsvWriter(os.path.join(req["out_dir"], name), iof.TRIAL_COLUMNS) as w:
            w.write_row({"t_trial": 0.0, "state": "WAIT_PERSON"})
        if wi == self.interrupt_at:
            raise KeyboardInterrupt()
        ok = wi not in self.invalid
        outcome = ("catch_done" if req["type"] == "catch" else "completed") if ok else "no_trigger"
        self.send(tid, "trial_end", outcome=outcome, valid_auto=ok)


def run_main(mod, argv):
    return mod.main(argv)


@pytest.fixture
def runner_mod(repo_root):
    return load_runner_module(repo_root)


def test_dry_run_writes_nothing(tmp_path, runner_mod, capsys):
    d = str(tmp_path)
    write_schedule(os.path.join(d, "P003"))
    before = sorted(os.listdir(os.path.join(d, "P003")))
    assert run_main(runner_mod, ["3", "--dry-run", "--data-dir", d]) == 0
    out = capsys.readouterr().out
    assert "DRY RUN" in out and "P003_B1_T01" in out and "Block 3" in out
    assert sorted(os.listdir(os.path.join(d, "P003"))) == before
    assert run_main(runner_mod, ["3", "--sim", "--dry-run", "--data-dir", d]) == 0
    assert not os.path.exists(os.path.join(d, "SYNTHETIC_P003"))
    assert run_main(runner_mod, ["3", "--dry-run", "--data-dir", d,
                                 "--set", "robot.no_such_key=1"]) == 2


def test_sim_session_end_to_end_and_resume(tmp_path, runner_mod, monkeypatch, capsys):
    d = str(tmp_path)
    write_schedule(os.path.join(d, "P003"))
    ctl = FakeController(interrupt_at=13)
    ctl.install(runner_mod, monkeypatch)
    argv = ["3", "--sim", "--data-dir", d, "--reset", "none", "--controller-wait", "1",
            "--set", "robot.v_robot=1.2", "--set", "robot.v_robot_limit=1.2"]
    assert run_main(runner_mod, argv) == 1                      # interrupted at walk 13
    sdir = os.path.join(d, "SYNTHETIC_P003")
    resp = hs.read_responses(os.path.join(sdir, "SYNTHETIC_responses.csv"))
    assert [r["walk_index"] for r in resp] == list(range(1, 13))
    info = iof.read_json(os.path.join(sdir, "SYNTHETIC_session.json"))
    assert info["status"] == "interrupted" and info["mode"] == "sim" and info["synthetic"]
    # without --resume the runner refuses to touch the folder
    assert run_main(runner_mod, argv) == 2
    assert "--resume" in capsys.readouterr().out
    # resume: walk 13 was started (trial file exists) -> marked interrupted, re-run as 31
    ctl.interrupt_at = None
    assert run_main(runner_mod, argv + ["--resume"]) == 0
    resp = hs.read_responses(os.path.join(sdir, "SYNTHETIC_responses.csv"))
    idx = [r["walk_index"] for r in resp]
    assert idx[:13] == list(range(1, 14)) and 31 in idx and len(resp) == 31
    r13 = [r for r in resp if r["walk_index"] == 13][0]
    r31 = [r for r in resp if r["walk_index"] == 31][0]
    assert r13["outcome"] == hs.OUTCOME_INTERRUPTED and r13["valid"] is False
    assert r31["repeat_of"] == "P003_B2_T03" and r31["trial_id"] == "P003_B2_T11"
    assert r31["valid"] is True
    for r in resp:
        assert r["code_correct"] == r["comfort"] == r["side_answer"] == "NA"
        assert r["note"].startswith("SYNTHETIC")
    # all files, SYNTHETIC names, nothing overwritten, columns per contract
    names = sorted(os.listdir(sdir))
    assert all(n.startswith("SYNTHETIC_") for n in names)
    assert "SYNTHETIC_schedule_P003.csv" in names
    assert len([n for n in names if n.startswith("SYNTHETIC_trial_")]) == 31
    assert iof.check_columns(os.path.join(sdir, "SYNTHETIC_events.csv"), "events")
    assert iof.check_columns(os.path.join(sdir, "SYNTHETIC_responses.csv"), "responses")
    info = iof.read_json(os.path.join(sdir, "SYNTHETIC_session.json"))
    assert info["status"] == "completed" and len(info["resumes"]) == 1
    assert info["config"]["robot"]["v_robot"] == 1.2
    assert info["config"]["robot_pose"]["source"] == "sim_truth"
    ev = iof.read_events(os.path.join(sdir, "SYNTHETIC_events.csv"))
    names_ev = [e["event"] for e in ev]
    assert names_ev.count("trial_end") == 30 and names_ev.count("session_start") == 2
    # requests: overrides carry --set and per-trial person speed; synthetic flag; abs out_dir
    req = ctl.requests[-1]
    assert req["synthetic"] is True and os.path.isabs(req["out_dir"])
    assert req["overrides"]["robot.v_robot"] == 1.2 and "person_sim.v_h" in req["overrides"]
    # a finished session has nothing left to run
    assert run_main(runner_mod, argv + ["--resume"]) == 0
    assert "Nothing to run" in capsys.readouterr().out


def test_resume_refuses_changed_config(tmp_path, runner_mod, monkeypatch, capsys):
    d = str(tmp_path)
    write_schedule(os.path.join(d, "P003"))
    ctl = FakeController(interrupt_at=2)
    ctl.install(runner_mod, monkeypatch)
    base = ["3", "--sim", "--data-dir", d, "--reset", "none", "--controller-wait", "1"]
    assert run_main(runner_mod, base) == 1
    ctl.interrupt_at = None
    capsys.readouterr()
    sj = os.path.join(d, "SYNTHETIC_P003", "SYNTHETIC_session.json")
    with open(sj, "rb") as f:
        before = f.read()
    assert run_main(runner_mod, base + ["--resume", "--set", "robot.offset=0.45"]) == 2
    assert "differs" in capsys.readouterr().out
    with open(sj, "rb") as f:
        assert f.read() == before                   # refused resume leaves session.json alone


ROBOT_DEVICE = "plughw:CARD=Device,DEV=0"


def robot_params(repo_root, **extra):
    """Launch params of the pass controller as experiment_robot.launch sets them."""
    p = {"config": os.path.join(repo_root, "config", "experiment.yaml"), "set": "",
         "sim": False, "person_source": "topic", "robot_pose_source": "odom",
         "audio_mode": "aplay", "audio_device": ROBOT_DEVICE}
    p.update(extra)
    return p


@pytest.fixture
def fake_aplay(runner_mod, monkeypatch):
    """aplay 'installed' and every play recorded (no sound in the tests)."""
    import shutil
    played = []
    monkeypatch.setattr(shutil, "which", lambda name: "/usr/bin/" + name)
    monkeypatch.setattr(runner_mod, "play_wav",
                        lambda dev, path, timeout=10.0: (played.append((dev, path)) or
                                                         (True, "ok")))
    return played


def test_robot_session_answers_and_repeats(tmp_path, runner_mod, monkeypatch, repo_root,
                                           fake_aplay):
    d = str(tmp_path)
    write_schedule(os.path.join(d, "P003"))
    ctl = FakeController(invalid={2, 12}, params=robot_params(repo_root))
    ctl.install(runner_mod, monkeypatch)
    asked = []

    def fake_input(prompt=""):
        asked.append(prompt)
        rules = [("start the camera", ""), ("show the code", ""), ("reported correctly", "y"),
                 ("Comfort", "5"), ("Side the robot", "R"), ("Trial valid", ""), ("Note", ""),
                 ("Save these answers", ""), ("Repeat them now", "y"), ("BREAK", ""),
                 ("PLACEHOLDER", "y"), ("Continue", "y")]
        for key, ans in rules:
            if key in prompt:
                return ans
        raise AssertionError("unexpected prompt %r" % prompt)
    monkeypatch.setattr(builtins, "input", fake_input)
    rc = run_main(runner_mod, ["3", "--data-dir", d, "--controller-wait", "1",
                               "--set", "session.code_show_s=0", "--allow-placeholder"])
    assert rc == 0
    sdir = os.path.join(d, "P003")
    resp = hs.read_responses(os.path.join(sdir, "responses.csv"))
    assert len(resp) == 32
    reps = [r for r in resp if r["repeat_of"]]
    assert [(r["walk_index"], r["trial_id"], r["repeat_of"]) for r in reps] == [
        (31, "P003_B1_T11", "P003_B1_T02"), (32, "P003_B2_T11", "P003_B2_T02")]
    # the repeat of block 1 ran before block 2 started
    order = [r["walk_index"] for r in resp]
    assert order.index(31) < order.index(11)
    w2 = [r for r in resp if r["walk_index"] == 2][0]
    assert w2["valid"] is False and w2["valid_auto"] is False and w2["outcome"] == "no_trigger"
    catch = [r for r in resp if r["type"] == "catch"]
    assert catch and all(r["side_answer"] == "NA" for r in catch)
    robot = [r for r in resp if r["type"] == "robot"]
    assert all(r["side_answer"] == "R" and r["comfort"] == "5" for r in robot)
    assert not any(n.startswith("SYNTHETIC_") for n in os.listdir(sdir))
    assert len([n for n in os.listdir(sdir) if n.startswith("trial_")]) == 32
    info = iof.read_json(os.path.join(sdir, "session.json"))
    assert info["mode"] == "robot" and info["status"] == "completed"
    assert info["manifest_hash"] and info["max_repeats"] == 1
    ev = iof.read_events(os.path.join(sdir, "events.csv"))
    assert sum(1 for e in ev if e["event"] == "code_shown") == 32
    assert sum(1 for e in ev if e["event"] == "block_start") == 3
    assert ctl.requests[0]["overrides"] == {"session.code_show_s": 0}
    assert "synthetic" not in ctl.requests[0]
    # the sync chime is played once per block on the CONTROLLER's device (launch param), even
    # though config/experiment.yaml says audio.mode log / aplay_device default
    assert len(fake_aplay) == 3 and all(dev == ROBOT_DEVICE for dev, _ in fake_aplay)
    sync = [e for e in ev if e["event"] == "sync_chime"]
    assert len(sync) == 3
    assert all(e["data"]["played"] is True and e["data"]["device"] == ROBOT_DEVICE
               for e in sync)
    assert info["controller"]["known"] and info["controller"]["audio_mode"] == "aplay"
    assert info["controller"]["audio_device"] == ROBOT_DEVICE
    assert info["config"]["audio"]["mode"] == "aplay"
    assert info["config"]["audio"]["aplay_device"] == ROBOT_DEVICE
    assert info["sync_chime"]["enabled"] is True


def _robot_input(answers=None):
    rules = [("start the camera", ""), ("show the code", ""), ("reported correctly", "y"),
             ("Comfort", "5"), ("Side the robot", "R"), ("Trial valid", ""), ("Note", ""),
             ("Save these answers", ""), ("Repeat them now", "y"), ("BREAK", "q"),
             ("PLACEHOLDER", "y"), ("Continue", "y")] + list(answers or [])

    def fake_input(prompt=""):
        for key, ans in rules:
            if key in prompt:
                return ans
        raise AssertionError("unexpected prompt %r" % prompt)
    return fake_input


def test_robot_refuses_when_sync_chime_cannot_play(tmp_path, runner_mod, monkeypatch,
                                                   repo_root, fake_aplay, capsys):
    """Controller launched with audio_mode log: no sync anchor possible -> refuse (nothing
    written), unless --no-sync."""
    d = str(tmp_path)
    write_schedule(os.path.join(d, "P003"))
    ctl = FakeController(params=robot_params(repo_root, audio_mode="log"))
    ctl.install(runner_mod, monkeypatch)
    monkeypatch.setattr(builtins, "input", _robot_input())
    base = ["3", "--data-dir", d, "--controller-wait", "1", "--set", "session.code_show_s=0",
            "--allow-placeholder"]
    assert run_main(runner_mod, base) == 2
    assert "sync chime cannot be played" in capsys.readouterr().out
    sdir = os.path.join(d, "P003")
    assert not os.path.exists(os.path.join(sdir, "session.json"))
    assert not ctl.requests
    # --no-sync: runs (block 1, then q at the break)
    assert run_main(runner_mod, base + ["--no-sync"]) == 1
    info = iof.read_json(os.path.join(sdir, "session.json"))
    assert info["sync_chime"]["enabled"] is False and not fake_aplay
    assert len(ctl.requests) == 10


def test_robot_uses_controller_launch_trigger_mode(tmp_path, runner_mod, monkeypatch,
                                                   repo_root, fake_aplay, capsys):
    """launch set:="trigger.mode=manual" without the runner's --set: the manual keys are on and
    session.json stores the config the controller really used."""
    d = str(tmp_path)
    write_schedule(os.path.join(d, "P003"))
    ctl = FakeController(params=robot_params(repo_root, set="trigger.mode=manual "
                                                            "robot.v_robot=0.7"))
    ctl.install(runner_mod, monkeypatch)
    monkeypatch.setattr(builtins, "input", _robot_input())
    rc = run_main(runner_mod, ["3", "--data-dir", d, "--controller-wait", "1",
                               "--set", "session.code_show_s=0", "--allow-placeholder"])
    assert rc == 1                                    # q at the first break
    out = capsys.readouterr().out
    assert "MANUAL TRIGGER" in out and "trigger.mode: 'auto' -> 'manual'" in out
    info = iof.read_json(os.path.join(d, "P003", "session.json"))
    assert info["trigger_mode"] == "manual"
    assert info["config"]["trigger"]["mode"] == "manual"
    assert info["config"]["robot"]["v_robot"] == 0.7
    assert info["controller"]["launch_set"] == {"trigger.mode": "manual", "robot.v_robot": 0.7}
    assert "trigger.mode: 'auto' -> 'manual'" in info["controller"]["config_diff_vs_runner"]


def test_sim_refuses_v_robot_over_limit_like_the_controller(tmp_path, runner_mod, monkeypatch,
                                                            capsys):
    """The controller refuses v_robot > v_robot_limit; the runner must not start such a sim."""
    d = str(tmp_path)
    write_schedule(os.path.join(d, "P003"))
    ctl = FakeController()
    ctl.install(runner_mod, monkeypatch)
    rc = run_main(runner_mod, ["3", "--sim", "--data-dir", d, "--reset", "none",
                               "--controller-wait", "1", "--set", "robot.v_robot=1.2"])
    assert rc == 2
    assert "robot.v_robot_limit" in capsys.readouterr().out
    assert not ctl.requests and not os.path.exists(os.path.join(d, "SYNTHETIC_P003"))


def test_resolve_controller_settings(repo_root):
    from hearing_pass import config as hconfig
    cfg_path = os.path.join(repo_root, "config", "experiment.yaml")
    runner_cfg = hconfig.load_config(cfg_path)
    # unknown controller -> the runner's config, marked as not known
    r = hs.resolve_controller_settings(None, {}, runner_cfg)
    assert r["known"] is False and r["config"] is runner_cfg
    # launch params win for audio; launch set + request overrides make the effective config
    r = hs.resolve_controller_settings(
        {"config": cfg_path, "set": "trigger.mode=manual", "audio_mode": "aplay",
         "audio_device": ROBOT_DEVICE}, {"robot.v_robot": 0.5, "audio.mode": "log"}, runner_cfg)
    assert r["known"] and r["audio_mode"] == "aplay" and r["audio_device"] == ROBOT_DEVICE
    c = r["config"]
    assert hconfig.get(c, "trigger.mode") == "manual" and hconfig.get(c, "robot.v_robot") == 0.5
    assert hconfig.get(c, "audio.mode") == "aplay"
    assert any("audio.mode" in n for n in r["notes"])        # request audio.* has no effect
    # no audio params: the controller falls back to its config's audio.*
    r = hs.resolve_controller_settings({"config": cfg_path, "set": ["audio.aplay_device=hw:1"]},
                                       {}, runner_cfg)
    assert r["audio_device"] == "hw:1"
    assert r["audio_mode"] == hconfig.get(runner_cfg, "audio.mode")
    # every trial would be refused -> SessionError
    with pytest.raises(hs.SessionError):
        hs.resolve_controller_settings({"config": cfg_path}, {"robot.v_robot": 9.0}, runner_cfg)
    with pytest.raises(hs.SessionError):
        hs.resolve_controller_settings({"config": cfg_path, "set": "robot.no_such=1"}, {},
                                       runner_cfg)
    assert hs.set_list("a.b=1  c.d=x") == ["a.b=1", "c.d=x"] and hs.set_list("") == []


def test_check_speed_limit():
    hs.check_speed_limit({"robot": {"v_robot": 0.8, "v_robot_limit": 0.8}})
    with pytest.raises(hs.SessionError):
        hs.check_speed_limit({"robot": {"v_robot": 1.2, "v_robot_limit": 0.8}})
    hs.check_speed_limit({"robot": {}})                       # missing: validate() reports it


def test_sync_chime_problems(tmp_path):
    f = tmp_path / "sync.wav"
    f.write_bytes(b"RIFF")
    yes = lambda name: "/usr/bin/" + name        # noqa: E731
    no = lambda name: None                       # noqa: E731
    assert hs.sync_chime_problems("aplay", str(f), which=yes) == []
    assert len(hs.sync_chime_problems("log", str(f), which=yes)) == 1
    assert len(hs.sync_chime_problems("aplay", str(tmp_path / "missing.wav"), which=yes)) == 1
    assert len(hs.sync_chime_problems("aplay", None, which=no)) == 2


def test_play_wav_reports_aplay_failure(runner_mod, monkeypatch):
    class FakePopen(object):
        rc = 0

        def __init__(self, cmd):
            self.cmd = cmd

        def wait(self, timeout=None):
            return FakePopen.rc
    monkeypatch.setattr(runner_mod.subprocess, "Popen", FakePopen)
    assert runner_mod.play_wav("hw:1", "x.wav") == (True, "ok")
    FakePopen.rc = 1
    ok, detail = runner_mod.play_wav("hw:1", "x.wav")
    assert ok is False and "exit code 1" in detail


def test_run_session_is_executable_in_git(repo_root):
    """The docs run scripts/run_session.py directly: the git index must record 100755."""
    import subprocess
    r = subprocess.run(["git", "ls-files", "-s", "scripts/run_session.py"], cwd=repo_root,
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    if r.returncode != 0:
        pytest.skip("not a git checkout")
    assert r.stdout.strip(), "scripts/run_session.py is not in the git index"
    assert r.stdout.split()[0] == "100755", r.stdout
