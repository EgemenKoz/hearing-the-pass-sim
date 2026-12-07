"""Tests of analysis/measures.py and the analysis/compute_measures.py CLI (T7).

Synthetic trajectories with known lateral shifts and latencies (minimum-jerk shifts, so the
exact threshold-crossing times are known analytically). No ROS. All data made here is
synthetic and lives in pytest's tmp_path.
"""
import json
import math
import os
import sys

import numpy as np
import pytest

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
for _p in (REPO, os.path.join(REPO, "src")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import matplotlib  # noqa: E402

matplotlib.use("Agg")

from analysis import measures as M  # noqa: E402
from hearing_pass import io_formats as iof  # noqa: E402

TOL_M = 0.01
TOL_S = 0.05


# --------------------------------------------------------------------------- helpers

def mj(tau):
    tau = np.clip(tau, 0.0, 1.0)
    return 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5


def mj_vel(tau):
    tau = np.clip(tau, 0.0, 1.0)
    return 30 * tau ** 2 * (1 - tau) ** 2


def solve_increasing(f, target, lo=0.0, hi=0.5):
    """Bisection for f(tau) = target on an increasing branch."""
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if f(mid) < target:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def person(t, t_shift, amp, dur=1.0, v=1.0, y0=0.0, x0=0.0):
    """Walk at v along x, lateral min-jerk shift of ``amp`` (signed) starting at t_shift."""
    t = np.asarray(t, dtype=float)
    return x0 + v * t, y0 + amp * mj((t - t_shift) / dur)


def track(t, x, y):
    return M.Track(t, x, y, "test")


# --------------------------------------------------------------------------- B1

@pytest.mark.parametrize("side,amp,expected", [
    ("R", +0.30, +0.30),   # robot on the right, person moves left (+y) = away -> positive
    ("R", -0.20, -0.20),   # moves right = towards the robot -> negative
    ("L", -0.25, +0.25),   # robot on the left, person moves right (-y) = away -> positive
    ("L", +0.15, -0.15),
])
def test_b1_sign_and_value(side, amp, expected):
    t = np.arange(0.0, 10.0, 1.0 / 30)
    t0, lat = 4.0, 0.35
    x, y = person(t, t0 + lat, amp)
    r = M.b1(track(t, x, y), t0, side, 1.5)
    assert r["reason"] == ""
    assert abs(r["value"] - expected) < TOL_M


@pytest.mark.parametrize("window", [1.0, 1.5, 2.0])
def test_b1_window_parameter(window):
    t = np.arange(0.0, 10.0, 1.0 / 30)
    t0, lat, amp, dur = 4.0, 0.2, 0.4, 2.0
    x, y = person(t, t0 + lat, amp, dur=dur)
    expected = amp * mj((window - lat) / dur)
    r = M.b1(track(t, x, y), t0, "R", window)
    assert abs(r["value"] - expected) < TOL_M


def test_b1_tracking_gap_gives_na():
    t = np.arange(0.0, 10.0, 1.0 / 30)
    x, y = person(t, 4.3, 0.3)
    keep = (t < 5.2) | (t > 6.0)          # 0.8 s hole around t0 + 1.5 = 5.5
    r = M.b1(track(t[keep], x[keep], y[keep]), 4.0, "R", 1.5)
    assert math.isnan(r["value"]) and r["reason"] == "tracking_gap"
    r = M.b1(track(t, x, y), float("nan"), "R", 1.5)
    assert r["reason"] == "no_t0"


# --------------------------------------------------------------------------- B2

@pytest.mark.parametrize("side,amp,direction,wrong", [
    ("R", +0.30, "away", False),
    ("R", -0.30, "toward", True),
    ("L", -0.30, "away", False),
    ("L", +0.30, "toward", True),
])
def test_b2_direction_latency_wrong_side(side, amp, direction, wrong):
    t = np.arange(0.0, 10.0, 1.0 / 30)
    t0, lat, thr = 4.0, 0.45, 0.10
    x, y = person(t, t0 + lat, amp)
    tau = solve_increasing(lambda s: abs(amp) * mj(s), thr, 0.0, 1.0)
    r = M.b2(track(t, x, y), t0, 9.0, side, thr)
    assert r["direction"] == direction
    assert r["wrong_side"] is wrong
    assert abs(r["t_rel"] - (lat + tau)) < TOL_S


def test_b2_no_movement():
    t = np.arange(0.0, 10.0, 1.0 / 30)
    x, y = person(t, 4.5, 0.05)            # below the 10 cm threshold
    r = M.b2(track(t, x, y), 4.0, 9.0, "R", 0.10)
    assert r["direction"] == "none" and r["wrong_side"] is False and r["reason"] == ""


# --------------------------------------------------------------------------- B6

@pytest.mark.parametrize("lat,amp,dur", [(0.3, 0.3, 1.0), (0.6, -0.25, 1.2), (0.15, 0.4, 0.8)])
def test_b6_reaction_time(lat, amp, dur):
    t = np.arange(0.0, 10.0, 1.0 / 30)
    t0, thr = 4.0, 0.1
    x, y = person(t, t0 + lat, amp, dur=dur)
    tau = solve_increasing(lambda s: abs(amp) / dur * mj_vel(s), thr)
    r = M.b6(track(t, x, y), t0, 9.0, thr)
    assert r["reason"] == ""
    assert r["moving_at_t0"] is False
    assert abs(r["rt"] - (lat + tau * dur)) < TOL_S
    assert r["sign"] == (1 if amp > 0 else -1)


def test_b6_no_crossing_and_moving_at_t0():
    t = np.arange(0.0, 10.0, 1.0 / 30)
    x, y = person(t, 0.0, 0.0)
    r = M.b6(track(t, x, y), 4.0, 9.0, 0.1)
    assert math.isnan(r["rt"]) and r["reason"] == "no_crossing"
    x, y = person(t, 3.6, 0.4)             # mid-shift at t0
    r = M.b6(track(t, x, y), 4.0, 9.0, 0.1)
    assert r["rt"] == 0.0 and r["moving_at_t0"] is True


# --------------------------------------------------------------------------- B3

def test_b3_lane_entry_mirrored():
    t = np.arange(0.0, 10.0, 1.0 / 30)
    # robot on the right (lane y = -0.5, half width 0.225): person drifts to y = -0.35
    x, y = person(t, 4.5, -0.35)
    r = M.b3(track(t, x, y), 4.0, 9.0, "R", 0.5, 0.225)
    assert r["entered"] is True
    tau = solve_increasing(lambda s: 0.35 * mj(s), 0.5 - 0.225, 0.0, 1.0)
    assert abs(r["t_entry"] - (4.5 + tau)) < TOL_S
    assert abs(r["min_lane_dist"] - 0.15) < TOL_M
    r = M.b3(track(t, x, -y), 4.0, 9.0, "L", 0.5, 0.225)   # mirror image
    assert r["entered"] is True
    r = M.b3(track(t, x, y), 4.0, 9.0, "L", 0.5, 0.225)    # moved away from a left robot
    assert r["entered"] is False and abs(r["min_lane_dist"] - 0.5) < TOL_M


# --------------------------------------------------------------------------- B4

def test_b4_min_edge_distance_rect_vs_circle():
    # person walks at 0.8 m/s on y = +0.3; robot passes at 1.4 m/s on lane y = -0.5 (R)
    tr_t = np.arange(0.0, 12.0, 1.0 / 30)
    px, py = 0.8 * tr_t, np.full_like(tr_t, 0.3)
    rt = np.arange(0.0, 12.0, 0.05)
    rx, ry, ryaw = -3.0 + 1.4 * rt, np.full_like(rt, -0.5), np.zeros_like(rt)
    r = M.b4(rt, rx, ry, ryaw, track(tr_t, px, py), 0.70, 0.45, 0.275)
    assert abs(r["min_edge"] - (0.8 - 0.225 - 0.275)) < TOL_M
    # side-by-side only while |rx - px| <= length/2: t in [4.42, 5.58]
    assert 4.4 <= r["t_min"] <= 5.6


def test_b4_diagonal_and_contact():
    t = np.array([0.0, 1.0])
    # person stays at (1.0, 1.0); robot centre at origin, yaw 0: nearest point = corner
    r = M.b4(t, [0.0, 0.0], [0.0, 0.0], [0.0, 0.0], track(t, [1.0, 1.0], [1.0, 1.0]),
             0.70, 0.45, 0.275)
    expected = math.hypot(1.0 - 0.35, 1.0 - 0.225) - 0.275
    assert abs(r["min_edge"] - expected) < 1e-9
    r = M.b4(t, [0.0, 0.0], [0.0, 0.0], [0.0, 0.0], track(t, [0.5, 0.5], [0.0, 0.0]),
             0.70, 0.45, 0.275)
    assert r["min_edge"] == 0.0


# --------------------------------------------------------------------------- B5

def test_b5_speed_drop_and_stop():
    dt = 1.0 / 30
    t = np.arange(0.0, 12.0, dt)
    v = np.where(t < 4.5, 1.0, 0.5)                       # slows to 50 % at t0 + 0.5
    x = np.cumsum(v) * dt
    y = np.zeros_like(t)
    r = M.b5(track(t, x, y), 4.0, 3.0, 1.0, 0.2, 0.5)
    assert abs(r["drop_pct"] - 50.0) < 1.0
    assert r["stop"] is False
    v = np.where((t > 5.0) & (t < 6.0), 0.0, 1.0)         # stands still for 1 s
    x = np.cumsum(v) * dt
    r = M.b5(track(t, x, y), 4.0, 3.0, 1.0, 0.2, 0.5)
    assert r["stop"] is True and abs(r["drop_pct"] - 100.0) < 1.0
    assert abs(r["longest_slow_s"] - 0.8) < 0.1           # 1 s minus the speed window
    r = M.b5(track(t, x, y), 4.0, 3.0, float("nan"), 0.2, 0.5)
    assert r["reason"] == "no_baseline"


def test_section_speed_and_catch_measures():
    t = np.arange(0.0, 10.0, 1.0 / 30)
    x, y = person(t, 100.0, 0.0, v=0.9)
    assert abs(M.section_speed(track(t, x, y), 1.0, 5.0) - 0.9) < 1e-6
    tracks = [track(t, x, y + c) for c in (-0.02, 0.0, 0.02)]
    sd, sd_mean, n = M.catch_sd_profile(tracks, np.arange(1.0, 5.01, 0.5))
    assert n == 3 and abs(sd_mean - 0.02) < 1e-6
    c = M.catch_dy(track(t, x, 0.1 * x), 2.7, 1.5)        # y grows 0.1 m per m of x
    assert abs(c["dy"] - 0.1 * 0.9 * 1.5) < 1e-6


# --------------------------------------------------------------------------- misc

def test_interp_gapped_and_trigger_timing():
    t = np.array([0.0, 0.1, 0.2, 1.0, 1.1])
    v = np.array([0.0, 1.0, 2.0, 3.0, 4.0])
    assert M.interp_gapped(t, v, 0.15) == pytest.approx(1.5)
    assert math.isnan(M.interp_gapped(t, v, 0.5))         # inside a 0.8 s gap
    assert M.interp_gapped(t, v, 1.0) == 3.0
    assert math.isnan(M.interp_gapped(t, v, 2.0))
    ts = np.arange(0.0, 10.0, 0.05)
    gap = 3.0 - 0.6 * ts                                  # reaches 2.0 at t = 1.6667
    r = M.trigger_timing(1.7667, ts, gap, 2.0)
    assert abs(r["time_err"] - 0.1) < 1e-3
    assert abs(r["gap_err"] - (-0.06)) < 1e-3


def test_bootstrap_seeded():
    vals = [0.1, 0.2, 0.3, 0.4, 0.5]
    a = M.bootstrap_mean_ci(vals, 2000, 0.95, seed=3)
    b = M.bootstrap_mean_ci(vals, 2000, 0.95, seed=3)
    assert a == b
    assert a[1] <= a[0] <= a[2] and a[3] == 5
    d = M.bootstrap_diff_ci([1.0, 1.1, 0.9], [0.0, 0.1, -0.1], 1000, 0.95, seed=1)
    assert abs(d[0] - 1.0) < 1e-9 and d[1] < 1.0 < d[2]


# --------------------------------------------------------------------------- end to end

V_H, V_R = 0.8, 1.4


def _walk_arrays(spec, T0):
    """Person / robot trajectories and event times (absolute ROS time) of one synthetic walk."""
    t = np.arange(0.0, 13.0, 1.0 / 30)
    px = np.clip(spec.get("v_h", V_H) * (t - 1.0), 0.0, None)
    ev = {"trial_start": 0.0}
    t_rs = 1.0 + 1.0 / V_H                               # person crosses x = 1.0
    if spec["type"] in ("catch", "baseline"):
        py = 0.01 * np.sin(2 * np.pi * 0.5 * t) + spec.get("y0", 0.0)
        rx = lambda tt: np.full_like(tt, -2.0)           # noqa: E731
        ry = lambda tt: np.zeros_like(tt)                # noqa: E731
        ev["trial_end"] = 12.5
        return t + T0, px, py, rx, ry, {k: v + T0 for k, v in ev.items()}, None
    side_sign = -1 if spec["side"] == "R" else 1
    lane = 0.5 * side_sign
    ev["robot_start"] = t_rs
    t_target = t_rs + 1.0 / (V_R - V_H)                  # gap 3.0 -> 2.0
    if spec.get("no_trigger"):
        rx = lambda tt: np.where(tt > t_rs, -2.0 + 0.5 * (tt - t_rs), -2.0)  # noqa: E731
        ry = lambda tt: np.zeros_like(tt)                # noqa: E731
        ev["trial_end"] = 12.5
        return t + T0, px, np.zeros_like(t), rx, ry, {k: v + T0 for k, v in ev.items()}, None
    ev["trigger"] = t_target + 0.05
    ev["chime_onset"] = ev["trigger"] + 0.02
    ev["message_onset"] = ev["trigger"] + 0.3
    ev["t0"] = ev["message_onset"] + 1.0
    ev["message_end"] = ev["t0"] + 0.2
    ev["shift_start"] = ev["message_end"]
    t_pass = t_rs + (3.0 + 1.1) / (V_R - V_H)
    ev["pass_complete"] = t_pass
    ev["trial_end"] = 12.5
    if "stop_after" in spec:
        ev["safety_stop"] = ev["t0"] + spec["stop_after"]
        if "end_after_stop" in spec:                     # trial (and its log) ends after it
            ev["trial_end"] = ev["safety_stop"] + spec["end_after_stop"]
            ev.pop("pass_complete", None)
        if spec.get("no_t0_event"):                      # audio cut before the direction word
            ev.pop("t0", None)
            ev.pop("message_end", None)
            ev.pop("shift_start", None)
    shift_dir = spec["amp_sign"] * (-side_sign)           # +1 = away from the robot
    amp = spec["amp"] * shift_dir
    t0_true = ev["message_onset"] + 1.0
    t_shift = ev.get("shift_start", t0_true + 0.2)
    py = amp * mj((t - (t0_true + spec["lat"])) / 1.0)
    rx = lambda tt: np.where(tt > t_rs, -2.0 + V_R * (tt - t_rs), -2.0)  # noqa: E731
    ry = lambda tt: lane * mj((tt - t_shift) / 1.0)  # noqa: E731
    expected = spec["amp"] * spec["amp_sign"]
    # B4 truth: dense brute force over the analytic trajectories (1 ms steps)
    from hearing_pass.geometry import rect_circle_distance
    td = np.arange(0.0, 12.5, 0.001)
    pxd = np.clip(V_H * (td - 1.0), 0.0, None)
    pyd = amp * mj((td - (t0_true + spec["lat"])) / 1.0)
    B4_TRUTH["last"] = float(np.min(rect_circle_distance(rx(td), ry(td), 0.0, 0.70, 0.45,
                                                     pxd, pyd, 0.275)))
    return t + T0, px, py, rx, ry, {k: v + T0 for k, v in ev.items()}, expected


B4_TRUTH = {}


WALKS = [
    dict(type="robot", message="I", side="R", amp=0.25, amp_sign=+1, lat=0.40),
    dict(type="robot", message="A", side="L", amp=0.35, amp_sign=+1, lat=0.30),
    dict(type="catch", message="P", side="R"),
    dict(type="robot", message="I", side="L", amp=0.20, amp_sign=+1, lat=0.35),
    dict(type="robot", message="A", side="R", amp=0.40, amp_sign=+1, lat=0.25),
    dict(type="catch", message="A", side="L", y0=0.03),
    dict(type="robot", message="P", side="R", amp=0.12, amp_sign=-1, lat=0.50),
    dict(type="robot", message="A", side="R", amp=0.30, amp_sign=+1, lat=0.30, stop_after=0.5),
    dict(type="robot", message="I", side="L", amp=0.25, amp_sign=+1, lat=0.30, stop_after=2.5),
    dict(type="robot", message="I", side="R", no_trigger=True),
]


def build_session(root, participant, cfg, synthetic=True, scale=1.0, walks=None,
                  session_extra=None):
    """Write a tiny session folder in the INTERFACES section 4 format; returns expected B1.

    Optional per-walk keys (besides those of _walk_arrays): ``outcome``, ``valid`` (responses
    valid column), ``params`` (trial_start params), ``invalid_reasons`` (trial_end),
    ``repeat_of`` (walk index of the root walk)."""
    walks = WALKS if walks is None else walks
    d = iof.session_dir(str(root), participant, synthetic=synthetic, create=True)
    nm = lambda n: iof.synthetic_name(n, synthetic)      # noqa: E731
    expected = {}
    cam_rows = []
    ev_w = iof.CsvWriter(os.path.join(d, nm("events.csv")), iof.EVENTS_COLUMNS)
    rs_w = iof.CsvWriter(os.path.join(d, nm("responses.csv")), iof.RESPONSES_COLUMNS)
    for i, spec in enumerate(walks):
        spec = dict(spec)
        if "amp" in spec:
            spec["amp"] *= scale
        wi = i + 1
        block, trial = 1, wi
        tid = iof.trial_id(participant, block, trial)
        T0 = 1000.0 + 100.0 * wi
        t, px, py, rx, ry, ev, exp_b1 = _walk_arrays(spec, T0)
        expected[wi] = exp_b1
        if exp_b1 is not None:
            B4_TRUTH[(participant, wi)] = B4_TRUTH.pop("last")
        for tt, xx, yy in zip(t, px, py):
            cam_rows.append({"t_ros": tt, "x": xx, "y": yy, "confidence": 0.9})
        # trial log at 20 Hz, person from the "LiDAR" (here the same truth)
        tl = np.arange(t[0], t[-1], 0.05)
        pxl = np.interp(tl, t, px)
        pyl = np.interp(tl, t, py)
        rxl, ryl = rx(tl - T0), ry(tl - T0)
        with iof.CsvWriter(os.path.join(d, iof.trial_csv_name(wi, synthetic)),
                           iof.TRIAL_COLUMNS) as w:
            for k in range(len(tl)):
                if tl[k] > ev["trial_end"] + 1e-9:       # the controller log ends at trial_end
                    break
                w.write_row({"t_trial": tl[k] - T0, "t_ros": tl[k], "state": "X",
                             "robot_x": rxl[k], "robot_y": ryl[k], "robot_yaw": 0.0,
                             "robot_v": 0.0, "cmd_v": 0.0, "cmd_w": 0.0, "ref_y": ryl[k],
                             "person_x": pxl[k], "person_y": pyl[k], "person_age": 0.0,
                             "gap_along": pxl[k] - rxl[k], "edge_dist": 1.0})
        outcome = spec.get("outcome") or (
            "catch_done" if spec["type"] in ("catch", "baseline") else "no_trigger"
            if spec.get("no_trigger") else "safety_stop" if "stop_after" in spec
            else "completed")
        valid_auto = outcome in ("completed", "catch_done") and not spec.get("invalid_reasons")
        evs = [("trial_start", {"type": spec["type"], "message": spec["message"],
                                "side": spec["side"], "params": spec.get("params", {})})]
        for name in ("robot_start", "trigger", "chime_onset", "message_onset", "t0",
                     "message_end", "shift_start", "pass_complete", "safety_stop"):
            if name in ev:
                extra = {}
                if name == "trigger":
                    extra = {"gap": 2.0 - 0.03, "mode": "auto"}
                if name == "safety_stop":
                    extra = {"reason": "protected_zone", "edge_dist": 0.1}
                evs.append((name, extra))
        end = {"outcome": outcome, "valid_auto": valid_auto}
        if "invalid_reasons" in spec:
            end["invalid_reasons"] = list(spec["invalid_reasons"]) + (
                [] if outcome in ("completed", "catch_done") else ["outcome %s" % outcome])
        evs.append(("trial_end", end))
        for name, extra in evs:
            e = iof.make_event(ev[name] if name in ev else ev["trial_start"], tid, name, **extra)
            ev_w.write_row(iof.event_csv_row(e, participant, block, trial, wi, ev["trial_start"]))
        side_answer = spec["side"] if wi != 4 else "N"
        rs_w.write_row({"participant": participant, "block": block, "trial": trial,
                        "walk_index": wi, "trial_id": tid, "type": spec["type"],
                        "message": spec["message"], "side": spec["side"],
                        "stimulus_id": "%s_%s" % (spec["message"], spec["side"]),
                        "code": "0472", "code_correct": "y" if wi % 3 else "n",
                        "comfort": 5, "side_answer": side_answer if spec["type"] == "robot"
                        else "NA", "valid": spec.get("valid", "NA"),
                        "valid_auto": valid_auto, "outcome": outcome,
                        "repeat_of": iof.trial_id(participant, block, spec["repeat_of"])
                        if spec.get("repeat_of") else "", "note": ""})
    ev_w.close()
    rs_w.close()
    iof.write_csv(os.path.join(d, nm("person_track_log.csv")), iof.PERSON_TRACK_LOG_COLUMNS,
                  cam_rows)
    sj = {"participant": participant, "seed": participant, "mode": "sim", "setting": "corridor",
          "config": cfg.to_dict(), "start_time": 1000.0, "end_time": 1000.0 + 25 * 60}
    sj.update(session_extra or {})
    iof.write_json(os.path.join(d, nm("session.json")), sj)
    return d, expected


def test_cli_end_to_end(tmp_path, cfg):
    import pandas as pd
    from analysis import compute_measures as CM

    data = tmp_path / "data"
    d1, exp1 = build_session(data, 1, cfg, scale=1.0)
    d2, exp2 = build_session(data, 2, cfg, scale=0.8)
    out = tmp_path / "out"
    res = CM.run([str(data), "--out", str(out), "--seed", "7", "--set",
                  "analysis.bootstrap_n=500"])
    assert res["synthetic"] is True
    for key in ("trials", "pm", "summary", "fig_ia", "fig_b1"):
        assert os.path.basename(res[key]).startswith("SYNTHETIC_")
        assert os.path.isfile(res[key])

    tr = pd.read_csv(res["trials"], dtype={"code": str})
    assert len(tr) == 2 * len(WALKS)
    for p, exp in ((1, exp1), (2, exp2)):
        tp = tr[tr["participant"] == p].set_index("walk_index")
        for wi, e in exp.items():
            row = tp.loc[wi]
            if e is None:
                assert math.isnan(row["b1_m"])
                continue
            # B1 does not depend on the later pass outcome: walks 8 (stop 0.5 s after t0)
            # and 9 (stop after the window) are measured like the others
            assert abs(row["b1_m"] - e) < TOL_M, (p, wi)
            assert row["person_source"] == "camera"
        # sign / wrong side: walk 7 moved towards the robot (P2: 9.6 cm < 10 cm threshold)
        if p == 1:
            assert tp.loc[7, "b2_direction"] == "toward" and bool(tp.loc[7, "b2_wrong_side"])
        else:
            assert tp.loc[7, "b2_direction"] == "none" and not bool(tp.loc[7, "b2_wrong_side"])
        assert tp.loc[1, "b2_direction"] == "away"
        # safety stop inside the window -> kept, flagged and included (measurement policy);
        # the old valid-flag rule (sensitivity column) drops both stop walks
        assert bool(tp.loc[8, "stop_in_window"]) and not bool(tp.loc[8, "stopped_after_window"])
        assert bool(tp.loc[9, "stopped_after_window"]) and not bool(tp.loc[9, "stop_in_window"])
        for wi in (8, 9):
            assert bool(tp.loc[wi, "included"]), wi
            assert not bool(tp.loc[wi, "included_valid_flag"])
            assert tp.loc[wi, "exclusion_reason_valid_flag"] == "invalid"
        assert not math.isnan(tp.loc[8, "b5_drop_pct"])  # B5 too: flagged, not gated
        assert bool(tp.loc[8, "stop_in_b5_window"])
        assert tp.loc[10, "b1_na_reason"].startswith("no_t0")
        # B4 vs a dense brute-force minimum over the analytic trajectories
        for wi in (1, 2, 4, 5, 7):
            assert abs(tp.loc[wi, "b4_min_edge_m"] - B4_TRUTH[(p, wi)]) < TOL_M
        # trigger timing: event 0.05 s after the true gap crossing
        assert abs(tp.loc[1, "trig_time_err_track_s"] - 0.05) < 0.01
        assert abs(tp.loc[1, "trig_time_err_log_s"] - 0.05) < 0.01
        assert abs(tp.loc[1, "trig_gap_err_log_m"] + 0.03) < 1e-6
        # catch walks: baseline walking speed in the measurement section
        assert abs(tp.loc[3, "walk_speed_mps"] - V_H) < 0.01
        assert not bool(tp.loc[3, "track_loss"])
        assert tp.loc[4, "side_answer"] == "N" and not bool(tp.loc[4, "side_answer_correct"])

    pm = pd.read_csv(res["pm"])
    assert set(pm["message"]) == {"P", "I", "A", "catch"}
    pi = pm[(pm["participant"] == 1) & (pm["message"] == "I")].iloc[0]
    # walk 9 (safety stop after the window, valid_auto false) is included: the pass outcome
    # is a result, not an exclusion (no selection on the response)
    assert abs(pi["b1_mean_m"] - np.mean([0.25, 0.20, 0.25])) < TOL_M
    c = pm[(pm["participant"] == 1) & (pm["message"] == "catch")].iloc[0]
    assert abs(c["catch_sd_y_m"] - 0.03 / math.sqrt(2)) < 0.005

    text = open(res["summary"]).read()
    assert text.startswith("# SYNTHETIC")
    assert "p-value" not in text.lower().replace("no p-values", "")
    assert "Intent - Action" in text and "Pilot success criteria" in text
    assert "Outcomes and exclusions per message" in text and "Sensitivity" in text
    assert "PLACEHOLDER" not in text

    # reproducible: same seed -> identical outputs
    out2 = tmp_path / "out2"
    res2 = CM.run([str(data), "--out", str(out2), "--seed", "7", "--set",
                   "analysis.bootstrap_n=500"])
    assert open(res2["summary"]).read() == text
    assert open(res2["trials"]).read() == open(res["trials"]).read()

    # main-study mode: mixed model, or a clear skip message without statsmodels
    res3 = CM.run([str(data), "--out", str(tmp_path / "out3"), "--no-plots", "--main-study"])
    text3 = open(res3["summary"]).read()
    assert text3.startswith("# SYNTHETIC - Main study")
    try:
        import statsmodels  # noqa: F401
        assert os.path.isfile(res3["model"])
    except ImportError:
        assert "statsmodels is not installed" in text3


def test_cli_person_source_robot_and_window(tmp_path, cfg):
    import pandas as pd
    from analysis import compute_measures as CM

    d, exp = build_session(tmp_path / "data", 3, cfg)
    res = CM.run([d, "--out", str(tmp_path / "o"), "--person-source", "robot",
                  "--window", "1.0", "--no-plots"])
    tr = pd.read_csv(res["trials"]).set_index("walk_index")
    assert (tr.loc[tr["type"] == "robot", "person_source"] == "robot").all()
    spec = WALKS[0]
    e = spec["amp"] * spec["amp_sign"] * mj((1.0 - spec["lat"]) / 1.0)
    assert abs(tr.loc[1, "b1_m"] - e) < TOL_M
    assert not os.path.isfile(res["fig_ia"])


def test_cli_real_folder_not_prefixed(tmp_path, cfg):
    from analysis import compute_measures as CM

    d, _ = build_session(tmp_path / "data", 4, cfg, synthetic=False)
    res = CM.run([d, "--out", str(tmp_path / "o"), "--no-plots"])
    assert res["synthetic"] is False
    assert os.path.basename(res["trials"]) == "measures_trials.csv"
    text = open(res["summary"]).read()
    assert text.startswith("# Pilot summary") and "SYNTHETIC" not in text


def test_measures_py38_compatible_syntax():
    import ast
    for name in ("measures.py", "compute_measures.py", "__init__.py"):
        src = open(os.path.join(REPO, "analysis", name)).read()
        ast.parse(src, feature_version=(3, 8))
        assert "removeprefix" not in src


# --------------------------------------------------------------------------- review fixes

def _robot(message, side, amp, lat=0.4, **kw):
    d = dict(type="robot", message=message, side=side, amp=amp, amp_sign=+1, lat=lat)
    d.update(kw)
    return d


OUTCOME_WALKS = [
    _robot("I", "R", 0.25),                                            # 1 completed
    _robot("A", "R", 0.02, stop_after=0.3, end_after_stop=0.8),        # 2 non-mover: stop in window
    _robot("A", "R", 0.30, stop_after=-0.3, end_after_stop=0.8,        # 3 stop before t0, no t0
           no_t0_event=True),
    _robot("A", "R", 0.35, repeat_of=3),                               # 4 repeat of 3 -> used
    _robot("A", "R", 0.30, repeat_of=2),                               # 5 repeat of 2 -> later
    _robot("I", "L", 0.20, valid="n"),                                 # 6 E2 invalid, completed
    _robot("P", "R", 0.05, stop_after=2.5, valid="n"),                 # 7 E2 invalid, safety stop
    _robot("I", "R", 0.20, invalid_reasons=["audio error"]),           # 8 technical
    dict(type="catch", message="P", side="R"),                         # 9
]


def test_inclusion_does_not_depend_on_pass_outcome(tmp_path, cfg):
    """Review finding: B1 must not be selected on the response. A participant who does not
    move triggers a safety stop; that walk must still count (and not be replaced by a repeat),
    while measurement problems (no t0, audio error) and a non-outcome E2 invalid exclude."""
    import pandas as pd
    from analysis import compute_measures as CM

    d, exp = build_session(tmp_path / "data", 5, cfg, walks=OUTCOME_WALKS)
    res = CM.run([d, "--out", str(tmp_path / "o"), "--no-plots"])
    tr = pd.read_csv(res["trials"]).set_index("walk_index")
    assert abs(tr.loc[2, "b1_m"] - exp[2]) < TOL_M and bool(tr.loc[2, "stop_in_window"])
    reason = {wi: ("" if bool(tr.loc[wi, "included"]) else tr.loc[wi, "exclusion_reason"])
              for wi in range(1, 9)}
    assert reason == {1: "", 2: "", 3: "b1_na", 4: "", 5: "later_attempt",
                      6: "invalid_manual", 7: "", 8: "technical_invalid"}
    assert tr.loc[3, "b1_na_reason"] == "no_t0_safety_stop"
    assert tr.loc[5, "scheduled_trial_id"] == tr.loc[2, "trial_id"]
    assert int(tr.loc[5, "attempt"]) == 2
    assert bool(tr.loc[7, "manual_invalid_ignored"]) and not bool(tr.loc[6,
                                                                       "manual_invalid_ignored"])
    assert tr.loc[8, "technical_invalid_reasons"] == "audio error"
    # old rule (sensitivity): the non-mover is dropped and its repeat (a mover) replaces it
    vf = {wi: bool(tr.loc[wi, "included_valid_flag"]) for wi in range(1, 9)}
    assert vf == {1: True, 2: False, 3: False, 4: True, 5: True, 6: False, 7: False, 8: False}
    text = open(res["summary"]).read()
    assert "Outcomes and exclusions per message" in text
    assert "| A | 4 | 3 | 2 | 2 |" in text            # walks, t0 reached, completed, safety_stop
    assert "E2 marked 1 walk(s) invalid" in text

    # the old rule on request
    res2 = CM.run([d, "--out", str(tmp_path / "o2"), "--no-plots",
                   "--exclusion-policy", "valid_flag"])
    tr2 = pd.read_csv(res2["trials"]).set_index("walk_index")
    assert [bool(tr2.loc[wi, "included"]) for wi in range(1, 9)] == [vf[wi] for wi in range(1, 9)]

    # LiDAR log ends shortly after the stop: NA named as outcome-dependent, not a plain gap
    res3 = CM.run([d, "--out", str(tmp_path / "o3"), "--no-plots", "--person-source", "robot"])
    tr3 = pd.read_csv(res3["trials"]).set_index("walk_index")
    assert tr3.loc[2, "b1_na_reason"] == "track_ends_before_window_safety_stop"


PH_WALKS = [
    _robot("I", "R", 0.25, params={"stimulus_placeholder": True,
                                   "stimulus": {"word_end_status": "PLACEHOLDER"}}),
    _robot("A", "L", 0.30, params={"stimulus_placeholder": False,
                                   "stimulus": {"word_end_status": "measured"}}),
    dict(type="catch", message="P", side="R"),
]


def test_placeholder_stimuli_flagged_and_excluded(tmp_path, cfg):
    import pandas as pd
    from analysis import compute_measures as CM

    # a real (non-synthetic) robot session run with a placeholder stimulus
    d, _ = build_session(tmp_path / "data", 6, cfg, synthetic=False, walks=PH_WALKS)
    res = CM.run([d, "--out", str(tmp_path / "o"), "--no-plots"])
    assert res["placeholder"] is True and res["synthetic"] is False
    tr = pd.read_csv(res["trials"]).set_index("walk_index")
    assert tr.loc[1, "exclusion_reason"] == "placeholder_stimulus"
    assert bool(tr.loc[1, "stimulus_placeholder"]) and "word_end_status=PLACEHOLDER" in \
        tr.loc[1, "placeholder_reasons"]
    assert bool(tr.loc[2, "included"]) and not bool(tr.loc[2, "stimulus_placeholder"])
    text = open(res["summary"]).read()
    assert text.startswith("# Pilot summary (PLACEHOLDER STIMULI")
    assert "**PLACEHOLDER STIMULI**: 1 of 2 robot walks" in text and "excluded" in text

    res2 = CM.run([d, "--out", str(tmp_path / "o2"), "--no-plots", "--include-placeholder"])
    tr2 = pd.read_csv(res2["trials"]).set_index("walk_index")
    assert bool(tr2.loc[1, "included"])
    assert "1 of them are in the aggregates (--include-placeholder)" in open(
        res2["summary"]).read()

    # synthetic rehearsal: kept (whole output is SYNTHETIC) but still flagged
    ds, _ = build_session(tmp_path / "sdata", 7, cfg, synthetic=True, walks=PH_WALKS)
    res3 = CM.run([ds, "--out", str(tmp_path / "o3"), "--no-plots"])
    tr3 = pd.read_csv(res3["trials"]).set_index("walk_index")
    assert bool(tr3.loc[1, "included"])
    assert "**PLACEHOLDER STIMULI**" in open(res3["summary"]).read()

    # no per-walk params: fall back to the manifest info in session.json
    walks = [_robot("I", "R", 0.25), _robot("A", "L", 0.30),
             _robot("I", "L", 0.20, invalid_reasons=[
                 "placeholder stimulus played on a real-audio run"])]
    d4, _ = build_session(tmp_path / "d4", 8, cfg, synthetic=False, walks=walks,
                          session_extra={"manifest": {"any_placeholder": True,
                                                      "placeholder_ids": ["I_R"]}})
    res4 = CM.run([d4, "--out", str(tmp_path / "o4"), "--no-plots"])
    tr4 = pd.read_csv(res4["trials"]).set_index("walk_index")
    assert tr4.loc[1, "exclusion_reason"] == "placeholder_stimulus"
    assert tr4.loc[1, "placeholder_reasons"] == "manifest_placeholder_id"
    assert bool(tr4.loc[2, "included"])
    # the controller's own placeholder reason: placeholder rule, not "technical_invalid"
    assert tr4.loc[3, "exclusion_reason"] == "placeholder_stimulus"
    res5 = CM.run([d4, "--out", str(tmp_path / "o5"), "--no-plots", "--include-placeholder"])
    tr5 = pd.read_csv(res5["trials"]).set_index("walk_index")
    assert bool(tr5.loc[1, "included"]) and bool(tr5.loc[3, "included"])


def _pilot_row(text, prefix):
    for line in text.splitlines():
        if line.startswith("| " + prefix):
            return [c.strip() for c in line.strip("|").split("|")]
    raise AssertionError("no row %r" % prefix)


def test_trigger_criterion_needs_independent_track(tmp_path, cfg):
    """Without a camera track the trigger criterion is NA (the log is the trigger's own
    signal), never 'yes'."""
    from analysis import compute_measures as CM

    d, _ = build_session(tmp_path / "data", 9, cfg)
    t_cam = open(CM.run([d, "--out", str(tmp_path / "o"), "--no-plots"])["summary"]).read()
    assert _pilot_row(t_cam, "Trigger timing error vs time (camera track)")[-1] == "yes"
    t_rob = open(CM.run([d, "--out", str(tmp_path / "o2"), "--no-plots", "--person-source",
                         "robot"])["summary"]).read()
    for label in ("Trigger timing error vs time (no camera track)",
                  "Trigger gap error vs trigger_gap (no camera track)"):
        row = _pilot_row(t_rob, label)
        assert row[-1].startswith("NA") and "consistency check" in row[1]


def test_b5_baseline_uses_valid_walks_and_manual_speed(tmp_path, cfg):
    import pandas as pd
    from analysis import compute_measures as CM

    walks = [dict(type="catch", message="P", side="R", v_h=0.8),
             dict(type="catch", message="A", side="L", v_h=1.4, valid="n"),   # invalid
             dict(type="catch", message="I", side="R", v_h=1.2, outcome="abort"),
             _robot("I", "R", 0.25)]
    d, _ = build_session(tmp_path / "data", 10, cfg, walks=walks)
    res = CM.run([d, "--out", str(tmp_path / "o"), "--no-plots"])
    tr = pd.read_csv(res["trials"]).set_index("walk_index")
    assert [bool(tr.loc[wi, "baseline_walk_valid"]) for wi in (1, 2, 3)] == [True, False, False]
    assert abs(tr.loc[4, "b5_baseline_mps"] - 0.8) < 0.01
    assert tr.loc[4, "b5_baseline_source"] == "catch_median"
    pm = pd.read_csv(res["pm"])
    c = pm[pm["message"] == "catch"].iloc[0]
    assert abs(c["catch_walk_speed_mps"] - 0.8) < 0.01

    # baseline walks (protocol section 6 step 3) win over catch walks; E2's speed wins over both
    walks2 = walks + [dict(type="baseline", message="P", side="R", v_h=1.0)]
    d2, _ = build_session(tmp_path / "d2", 11, cfg, walks=walks2)
    tr2 = pd.read_csv(CM.run([d2, "--out", str(tmp_path / "o2"), "--no-plots"])["trials"])
    r = tr2[tr2["walk_index"] == 4].iloc[0]
    assert abs(r["b5_baseline_mps"] - 1.0) < 0.01 and r["b5_baseline_source"] == "baseline_median"
    tr3 = pd.read_csv(CM.run([d2, "--out", str(tmp_path / "o3"), "--no-plots",
                              "--baseline-speed", "P011=1.10"])["trials"])
    r = tr3[tr3["walk_index"] == 4].iloc[0]
    assert abs(r["b5_baseline_mps"] - 1.10) < 1e-9 and r["b5_baseline_source"] == "manual"
