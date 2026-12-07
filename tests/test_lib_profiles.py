"""Tests of hearing_pass.profiles."""
import math

import numpy as np
import pytest

from hearing_pass.profiles import (LongitudinalProfile, Motion1D, PassPlan, Segment,
                                   lateral_ref, min_jerk, min_jerk_peak_rate)


# --------------------------------------------------------------------------- min jerk

def test_min_jerk_endpoints_and_symmetry():
    assert min_jerk(0.0, 1.5) == (0.0, 0.0)
    p, v = min_jerk(1.5, 1.5)
    assert p == pytest.approx(1.0) and v == pytest.approx(0.0)
    assert min_jerk(-1.0, 1.5) == (0.0, 0.0)
    assert min_jerk(9.0, 1.5)[0] == pytest.approx(1.0)
    assert min_jerk(0.75, 1.5)[0] == pytest.approx(0.5)
    assert min_jerk(0.75, 1.5)[1] == pytest.approx(min_jerk_peak_rate(1.5))
    for t in (0.1, 0.4, 0.6):
        assert min_jerk(t, 1.5)[0] + min_jerk(1.5 - t, 1.5)[0] == pytest.approx(1.0)


def test_min_jerk_velocity_is_derivative():
    T = 1.5
    t = np.linspace(0.01, 1.49, 50)
    p, v = min_jerk(t, T)
    h = 1e-6
    num = (min_jerk(t + h, T)[0] - min_jerk(t - h, T)[0]) / (2 * h)
    assert np.allclose(v, num, atol=1e-6)
    assert np.all(np.diff(p) > 0)


def test_min_jerk_rejects_zero_duration():
    with pytest.raises(ValueError):
        min_jerk(0.1, 0.0)


# --------------------------------------------------------------------------- lateral ref

def test_lateral_ref_mirrored_and_distance_based():
    v, T, off = 0.8, 1.5, 0.5
    L = v * T
    for s in (0.0, 0.3, 0.6, 1.0, L, 5.0):
        yr, dr = lateral_ref(s, v, T, off, "R")
        yl, dl = lateral_ref(s, v, T, off, "L")
        assert yr == pytest.approx(-yl) and dr == pytest.approx(-dl)
    assert lateral_ref(L, v, T, off, "R")[0] == pytest.approx(-0.5)
    assert lateral_ref(L, v, T, off, "L")[0] == pytest.approx(0.5)
    assert lateral_ref(-0.2, v, T, off, "L") == (0.0, 0.0)
    assert lateral_ref(L / 2, v, T, off, "L")[0] == pytest.approx(0.25)
    # slope dy/ds peaks at 1.875 * offset / L
    assert lateral_ref(L / 2, v, T, off, "L")[1] == pytest.approx(1.875 * off / L)


# --------------------------------------------------------------------------- longitudinal

def test_profile_helpers():
    p = LongitudinalProfile(0.8, 0.5, 0.8, dec_emergency=1.5)
    assert p.time_to_cruise == pytest.approx(1.6)
    assert p.distance_to_cruise == pytest.approx(0.64)
    assert p.braking_distance() == pytest.approx(0.4)
    assert p.braking_distance(0.8, dec=1.5) == pytest.approx(0.64 / 3.0)
    assert p.braking_time(0.4) == pytest.approx(0.5)
    assert p.stop_speed_limit(0.4) == pytest.approx(0.8)
    assert p.stop_speed_limit(-1.0) == 0.0


def test_profile_from_config(cfg):
    p = LongitudinalProfile.from_config(cfg)
    assert p.v_cruise == cfg.get_path("robot.v_robot")
    assert p.acc == cfg.get_path("robot.acc_v")
    assert p.dec_emergency == cfg.get_path("robot.dec_emergency")
    assert LongitudinalProfile.from_config(cfg, v_cruise=0.3).v_cruise == 0.3


def test_step_and_command_rate_limits():
    p = LongitudinalProfile(0.8, 0.5, 0.8)
    assert p.step(0.0, 0.8, 0.05) == pytest.approx(0.025)
    assert p.step(0.8, 0.0, 0.05) == pytest.approx(0.76)
    assert p.step(0.79, 0.8, 0.05) == pytest.approx(0.8)
    # far from stop_x: rate-limited acceleration
    assert p.command(0.5, 0.05, x_now=0.0, stop_x=10.0) == pytest.approx(0.525)
    # close to stop_x: capped by the stopping speed
    assert p.command(0.8, 0.05, x_now=6.7, stop_x=6.8) <= p.stop_speed_limit(0.1) + 1e-12
    assert p.command(0.0, 0.05, x_now=7.0, stop_x=6.8) == 0.0


def test_command_simulation_stops_before_stop_x():
    p = LongitudinalProfile(0.8, 0.5, 0.8)
    x, v, dt = -2.0, 0.0, 0.05
    vmax = 0.0
    for _ in range(2000):
        v = p.command(v, dt, x_now=x, stop_x=6.8)
        x += v * dt
        vmax = max(vmax, v)
    assert vmax == pytest.approx(0.8)
    assert x <= 6.8 + 2 * 0.8 * dt * dt + 1e-9
    assert x > 6.7


def test_motion_free_closed_form():
    p = LongitudinalProfile(1.5, 1.0, 0.8)
    m = p.motion(0.0)
    assert m.x_at(1.5) == pytest.approx(1.125)
    assert m.x_at(3.5) == pytest.approx(1.125 + 3.0)
    assert m.v_at(0.75) == pytest.approx(0.75)
    assert m.t_stop is None and m.x_final is None
    assert m.time_at_x(1.125) == pytest.approx(1.5)
    assert m.time_at_x(4.125) == pytest.approx(3.5)


def test_motion_with_stop_x_and_triangular():
    p = LongitudinalProfile(0.8, 0.5, 0.8)
    m = p.motion(-2.0, stop_x=6.8)
    assert m.x_final == pytest.approx(6.8)
    assert m.x_at(1000.0) == pytest.approx(6.8)
    assert float(np.max(m.v_at(np.linspace(0, 20, 2001)))) == pytest.approx(0.8)
    # cruise 0.8 needs 0.64 + 0.4 m: with 0.5 m the profile is triangular
    m2 = p.motion(0.0, stop_x=0.5)
    vpk = math.sqrt(2 * 0.5 * 0.5 * 0.8 / 1.3)
    assert float(np.max(m2.v_at(np.linspace(0, 5, 5001)))) == pytest.approx(vpk, abs=1e-3)
    assert m2.x_final == pytest.approx(0.5)
    # brake_x
    m3 = p.motion(0.0, brake_x=3.0)
    assert m3.x_final == pytest.approx(3.4)
    # stop_x behind the start: no motion
    assert p.motion(1.0, stop_x=0.5).x_at(10.0) == pytest.approx(1.0)


def test_first_time_gap_le_segments():
    m = Motion1D([Segment(0.0, float("inf"), 0.0, 1.0, 0.0)])
    assert m.first_time_gap_le(3.0, 0.5, 2.0) == pytest.approx(2.0)
    assert m.first_time_gap_le(3.0, 1.0, 2.0) is None
    assert m.first_time_gap_le(1.0, 1.0, 2.0) == 0.0
    # braking robot that catches up only briefly (decelerating segment)
    p = LongitudinalProfile(1.0, 10.0, 0.5)
    m = p.motion(0.0, stop_x=4.0)
    t = m.first_time_gap_le(2.0, 0.2, 0.0)
    assert t is not None
    assert float(m.x_at(t)) == pytest.approx(2.0 + 0.2 * t, abs=1e-9)


# --------------------------------------------------------------------------- pass plan

def test_pass_plan_geometry(cfg):
    plan = PassPlan.from_config(cfg, "R")
    off = cfg.get_path("robot.offset")
    v = cfg.get_path("robot.v_robot")
    assert plan.shift_length == pytest.approx(v * cfg.get_path("robot.shift_duration"))
    assert plan.lane_y == pytest.approx(-off)
    assert plan.ref_y(1.0) == 0.0 and plan.phase(1.0) == "approach"
    plan.begin_shift(1.0)
    assert plan.phase(1.0 + plan.shift_length / 2) == "shift"
    assert plan.ref_y(1.0 + plan.shift_length / 2) == pytest.approx(-off / 2)
    assert plan.ref_y(plan.x_shift_end) == pytest.approx(-off)
    assert plan.phase(plan.x_shift_end + 0.1) == "hold"
    plan.begin_return(4.0)
    assert plan.phase(4.1) == "return"
    assert plan.ref_y(4.0) == pytest.approx(-off)
    assert plan.ref_y(plan.x_return_end) == pytest.approx(0.0, abs=1e-12)
    assert plan.phase(plan.x_return_end + 0.01) == "done"
    xs = np.linspace(0, 8, 801)
    y, dy = plan.ref(xs)
    assert np.all(np.abs(np.diff(y)) < 0.02)               # continuous
    assert plan.ref_yaw(1.0 + plan.shift_length / 2) < 0     # heading towards -y
    d = plan.describe()
    assert d["side"] == "R" and d["x_shift_start"] == 1.0 and d["x_return_start"] == 4.0


def test_pass_plan_mirror_and_repeatable(cfg):
    a = PassPlan.from_config(cfg, "R")
    b = PassPlan.from_config(cfg, "R")
    for p in (a, b):
        p.begin_shift(2.0)
        p.begin_return(4.5)
    mirror = a.copy_mirrored()
    xs = np.linspace(-2, 7, 500)
    assert np.array_equal(a.ref_y(xs), b.ref_y(xs))
    assert np.allclose(mirror.ref_y(xs), -a.ref_y(xs))
    # geometry does not depend on where the shift starts (translation invariance)
    c = PassPlan.from_config(cfg, "R")
    c.begin_shift(3.0)
    d = PassPlan.from_config(cfg, "R")
    d.begin_shift(2.0)
    assert np.allclose(c.ref_y(xs + 1.0), d.ref_y(xs))


def test_pass_plan_early_return_is_continuous(cfg):
    plan = PassPlan.from_config(cfg, "L")
    plan.begin_shift(0.0)
    x_ret = plan.shift_length * 0.5
    plan.begin_return(x_ret)
    assert plan.ref_y(x_ret) == pytest.approx(plan.offset / 2)
    assert plan.ref_y(x_ret + plan.return_length) == pytest.approx(0.0, abs=1e-12)
    with pytest.raises(RuntimeError):
        plan.begin_shift(1.0)


def test_brake_start_x(cfg):
    plan = PassPlan.from_config(cfg, "R")
    assert plan.brake_start_x(0.8, 0.8) == pytest.approx(cfg.get_path("robot.stop_x") - 0.4)
