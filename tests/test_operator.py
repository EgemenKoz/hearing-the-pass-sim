"""Operator test console pieces: home drive (reset to the start pose) and side at trigger."""
import math

import pytest

from hearing_pass.home_drive import HomeDriveParams, home_drive_cmd

import test_trial_logic as ttl
from hearing_pass.trial_logic import PassStateMachine, PersonEstimate


def _drive(pose, home, lag_steps=0, t_max=120.0, dt=0.05):
    p = HomeDriveParams()
    x, y, yaw = pose
    phase, t, hist = "drive", 0.0, [(0.0, 0.0)] * (lag_steps + 1)
    vmax = 0.0
    while t < t_max:
        v, w, phase, _ = home_drive_cmd((x, y, yaw), home, p, phase)
        if phase == "done":
            return (x, y, yaw), t, vmax
        hist.append((v, w))
        v, w = hist.pop(0)
        vmax = max(vmax, abs(v))
        yaw += w * dt
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        t += dt
    raise AssertionError("not home after %.0f s: %r" % (t_max, (x, y, yaw)))


@pytest.mark.parametrize("start", [(9.0, 0.35, 0.15), (8.0, -0.4, -0.2), (5.0, 0.0, 0.0),
                                   (1.0, 0.3, 3.0), (-0.5, 0.1, 0.0)])
@pytest.mark.parametrize("lag", [0, 6])
def test_home_drive_reaches_home(start, lag):
    home = (0.0, 0.0, 0.0)
    (x, y, yaw), t, vmax = _drive(start, home, lag_steps=lag)
    yaw = (yaw + math.pi) % (2 * math.pi) - math.pi
    assert math.hypot(x, y) < 0.13 and abs(yaw) < math.radians(3.0), (x, y, yaw)
    assert vmax <= HomeDriveParams().v_max + 1e-9


def test_home_drive_reverses_when_home_is_behind():
    v, w, phase, _ = home_drive_cmd((5.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert v < 0.0 and phase == "drive"
    v, w, phase, _ = home_drive_cmd((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert v == 0.0 and w == 0.0 and phase == "done"


@pytest.mark.parametrize("side", ["L", "R"])
def test_side_chosen_at_the_trigger(cfg, side):
    sm = PassStateMachine(cfg)
    req = ttl.request(side="L")
    sm.start(0.0, req, ttl.entry_for("I_L"))
    sm.manual = True
    sm.require_person = False
    sm.step(0.05, (-2.0, 0.0, 0.0), 0.0, None)
    sm.manual_trigger(0.06)                                     # robot start
    sm.step(0.10, (-1.9, 0.0, 0.0), 0.3, None)
    assert sm.state == "APPROACH"
    assert sm.set_side(0.11, side)
    ev = sm.manual_trigger(0.11)
    assert any(e["event"] == "trigger" for e in ev)
    assert sm.side == side and sm.plan.side == side
    assert not sm.set_side(0.2, "R" if side == "L" else "L")    # too late after the trigger
