"""Tests of hearing_pass.geometry."""
import math

import numpy as np
import pytest

from hearing_pass.config import apply_overrides
from hearing_pass.geometry import (circle_wall_clearance, corridor_clearances, in_protected_zone,
                                   protected_zone_distance, rect_circle_distance, rect_corners,
                                   rect_wall_clearance, safety_zone, zone_distance)

L, W = 0.70, 0.45


def _brute(rx, ry, yaw, length, width, cx, cy, r, n=400):
    """Sample the rectangle boundary and take the min distance to the circle centre."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for u in np.linspace(-0.5, 0.5, n):
        for lx, ly in ((u * length, width / 2), (u * length, -width / 2),
                       (length / 2, u * width), (-length / 2, u * width)):
            pts.append((rx + c * lx - s * ly, ry + s * lx + c * ly))
    pts = np.array(pts)
    lx = c * (cx - rx) + s * (cy - ry)
    ly = -s * (cx - rx) + c * (cy - ry)
    if abs(lx) <= length / 2 and abs(ly) <= width / 2:
        return 0.0
    return max(np.min(np.hypot(pts[:, 0] - cx, pts[:, 1] - cy)) - r, 0.0)


def test_axis_aligned_cases():
    # beside the robot: lateral gap = 1.0 - 0.225 - 0.25
    assert rect_circle_distance(0, 0, 0, L, W, 0.0, 1.0, 0.25) == pytest.approx(0.525)
    # ahead: 2.0 - 0.35 - 0.25
    assert rect_circle_distance(0, 0, 0, L, W, 2.0, 0.0, 0.25) == pytest.approx(1.4)
    # diagonal from the corner (0.35, 0.225)
    d = rect_circle_distance(0, 0, 0, L, W, 1.35, 1.225, 0.1)
    assert d == pytest.approx(math.sqrt(2) - 0.1)
    # overlap -> 0, centre inside -> 0
    assert rect_circle_distance(0, 0, 0, L, W, 0.5, 0.0, 0.2) == 0.0
    assert rect_circle_distance(0, 0, 0, L, W, 0.0, 0.0, 0.2) == 0.0


def test_rotated_matches_brute_force():
    rng = np.random.RandomState(1)
    for _ in range(60):
        rx, ry, yaw = rng.uniform(-2, 2), rng.uniform(-1, 1), rng.uniform(-math.pi, math.pi)
        cx, cy, r = rng.uniform(-3, 3), rng.uniform(-2, 2), rng.uniform(0.05, 0.4)
        exact = rect_circle_distance(rx, ry, yaw, L, W, cx, cy, r)
        assert exact == pytest.approx(_brute(rx, ry, yaw, L, W, cx, cy, r), abs=2e-3)


def test_yaw_90_swaps_axes():
    # rotated 90 deg: the 0.70 m side now runs along y
    assert rect_circle_distance(0, 0, math.pi / 2, L, W, 0.0, 1.0, 0.25) == pytest.approx(0.4)
    assert rect_circle_distance(0, 0, math.pi / 2, L, W, 1.0, 0.0, 0.25) == pytest.approx(0.525)


def test_vectorised():
    xs = np.array([2.0, 0.0, 0.0])
    ys = np.array([0.0, 1.0, 0.0])
    d = rect_circle_distance(0.0, 0.0, 0.0, L, W, xs, ys, 0.25)
    assert isinstance(d, np.ndarray)
    assert d == pytest.approx([1.4, 0.525, 0.0])
    assert isinstance(rect_circle_distance(0, 0, 0, L, W, 2.0, 0.0, 0.25), float)


def test_corners_and_wall_clearance():
    c = rect_corners(1.0, 0.5, 0.0, L, W)
    assert c.shape == (4, 2)
    assert c[:, 1].max() == pytest.approx(0.725)
    # robot at y = -0.5 in a 1.75 m corridor: wall gap 0.875 - 0.5 - 0.225 = 0.15
    assert rect_wall_clearance(0, -0.5, 0.0, L, W, 1.75) == pytest.approx(0.15)
    # a heading swings the corners outwards
    assert rect_wall_clearance(0, -0.5, 0.2, L, W, 1.75) < 0.15
    assert circle_wall_clearance(0.3, 0.275, 1.75) == pytest.approx(0.3)


def _zone_cfg(cfg, **safety):
    ov = {"robot.length": L, "robot.width": W, "person.radius": 0.25,
          "safety.front": 0.8, "safety.side": 0.10, "safety.rear": 0.0}
    ov.update({"safety." + k: v for k, v in safety.items()})
    return apply_overrides(cfg, ov)


def test_protected_zone_front_side_rear(cfg):
    c = _zone_cfg(cfg)
    pose = (0.0, 0.0, 0.0)
    # front edge at 0.35, zone to 1.15; person radius 0.25 -> inside while centre < 1.40
    assert in_protected_zone(pose, (1.39, 0.0), c) == (True, "front")
    assert in_protected_zone(pose, (1.41, 0.0), c) == (False, "")
    # side: robot side at 0.225, zone to 0.325, + radius -> limit 0.575
    assert in_protected_zone(pose, (0.0, 0.57), c) == (True, "side")
    assert in_protected_zone(pose, (0.0, -0.58), c) == (False, "")
    # rear zone 0 -> only touching the body counts behind
    assert in_protected_zone(pose, (-0.59, 0.0), c)[0] is True
    assert in_protected_zone(pose, (-0.59, 0.0), c)[1] == "body"
    assert in_protected_zone(pose, (-0.61, 0.0), c) == (False, "")
    c2 = _zone_cfg(cfg, rear=0.3)
    assert in_protected_zone(pose, (-0.85, 0.0), c2) == (True, "rear")


def test_protected_zone_robot_frame(cfg):
    c = _zone_cfg(cfg)
    # robot facing +y: a person at +y 1.3 is in front
    assert in_protected_zone((0.0, 0.0, math.pi / 2), (0.0, 1.3), c) == (True, "front")
    assert in_protected_zone((0.0, 0.0, math.pi / 2), (1.3, 0.0), c) == (False, "")
    # translation
    assert in_protected_zone((5.0, -0.5, 0.0, 0.8), (6.3, -0.5), c) == (True, "front")
    d, lx, ly = protected_zone_distance((5.0, -0.5, 0.0), (8.0, -0.5), c)
    assert d == pytest.approx(3.0 - 1.15 - 0.25) and lx == pytest.approx(3.0)


def test_zone_distance_arrays_match_scalar(cfg):
    """The vectorised zone (used by the kinematic model) equals in_protected_zone (controller)."""
    c = _zone_cfg(cfg, rear=0.2)
    rng = np.random.RandomState(3)
    n = 400
    rx, ry = rng.uniform(-1, 1, n), rng.uniform(-0.5, 0.5, n)
    yaw = rng.uniform(-math.pi, math.pi, n)
    px, py = rng.uniform(-2.5, 2.5, n), rng.uniform(-1.5, 1.5, n)
    front, side, rear = safety_zone(c)
    d = zone_distance(rx, ry, yaw, L, W, front, side, rear, px, py, 0.25)
    assert d.shape == (n,)
    for i in range(n):
        ds, _, _ = protected_zone_distance((rx[i], ry[i], yaw[i]), (px[i], py[i]), c)
        assert d[i] == pytest.approx(ds, abs=1e-12)
        assert in_protected_zone((rx[i], ry[i], yaw[i]), (px[i], py[i]), c)[0] == (d[i] <= 0.0)
    assert isinstance(zone_distance(0.0, 0.0, 0.0, L, W, 0.8, 0.1, 0.0, 1.0, 0.0, 0.25), float)


def test_centred_person_in_narrow_corridor_needs_to_move(cfg):
    """Team setup: 1.75 m corridor, robot 0.45 wide at offset 0.50, person r 0.275."""
    c = apply_overrides(cfg, {"corridor.width": 1.75, "robot.width": 0.45, "robot.offset": 0.50,
                              "person.radius": 0.275, "safety.side": 0.10})
    cl = corridor_clearances(c, person_y=0.0)
    assert cl["robot_wall"] == pytest.approx(0.15)
    assert cl["robot_person_R"] == pytest.approx(0.0)
    assert cl["robot_person_L"] == pytest.approx(0.0)
    assert cl["person_shift_needed_R"] == pytest.approx(0.10)
    assert cl["person_wall_left"] == pytest.approx(0.6)
    # person moved 0.2 m to the left (+y): the right-side pass is clear, left is not
    cl = corridor_clearances(c, person_y=0.2)
    assert cl["robot_person_R"] == pytest.approx(0.2)
    assert cl["side_zone_margin_R"] == pytest.approx(0.1)
    assert cl["robot_person_L"] == pytest.approx(-0.2)
    assert cl["robot_person"] == pytest.approx(-0.2)
    assert cl["person_shift_needed_R"] == 0.0


def test_corridor_clearances_protocol_numbers(cfg):
    """Protocol section 3: 2.7 m corridor, robot 0.47 wide at 0.95, person r 0.25 -> ~0.47 / ~0.17."""
    c = apply_overrides(cfg, {"corridor.width": 2.7, "robot.width": 0.47, "robot.offset": 0.95,
                              "person.radius": 0.25})
    cl = corridor_clearances(c)
    assert cl["robot_person"] == pytest.approx(0.465)
    assert cl["robot_wall"] == pytest.approx(0.165)
