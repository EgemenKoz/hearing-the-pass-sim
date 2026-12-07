"""Footprint geometry in the corridor frame (docs/INTERFACES.md section 1).

Robot = rectangle ``robot.length x robot.width`` centred on the robot pose (any yaw).
Person = circle of ``person.radius``. Edge-to-edge distance = distance between those shapes,
0 when they touch or overlap.

All distance functions accept floats or numpy arrays (broadcast); floats in -> float out.
"""
from __future__ import annotations

import math

import numpy as np

from .config import get


def _out(v):
    a = np.asarray(v)
    return float(a) if a.ndim == 0 else a


def to_local(px, py, rx, ry, ryaw):
    """Point(s) (px, py) in the frame of a body at (rx, ry, ryaw): returns (forward, left)."""
    dx = np.asarray(px, dtype=float) - rx
    dy = np.asarray(py, dtype=float) - ry
    c, s = np.cos(ryaw), np.sin(ryaw)
    return c * dx + s * dy, -s * dx + c * dy


def rect_point_distance_local(lx, ly, half_l, half_w):
    """Distance from local point(s) to an axis-aligned rectangle [-half_l, half_l] x
    [-half_w, half_w] (0 inside)."""
    ex = np.maximum(np.abs(lx) - half_l, 0.0)
    ey = np.maximum(np.abs(ly) - half_w, 0.0)
    return np.hypot(ex, ey)


def rect_circle_distance(rx, ry, ryaw, length, width, cx, cy, r):
    """Exact edge-to-edge distance between a rectangle (centre rx, ry, heading ryaw,
    ``length`` along the heading, ``width`` across) and a circle (cx, cy, radius r).
    0 when touching or overlapping."""
    lx, ly = to_local(cx, cy, rx, ry, ryaw)
    d = rect_point_distance_local(lx, ly, length / 2.0, width / 2.0) - r
    return _out(np.maximum(d, 0.0))


def rect_corners(rx, ry, ryaw, length, width):
    """4 corners (front-left, front-right, rear-right, rear-left) as an array of shape
    (..., 4, 2) for array inputs, (4, 2) for scalars."""
    rx = np.asarray(rx, dtype=float)
    ry = np.asarray(ry, dtype=float)
    yaw = np.asarray(ryaw, dtype=float)
    hl, hw = length / 2.0, width / 2.0
    local = np.array([[hl, hw], [hl, -hw], [-hl, -hw], [-hl, hw]])
    c, s = np.cos(yaw)[..., None], np.sin(yaw)[..., None]
    xs = rx[..., None] + c * local[:, 0] - s * local[:, 1]
    ys = ry[..., None] + s * local[:, 0] + c * local[:, 1]
    return np.stack([xs, ys], axis=-1)


def rect_wall_clearance(rx, ry, ryaw, length, width, corridor_width):
    """Smallest gap between the rectangle and either corridor wall (y = +-corridor_width/2).
    Negative when the rectangle crosses a wall."""
    corners = rect_corners(rx, ry, ryaw, length, width)
    ys = corners[..., 1]
    half = corridor_width / 2.0
    return _out(np.minimum(half - ys.max(axis=-1), ys.min(axis=-1) + half))


def circle_wall_clearance(cy, r, corridor_width):
    """Smallest gap between a circle at lateral position cy and either wall."""
    cy = np.asarray(cy, dtype=float)
    return _out(corridor_width / 2.0 - np.abs(cy) - r)


def _pose3(robot_pose):
    p = list(robot_pose)
    if len(p) < 3:
        raise ValueError("robot_pose must be (x, y, yaw[, ...])")
    return float(p[0]), float(p[1]), float(p[2])


def zone_distance(rx, ry, ryaw, length, width, front, side, rear, cx, cy, r):
    """Edge-to-edge distance between a circle (cx, cy, r) and the protected zone of a robot
    rectangle (centre rx, ry, heading ryaw): the footprint grown by ``front`` ahead, ``rear``
    behind and ``side`` on each side, in the robot frame. 0 = inside (touching counts).
    Accepts floats or numpy arrays (broadcast); used by ``protected_zone_distance`` and by the
    kinematic model (one definition of the zone)."""
    lx, ly = to_local(cx, cy, rx, ry, ryaw)
    front, side, rear = float(front), float(side), float(rear)
    # zone in local coordinates: x in [-L/2 - rear, L/2 + front], y in [-W/2 - side, W/2 + side]
    cx_zone = (front - rear) / 2.0
    half_l = length / 2.0 + (front + rear) / 2.0
    half_w = width / 2.0 + side
    d = rect_point_distance_local(lx - cx_zone, ly, half_l, half_w) - r
    return _out(np.maximum(d, 0.0))


def zone_part(lx, ly, length, width, r):
    """Part of the protected zone for a person centre at local (lx, ly) that is inside the
    zone: ``"body"`` (circle touches the footprint), ``"front"``, ``"rear"`` or ``"side"``."""
    if float(rect_point_distance_local(lx, ly, length / 2.0, width / 2.0)) - r <= 0.0:
        return "body"
    if lx > length / 2.0:
        return "front"
    if lx < -length / 2.0:
        return "rear"
    return "side"


def safety_zone(cfg):
    """(front, side, rear) of the protected zone from ``safety.*`` in the config."""
    return (float(get(cfg, "safety.front")), float(get(cfg, "safety.side")),
            float(get(cfg, "safety.rear")))


def protected_zone_distance(robot_pose, person_xy, cfg, person_radius=None):
    """Edge-to-edge distance between the person circle and the protected zone (robot footprint
    grown by ``safety.front`` ahead, ``safety.rear`` behind, ``safety.side`` on each side, in the
    robot frame). 0 = inside the zone. Returns (distance, local_x, local_y) of the person centre."""
    x, y, yaw = _pose3(robot_pose)
    L, W = float(get(cfg, "robot.length")), float(get(cfg, "robot.width"))
    front, side, rear = safety_zone(cfg)
    r = float(get(cfg, "person.radius")) if person_radius is None else float(person_radius)
    lx, ly = to_local(person_xy[0], person_xy[1], x, y, yaw)
    d = float(zone_distance(x, y, yaw, L, W, front, side, rear, person_xy[0], person_xy[1], r))
    return d, float(lx), float(ly)


def in_protected_zone(robot_pose, person_xy, cfg, person_radius=None):
    """Is the person (circle of ``person.radius``) inside the protected zone around the robot?

    ``robot_pose`` = (x, y, yaw[, v]) in the corridor frame, ``person_xy`` = (x, y) person centre.
    Returns ``(inside, reason)``; reason is ``""`` when outside, otherwise the part of the zone:
    ``"body"`` (touches the robot footprint itself), ``"front"``, ``"rear"`` or ``"side"``.
    """
    d, lx, ly = protected_zone_distance(robot_pose, person_xy, cfg, person_radius)
    if d > 0.0:
        return False, ""
    L, W = float(get(cfg, "robot.length")), float(get(cfg, "robot.width"))
    r = float(get(cfg, "person.radius")) if person_radius is None else float(person_radius)
    return True, zone_part(lx, ly, L, W, r)


def corridor_clearances(cfg, person_y=0.0, offset=None):
    """Lateral clearances with the robot in its pass lane (y = +-offset, yaw 0) beside a person
    standing at ``person_y``.

    Returns a dict (metres; negative = overlap):

    - ``robot_wall``: robot outer side to the near wall (same for both sides)
    - ``robot_person_R`` / ``robot_person_L``: edge-to-edge robot-person gap when the robot passes
      on the person's right (lane y = -offset) / left (lane y = +offset)
    - ``robot_person``: the smaller of the two
    - ``person_wall_left`` / ``person_wall_right``: person edge to the +y / -y wall
    - ``side_zone_margin_R`` / ``_L``: robot-person gap minus ``safety.side``
      (< 0: a person at ``person_y`` would trigger the side protected zone)
    - ``person_shift_needed_R`` / ``_L``: how far the person must move away from the robot so
      that the side zone is clear (0 if already clear)
    """
    W = float(get(cfg, "corridor.width"))
    rw = float(get(cfg, "robot.width"))
    off = abs(float(get(cfg, "robot.offset") if offset is None else offset))
    r = float(get(cfg, "person.radius"))
    side_zone = float(get(cfg, "safety.side"))
    py = float(person_y)
    out = {
        "corridor_width": W,
        "offset": off,
        "person_y": py,
        "robot_wall": W / 2.0 - off - rw / 2.0,
        "person_wall_left": W / 2.0 - py - r,
        "person_wall_right": W / 2.0 + py - r,
    }
    for side, sign in (("R", -1.0), ("L", 1.0)):
        gap = abs(sign * off - py) - rw / 2.0 - r
        out["robot_person_" + side] = gap
        out["side_zone_margin_" + side] = gap - side_zone
        out["person_shift_needed_" + side] = max(0.0, side_zone - gap)
    out["robot_person"] = min(out["robot_person_R"], out["robot_person_L"])
    return out


def heading_from_slope(dy_dx):
    """Yaw of a path y(x) with slope dy/dx (the robot drives in +x)."""
    if np.ndim(dy_dx) == 0:
        return math.atan(float(dy_dx))
    return np.arctan(np.asarray(dy_dx, dtype=float))
