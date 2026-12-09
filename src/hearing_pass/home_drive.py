"""Drive back to a saved home pose (operator test: "reset" between walks).

Works in the raw odometry frame (``/odom``): the home pose is the odometry pose saved when the
operator pressed "set home"; between walks the robot has driven forward, so it normally reverses
straight back. ``home_drive_cmd`` is one control step (pure, testable):

1. far from home (> ``pos_tol``): drive towards the home point, in REVERSE when it is behind
   the robot (the usual case), forward otherwise; turn on the spot first when the heading error
   to the path is larger than ``turn_first``;
2. at the home point: turn on the spot to the home heading;
3. done when both are within tolerance.
"""

import math


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class HomeDriveParams(object):
    def __init__(self, v_max=0.25, w_max=0.5, k_v=0.6, k_w=1.5, pos_tol=0.04,
                 yaw_tol=math.radians(1.5), turn_first=math.radians(25.0), slow_dist=0.5):
        self.v_max = float(v_max)
        self.w_max = float(w_max)
        self.k_v = float(k_v)
        self.k_w = float(k_w)
        self.pos_tol = float(pos_tol)
        self.yaw_tol = float(yaw_tol)
        self.turn_first = float(turn_first)
        self.slow_dist = float(slow_dist)


def home_drive_cmd(pose, home, p=None, phase="drive"):
    """One step towards ``home`` from ``pose`` (both (x, y, yaw), odometry frame).

    Returns ``(v, w, phase, info)``; ``phase`` is "drive", "align" or "done" (sticky: once at
    the home point it does not go back to "drive" unless more than 3 * pos_tol away)."""
    p = p or HomeDriveParams()
    x, y, yaw = pose
    hx, hy, hyaw = home
    dx, dy = hx - x, hy - y
    dist = math.hypot(dx, dy)
    info = {"dist": dist, "yaw_err": wrap(hyaw - yaw)}
    if phase == "drive" and dist <= p.pos_tol:
        phase = "align"
    if phase in ("align", "done") and dist > 3.0 * p.pos_tol:
        phase = "drive"
    if phase == "drive":
        bearing = math.atan2(dy, dx)
        err_fwd = wrap(bearing - yaw)
        reverse = abs(err_fwd) > math.pi / 2.0
        err = wrap(err_fwd - math.pi) if reverse else err_fwd
        w = max(-p.w_max, min(p.w_max, p.k_w * err))
        if abs(err) > p.turn_first:
            return 0.0, w, phase, info
        v = min(p.v_max, p.k_v * dist, p.v_max * max(0.3, min(1.0, dist / p.slow_dist)))
        v *= max(0.0, math.cos(err))
        return (-v if reverse else v), w, phase, info
    e = info["yaw_err"]
    if abs(e) <= p.yaw_tol:
        return 0.0, 0.0, "done", info
    w = max(-p.w_max, min(p.w_max, p.k_w * e))
    if abs(w) < 0.12:
        w = math.copysign(0.12, w)          # overcome drive deadband for the last degrees
    return 0.0, w, "align", info
