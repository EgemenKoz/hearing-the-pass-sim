"""Motion profiles of the pre-defined pass path (used by the controller, the kinematic model and
the feasibility sweep).

- ``min_jerk(t, T)``: minimum-jerk 0 -> 1 position and its time derivative.
- ``lateral_ref(s, v, shift_duration, offset, side)``: lateral reference as a function of the
  distance ``s`` travelled along x since the shift started. The shift length is
  ``v * shift_duration`` with ``v`` the nominal cruise speed, so the path GEOMETRY is identical in
  every trial (independent of the speed actually reached) and mirrored for L / R.
- ``LongitudinalProfile``: acceleration-limited speed profile with braking helpers, a per-step
  speed command for the controller, and a closed-form ``motion()`` (piecewise constant
  acceleration) for the kinematic model.
- ``PassPlan``: the x-y path of one trial: approach on y = 0, minimum-jerk shift to the side lane
  y = side_sign * offset, hold, minimum-jerk return to y = 0, stop before ``stop_x``. The x where
  the shift / return start is set at run time (``begin_shift`` at the shift_start event,
  ``begin_return`` at pass_complete); everything else is fixed.

Floats in -> floats out; numpy arrays are accepted where noted.
"""
from __future__ import annotations

import math
from collections import namedtuple

import numpy as np

from . import conventions as conv
from .config import get

INF = float("inf")


def _out(v):
    a = np.asarray(v)
    return float(a) if a.ndim == 0 else a


# --------------------------------------------------------------------------- minimum jerk

def min_jerk(t, T):
    """Minimum-jerk transition from 0 to 1 over duration ``T``.

    Returns ``(pos, vel)`` with ``pos = 10 u^3 - 15 u^4 + 6 u^5`` (u = t / T clipped to [0, 1])
    and ``vel = d pos / d t``. Works for any monotone parameter (time or distance) and for arrays.
    """
    if T <= 0:
        raise ValueError("min_jerk duration must be > 0")
    u = np.clip(np.asarray(t, dtype=float) / T, 0.0, 1.0)
    pos = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
    vel = 30.0 * u * u * (1.0 - u) * (1.0 - u) / T
    return _out(pos), _out(vel)


def min_jerk_peak_rate(T):
    """Largest d pos / d t of ``min_jerk`` (at u = 0.5): 1.875 / T."""
    return 1.875 / T


def lateral_ref(s_since_shift, v, shift_duration, offset, side):
    """Lateral reference during the shift, as a function of the distance travelled along x
    since the shift started.

    Returns ``(y, dy_ds)``: ``y = side_sign(side) * |offset| * min_jerk(s / (v * shift_duration))``.
    ``s < 0`` -> 0, ``s >= v * shift_duration`` -> the full lane offset.
    """
    length = float(v) * float(shift_duration)
    if length <= 0:
        raise ValueError("shift length v * shift_duration must be > 0")
    lane = conv.lane_y(side, offset)
    pos, dpos = min_jerk(s_since_shift, length)
    return _out(lane * np.asarray(pos)), _out(lane * np.asarray(dpos))


# --------------------------------------------------------------------------- longitudinal

Segment = namedtuple("Segment", "t0 t1 x0 v0 a")
Segment.__doc__ = "Constant-acceleration piece: x(t) = x0 + v0 (t - t0) + a (t - t0)^2 / 2 on [t0, t1]."


class Motion1D(object):
    """Piecewise constant-acceleration motion along x (the last segment ends at t = inf)."""

    def __init__(self, segments):
        if not segments:
            raise ValueError("Motion1D needs at least one segment")
        self.segments = list(segments)

    def _seg_index(self, t):
        t = np.asarray(t, dtype=float)
        starts = np.array([s.t0 for s in self.segments])
        idx = np.searchsorted(starts, t, side="right") - 1
        return np.clip(idx, 0, len(self.segments) - 1)

    def x_at(self, t):
        t = np.asarray(t, dtype=float)
        idx = self._seg_index(t)
        t0 = np.array([s.t0 for s in self.segments])[idx]
        x0 = np.array([s.x0 for s in self.segments])[idx]
        v0 = np.array([s.v0 for s in self.segments])[idx]
        a = np.array([s.a for s in self.segments])[idx]
        tau = np.maximum(t - t0, 0.0)
        return _out(x0 + v0 * tau + 0.5 * a * tau * tau)

    def v_at(self, t):
        t = np.asarray(t, dtype=float)
        idx = self._seg_index(t)
        t0 = np.array([s.t0 for s in self.segments])[idx]
        v0 = np.array([s.v0 for s in self.segments])[idx]
        a = np.array([s.a for s in self.segments])[idx]
        return _out(np.maximum(v0 + a * np.maximum(t - t0, 0.0), 0.0))

    @property
    def t_stop(self):
        """Time the motion comes to rest for good (None if it never does)."""
        last = self.segments[-1]
        if last.v0 == 0.0 and last.a == 0.0:
            return last.t0
        return None

    @property
    def x_final(self):
        last = self.segments[-1]
        return last.x0 if (last.v0 == 0.0 and last.a == 0.0) else None

    def first_time_gap_le(self, person_x0, v_h, gap):
        """First t >= 0 at which ``person_x0 + v_h t - x(t) <= gap`` (None if never)."""
        for s in self.segments:
            p0 = person_x0 + v_h * s.t0
            c = p0 - s.x0 - gap            # gap excess at segment start
            if c <= 0.0:
                return s.t0
            b = v_h - s.v0                 # d(tau) = c + b tau - a tau^2 / 2
            span = s.t1 - s.t0
            cands = []
            if abs(s.a) < 1e-15:
                if b < 0.0:
                    cands.append(-c / b)
            else:
                disc = b * b + 2.0 * s.a * c
                if disc >= 0.0:
                    sq = math.sqrt(disc)
                    cands.extend([(b + sq) / s.a, (b - sq) / s.a])
            cands = [tau for tau in cands if 0.0 <= tau <= span]
            if cands:
                return s.t0 + min(cands)
        return None

    def time_at_x(self, x):
        """First t at which x(t) >= x (None if never reached)."""
        for s in self.segments:
            if s.x0 >= x:
                return s.t0
            dx = x - s.x0
            span = s.t1 - s.t0
            if abs(s.a) < 1e-15:
                if s.v0 > 0.0:
                    tau = dx / s.v0
                    if tau <= span:
                        return s.t0 + tau
                continue
            disc = s.v0 * s.v0 + 2.0 * s.a * dx
            if disc < 0.0:
                continue
            # smallest non-negative root of x0 + v0 tau + a tau^2 / 2 = x (for a > 0 and a < 0)
            tau = (-s.v0 + math.sqrt(disc)) / s.a
            if 0.0 <= tau <= span:
                return s.t0 + tau
        return None


class LongitudinalProfile(object):
    """Acceleration-limited speed profile along x.

    ``v_cruise`` (m/s), ``acc`` (m/s^2, speeding up), ``dec`` (m/s^2, normal braking),
    ``dec_emergency`` (m/s^2, SAFETY_STOP / ABORT; default = ``dec``).
    """

    def __init__(self, v_cruise, acc, dec, dec_emergency=None):
        self.v_cruise = float(v_cruise)
        self.acc = float(acc)
        self.dec = float(dec)
        self.dec_emergency = float(dec if dec_emergency is None else dec_emergency)
        if self.v_cruise < 0 or self.acc <= 0 or self.dec <= 0 or self.dec_emergency <= 0:
            raise ValueError("LongitudinalProfile needs v_cruise >= 0 and acc, dec > 0")

    @classmethod
    def from_config(cls, cfg, v_cruise=None):
        v = get(cfg, "robot.v_robot") if v_cruise is None else v_cruise
        return cls(v, get(cfg, "robot.acc_v"), get(cfg, "robot.dec_v"),
                   get(cfg, "robot.dec_emergency"))

    # helpers ---------------------------------------------------------------
    @property
    def time_to_cruise(self):
        return self.v_cruise / self.acc

    @property
    def distance_to_cruise(self):
        return self.v_cruise ** 2 / (2.0 * self.acc)

    def braking_distance(self, v=None, dec=None):
        """Distance to stop from speed ``v`` (default cruise) at ``dec`` (default normal)."""
        v = self.v_cruise if v is None else max(float(v), 0.0)
        d = self.dec if dec is None else float(dec)
        return v * v / (2.0 * d)

    def braking_time(self, v=None, dec=None):
        v = self.v_cruise if v is None else max(float(v), 0.0)
        return v / (self.dec if dec is None else float(dec))

    def stop_speed_limit(self, dist_remaining, dec=None):
        """Largest speed from which the robot still stops within ``dist_remaining``."""
        d = self.dec if dec is None else float(dec)
        return math.sqrt(2.0 * d * max(float(dist_remaining), 0.0))

    # controller ------------------------------------------------------------
    def step(self, v_now, v_target, dt, dec=None):
        """Move ``v_now`` towards ``v_target`` by at most ``acc * dt`` up / ``dec * dt`` down."""
        d = self.dec if dec is None else float(dec)
        v_now, v_target = float(v_now), float(v_target)
        if v_target > v_now:
            return min(v_target, v_now + self.acc * dt)
        return max(v_target, v_now - d * dt)

    def command(self, v_now, dt, x_now=None, stop_x=None, v_target=None, dec=None):
        """Speed command for one control step: rate-limited (``acc`` / ``dec``) towards
        ``v_target`` (default cruise) and never above ``stop_speed_limit(stop_x - x_now)``. The
        stop cap overrides the ``dec`` rate limit, so the robot centre stops at ``stop_x``
        (discrete-time overshoot <= 2 * dec * dt^2, i.e. ~4 mm at 20 Hz)."""
        target = self.v_cruise if v_target is None else float(v_target)
        v = self.step(v_now, target, dt, dec)
        if stop_x is not None and x_now is not None:
            v = min(v, self.stop_speed_limit(float(stop_x) - float(x_now), dec))
        return max(v, 0.0)

    # closed-form motion (kinematic model) -----------------------------------
    def brake_start_for_stop(self, x0, stop_x):
        """x at which braking must begin (starting from rest at ``x0``) to stop at ``stop_x``."""
        D = float(stop_x) - float(x0)
        if D <= 0:
            return float(x0)
        if self.distance_to_cruise + self.braking_distance() <= D:
            return float(stop_x) - self.braking_distance()
        return float(x0) + D * self.dec / (self.acc + self.dec)   # triangular profile

    def motion(self, x0=0.0, t0=0.0, stop_x=None, brake_x=None):
        """Motion from rest at (t0, x0): accelerate to cruise, cruise, brake at ``dec``.

        Braking starts at ``brake_x`` and / or early enough to stop at ``stop_x`` (whichever comes
        first); without either the robot cruises forever. Returns a ``Motion1D``.
        """
        x0, t0 = float(x0), float(t0)
        xb = INF
        if stop_x is not None:
            xb = min(xb, self.brake_start_for_stop(x0, stop_x))
        if brake_x is not None:
            xb = min(xb, max(float(brake_x), x0))
        segs = []
        if xb <= x0 or self.v_cruise == 0.0:
            return Motion1D([Segment(t0, INF, x0, 0.0, 0.0)])
        x_acc_end = x0 + self.distance_to_cruise
        if xb <= x_acc_end:
            vb = math.sqrt(2.0 * self.acc * (xb - x0))
            ta = vb / self.acc
            segs.append(Segment(t0, t0 + ta, x0, 0.0, self.acc))
            t = t0 + ta
        else:
            ta = self.time_to_cruise
            segs.append(Segment(t0, t0 + ta, x0, 0.0, self.acc))
            vb = self.v_cruise
            if xb == INF:
                segs.append(Segment(t0 + ta, INF, x_acc_end, vb, 0.0))
                return Motion1D(segs)
            tc = (xb - x_acc_end) / vb
            segs.append(Segment(t0 + ta, t0 + ta + tc, x_acc_end, vb, 0.0))
            t = t0 + ta + tc
        tb = vb / self.dec
        segs.append(Segment(t, t + tb, xb, vb, -self.dec))
        segs.append(Segment(t + tb, INF, xb + vb * vb / (2.0 * self.dec), 0.0, 0.0))
        return Motion1D(segs)


# --------------------------------------------------------------------------- pass plan

class PassPlan(object):
    """Pre-defined x-y path of one trial, identical in every trial and mirrored for L / R.

    Geometry (corridor frame, path parametrised by x):

    1. approach on y = ``start_y`` (0) from ``start_x``;
    2. shift: minimum-jerk from y = 0 to ``lane_y = side_sign * offset`` over
       ``shift_length = v_ref * shift_duration`` metres of x, starting at ``x_shift_start``
       (set at run time by ``begin_shift``);
    3. hold y = lane_y until ``begin_return`` (pass complete);
    4. return: minimum-jerk back to y = 0 over ``return_length = v_ref * return_duration``;
    5. the robot centre is at rest at or before ``stop_x``.
    """

    PHASES = ("approach", "shift", "hold", "return", "done")

    def __init__(self, side, offset, shift_length, return_length, start_x=0.0, start_y=0.0,
                 stop_x=None, v_ref=None):
        self.side = conv.check_side(side)
        self.offset = abs(float(offset))
        self.lane_y = conv.lane_y(self.side, self.offset)
        self.shift_length = float(shift_length)
        self.return_length = float(return_length)
        if self.shift_length <= 0 or self.return_length <= 0:
            raise ValueError("shift and return lengths must be > 0")
        self.start_x = float(start_x)
        self.start_y = float(start_y)
        self.stop_x = None if stop_x is None else float(stop_x)
        self.v_ref = None if v_ref is None else float(v_ref)
        self.x_shift_start = None
        self.x_return_start = None
        self._y_return_from = None

    @classmethod
    def from_config(cls, cfg, side, v_ref=None):
        """Plan from ``config/experiment.yaml``; ``v_ref`` (default ``robot.v_robot``) converts the
        shift / return durations into path lengths."""
        v = float(get(cfg, "robot.v_robot") if v_ref is None else v_ref)
        offset = get(cfg, "robot.offset")
        if str(side).upper() == "R" and get(cfg, "robot.offset_right", None) is not None:
            offset = get(cfg, "robot.offset_right")      # wider pass on the window side
        return cls(side, offset,
                   v * float(get(cfg, "robot.shift_duration")),
                   v * float(get(cfg, "robot.return_duration")),
                   start_x=get(cfg, "robot.start_x"), start_y=get(cfg, "robot.start_y"),
                   stop_x=get(cfg, "robot.stop_x"), v_ref=v)

    def copy_mirrored(self):
        """Same plan (and run-time anchors) for the other side."""
        other = PassPlan("L" if self.side == "R" else "R", self.offset, self.shift_length,
                         self.return_length, self.start_x, self.start_y, self.stop_x, self.v_ref)
        if self.x_shift_start is not None:
            other.begin_shift(self.x_shift_start)
        if self.x_return_start is not None:
            other.begin_return(self.x_return_start)
        return other

    # run-time anchors ---------------------------------------------------------
    def begin_shift(self, x):
        if self.x_return_start is not None:
            raise RuntimeError("begin_shift after begin_return")
        self.x_shift_start = float(x)

    def begin_return(self, x):
        x = float(x)
        if self.x_shift_start is not None and x < self.x_shift_start:
            x = self.x_shift_start
        self._y_return_from = float(self._shift_ref(x)[0])
        self.x_return_start = x

    @property
    def x_shift_end(self):
        return None if self.x_shift_start is None else self.x_shift_start + self.shift_length

    @property
    def x_return_end(self):
        return None if self.x_return_start is None else self.x_return_start + self.return_length

    # reference ------------------------------------------------------------
    def _shift_ref(self, x):
        x = np.asarray(x, dtype=float)
        if self.x_shift_start is None:
            return np.zeros_like(x), np.zeros_like(x)
        pos, dpos = min_jerk(x - self.x_shift_start, self.shift_length)
        return self.lane_y * np.asarray(pos), self.lane_y * np.asarray(dpos)

    def ref(self, x):
        """``(y, dy_dx)`` of the reference path at x (floats or arrays)."""
        x = np.asarray(x, dtype=float)
        y, dy = self._shift_ref(x)
        y = y + self.start_y
        if self.x_return_start is not None:
            pos, dpos = min_jerk(x - self.x_return_start, self.return_length)
            yr = self.start_y + self._y_return_from * (1.0 - np.asarray(pos))
            dyr = -self._y_return_from * np.asarray(dpos)
            after = x >= self.x_return_start
            y = np.where(after, yr, y)
            dy = np.where(after, dyr, dy)
        return _out(y), _out(dy)

    def ref_y(self, x):
        return self.ref(x)[0]

    def ref_yaw(self, x):
        """Path heading (rad) at x: atan(dy/dx)."""
        dy = self.ref(x)[1]
        return _out(np.arctan(np.asarray(dy)))

    def phase(self, x):
        x = float(x)
        if self.x_return_start is not None and x >= self.x_return_start:
            return "return" if x < self.x_return_end else "done"
        if self.x_shift_start is None or x < self.x_shift_start:
            return "approach"
        return "shift" if x < self.x_shift_end else "hold"

    def brake_start_x(self, v, dec):
        """x at which braking from speed ``v`` at ``dec`` must begin to stop at ``stop_x``."""
        if self.stop_x is None:
            return None
        return self.stop_x - max(float(v), 0.0) ** 2 / (2.0 * float(dec))

    def describe(self):
        """Plain dict for logging (trial_start params)."""
        return {"side": self.side, "offset": self.offset, "lane_y": self.lane_y,
                "shift_length": self.shift_length, "return_length": self.return_length,
                "start_x": self.start_x, "start_y": self.start_y, "stop_x": self.stop_x,
                "v_ref": self.v_ref, "x_shift_start": self.x_shift_start,
                "x_return_start": self.x_return_start}
