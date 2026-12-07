"""Per-trial behavioural measures of Hearing the Pass (T7), ROS-free, numpy only.

All positions are in the corridor frame (docs/INTERFACES.md section 1): x along the walking
direction, +y = participant's LEFT. Side ``R`` = robot passes on the participant's right
(robot lane y = -offset), ``L`` = left (lane y = +offset).

Measures (definitions from docs/IMPLEMENTATION_TASKS.md T7):

    B1  b1(track, t0, side, window)            y(t0 + w) - y(t0), signed: + = away from robot
    B2  b2(track, t0, t_end, side, threshold)  first lateral movement >= threshold; wrong side
                                               = towards the robot's pass side
    B3  b3(track, t_from, t_to, side, offset, lane_half_width)
                                               entry into the robot's lane |y - lane_y| < half
    B4  b4(robot_t, rx, ry, ryaw, track, length, width, radius)
                                               min edge-to-edge distance rectangle vs circle
    B5  b5(track, t0, window, baseline, stop_speed, stop_min_duration)
                                               largest speed drop (%) vs baseline; stop flag
    B6  b6(track, t0, t_end, threshold)        reaction time: first time |dy/dt| >= threshold

    catch: section_speed, catch_sd_profile, catch_dy (measurement-noise baseline)
    stats: bootstrap_mean_ci, bootstrap_diff_ci (seeded, percentile intervals)

A person track is a ``Track(t, x, y)`` (seconds, metres). Values between samples are linearly
interpolated, but never across a gap longer than ``max_gap`` seconds (-> NaN). Speeds are
central differences over ``speed_window`` seconds evaluated on a regular grid of ``GRID_DT``.

Each measure returns a dict; a value that cannot be computed is NaN with a non-empty
``reason`` (e.g. ``tracking_gap``). "No movement" is a valid result, not missing data: B2 then
reports direction ``none`` and B6 a NaN reaction time with reason ``no_crossing``.

Python 3.8 / numpy 1.17 compatible.
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")
if os.path.isdir(_SRC) and os.path.abspath(_SRC) not in [os.path.abspath(p) for p in sys.path]:
    sys.path.insert(0, os.path.abspath(_SRC))

from hearing_pass.conventions import away_sign, b1_value, check_side, lane_y  # noqa: E402
from hearing_pass.geometry import rect_circle_distance  # noqa: E402

NAN = float("nan")
GRID_DT = 0.01          # internal evaluation grid (s); a numerical resolution, not a parameter
_EPS = 1e-9

# Defaults of the analysis options that are not in config/experiment.yaml (CLI can change them).
DEFAULT_MAX_GAP_S = 0.3        # longest gap between track samples that is interpolated (s)
DEFAULT_SPEED_WINDOW_S = 0.2   # central-difference window for speeds (s)


def _isnan(v) -> bool:
    try:
        return v is None or math.isnan(float(v))
    except (TypeError, ValueError):
        return True


# --------------------------------------------------------------------------- tracks

class Track(object):
    """Time-sorted person track with unique, finite samples."""

    def __init__(self, t, x, y, source: str = ""):
        t = np.asarray(t, dtype=float).ravel()
        x = np.asarray(x, dtype=float).ravel()
        y = np.asarray(y, dtype=float).ravel()
        if not (len(t) == len(x) == len(y)):
            raise ValueError("t, x, y must have the same length")
        ok = np.isfinite(t) & np.isfinite(x) & np.isfinite(y)
        t, x, y = t[ok], x[ok], y[ok]
        order = np.argsort(t, kind="mergesort")
        t, x, y = t[order], x[order], y[order]
        if len(t) > 1:
            keep = np.concatenate(([True], np.diff(t) > _EPS))
            t, x, y = t[keep], x[keep], y[keep]
        self.t, self.x, self.y = t, x, y
        self.source = source

    def __len__(self):
        return len(self.t)

    def window(self, t_from=None, t_to=None) -> "Track":
        m = np.ones(len(self.t), dtype=bool)
        if t_from is not None:
            m &= self.t >= t_from - _EPS
        if t_to is not None:
            m &= self.t <= t_to + _EPS
        return Track(self.t[m], self.x[m], self.y[m], self.source)

    def x_at(self, tq, max_gap=DEFAULT_MAX_GAP_S):
        return interp_gapped(self.t, self.x, tq, max_gap)

    def y_at(self, tq, max_gap=DEFAULT_MAX_GAP_S):
        return interp_gapped(self.t, self.y, tq, max_gap)

    def largest_gap(self, t_from, t_to) -> float:
        """Longest stretch of [t_from, t_to] without a sample (edges included)."""
        return largest_gap(self.t, t_from, t_to)


def interp_gapped(t, v, tq, max_gap=DEFAULT_MAX_GAP_S):
    """Linear interpolation of samples (t, v) at ``tq`` (scalar or array). NaN outside the
    sampled range and inside gaps longer than ``max_gap``. Scalar in -> float out."""
    t = np.asarray(t, dtype=float)
    v = np.asarray(v, dtype=float)
    scalar = np.ndim(tq) == 0
    q = np.atleast_1d(np.asarray(tq, dtype=float))
    out = np.full(q.shape, np.nan)
    n = len(t)
    if n == 0:
        return float(out[0]) if scalar else out
    if n == 1:
        hit = np.abs(q - t[0]) <= _EPS
        out[hit] = v[0]
        return float(out[0]) if scalar else out
    fin = np.isfinite(q)
    qq = np.where(fin, q, t[0])
    i = np.clip(np.searchsorted(t, qq, side="left"), 1, n - 1)
    ta, tb = t[i - 1], t[i]
    w = (qq - ta) / (tb - ta)
    val = v[i - 1] + w * (v[i] - v[i - 1])
    inside = fin & (qq >= t[0] - _EPS) & (qq <= t[-1] + _EPS)
    exact = (np.abs(qq - ta) <= _EPS) | (np.abs(qq - tb) <= _EPS)
    ok = inside & (((tb - ta) <= max_gap + _EPS) | exact)
    out[ok] = val[ok]
    return float(out[0]) if scalar else out


def largest_gap(t, t_from, t_to) -> float:
    """Longest time in [t_from, t_to] not covered by a sample (inf when no samples)."""
    t = np.asarray(t, dtype=float)
    if t_to < t_from:
        return 0.0
    inside = t[(t >= t_from) & (t <= t_to)]
    if len(inside) == 0:
        return float("inf")
    pts = np.concatenate(([t_from], inside, [t_to]))
    return float(np.max(np.diff(pts)))


def time_grid(t_from, t_to, dt=GRID_DT):
    """Regular grid from t_from to t_to (both included)."""
    if _isnan(t_from) or _isnan(t_to) or t_to < t_from:
        return np.zeros(0)
    n = int(math.floor((t_to - t_from) / dt + 1e-6)) + 1
    g = t_from + dt * np.arange(n)
    if g[-1] < t_to - 1e-6:
        g = np.concatenate((g, [t_to]))
    return g


def derivative(t, v, tq, window=DEFAULT_SPEED_WINDOW_S, max_gap=DEFAULT_MAX_GAP_S):
    """Central difference (v(tq + w/2) - v(tq - w/2)) / w of the interpolated samples."""
    h = window / 2.0
    tq = np.asarray(tq, dtype=float)
    return (interp_gapped(t, v, tq + h, max_gap) - interp_gapped(t, v, tq - h, max_gap)) / window


def lateral_speed(track: Track, tq, window=DEFAULT_SPEED_WINDOW_S, max_gap=DEFAULT_MAX_GAP_S):
    """Signed lateral speed dy/dt (m/s)."""
    return derivative(track.t, track.y, tq, window, max_gap)


def planar_speed(track: Track, tq, window=DEFAULT_SPEED_WINDOW_S, max_gap=DEFAULT_MAX_GAP_S):
    """Walking speed |(dx/dt, dy/dt)| (m/s)."""
    vx = derivative(track.t, track.x, tq, window, max_gap)
    vy = derivative(track.t, track.y, tq, window, max_gap)
    return np.hypot(vx, vy)


def first_at_least(tg, f, level):
    """First time the series ``f`` on grid ``tg`` reaches ``level`` (linear interpolation).

    Returns ``(t, status, k)``: status ``ok``; ``at_start`` (already >= level at tg[0]);
    ``none`` (never, no missing values); ``gap`` (a NaN occurs before the first hit, or no hit
    and some NaN). ``k`` = index of the first sample >= level (None if no hit)."""
    tg = np.asarray(tg, dtype=float)
    f = np.asarray(f, dtype=float)
    if len(tg) == 0:
        return NAN, "gap", None
    valid = np.isfinite(f)
    hit = valid & (f >= level)
    if not hit.any():
        return NAN, ("gap" if (~valid).any() else "none"), None
    k = int(np.argmax(hit))
    if (~valid[:k + 1]).any():
        return NAN, "gap", None
    if k == 0:
        return float(tg[0]), "at_start", 0
    f0, f1 = f[k - 1], f[k]
    tc = tg[k - 1] + (level - f0) / (f1 - f0) * (tg[k] - tg[k - 1]) if f1 != f0 else tg[k]
    return float(tc), "ok", k


def crossing_time(t, v, level, t_from=None, max_gap=DEFAULT_MAX_GAP_S, downward=False):
    """First time at/after ``t_from`` that the sampled series ``v`` reaches ``level`` from
    below (``downward=True``: from above), interpolated between samples. NaN if it never
    does, if it already is past ``level`` at the first usable sample, or if the bracketing
    samples are more than ``max_gap`` apart."""
    t = np.asarray(t, dtype=float)
    v = np.asarray(v, dtype=float)
    ok = np.isfinite(t) & np.isfinite(v)
    if t_from is not None:
        ok &= t >= t_from - _EPS
    t, v = t[ok], v[ok]
    if len(t) < 2:
        return NAN
    s = -1.0 if downward else 1.0
    f = s * v
    lev = s * level
    hit = f >= lev
    if not hit.any():
        return NAN
    k = int(np.argmax(hit))
    if k == 0:
        if abs(f[0] - lev) <= 1e-12:
            return float(t[0])
        return NAN
    if t[k] - t[k - 1] > max_gap + _EPS:
        return NAN
    f0, f1 = f[k - 1], f[k]
    return float(t[k - 1] + (lev - f0) / (f1 - f0) * (t[k] - t[k - 1]))


# --------------------------------------------------------------------------- B1 - B6

def b1(track: Track, t0, side, window, max_gap=DEFAULT_MAX_GAP_S) -> dict:
    """B1 = -side_sign * (y(t0 + window) - y(t0)); positive = away from the robot."""
    side = check_side(side)
    if _isnan(t0):
        return {"value": NAN, "y_t0": NAN, "y_tw": NAN, "reason": "no_t0"}
    y0 = track.y_at(t0, max_gap)
    yw = track.y_at(t0 + window, max_gap)
    if _isnan(y0) or _isnan(yw):
        return {"value": NAN, "y_t0": y0, "y_tw": yw, "reason": "tracking_gap"}
    return {"value": b1_value(side, y0, yw), "y_t0": y0, "y_tw": yw, "reason": ""}


def b2(track: Track, t0, t_end, side, threshold, max_gap=DEFAULT_MAX_GAP_S,
       dt=GRID_DT) -> dict:
    """First lateral movement of at least ``threshold`` (m) relative to y(t0), searched in
    [t0, t_end]. ``direction`` = ``away`` / ``toward`` (the robot's pass side) / ``none``;
    ``wrong_side`` = moved towards the robot first. ``t_rel`` = crossing time - t0."""
    side = check_side(side)
    res = {"direction": "", "sign": NAN, "t_rel": NAN, "wrong_side": None, "reason": ""}
    if _isnan(t0):
        res["reason"] = "no_t0"
        return res
    y0 = track.y_at(t0, max_gap)
    tg = time_grid(t0, t_end, dt)
    if _isnan(y0) or len(tg) == 0:
        res["reason"] = "tracking_gap" if _isnan(y0) else "empty_window"
        return res
    dy = track.y_at(tg, max_gap) - y0
    tc, status, k = first_at_least(tg, np.abs(dy), threshold)
    if status == "gap":
        res["reason"] = "tracking_gap"
        return res
    if status == "none":
        res.update(direction="none", sign=0, wrong_side=False)
        return res
    sgn = 1 if dy[k] > 0 else -1
    direction = "away" if sgn == away_sign(side) else "toward"
    res.update(direction=direction, sign=sgn, t_rel=tc - t0, wrong_side=(direction == "toward"))
    return res


def b3(track: Track, t_from, t_to, side, offset, lane_half_width,
       max_gap=DEFAULT_MAX_GAP_S, dt=GRID_DT) -> dict:
    """Entry of the person centre into the robot's planned lane |y - lane_y| < half width in
    [t_from, t_to]. ``t_entry`` is absolute time; ``min_lane_dist`` = min |y - lane_y|."""
    lane = lane_y(check_side(side), offset)
    res = {"entered": None, "t_entry": NAN, "min_lane_dist": NAN, "lane_y": lane, "reason": ""}
    tg = time_grid(t_from, t_to, dt)
    if len(tg) == 0:
        res["reason"] = "empty_window"
        return res
    d = np.abs(track.y_at(tg, max_gap) - lane)
    valid = np.isfinite(d)
    if not valid.any():
        res["reason"] = "tracking_gap"
        return res
    res["min_lane_dist"] = float(np.min(d[valid]))
    inside = valid & (d < lane_half_width)
    if inside.any():
        k = int(np.argmax(inside))
        res.update(entered=True, t_entry=float(tg[k]))
    elif (~valid).any():
        res["reason"] = "tracking_gap"
    else:
        res["entered"] = False
    return res


def b4(robot_t, rx, ry, ryaw, track: Track, length, width, radius,
       max_gap=DEFAULT_MAX_GAP_S, t_from=None, t_to=None, dt=GRID_DT) -> dict:
    """Minimum edge-to-edge distance robot rectangle (length x width, centred on the pose)
    vs person circle (radius) inside [t_from, t_to], evaluated at the robot log times and on a
    ``dt`` grid between them (``dt=None``: log times only). ``coverage`` = fraction of those
    times with a person position."""
    rt = np.asarray(robot_t, dtype=float)
    rx = np.asarray(rx, dtype=float)
    ry = np.asarray(ry, dtype=float)
    ryaw = np.asarray(ryaw, dtype=float)
    m = np.isfinite(rt) & np.isfinite(rx) & np.isfinite(ry) & np.isfinite(ryaw)
    if t_from is not None and not _isnan(t_from):
        m &= rt >= t_from - _EPS
    if t_to is not None and not _isnan(t_to):
        m &= rt <= t_to + _EPS
    res = {"min_edge": NAN, "t_min": NAN, "coverage": 0.0, "reason": ""}
    if not m.any():
        res["reason"] = "no_robot_samples"
        return res
    rt, rx, ry, ryaw = rt[m], rx[m], ry[m], ryaw[m]
    order = np.argsort(rt, kind="mergesort")
    rt, rx, ry, ryaw = rt[order], rx[order], ry[order], np.unwrap(ryaw[order])
    if len(rt) >= 2 and dt:
        # refine between robot log samples (pose linearly interpolated, never across a gap)
        g = time_grid(rt[0], rt[-1], dt)
        g = np.unique(np.concatenate((g, rt)))
        rx, ry, ryaw = (interp_gapped(rt, v, g, max_gap) for v in (rx, ry, ryaw))
        rt = g
        fin = np.isfinite(rx) & np.isfinite(ry) & np.isfinite(ryaw)
        rt, rx, ry, ryaw = rt[fin], rx[fin], ry[fin], ryaw[fin]
    px = track.x_at(rt, max_gap)
    py = track.y_at(rt, max_gap)
    ok = np.isfinite(px) & np.isfinite(py)
    res["coverage"] = float(np.mean(ok))
    if not ok.any():
        res["reason"] = "tracking_gap"
        return res
    d = np.asarray(rect_circle_distance(rx[ok], ry[ok], ryaw[ok], float(length), float(width),
                                        px[ok], py[ok], float(radius)), dtype=float)
    k = int(np.argmin(d))
    res.update(min_edge=float(d[k]), t_min=float(rt[ok][k]))
    return res


def b5(track: Track, t0, window, baseline, stop_speed, stop_min_duration,
       speed_window=DEFAULT_SPEED_WINDOW_S, max_gap=DEFAULT_MAX_GAP_S, dt=GRID_DT) -> dict:
    """Largest speed drop (%) relative to ``baseline`` (m/s) in [t0, t0 + window]:
    max over the window of 100 * (baseline - v) / baseline (negative = never slower than the
    baseline). ``stop`` = speed < stop_speed for >= stop_min_duration inside the window."""
    res = {"drop_pct": NAN, "min_speed": NAN, "t_rel_min": NAN, "stop": None,
           "longest_slow_s": NAN, "reason": ""}
    if _isnan(t0):
        res["reason"] = "no_t0"
        return res
    if _isnan(baseline) or baseline <= 0:
        res["reason"] = "no_baseline"
        return res
    tg = time_grid(t0, t0 + window, dt)
    v = planar_speed(track, tg, speed_window, max_gap)
    if len(tg) == 0 or (~np.isfinite(v)).any():
        res["reason"] = "tracking_gap"
        return res
    k = int(np.argmin(v))
    res["min_speed"] = float(v[k])
    res["t_rel_min"] = float(tg[k] - t0)
    res["drop_pct"] = float(100.0 * (baseline - v[k]) / baseline)
    longest = _longest_run(tg, v < stop_speed)
    res["longest_slow_s"] = longest
    res["stop"] = bool(longest >= stop_min_duration - 1e-6)
    return res


def _longest_run(tg, mask) -> float:
    """Longest duration (tg[j] - tg[i]) of consecutive True values (0 if none)."""
    best = 0.0
    start = None
    for i, m in enumerate(mask):
        if m and start is None:
            start = i
        if start is not None and (not m or i == len(mask) - 1):
            end = i if m else i - 1
            best = max(best, float(tg[end] - tg[start]))
            start = None
    return best


def b6(track: Track, t0, t_end, threshold, speed_window=DEFAULT_SPEED_WINDOW_S,
       max_gap=DEFAULT_MAX_GAP_S, dt=GRID_DT) -> dict:
    """Reaction time: first time in [t0, t_end] at which |dy/dt| >= threshold, minus t0.
    Already moving at t0 -> rt 0 and ``moving_at_t0`` True."""
    res = {"rt": NAN, "moving_at_t0": None, "sign": NAN, "reason": ""}
    if _isnan(t0):
        res["reason"] = "no_t0"
        return res
    tg = time_grid(t0, t_end, dt)
    if len(tg) == 0:
        res["reason"] = "empty_window"
        return res
    vy = lateral_speed(track, tg, speed_window, max_gap)
    tc, status, k = first_at_least(tg, np.abs(vy), threshold)
    if status == "gap":
        res["reason"] = "tracking_gap"
    elif status == "none":
        res.update(reason="no_crossing", moving_at_t0=False)
    else:
        res.update(rt=tc - t0, moving_at_t0=(status == "at_start"),
                   sign=1 if vy[k] > 0 else -1)
    return res


# --------------------------------------------------------------------------- speeds, catch

def section_speed(track: Track, x0, x1, max_gap=DEFAULT_MAX_GAP_S) -> float:
    """Mean walking speed between the first crossings of x0 and x1 (> x0): (x1-x0)/(t1-t0)."""
    ta = crossing_time(track.t, track.x, x0, max_gap=max_gap)
    if _isnan(ta):
        return NAN
    tb = crossing_time(track.t, track.x, x1, t_from=ta, max_gap=max_gap)
    if _isnan(tb) or tb <= ta:
        return NAN
    return float((x1 - x0) / (tb - ta))


def mean_speed_between(track: Track, ta, tb, max_gap=DEFAULT_MAX_GAP_S) -> float:
    """Along-corridor speed (x(tb) - x(ta)) / (tb - ta)."""
    if _isnan(ta) or _isnan(tb) or tb <= ta:
        return NAN
    xa, xb = track.x_at(ta, max_gap), track.x_at(tb, max_gap)
    if _isnan(xa) or _isnan(xb):
        return NAN
    return float((xb - xa) / (tb - ta))


def y_at_x(track: Track, xq, max_gap=DEFAULT_MAX_GAP_S) -> float:
    """Lateral position when the person first reaches along-corridor position xq."""
    tc = crossing_time(track.t, track.x, xq, max_gap=max_gap)
    return NAN if _isnan(tc) else track.y_at(tc, max_gap)


def catch_sd_profile(tracks, x_grid, max_gap=DEFAULT_MAX_GAP_S):
    """Across-trial SD (ddof 1) of y at matched along-corridor positions ``x_grid``.
    Returns (sd array per x (NaN where < 2 trials), mean of the finite SDs, n trials used)."""
    x_grid = np.asarray(x_grid, dtype=float)
    if not tracks:
        return np.full(len(x_grid), np.nan), NAN, 0
    ys = np.array([[y_at_x(tr, xq, max_gap) for xq in x_grid] for tr in tracks], dtype=float)
    sd = np.full(len(x_grid), np.nan)
    for j in range(len(x_grid)):
        col = ys[:, j][np.isfinite(ys[:, j])]
        if len(col) >= 2:
            sd[j] = float(np.std(col, ddof=1))
    fin = np.isfinite(sd)
    n_used = int(np.sum(np.isfinite(ys).any(axis=1)))
    return sd, (float(np.mean(sd[fin])) if fin.any() else NAN), n_used


def catch_dy(track: Track, x_match, window, max_gap=DEFAULT_MAX_GAP_S) -> dict:
    """Pseudo-B1 of a catch trial (unsigned): y(t_m + window) - y(t_m), t_m = time the person
    reaches ``x_match`` (the along-corridor position where t0 falls in robot trials)."""
    if _isnan(x_match):
        return {"dy": NAN, "t_match": NAN, "reason": "no_x_match"}
    tm = crossing_time(track.t, track.x, x_match, max_gap=max_gap)
    if _isnan(tm):
        return {"dy": NAN, "t_match": NAN, "reason": "x_not_reached"}
    y0, yw = track.y_at(tm, max_gap), track.y_at(tm + window, max_gap)
    if _isnan(y0) or _isnan(yw):
        return {"dy": NAN, "t_match": tm, "reason": "tracking_gap"}
    return {"dy": float(yw - y0), "t_match": tm, "reason": ""}


# --------------------------------------------------------------------------- trigger timing

def trigger_timing(t_trigger, series_t, gap_series, trigger_gap, t_from=None,
                   max_gap=DEFAULT_MAX_GAP_S) -> dict:
    """Trigger error from a gap time series (gap = person_x - robot_x, centre to centre):
    ``time_err`` = t_trigger - (first time gap <= trigger_gap after t_from);
    ``gap_err`` = gap(t_trigger) - trigger_gap."""
    res = {"time_err": NAN, "gap_err": NAN, "t_target": NAN}
    if _isnan(t_trigger):
        return res
    t = np.asarray(series_t, dtype=float)
    g = np.asarray(gap_series, dtype=float)
    ok = np.isfinite(t) & np.isfinite(g)
    t, g = t[ok], g[ok]
    if len(t) < 2:
        return res
    order = np.argsort(t, kind="mergesort")
    t, g = t[order], g[order]
    tt = crossing_time(t, g, trigger_gap, t_from=t_from, max_gap=max_gap, downward=True)
    res["t_target"] = tt
    if not _isnan(tt):
        res["time_err"] = float(t_trigger - tt)
    gv = interp_gapped(t, g, t_trigger, max_gap)
    if not _isnan(gv):
        res["gap_err"] = float(gv - trigger_gap)
    return res


# --------------------------------------------------------------------------- statistics

def bootstrap_mean_ci(values, n_boot=5000, ci=0.95, seed=0):
    """Mean and percentile bootstrap CI of the finite ``values``.
    Returns (mean, lo, hi, n); lo/hi are NaN when n < 2."""
    v = np.asarray([x for x in values if not _isnan(x)], dtype=float)
    n = len(v)
    if n == 0:
        return NAN, NAN, NAN, 0
    m = float(np.mean(v))
    if n < 2:
        return m, NAN, NAN, n
    rs = np.random.RandomState(int(seed))
    idx = rs.randint(0, n, size=(int(n_boot), n))
    means = v[idx].mean(axis=1)
    a = (1.0 - ci) / 2.0
    lo, hi = np.percentile(means, [100 * a, 100 * (1 - a)])
    return m, float(lo), float(hi), n


def bootstrap_diff_ci(a, b, n_boot=5000, ci=0.95, seed=0):
    """mean(a) - mean(b) with a CI from resampling a and b independently.
    Returns (diff, lo, hi, n_a, n_b)."""
    va = np.asarray([x for x in a if not _isnan(x)], dtype=float)
    vb = np.asarray([x for x in b if not _isnan(x)], dtype=float)
    if len(va) == 0 or len(vb) == 0:
        return NAN, NAN, NAN, len(va), len(vb)
    d = float(np.mean(va) - np.mean(vb))
    if len(va) < 2 or len(vb) < 2:
        return d, NAN, NAN, len(va), len(vb)
    rs = np.random.RandomState(int(seed))
    ma = va[rs.randint(0, len(va), size=(int(n_boot), len(va)))].mean(axis=1)
    mb = vb[rs.randint(0, len(vb), size=(int(n_boot), len(vb)))].mean(axis=1)
    al = (1.0 - ci) / 2.0
    lo, hi = np.percentile(ma - mb, [100 * al, 100 * (1 - al)])
    return d, float(lo), float(hi), len(va), len(vb)
