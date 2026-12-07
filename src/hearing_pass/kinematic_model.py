"""Pure kinematic simulation of one pass (no ROS). Used by ``scripts/feasibility_sweep.py``,
``scripts/run_session.py --dry-run`` (prediction) and by tests of the controller logic.

Model (docs/IMPLEMENTATION_TASKS.md T1, plus the controller's stopping rules):

- The person walks at constant ``v_h`` along y = ``person_y`` and does not react; optionally
  stops at ``person_end_x`` (as ``person_sim`` does at ``corridor.goal_x``).
- The robot starts at rest at x = ``robot_x0`` (default 0) at t = 0 while the person is ``h0``
  ahead (centre to centre along x), accelerates at ``acc_v`` to ``v_robot``.
- The message is triggered when the along-x gap ``person_x - robot_x`` <= ``trigger_gap``.
  Chime at the trigger, message onset ``chime_to_message_s`` later, t0 = onset + ``word_end_s``,
  message end = onset + ``message_duration_s`` (from the stimulus manifest; default 0 = not given).
  Optional ``max_person_x``: no trigger once the person is past it; the robot brakes at ``dec_v``.
- The lateral shift to the pass lane starts per ``shift_start`` (``trigger`` | ``t0`` |
  ``message_end`` | float s after message onset) or a fixed ``shift_delay_s`` after the trigger,
  and follows ``profiles.PassPlan`` (path parametrised by x; the along-x speed stays ``v_robot``
  during the shift).
- Pass complete when the robot centre is ``ahead_margin`` ahead of the person centre. Then the
  robot returns to y = 0 and brakes at ``dec_v``; with ``stop_x`` it always stops at ``stop_x``
  (centre), and a pass not complete by then is ``incomplete``.
- Optional safety layer (``safety = (front, side, rear)``, ``wall_stop_clearance``): checked at
  every step while the robot moves, with the same protected zone as the controller
  (``geometry.zone_distance`` / ``in_protected_zone``). On the first hit the robot brakes at
  ``dec_emergency`` along its heading and the outcome is ``safety_stop``.

``simulate_from_config`` turns on the person stop at ``corridor.goal_x``, the safety layer from
``safety.*`` / ``robot.dec_emergency`` / ``robot.wall_margin_min``, ``trigger.max_person_x`` and
the controller's shift delay (``trial_logic.shift_delay``), so its outcome matches the pass
controller (``trial_logic.PassStateMachine``) for a non-reacting person (tested in
tests/test_lib_kinematic.py). ``simulate_pass`` with only the explicit T1 parameters is the bare
plan-following model.

Usage::

    from hearing_pass.kinematic_model import simulate_pass, simulate_from_config
    res = simulate_pass(v_h=1.0, v_robot=1.5, acc_v=1.0, trigger_gap=2.0, ahead_margin=1.1,
                        h0=3.0, offset=0.95, shift_duration=1.5, return_duration=1.5, dec_v=0.8,
                        robot_length=0.70, robot_width=0.47, person_radius=0.25,
                        corridor_width=2.7)
    res.summary["t_pass_complete"], res.arrays["edge_dist"]
    res = simulate_from_config(cfg, v_h=0.6, side="L", manifest_entry=entry, stimuli=entries)
    res = simulate_from_config(cfg, safety=False, person_stop=False, max_person_x=None)  # bare

Outcomes (``summary["outcome"]``) use the trial_end names: ``completed``, ``no_trigger`` (the gap
never reaches ``trigger_gap``, e.g. a robot slower than the person, or the person passed
``max_person_x`` first), ``incomplete`` (triggered, but the pass never completes / the robot
reached ``stop_x`` first), ``safety_stop`` (person in the protected zone or robot too close to a
wall while the robot moves).

All numbers are MODEL ESTIMATES (kinematic, non-reacting person), not measurements.
"""
from __future__ import annotations

import math

import numpy as np

from . import conventions as conv
from .config import get
from .geometry import (rect_circle_distance, rect_wall_clearance, safety_zone, to_local,
                       zone_distance, zone_part)
from .profiles import INF, LongitudinalProfile, Motion1D, PassPlan, Segment, _out


class PassResult(object):
    """``summary`` (dict of scalars / None / flags), ``arrays`` (dict of per-step numpy arrays:
    t, robot_x, robot_y, robot_yaw, robot_v, ref_y, person_x, person_y, gap_along, edge_dist,
    wall_clearance), ``plan`` (PassPlan), ``motion`` (profiles.Motion1D)."""

    def __init__(self, summary, arrays, plan, motion):
        self.summary = summary
        self.arrays = arrays
        self.plan = plan
        self.motion = motion

    def __repr__(self):
        return "PassResult(%r)" % ({k: self.summary.get(k) for k in
                                    ("outcome", "t_trigger", "t_pass_complete",
                                     "person_x_pass_complete")},)


def message_times(t_trigger, chime_to_message_s=0.0, word_end_s=0.0, message_duration_s=0.0):
    """Nominal audio timeline after a trigger: dict chime_onset, message_onset, t0, message_end."""
    onset = t_trigger + float(chime_to_message_s)
    return {"chime_onset": t_trigger, "message_onset": onset,
            "t0": onset + float(word_end_s), "message_end": onset + float(message_duration_s)}


def shift_start_time(shift_start, times):
    """Time the lateral shift starts for a ``trigger.shift_start`` option and ``message_times``."""
    if shift_start == "trigger":
        return times["chime_onset"]
    if shift_start == "t0":
        return times["t0"]
    if shift_start == "message_end":
        return times["message_end"]
    if isinstance(shift_start, (int, float)) and not isinstance(shift_start, bool):
        return times["message_onset"] + float(shift_start)
    raise ValueError("shift_start must be one of %s or a number, got %r"
                     % (conv.SHIFT_START_OPTIONS, shift_start))


def _f(v):
    return None if v is None else float(v)


def _first_gap_le(motion, person_x0, v_h, gap, person_stop):
    """First t >= 0 with ``person_x(t) - robot_x(t) <= gap`` for a person who walks at ``v_h``
    from ``person_x0`` and, with ``person_stop = (t_stop, x_stop)``, stands at ``x_stop`` from
    ``t_stop`` on. None if never."""
    t = motion.first_time_gap_le(person_x0, v_h, gap)
    if person_stop is None or (t is not None and t <= person_stop[0]):
        return t
    # no crossing while the person walks: robot x is monotone, so the crossing with the person
    # standing at x_stop lies after t_stop
    t2 = motion.first_time_gap_le(person_stop[1], 0.0, gap)
    return None if t2 is None else max(float(t2), float(person_stop[0]))


def _make_plan(side, offset, v_robot, shift_duration, return_duration, robot_x0, stop_x,
               x_shift, x_comp):
    plan = PassPlan(side, offset, v_robot * float(shift_duration),
                    v_robot * float(return_duration), start_x=robot_x0, start_y=0.0,
                    stop_x=stop_x, v_ref=v_robot)
    if x_shift is not None:
        plan.begin_shift(x_shift)
    if x_comp is not None:
        plan.begin_return(x_comp)
    return plan


def _brake_from(motion, t_b, dec, decel_x=None):
    """``motion`` up to ``t_b``, then constant deceleration to rest. ``dec`` is the speed
    deceleration; ``decel_x`` (default ``dec``) the deceleration along x."""
    x_b = float(motion.x_at(t_b))
    v_b = float(motion.v_at(t_b))
    ax = float(dec if decel_x is None else decel_x)
    segs = [Segment(sg.t0, min(sg.t1, t_b), sg.x0, sg.v0, sg.a)
            for sg in motion.segments if sg.t0 < t_b]
    if not segs:
        segs = [Segment(0.0, t_b, x_b, v_b, 0.0)]
    if v_b > 0.0 and ax > 0.0:
        t_rest = t_b + v_b / ax
        segs.append(Segment(t_b, t_rest, x_b, v_b, -ax))
        segs.append(Segment(t_rest, INF, x_b + v_b * v_b / (2.0 * ax), 0.0, 0.0))
    else:
        segs.append(Segment(t_b, INF, x_b, 0.0, 0.0))
    return Motion1D(segs)


def _time_grid(t_end, dt):
    n = int(np.floor(t_end / dt + 1e-9)) + 1
    t = np.arange(n) * dt
    if t[-1] < t_end - 1e-12:
        t = np.append(t, t_end)
    return t


def simulate_pass(*, v_h, v_robot, acc_v, trigger_gap, ahead_margin, h0, offset,
                  shift_duration, return_duration, dec_v, robot_length, robot_width,
                  person_radius, corridor_width=None, stop_x=None, robot_x0=0.0, person_y=0.0,
                  side="R", shift_start="message_end", chime_to_message_s=0.0, word_end_s=0.0,
                  message_duration_s=0.0, goal_x=None, person_end_x=None, safety=None,
                  dec_emergency=None, wall_stop_clearance=None, max_person_x=None,
                  shift_delay_s=None, dt=0.01, t_max=60.0):
    """Simulate one pass; returns a ``PassResult``. All lengths in metres, times in seconds,
    x in the frame where the robot starts at ``robot_x0`` and the person at ``robot_x0 + h0``.

    Optional parts that make the model behave like the pass controller (``trial_logic``) and the
    simulated person (``person_sim``); all off by default (``simulate_from_config`` turns them on):

    - ``person_end_x``: the person stops at this x (``person_sim`` stops at ``corridor.goal_x``);
      a person already at or past it stands still.
    - ``safety = (front, side, rear)``: protected zone around the robot footprint
      (``geometry.zone_distance``, same zone as ``geometry.in_protected_zone``). Checked at every
      step while the robot moves (as the controller does in APPROACH ... STOP while v > 0). On
      the first hit the robot brakes at ``dec_emergency`` (default ``dec_v``) straight along its
      current heading (w = 0) and the outcome is ``safety_stop``; later trigger / shift /
      completion events do not happen.
    - ``wall_stop_clearance``: same, when the robot-wall clearance drops below this value
      (controller reason ``wall_margin``; needs ``corridor_width``). Checked before the zone,
      as in the controller.
    - ``max_person_x``: no trigger once the person is at or past this x; the robot then brakes
      at ``dec_v`` and the outcome is ``no_trigger`` (controller: ``trigger.max_person_x``,
      default ``corridor.goal_x``; the message is never played after the walk is over).
    - ``shift_delay_s``: the shift starts this long after the trigger, replacing ``shift_start``
      (controller: ``trial_logic.shift_delay``, fixed over the whole stimulus set).

    Summary keys (None when the event never happens): outcome, triggered, completed,
    robot_faster, t_trigger, robot_x_trigger, person_x_trigger, t_message_onset, t_t0,
    t_message_end, t_shift_start, x_shift_start, x_shift_end, t_pass_complete,
    robot_x_pass_complete, person_x_pass_complete, person_walked_pass_complete,
    message_to_pass_s, onset_to_pass_s, t_robot_stop, robot_x_stop, robot_travel,
    required_length (robot rear at start to robot front at stop), required_length_ahead
    (person start to robot front at stop), return_complete, min_edge_dist, t_min_edge_dist,
    min_edge_dist_pass (between shift start and pass complete), min_wall_clearance
    (None without corridor_width), t_person_goal / completed_before_goal (with goal_x),
    person_end_x, t_person_stop (with person_end_x), safety_checked, safety_stop (bool),
    safety_reason (``protected_zone`` | ``wall_margin``), safety_zone_part (``body`` | ``front``
    | ``rear`` | ``side``), t_safety_stop, robot_x_safety_stop, person_x_safety_stop,
    edge_dist_safety_stop, min_zone_dist (smallest person-zone distance while moving, with
    ``safety``), t_end (simulated horizon), flags (list of strings).
    """
    side = conv.check_side(side)
    L, W, r = float(robot_length), float(robot_width), float(person_radius)
    v_h, v_robot = float(v_h), float(v_robot)
    robot_x0 = float(robot_x0)
    person_x0 = robot_x0 + float(h0)
    flags = []
    if safety is not None:
        safety = tuple(float(v) for v in safety)
        if len(safety) != 3:
            raise ValueError("safety must be (front, side, rear), got %r" % (safety,))
    dec_e = float(dec_v if dec_emergency is None else dec_emergency)
    if dec_e <= 0:
        raise ValueError("dec_emergency must be > 0")
    wall_stop = None if (wall_stop_clearance is None or corridor_width is None) \
        else float(wall_stop_clearance)

    # person along x: walks at v_h, optionally stops at person_end_x
    person_stop = None
    if person_end_x is not None:
        x_end = max(float(person_end_x), person_x0)
        if x_end <= person_x0 or v_h <= 0.0:
            person_stop = (0.0, person_x0)
        else:
            person_stop = ((x_end - person_x0) / v_h, x_end)

    def person_x_at(tt):
        tt = np.asarray(tt, dtype=float)
        if person_stop is None:
            return _out(person_x0 + v_h * tt)
        return _out(np.where(tt >= person_stop[0], person_stop[1],
                             person_x0 + v_h * np.minimum(tt, person_stop[0])))

    prof = LongitudinalProfile(v_robot, acc_v, dec_v)
    free = prof.motion(robot_x0, stop_x=stop_x)
    t_trig = _first_gap_le(free, person_x0, v_h, float(trigger_gap), person_stop)
    t_comp = _first_gap_le(free, person_x0, v_h, -float(ahead_margin), person_stop)
    if t_trig is not None and t_comp is not None and t_comp < t_trig:
        t_comp = t_trig  # cannot be complete before the message (only if ahead_margin < -gap)

    # walk over before the trigger (controller: trigger.max_person_x): brake, no message
    t_halt = None
    if max_person_x is not None:
        mpx = float(max_person_x)
        if person_x0 >= mpx:
            t_reach = 0.0
        elif v_h > 0.0 and (person_stop is None or person_stop[1] >= mpx):
            t_reach = (mpx - person_x0) / v_h
        else:
            t_reach = None
        if t_reach is not None and (t_trig is None or t_trig >= t_reach):
            t_halt = t_reach
            t_trig = t_comp = None
            flags.append("halted_person_past_max_person_x")

    times = None
    t_shift = x_shift = None
    if t_trig is not None:
        times = message_times(t_trig, chime_to_message_s, word_end_s, message_duration_s)
        if shift_delay_s is not None:
            t_shift = t_trig + float(shift_delay_s)
        else:
            t_shift = shift_start_time(shift_start, times)
        if t_comp is None or t_shift < t_comp:
            x_shift = float(free.x_at(t_shift))
        else:
            flags.append("completed_before_shift")

    x_comp = None
    motion = free
    if t_halt is not None:
        motion = _brake_from(free, t_halt, float(dec_v))
    plan = _make_plan(side, offset, v_robot, shift_duration, return_duration, robot_x0, stop_x,
                      x_shift, None)
    if t_comp is not None:
        x_comp = float(free.x_at(t_comp))
        plan.begin_return(x_comp)
        if stop_x is None:
            # brake after the return to the centre line (completion time is unaffected)
            motion = prof.motion(robot_x0, brake_x=plan.x_return_end)

    t_stop = motion.t_stop
    if t_stop is not None:
        t_end = t_stop
    elif t_comp is not None:
        t_end = t_comp
    else:
        t_end = float(t_max)
    if t_end > t_max:
        t_end = float(t_max)
        flags.append("t_max_reached")

    def nominal(tt, _motion=motion, _plan=plan):
        """Robot x, along-x speed, y, yaw on the pre-defined path (no safety stop)."""
        x = np.asarray(_motion.x_at(tt), dtype=float)
        v = np.asarray(_motion.v_at(tt), dtype=float)
        y, dy = _plan.ref(x)
        return x, v, np.asarray(y, dtype=float), np.arctan(np.asarray(dy, dtype=float))

    # per-step arrays (nominal path)
    t = _time_grid(t_end, dt)
    rx, rv, ry, yaw = nominal(t)
    px = np.asarray(person_x_at(t), dtype=float)
    py = np.full_like(t, float(person_y))

    # ---------------------------------------------------------------- safety layer
    safety_reason = zone_part_hit = None
    t_s = None
    min_zone = None
    if safety is not None or wall_stop is not None:
        moving = np.ones(t.shape, dtype=bool) if t_stop is None else (t < t_stop - 1e-12)
        hit_zone = np.zeros(t.shape, dtype=bool)
        hit_wall = np.zeros(t.shape, dtype=bool)
        if safety is not None:
            zd = np.asarray(zone_distance(rx, ry, yaw, L, W, safety[0], safety[1], safety[2],
                                          px, py, r), dtype=float)
            hit_zone = moving & (zd <= 0.0)
        if wall_stop is not None:
            wl = np.asarray(rect_wall_clearance(rx, ry, yaw, L, W, float(corridor_width)),
                            dtype=float)
            hit_wall = moving & (wl < wall_stop)
        hits = np.nonzero(hit_zone | hit_wall)[0]
        if hits.size:
            i_s = int(hits[0])
            t_s = float(t[i_s])
            if hit_wall[i_s]:
                safety_reason = "wall_margin"
            else:
                safety_reason = "protected_zone"
                lx, ly = to_local(px[i_s], py[i_s], rx[i_s], ry[i_s], yaw[i_s])
                zone_part_hit = zone_part(float(lx), float(ly), L, W, r)
            flags.append("safety_stop_" + safety_reason)

    if t_s is not None:
        # events after the safety stop do not happen
        if t_trig is not None and t_trig > t_s:
            t_trig, times = None, None
        if t_shift is not None and (t_trig is None or t_shift > t_s):
            t_shift, x_shift = None, None
        if t_comp is not None and t_comp > t_s:
            t_comp, x_comp = None, None
        if times is not None and times["message_end"] > t_s:
            flags.append("audio_stopped_by_safety")
        plan = _make_plan(side, offset, v_robot, shift_duration, return_duration, robot_x0,
                          stop_x, x_shift, x_comp)
        # state at the stop: the path is followed up to t_s, then the robot brakes at dec_e
        # straight along its heading (w = 0) from its speed along that heading
        xs, vs, ys, yaws = (float(np.asarray(v_).reshape(-1)[0]) for v_ in nominal(t_s))
        c, sn = math.cos(yaws), math.sin(yaws)
        v_head = vs / c if c > 1e-9 else vs
        motion = _brake_from(motion, t_s, dec_e, dec_e * c if c > 1e-9 else dec_e)
        t_rest = motion.t_stop
        t_stop = t_rest
        t = _time_grid(t_rest, dt)
        before = t <= t_s
        rx, rv, ry, yaw = nominal(t)               # path up to t_s (overwritten after it)
        tau = np.maximum(t - t_s, 0.0)
        tau = np.minimum(tau, t_rest - t_s)
        s_b = v_head * tau - 0.5 * dec_e * tau * tau        # distance along the heading
        rx = np.where(before, rx, xs + s_b * c)
        ry = np.where(before, ry, ys + s_b * sn)
        yaw = np.where(before, yaw, yaws)
        rv = np.where(before, rv, np.maximum(v_head - dec_e * tau, 0.0) * c)
        px = np.asarray(person_x_at(t), dtype=float)
        py = np.full_like(t, float(person_y))

    edge = np.asarray(rect_circle_distance(rx, ry, yaw, L, W, px, py, r), dtype=float)
    if corridor_width is not None:
        wall = np.asarray(rect_wall_clearance(rx, ry, yaw, L, W, float(corridor_width)),
                          dtype=float)
    else:
        wall = np.full_like(t, np.nan)
    ref_y = np.asarray(plan.ref(rx)[0], dtype=float)
    arrays = {"t": t, "robot_x": rx, "robot_y": ry, "robot_yaw": yaw, "robot_v": rv,
              "ref_y": ref_y, "person_x": px, "person_y": py, "gap_along": px - rx,
              "edge_dist": edge, "wall_clearance": wall}
    if safety is not None:
        moving = np.ones(t.shape, dtype=bool) if t_stop is None else (t < t_stop - 1e-12)
        if moving.any():
            zd = np.asarray(zone_distance(rx, ry, yaw, L, W, safety[0], safety[1], safety[2],
                                          px, py, r), dtype=float)
            min_zone = float(zd[moving].min())

    i_min = int(np.argmin(edge))
    min_edge_pass = None
    if t_shift is not None and t_comp is not None:
        m = (t >= min(t_shift, t_comp)) & (t <= t_comp)
        if m.any():
            min_edge_pass = float(edge[m].min())

    triggered = t_trig is not None
    completed = t_comp is not None
    if t_s is not None:
        outcome = "safety_stop"
    elif not triggered:
        outcome = "no_trigger"
    elif not completed:
        outcome = "incomplete"
    else:
        outcome = "completed"
    if v_robot <= v_h:
        flags.append("robot_not_faster")

    x_stop = motion.x_final
    i_s = None if t_s is None else int(np.argmin(np.abs(t - t_s)))
    summary = {
        "outcome": outcome,
        "triggered": triggered,
        "completed": completed,
        "robot_faster": v_robot > v_h,
        "side": side,
        "v_h": v_h,
        "v_robot": v_robot,
        "h0": float(h0),
        "t_trigger": _f(t_trig),
        "robot_x_trigger": None if t_trig is None else float(free.x_at(t_trig)),
        "person_x_trigger": None if t_trig is None else float(person_x_at(t_trig)),
        "t_message_onset": None if times is None else times["message_onset"],
        "t_t0": None if times is None else times["t0"],
        "t_message_end": None if times is None else times["message_end"],
        "t_shift_start": _f(t_shift) if x_shift is not None else None,
        "x_shift_start": x_shift,
        "x_shift_end": plan.x_shift_end,
        "t_pass_complete": _f(t_comp),
        "robot_x_pass_complete": x_comp,
        "person_x_pass_complete": None if t_comp is None else float(person_x_at(t_comp)),
        "person_walked_pass_complete": (None if t_comp is None
                                        else float(person_x_at(t_comp)) - person_x0),
        "message_to_pass_s": None if (t_comp is None or t_trig is None) else t_comp - t_trig,
        "onset_to_pass_s": (None if (t_comp is None or times is None)
                            else t_comp - times["message_onset"]),
        "t_robot_stop": _f(t_stop),
        "robot_x_stop": _f(x_stop),
        "robot_travel": None if x_stop is None else x_stop - robot_x0,
        "required_length": None if x_stop is None else (x_stop + L / 2.0) - (robot_x0 - L / 2.0),
        "required_length_ahead": None if x_stop is None else (x_stop + L / 2.0) - person_x0,
        "return_complete": (plan.x_return_end is not None and x_stop is not None
                            and x_stop >= plan.x_return_end - 1e-9),
        "min_edge_dist": float(edge[i_min]),
        "t_min_edge_dist": float(t[i_min]),
        "min_edge_dist_pass": min_edge_pass,
        "min_wall_clearance": None if corridor_width is None else float(np.nanmin(wall)),
        "person_end_x": None if person_stop is None else float(person_stop[1]),
        "t_person_stop": None if person_stop is None else float(person_stop[0]),
        "safety_checked": safety is not None or wall_stop is not None,
        "safety_stop": t_s is not None,
        "safety_reason": safety_reason,
        "safety_zone_part": zone_part_hit,
        "t_safety_stop": t_s,
        "robot_x_safety_stop": None if i_s is None else float(rx[i_s]),
        "person_x_safety_stop": None if i_s is None else float(px[i_s]),
        "edge_dist_safety_stop": None if i_s is None else float(edge[i_s]),
        "min_zone_dist": min_zone,
        "t_end": float(t[-1]),
        "flags": flags,
    }
    if goal_x is not None:
        t_goal = (float(goal_x) - person_x0) / v_h if v_h > 0 else None
        summary["t_person_goal"] = t_goal
        summary["completed_before_goal"] = bool(completed and t_goal is not None
                                                and t_comp <= t_goal)
    if completed and not summary["return_complete"]:
        flags.append("return_incomplete_at_stop")
    return PassResult(summary, arrays, plan, motion)


# Default of ``trial_logic.PassStateMachine(wall_stop_fraction=...)``: the controller stops when
# the robot-wall clearance is below this fraction of ``robot.wall_margin_min``. Kept equal to the
# controller default by tests/test_lib_kinematic.py.
WALL_STOP_FRACTION = 0.5


def simulate_from_config(cfg, v_h=None, side="R", manifest_entry=None, person_y=0.0,
                         dt=0.01, t_max=None, safety=True, person_stop=True,
                         wall_stop_fraction=WALL_STOP_FRACTION, stimuli=None, plan_only=False,
                         **overrides):
    """``simulate_pass`` with the values of ``config/experiment.yaml`` in the corridor frame:
    robot at rest at ``robot.start_x``; it starts when the person crosses
    ``trigger.start_trigger_x`` (so h0 = start_trigger_x - robot.start_x); stops at
    ``robot.stop_x``; ``v_h`` defaults to ``person_sim.v_h``. ``manifest_entry`` (a stimuli
    manifest entry) supplies chime_to_message_s / word_end_s / duration_s.

    By default the model matches the pass controller and the simulated person:
    ``safety=True`` uses the protected zone ``safety.front / side / rear``, the emergency braking
    ``robot.dec_emergency`` and the wall stop ``wall_stop_fraction * robot.wall_margin_min``
    (outcome ``safety_stop``); ``person_stop=True`` stops the person at ``corridor.goal_x``.
    ``plan_only=True`` (= ``safety=False, person_stop=False, max_person_x=None``) gives the bare
    plan-following model: the robot never stops for the person, the person walks on, the
    trigger is allowed anywhere. As in the controller, the trigger is only allowed
    before ``trigger.max_person_x`` (default and cap ``corridor.goal_x``; ``max_person_x=None``
    turns it off), and the shift starts a fixed delay after the trigger computed by
    ``trial_logic.shift_delay(trigger.shift_start, manifest_entry, stimuli)``: pass the whole
    stimulus set as ``stimuli`` (manifest entries) to get the controller's delay; without it
    only ``manifest_entry`` is used (none: delay 0). Any keyword of ``simulate_pass`` can be
    overridden (e.g. ``v_robot=1.2``)."""
    from .trial_logic import shift_delay   # one definition of the delay (controller's)
    if plan_only:
        safety = person_stop = False
        overrides.setdefault("max_person_x", None)
    if isinstance(stimuli, dict):           # manifest dict id -> entry, as the controller takes
        stimuli = list(stimuli.values())
    entry = manifest_entry or {}
    goal_x = float(get(cfg, "corridor.goal_x"))
    mpx = get(cfg, "trigger.max_person_x", None)
    mpx = goal_x if mpx is None else min(float(mpx), goal_x)
    delay, _notes = shift_delay(get(cfg, "trigger.shift_start"), manifest_entry, stimuli)
    kw = dict(
        v_h=get(cfg, "person_sim.v_h") if v_h is None else v_h,
        v_robot=get(cfg, "robot.v_robot"),
        acc_v=get(cfg, "robot.acc_v"),
        dec_v=get(cfg, "robot.dec_v"),
        trigger_gap=get(cfg, "trigger.trigger_gap"),
        ahead_margin=get(cfg, "robot.ahead_margin"),
        h0=float(get(cfg, "trigger.start_trigger_x")) - float(get(cfg, "robot.start_x")),
        robot_x0=get(cfg, "robot.start_x"),
        offset=get(cfg, "robot.offset"),
        shift_duration=get(cfg, "robot.shift_duration"),
        return_duration=get(cfg, "robot.return_duration"),
        robot_length=get(cfg, "robot.length"),
        robot_width=get(cfg, "robot.width"),
        person_radius=get(cfg, "person.radius"),
        corridor_width=get(cfg, "corridor.width"),
        stop_x=get(cfg, "robot.stop_x"),
        goal_x=goal_x,
        person_end_x=goal_x if person_stop else None,
        max_person_x=mpx,
        shift_delay_s=delay,
        safety=safety_zone(cfg) if safety else None,
        dec_emergency=get(cfg, "robot.dec_emergency") if safety else None,
        wall_stop_clearance=(float(wall_stop_fraction) * float(get(cfg, "robot.wall_margin_min"))
                             if safety else None),
        shift_start=get(cfg, "trigger.shift_start"),
        chime_to_message_s=float(entry.get("chime_to_message_s", 0.0)),
        word_end_s=float(entry.get("word_end_s", 0.0)),
        message_duration_s=float(entry.get("duration_s", 0.0)),
        side=side, person_y=person_y, dt=dt,
        t_max=float(get(cfg, "trigger.trial_timeout_s")) if t_max is None else t_max,
    )
    kw.update(overrides)
    return simulate_pass(**kw)
