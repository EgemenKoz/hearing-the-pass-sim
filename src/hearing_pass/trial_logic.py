"""ROS-free state machine of the pass controller (docs/IMPLEMENTATION_TASKS.md T4,
docs/INTERFACES.md sections 2, 3 and 4). ``scripts/pass_controller.py`` is a thin rospy wrapper
around it; the same code runs in Gazebo and on the real robot, and the unit tests drive it with a
simulated robot and person.

States::

    IDLE -> WAIT_PERSON -> APPROACH -> MESSAGE -> PASS -> CLEAR -> STOP     (robot trial)
    IDLE -> WAIT_PERSON ------------------------------------------> STOP     (catch trial)
    any running state -> SAFETY_STOP | ABORT

- WAIT_PERSON: robot held still (zero commands). Auto trigger: the person crosses
  ``trigger.start_trigger_x``; manual (Wizard-of-Oz, ``trigger.mode: manual``): first
  ``manual_trigger()``. Catch trial: stays here until the person crosses ``corridor.goal_x``.
- APPROACH: accel-limited (``robot.acc_v``) drive to ``v_cruise = min(robot.v_robot,
  robot.v_robot_limit)`` along the pre-defined path (``profiles.PassPlan``, y = 0 here).
  Auto trigger: along-x gap ``person_x - robot_x <= trigger.trigger_gap``; manual: second
  ``manual_trigger()``. Starts the stimulus (chime, then message).
  The auto trigger is only allowed while the person is before ``trigger.max_person_x`` (null =
  ``corridor.goal_x``; never larger); once the person is past it, the robot brakes (``dec_v``)
  and the trial ends ``no_trigger`` (the message is never played after the walk is over). The
  same happens before the trigger when the person has stopped (speed below
  ``trigger.stopped_speed`` over ``trigger.stopped_s``) at or after ``trigger.stopped_halt_x``
  (null = off): a participant standing short of the goal line is never caught up with.
- MESSAGE: keeps the path while the audio plays; the min-jerk shift to the pass lane starts a
  FIXED delay after the trigger -> PASS. The delay depends only on ``trigger.shift_start``
  (message_end | t0 | trigger | float s after message onset) and on the WHOLE stimulus set
  (longest message / latest word end), never on the stimulus of this trial, so the robot path is
  identical for P, I and A and mirrored for L / R (``shift_delay``).
- PASS: hold the lane until ``robot_x - person_x >= robot.ahead_margin`` (pass_complete) ->
  CLEAR (min-jerk return to y = 0; ``clear`` event when back on the centre line). Wizard-of-Oz
  without a person estimate: pass_complete at the fixed ``robot_x >= corridor.goal_x +
  robot.ahead_margin`` (the participant stops at the goal line) or a third manual press.
- STOP: braking so that the robot centre never passes ``robot.stop_x``: entered as soon as
  ``x + v^2 / (2 dec_v) >= stop_x`` (from APPROACH, MESSAGE, PASS or CLEAR). Outcome when at
  rest: ``completed`` (pass complete), ``incomplete`` (message played, pass not complete),
  ``no_trigger`` (trigger gap never reached, e.g. person faster than the robot).
- SAFETY_STOP (always on while the robot moves): person in the protected zone
  (``geometry.in_protected_zone``), person estimate older than ``safety.max_person_age_s``
  (``person_stale``) or missing (``person_lost``), robot-wall clearance below
  ``wall_stop_fraction * robot.wall_margin_min`` (``wall_margin``), no robot pose
  (``pose_lost``), no LiDAR wall fix for ``wall_fix_timeout_s`` while the odometry pose relies on
  it (``pose_unverified``). Emergency deceleration ``robot.dec_emergency`` to zero; while the
  robot still moves and its pose is known, the heading is turned back parallel to the walls
  (for every stop reason and for ABORT: a stop in the middle of the lateral shift would
  otherwise carry the leading corner into the wall; bench test 2026-12-09: 0.011 m left).
- ABORT: ``abort(now, reason)`` (operator, joystick, timeout from the runner, ...) or the trial
  timeout. Same braking (normal ``dec_v`` and outcome ``timeout`` for a timeout).
- After ``trial_end`` the machine returns zero commands with ``publish=True`` for
  ``zero_tail_s`` (0.5 s), then ``publish=False`` (the node goes silent on /cmd_vel) and IDLE.
- Catch trial: ``catch_done`` when the person crosses ``corridor.goal_x``, or has stayed within
  ``trigger.catch_end_margin`` (default 0.3 m) of it for ``catch_settle_s`` (the LiDAR estimate of
  a participant standing at the goal line is often a few cm short of it).
- Person estimates stamped before the trial start (+ ``person_holdoff_s``) or more than
  ``future_stamp_tol`` in the future (clock problem) are rejected (counted in ``trial_end``).
- Request overrides may not change the safety envelope (``PROTECTED_KEYS``) unless the machine
  is built with ``allow_safety_overrides=True``; ``robot.v_robot`` is checked against the BASE
  config's ``robot.v_robot_limit`` (``trial_config``: the same rules are used by the session
  runner's pre-flight check, ``session.resolve_controller_settings``).
- Wall fixes (odometry pose): ``note_wall_fix(t, dy, dyaw)`` for every fused LiDAR wall fit;
  count and corrections are reported in ``trial_end.wall_fixes``.

Usage::

    sm = PassStateMachine(cfg)                       # cfg: hearing_pass.config.Config
    events = sm.start(now, request, entry)           # request: /hri/trial_request dict
    cmd, events = sm.step(now, (x, y, yaw), v, PersonEstimate(px, py, stamp))
    cmd.v, cmd.w, cmd.publish ; sm.row (trial CSV row) ; sm.state_message(now)
    sm.manual_trigger(now) ; sm.abort(now, "operator")

Python 3.8 / numpy 1.17 compatible (runs on the robot).
"""
from __future__ import annotations

import math
from collections import namedtuple

from . import conventions as conv
from .audio import AudioPlayer
from .config import ConfigError, apply_overrides, get, validate
from .geometry import in_protected_zone, rect_circle_distance, rect_wall_clearance
from .io_formats import make_event
from .profiles import LongitudinalProfile, PassPlan

Command = namedtuple("Command", "v w publish")
Command.__doc__ = "Velocity command: v (m/s, forward), w (rad/s), publish (bool: send on /cmd_vel)."

PersonEstimate = namedtuple("PersonEstimate", "x y stamp")
PersonEstimate.__doc__ = "Person centre in the corridor frame and its measurement time (s)."

IDLE, WAIT_PERSON, APPROACH, MESSAGE, PASS, CLEAR, STOP, SAFETY_STOP, ABORT = conv.STATES
MOVING_STATES = (APPROACH, MESSAGE, PASS, CLEAR, STOP)
VALID_OUTCOMES = ("completed", "catch_done")
# config keys a per-trial request may not override (the safety envelope; node-level ~set only).
# start_x / start_y (odometry reset pose), dec_v / acc_v (stop_x braking vs the real drive),
# offset / max_w / shift and return durations (swept wall clearance) and actuation_lag_s
# decide where the robot really goes and stops, so they belong to the envelope as well.
PROTECTED_KEYS = ("robot.v_robot_limit", "robot.dec_emergency", "robot.dec_v", "robot.acc_v",
                  "robot.stop_x", "robot.start_x", "robot.start_y", "robot.offset",
                  "robot.max_w", "robot.shift_duration", "robot.return_duration",
                  "robot.actuation_lag_s", "robot.wall_margin_min", "robot.length",
                  "robot.width", "corridor.width", "corridor.length", "corridor.behind",
                  "person.radius")
PROTECTED_SECTIONS = ("safety",)
# braking turn: fractions of the straightening yaw rate tried (see _brake_turn)
BRAKE_TURN_FRACTIONS = (0.0, 0.25, 0.5, 0.75, 1.0)
BRAKE_TURN_SAFE_CLEARANCE = 0.20  # m; clearances above this count as equal (then brake straight)
WALL_STOP_FRACTION = 0.5           # wall_margin safety stop at this fraction of robot.wall_margin_min
DEFAULT_CATCH_END_MARGIN = 0.3      # m, used when trigger.catch_end_margin is not in the config
JOY_ABORT_BUTTONS = (0, 1, 2, 3, 4)  # F710: A/B/X/Y and L1 (docs/INTERFACES.md section 3)
AUDIO_EVENTS = (("chime_onset", "chime_onset"), ("message_onset", "message_onset"),
                ("t0", "t0"), ("message_end", "message_end"))


def wrap_angle(a):
    """Angle wrapped to [-pi, pi)."""
    return (float(a) + math.pi) % (2.0 * math.pi) - math.pi


def person_to_corridor(px, py, robot_pose):
    """Point (px, py) given in ``base_link`` (x forward, y left) -> corridor frame, using the
    robot pose (x, y, yaw) in the corridor frame."""
    x, y, yaw = float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2])
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * float(px) - s * float(py), y + s * float(px) + c * float(py)


def joy_abort_pressed(buttons):
    """True when any operator-takeover button of ``/joy`` is pressed (``buttons[0..4]``)."""
    b = list(buttons or [])
    return any(b[i] for i in JOY_ABORT_BUTTONS if i < len(b))


class JoyAbortMonitor(object):
    """Joystick takeover state. ``update(buttons)`` returns True on a rising edge (-> abort);
    ``held`` stays True while a button is held, so a trial is refused / aborted even when the
    button was already held before the trial started (no new edge)."""

    def __init__(self):
        self.held = False

    def update(self, buttons):
        pressed = joy_abort_pressed(buttons)
        edge = pressed and not self.held
        self.held = pressed
        return edge


class PoseHistory(object):
    """Short history of robot poses (corridor frame) for transforming a ``base_link`` person
    measurement with the pose at its measurement time (``header.stamp``), not the current pose.

    ``add(t, pose)``; ``at(t)`` -> pose linearly interpolated at ``t`` (yaw on the circle); the
    newest pose for ``t`` after the newest sample; the oldest pose for ``t`` up to ``max_back_s``
    before the oldest sample (robot at rest on its start mark at trial start); None otherwise.
    ``clear()`` at a pose reset (odometry re-zeroed at trial start).
    """

    def __init__(self, keep_s=1.0, max_back_s=0.5):
        self.keep_s = float(keep_s)
        self.max_back_s = float(max_back_s)
        self._items = []

    def clear(self):
        self._items = []

    def shift(self, dy, dyaw):
        """Apply a lateral / heading correction (wall fix) to every stored pose, so that later
        corrections measured against an older pose do not count this one twice."""
        self._items = [(t, x, y + float(dy), wrap_angle(yaw + float(dyaw)))
                       for (t, x, y, yaw) in self._items]

    def __len__(self):
        return len(self._items)

    def add(self, t, pose):
        t = float(t)
        item = (t, float(pose[0]), float(pose[1]), float(pose[2]))
        if self._items and t < self._items[-1][0]:
            # time moved backwards (sim reset): start again
            self._items = []
        if self._items and t == self._items[-1][0]:
            self._items[-1] = item
        else:
            self._items.append(item)
        t_min = t - self.keep_s
        while len(self._items) > 2 and self._items[1][0] <= t_min:
            self._items.pop(0)

    def at(self, t):
        if not self._items:
            return None
        t = float(t)
        last = self._items[-1]
        if t >= last[0]:
            return last[1:]
        first = self._items[0]
        if t <= first[0]:
            return first[1:] if first[0] - t <= self.max_back_s else None
        lo, hi = 0, len(self._items) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if self._items[mid][0] <= t:
                lo = mid
            else:
                hi = mid
        a, b = self._items[lo], self._items[hi]
        f = (t - a[0]) / (b[0] - a[0])
        yaw = wrap_angle(a[3] + f * wrap_angle(b[3] - a[3]))
        return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), yaw)


def start_placement_problem(person_rel_x, cfg, tol):
    """Check that the robot stands on its start mark before a robot trial, from the LiDAR
    distance to the participant standing on the start line (``person_rel_x`` = person x in
    ``base_link``). Expected ``corridor.start_x - robot.start_x``. A robot placed AHEAD of its
    mark (the dangerous case: odometry is reset to the mark, so the robot believes it has more
    room before ``robot.stop_x`` and the corridor end) gives a shorter distance. Returns a problem
    text, or None when the distance is at least ``expected - tol``."""
    expected = float(get(cfg, "corridor.start_x")) - float(get(cfg, "robot.start_x"))
    if person_rel_x is None:
        return ("start placement check: no fresh person estimate (the participant must stand on "
                "the start line when the trial is requested)")
    d = float(person_rel_x)
    if d < expected - float(tol):
        return ("start placement check: participant %.2f m ahead of the robot, expected %.2f m "
                "(tolerance %.2f): is the robot ahead of its start mark, or the participant "
                "behind the start line?" % (d, expected, float(tol)))
    return None


def protected_override_problems(base_cfg, cfg):
    """Problems for a per-trial config ``cfg`` that changes the safety envelope of ``base_cfg``
    (``PROTECTED_KEYS``, ``PROTECTED_SECTIONS``)."""
    out = []
    for key in PROTECTED_KEYS:
        if get(cfg, key, None) != get(base_cfg, key, None):
            out.append("override of %s is not allowed per trial (set it on the controller)"
                       % key)
    for sec in PROTECTED_SECTIONS:
        if get(cfg, sec, None) != get(base_cfg, sec, None):
            out.append("override of %s.* is not allowed per trial (set it on the controller)"
                       % sec)
    return out


def trial_config(base_cfg, overrides=None, allow_safety_overrides=False):
    """The config the pass controller runs one request with, and why it would refuse it.

    ``base_cfg``: the controller's config (its file + launch ``set``); ``overrides``: the
    request's ``overrides``. Rules (identical in ``PassStateMachine.start`` and the runner's
    pre-flight check): the overrides apply on a copy; unless ``allow_safety_overrides`` they may
    not change ``PROTECTED_KEYS`` / ``PROTECTED_SECTIONS``; the result must pass ``validate``;
    ``robot.v_robot`` may not exceed the BASE ``robot.v_robot_limit``; ``robot.dec_emergency``
    may not be below ``robot.dec_v``.
    Returns ``(cfg, problems, warnings)`` (``cfg`` may be None when the overrides do not apply).
    """
    problems = []
    warnings = []
    cfg = None
    try:
        cfg = base_cfg.copy() if hasattr(base_cfg, "copy") else base_cfg
        if overrides:
            cfg = apply_overrides(cfg, overrides)
            if not allow_safety_overrides:
                problems += protected_override_problems(base_cfg, cfg)
        warnings = validate(cfg)
    except (ConfigError, KeyError, ValueError, TypeError) as exc:
        problems.append("config: %s" % exc)
        warnings = []
    if not problems:
        # the ceiling comes from the controller's BASE config, never from the request
        v_lim = float(get(base_cfg, "robot.v_robot_limit"))
        if float(get(cfg, "robot.v_robot")) > v_lim + 1e-12:
            problems.append("robot.v_robot %.3f above the controller's robot.v_robot_limit %.3f "
                            "(raise the limit on the controller launch, set:=..., not per trial)"
                            % (float(get(cfg, "robot.v_robot")), v_lim))
        if float(get(cfg, "robot.dec_emergency")) < float(get(cfg, "robot.dec_v")):
            problems.append("robot.dec_emergency below robot.dec_v")
    return cfg, problems, warnings


EXTERNAL_ABORT_REASONS = ("operator", "timeout")


def external_abort(text):
    """``/hri/abort`` text -> ``(reason, detail)``. The text is the reason when it is one of
    ``EXTERNAL_ABORT_REASONS`` (``operator``, ``timeout``: the runner's own trial timeout);
    anything else is an ``operator`` abort with the text as detail."""
    t = str(text if text is not None else "").strip()
    if t in EXTERNAL_ABORT_REASONS:
        return t, None
    return "operator", (t or None)


def track_turn_rate(pose, v, plan, k_cross=1.0, k_heading=3.0, v_soft=0.2, w_gate_v=0.1,
                    max_w=1.0):
    """Path-following turn rate of the pass controller (Stanley-like + curvature feed-forward),
    clipped to ``max_w``. ``pose`` = (x, y, yaw), ``v`` = commanded speed, ``plan`` = PassPlan.
    Returns ``(w, y_ref)``."""
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    y_ref, dy = plan.ref(x)
    y_ref, dy = float(y_ref), float(dy)
    h = 1e-3
    dyp = float(plan.ref(x + h)[1])
    dym = float(plan.ref(x - h)[1])
    ddy = (dyp - dym) / (2.0 * h)
    th_r = math.atan(dy)
    dth_dx = ddy / (1.0 + dy * dy)
    e = (y - y_ref) * math.cos(th_r)
    th_d = th_r - math.atan2(k_cross * e, abs(v) + v_soft)
    w = v * math.cos(yaw) * dth_dx + k_heading * wrap_angle(th_d - yaw)
    if w_gate_v > 0.0:
        w *= min(1.0, abs(v) / w_gate_v)
    return max(-max_w, min(max_w, w)), y_ref


def _mj(s, T):
    u = min(max(s / T, 0.0), 1.0)
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u)), 30.0 * u * u * (1.0 - u) * (1.0 - u) / T


class _ScalarPlan(object):
    """Pure-Python ``PassPlan.ref`` for scalar x (same formulas; ~20x faster than the numpy
    version on one value), used by ``follower_wall_clearance``."""

    def __init__(self, plan):
        self.p = plan

    def ref(self, x):
        p = self.p
        y, dy = 0.0, 0.0
        if p.x_shift_start is not None:
            pos, vel = _mj(x - p.x_shift_start, p.shift_length)
            y, dy = p.lane_y * pos, p.lane_y * vel
        y += p.start_y
        if p.x_return_start is not None and x >= p.x_return_start:
            pos, vel = _mj(x - p.x_return_start, p.return_length)
            y = p.start_y + p._y_return_from * (1.0 - pos)
            dy = -p._y_return_from * vel
        return y, dy


def follower_wall_clearance(cfg, lag_s=0.0, side="R", hold_s=(0.0, 2.0), k_cross=1.0,
                            k_heading=3.0, v_soft=0.2, w_gate_v=0.1, dt=None):
    """Smallest robot-wall gap (m) when the controller's own path follower (``track_turn_rate``,
    turn rate clipped to ``robot.max_w``) drives an ideal unicycle at the cruise speed
    ``min(robot.v_robot, robot.v_robot_limit)`` through the shift, a hold of each length in
    ``hold_s`` (s) and the return. ``lag_s``: first-order lag of the drive's turn rate and speed
    (actuation latency; 0 = ideal). Unlike ``config.swept_wall_clearance`` (robot exactly on the
    path, heading = path heading) this includes the follower's overshoot and the turn-rate limit.
    MODEL ESTIMATE for ``validate``; the real clearance must be checked in the dry run."""
    v = min(float(get(cfg, "robot.v_robot")), float(get(cfg, "robot.v_robot_limit")))
    max_w = float(get(cfg, "robot.max_w"))
    L, W = float(get(cfg, "robot.length")), float(get(cfg, "robot.width"))
    cw = float(get(cfg, "corridor.width"))
    rx = float(get(cfg, "corridor.right_extra", 0.0) or 0.0)
    off_r = get(cfg, "robot.offset_right", None)
    dt = 1.0 / float(get(cfg, "robot.control_rate")) if dt is None else float(dt)
    lag = max(float(lag_s or 0.0), 0.0)
    key = (v, max_w, L, W, cw, rx, off_r, dt, lag, str(side), tuple(float(h) for h in hold_s),
           float(k_cross), float(k_heading), float(v_soft), float(w_gate_v),
           float(get(cfg, "robot.offset")), float(get(cfg, "robot.shift_duration")),
           float(get(cfg, "robot.return_duration")), float(get(cfg, "robot.start_y")))
    if key in _FOLLOWER_CACHE:
        return _FOLLOWER_CACHE[key]
    worst = None
    for hold in hold_s:
        plan = PassPlan.from_config(cfg, side)
        splan = _ScalarPlan(plan)
        x0 = plan.start_x
        plan.begin_shift(x0 + 0.5)
        x_ret = plan.x_shift_end + v * float(hold)
        x, y, yaw = x0, float(plan.start_y), 0.0
        w_act, v_act = 0.0, v
        returned = False
        n_max = int((plan.shift_length + plan.return_length + v * float(hold) + 3.0)
                    / max(v * dt, 1e-6)) + 10
        for _ in range(n_max):
            if not returned and x >= x_ret:
                plan.begin_return(x)
                returned = True
            w_cmd, _ = track_turn_rate((x, y, yaw), v, splan, k_cross, k_heading, v_soft,
                                       w_gate_v, max_w)
            if lag > 0.0:
                a = min(dt / lag, 1.0)
                w_act += a * (w_cmd - w_act)
                v_act += a * (v - v_act)
            else:
                w_act, v_act = w_cmd, v
            x += v_act * math.cos(yaw) * dt
            y += v_act * math.sin(yaw) * dt
            yaw = wrap_angle(yaw + w_act * dt)
            c = _rect_wall_clearance_scalar(x, y, yaw, L, W, cw, rx)
            worst = c if worst is None else min(worst, c)
            if returned and x >= plan.x_return_end + 1.0:
                break
    if len(_FOLLOWER_CACHE) > 256:
        _FOLLOWER_CACHE.clear()
    _FOLLOWER_CACHE[key] = worst
    return worst


_FOLLOWER_CACHE = {}


def _rect_wall_clearance_scalar(x, y, yaw, length, width, corridor_width, right_extra=0.0):
    """Scalar ``geometry.rect_wall_clearance``: smallest corner-to-wall gap (m). The right wall
    is ``right_extra`` farther out than ``corridor_width / 2`` (``corridor.right_extra``)."""
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = 0.5 * length, 0.5 * width
    ext = abs(s) * hl + abs(c) * hw          # largest |corner y - y| of the rotated rectangle
    half = 0.5 * corridor_width
    return min(half - (y + ext), (y - ext) + half + right_extra)


def shift_delay(option, entry, stimuli=None):
    """Delay (s) from the trigger to the start of the lateral shift, identical for every
    stimulus: ``trigger`` -> 0; ``t0`` -> c2m + max word_end_s; ``message_end`` -> c2m + max
    duration_s; a number f -> c2m + f. c2m = the largest ``chime_to_message_s``; the maxima run
    over the whole stimulus set ``stimuli`` (manifest entries; default: only ``entry``).
    Returns (delay, notes)."""
    notes = []
    pool = [e for e in (stimuli or []) if e is not None]
    if not pool:
        pool = [entry] if entry is not None else []
        if option not in ("trigger",):
            notes.append("shift delay from this trial's stimulus only (no stimulus set given)")

    def values(key):
        out = []
        for e in pool:
            v = e.get(key) if isinstance(e, dict) else getattr(e, key, None)
            if v is not None and not isinstance(v, bool):
                out.append(float(v))
        return out

    if option == "trigger":
        return 0.0, notes
    c2ms = values("chime_to_message_s")
    c2m = max(c2ms) if c2ms else 0.0
    if c2ms and max(c2ms) - min(c2ms) > 1e-6:
        notes.append("chime_to_message_s differs between stimuli (%.3f..%.3f)"
                     % (min(c2ms), max(c2ms)))
    if option == "t0":
        we = values("word_end_s")
        return c2m + (max(we) if we else 0.0), notes
    if option == "message_end":
        du = values("duration_s")
        if len(du) < len(pool):
            notes.append("duration_s unknown for some stimuli")
        if not du:
            du = values("word_end_s")
        return c2m + (max(du) if du else 0.0), notes
    return c2m + float(option), notes


class OdomPoseTracker(object):
    """Robot pose in the corridor frame from odometry deltas (robot_pose.source = odom).

    ``reset(start_pose)`` at trial start sets the pose to ``(robot.start_x, robot.start_y, 0)``
    (the robot is placed on its start mark); every ``update(odom_pose)`` applies the motion since
    the previous odometry pose (expressed in the robot frame, so it does not matter where the
    odom frame is). ``fuse_wall(y, theta, gain)``: complementary correction of y / yaw from the
    LiDAR wall fit (``/hri/wall_pose``, ``robot_pose.wall_gain``).
    """

    def __init__(self):
        self.pose = None
        self._last = None

    def reset(self, start_pose, odom_pose=None):
        self.pose = [float(start_pose[0]), float(start_pose[1]), float(start_pose[2])]
        self._last = None if odom_pose is None else tuple(float(v) for v in odom_pose[:3])

    def update(self, odom_pose):
        o = tuple(float(v) for v in odom_pose[:3])
        if self.pose is None:
            self._last = o
            return None
        if self._last is None:
            self._last = o
            return tuple(self.pose)
        lx, ly, lyaw = self._last
        c, s = math.cos(lyaw), math.sin(lyaw)
        dx, dy = o[0] - lx, o[1] - ly
        fx, fy = c * dx + s * dy, -s * dx + c * dy          # motion in the previous robot frame
        dyaw = wrap_angle(o[2] - lyaw)
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        self.pose = [x + c * fx - s * fy, y + s * fx + c * fy, wrap_angle(yaw + dyaw)]
        self._last = o
        return tuple(self.pose)

    def fuse_wall(self, y, theta, gain, ref_pose=None):
        """Complementary correction from one wall fit (y, theta) measured at a scan time.
        ``ref_pose``: this tracker's pose AT that scan time (``PoseHistory.at(stamp)``); the
        correction is ``gain * (measurement - ref_pose)`` and is added to the current pose, so
        the scan latency (0.1-0.2 s, while the robot turns at up to max_w) does not drag the yaw
        estimate back to an old heading. Without ``ref_pose`` the current pose is the reference
        (only correct when the robot does not turn). Returns ``(dy, dyaw)`` applied, or None."""
        if self.pose is None:
            return None
        g = min(max(float(gain), 0.0), 1.0)
        ref = self.pose if ref_pose is None else ref_pose
        dy = g * (float(y) - float(ref[1]))
        dyaw = g * wrap_angle(float(theta) - float(ref[2]))
        self.pose[1] += dy
        self.pose[2] = wrap_angle(self.pose[2] + dyaw)
        return dy, dyaw


def _person_tuple(person):
    if person is None:
        return None
    if isinstance(person, PersonEstimate):
        return person
    if isinstance(person, dict):
        return PersonEstimate(float(person["x"]), float(person["y"]), float(person["stamp"]))
    p = list(person)
    return PersonEstimate(float(p[0]), float(p[1]), float(p[2]))


def _f(v):
    return None if v is None else float(v)


class PassStateMachine(object):
    """Pass controller logic (see the module docstring).

    ``cfg``: base config (``hearing_pass.config.Config``); each trial applies the request's
    ``overrides`` to a copy and validates it (``validate(cfg)`` without ``allow_over_limit``:
    ``robot.v_robot > robot.v_robot_limit`` is refused as ``request_invalid``).
    ``audio``: an ``AudioPlayer`` (default: ``log`` mode on the machine's own clock).
    ``require_person``: False only for Wizard-of-Oz runs without any person estimate; then the
    person-based safety checks are off (recorded in ``trial_start.params``).
    Controller gains: ``k_cross`` (Stanley cross-track gain, 1/s), ``k_heading`` (1/s),
    ``v_soft`` (m/s), ``w_gate_v`` (m/s: turn rate is faded in below this speed).
    ``brake_lookahead_s``: predict x this far ahead for the stop_x braking (actuation latency).
    ``rest_speed`` / ``settle_s``: the robot is at rest when the command is 0 and |v| <=
    rest_speed, or the command has been 0 for settle_s.
    ``stimuli``: every manifest entry of the session (list or dict); the shift delay is computed
    over the whole set so the path does not depend on the stimulus (see ``shift_delay``).
    ``allow_safety_overrides``: let a request override ``PROTECTED_KEYS`` / ``safety.*``.
    ``person_holdoff_s``: ignore person estimates stamped before ``t_start + person_holdoff_s``
    (the tracker resets its track on ``trial_start``). ``future_stamp_tol``: reject estimates
    stamped further than this in the future (clock problem). ``catch_settle_s``: see catch trial.
    """

    def __init__(self, cfg, audio=None, require_person=True, k_cross=1.0, k_heading=3.0,
                 v_soft=0.2, w_gate_v=0.1, brake_lookahead_s=0.0, rest_speed=0.02,
                 settle_s=1.0, zero_tail_s=0.5, wall_stop_fraction=WALL_STOP_FRACTION, audio_mode=None,
                 stimuli=None, allow_safety_overrides=False, person_holdoff_s=0.0,
                 future_stamp_tol=0.05, catch_settle_s=1.5, wall_fix_timeout_s=None):
        self.base_cfg = cfg
        if isinstance(stimuli, dict):
            stimuli = list(stimuli.values())
        self.stimuli = None if stimuli is None else list(stimuli)
        self.allow_safety_overrides = bool(allow_safety_overrides)
        self.person_holdoff_s = float(person_holdoff_s)
        self.future_stamp_tol = float(future_stamp_tol)
        self.catch_settle_s = float(catch_settle_s)
        self.wall_fix_timeout_s = None if wall_fix_timeout_s is None else float(wall_fix_timeout_s)
        self._now = 0.0
        if audio is None:
            audio = AudioPlayer("log", clock=lambda: self._now)
        self.audio = audio
        self.audio_mode = audio_mode or getattr(audio, "mode", "log")
        self.require_person_default = bool(require_person)
        self.k_cross = float(k_cross)
        self.k_heading = float(k_heading)
        self.v_soft = float(v_soft)
        self.w_gate_v = float(w_gate_v)
        self.brake_lookahead_s = float(brake_lookahead_s)
        self.rest_speed = float(rest_speed)
        self.settle_s = float(settle_s)
        self.zero_tail_s = float(zero_tail_s)
        self.wall_stop_fraction = float(wall_stop_fraction)
        self.state = IDLE
        self.trial_id = None
        self.request = None
        self.outcome = None
        self.valid_auto = None
        self.row = None
        self.cfg = None
        self.plan = None
        self._reset_trial()

    # ================================================================== trial bookkeeping
    def _reset_trial(self):
        self.t_start = None
        self.t_end = None
        self.ended = False
        self.outcome = None
        self.valid_auto = None
        self.invalid_reasons = []
        self.row = None
        self.plan = None
        self.profile = None
        self.entry = None
        self.is_catch = False
        self.manual = False
        self.require_person = self.require_person_default
        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self._last_now = None
        self._t_zero = None
        self._pose = None
        self._robot_v = None
        self._person = None
        self._prev_person = None
        self._t_last_fresh = None
        self._marks = []
        self._marks_done = set()
        self.triggered = False
        self.t_trigger = None
        self.trigger_info = None
        self.robot_started = False
        self.shift_started = False
        self.pass_completed = False
        self.cleared = False
        self.braking = False
        self.stop_logged = False
        self._audio_emitted = set()
        self._audio_errors_seen = 0
        self._audio_timing = None
        self._audio_stopped_at = None
        self.audio_failed = False
        self._pending_outcome = None
        self._stop_dec = None
        self._manual_count = 0
        self.min_edge_dist = None
        self.events_log = []
        self.halted = None             # reason the robot stopped approaching (no trigger)
        self.shift_delay = None
        self._t_catch_zone = None
        self.n_rejected_future = 0
        self.n_rejected_early = 0
        self.n_wall_fixes = 0
        self._t_wall_fix = None
        self.last_wall_correction = None
        self.max_wall_correction = [0.0, 0.0]
        self.safety_reason = None
        self._p_hist = []              # (stamp, x) of new person estimates (stopped check)

    @property
    def running(self):
        """True between ``start`` and ``trial_end``."""
        return self.state != IDLE and not self.ended

    @property
    def active(self):
        """True while the node must publish on /cmd_vel (trial running or zero tail)."""
        return self.state != IDLE

    def _ev(self, t, name, **extra):
        ev = make_event(t, self.trial_id, name, **extra)
        self.events_log.append(ev)
        return ev

    # ================================================================== start
    def start(self, now, request, entry=None, placeholder=None, extra_params=None,
              problems=None):
        """Start a trial from a ``/hri/trial_request`` dict. ``entry`` = stimuli manifest entry
        of the request's stimulus (required for robot trials unless the audio mode is ``log``).
        ``placeholder``: manifest says the entry is placeholder audio / timing.
        ``problems``: extra reasons (from the caller) to refuse the request.
        Returns the events (trial_request echo, trial_start, or abort + trial_end when the request
        is invalid)."""
        if self.running:
            raise RuntimeError("a trial is already running (%s)" % self.trial_id)
        self._reset_trial()
        self._now = float(now)
        self.request = dict(request) if isinstance(request, dict) else {}
        self.trial_id = str(self.request.get("trial_id") or "")
        self.state = WAIT_PERSON
        self.t_start = float(now)
        self._t_last_fresh = float(now)
        echo = dict((k, v) for k, v in self.request.items() if k not in ("t", "trial_id", "event"))
        events = [self._ev(now, "trial_request", **echo)]

        problems = self._check_request(request) + list(problems or [])
        cfg = None
        warnings = []
        if not problems:
            cfg, cfg_problems, warnings = trial_config(
                self.base_cfg, self.request.get("overrides") or {},
                self.allow_safety_overrides)
            problems += cfg_problems
        self.is_catch = (self.request.get("type") == "catch")
        stim_fallback = False
        if not problems and not self.is_catch:
            if entry is None:
                if self.audio_mode == "log":
                    stim_fallback = True
                    entry = {"id": self.request.get("stimulus_id"), "file": None,
                             "chime_file": None, "chime_to_message_s": 0.0, "word_end_s": 0.0,
                             "duration_s": 0.0}
                else:
                    problems.append("no stimulus manifest entry for %s"
                                    % self.request.get("stimulus_id"))
            elif str(entry.get("id")) != str(self.request.get("stimulus_id")):
                problems.append("manifest entry %s does not match stimulus_id %s"
                                % (entry.get("id"), self.request.get("stimulus_id")))
        if problems:
            self.cfg = cfg
            events += self._end_now(now, "abort", abort_reason="request_invalid",
                                    detail="; ".join(problems))
            return events

        self.cfg = cfg
        self.entry = entry
        self.manual = (get(cfg, "trigger.mode", "auto") == "manual")
        self.require_person = self.require_person_default or not self.manual
        side = conv.check_side(self.request["side"])
        self.side = side
        self.v_limit = min(float(get(cfg, "robot.v_robot_limit")),
                           float(get(self.base_cfg, "robot.v_robot_limit")))
        self.v_cruise = min(float(get(cfg, "robot.v_robot")), self.v_limit)
        self.profile = LongitudinalProfile(self.v_cruise, get(cfg, "robot.acc_v"),
                                           get(cfg, "robot.dec_v"), get(cfg, "robot.dec_emergency"))
        self.plan = PassPlan.from_config(cfg, side)
        self.stop_x = float(get(cfg, "robot.stop_x"))
        self.rate = float(get(cfg, "robot.control_rate"))
        self.max_w = float(get(cfg, "robot.max_w"))
        self.trigger_gap = float(get(cfg, "trigger.trigger_gap"))
        self.start_trigger_x = float(get(cfg, "trigger.start_trigger_x"))
        self.ahead_margin = float(get(cfg, "robot.ahead_margin"))
        self.max_age = float(get(cfg, "safety.max_person_age_s"))
        self.lost_timeout = float(get(cfg, "trigger.person_lost_timeout_s"))
        self.trial_timeout = float(get(cfg, "trigger.trial_timeout_s"))
        self.goal_x = float(get(cfg, "corridor.goal_x"))
        mpx = get(cfg, "trigger.max_person_x", None)
        self.max_person_x = self.goal_x if mpx is None else min(float(mpx), self.goal_x)
        shx = get(cfg, "trigger.stopped_halt_x", None)
        self.stopped_halt_x = None if shx is None else float(shx)
        self.stopped_speed = float(get(cfg, "trigger.stopped_speed", 0.0) or 0.0)
        self.stopped_s = float(get(cfg, "trigger.stopped_s", 0.0) or 0.0)
        cem = get(cfg, "trigger.catch_end_margin", None)
        self.catch_end_margin = DEFAULT_CATCH_END_MARGIN if cem is None else max(float(cem), 0.0)
        self.woz_pass_x = self.goal_x + float(get(cfg, "robot.ahead_margin"))
        self.shift_start_opt = get(cfg, "trigger.shift_start", "message_end")
        shift_notes = []
        if not self.is_catch:
            self.shift_delay, shift_notes = shift_delay(self.shift_start_opt, entry, self.stimuli)
        self.wall_stop = self.wall_stop_fraction * float(get(cfg, "robot.wall_margin_min"))
        self.L = float(get(cfg, "robot.length"))
        self.W = float(get(cfg, "robot.width"))
        self.corr_w = float(get(cfg, "corridor.width"))
        self.right_extra = float(get(cfg, "corridor.right_extra", 0.0) or 0.0)
        self.radius = float(get(cfg, "person.radius"))
        self._marks = self._make_marks(cfg)
        self.placeholder = bool(placeholder) if placeholder is not None else \
            bool(entry.get("placeholder")) if entry else False
        if stim_fallback:
            self.invalid_reasons.append("no stimulus manifest entry (log-mode fallback timings 0)")
        if self.placeholder and self.audio_mode != "log" and not self.is_catch:
            self.invalid_reasons.append("placeholder stimulus played on a real-audio run")
        params = {
            "robot": dict(get(cfg, "robot")),
            "trigger": dict(get(cfg, "trigger")),
            "safety": dict(get(cfg, "safety")),
            "person": dict(get(cfg, "person")),
            "corridor": dict(get(cfg, "corridor")),
            "v_cruise": self.v_cruise,
            "plan": self.plan.describe(),
            "marks": list(self._marks),
            "controller": {"k_cross": self.k_cross, "k_heading": self.k_heading,
                           "v_soft": self.v_soft, "w_gate_v": self.w_gate_v,
                           "brake_lookahead_s": self.brake_lookahead_s,
                           "rest_speed": self.rest_speed, "settle_s": self.settle_s,
                           "wall_stop_clearance": self.wall_stop,
                           "require_person": self.require_person,
                           "wall_fix_timeout_s": self.wall_fix_timeout_s},
            "audio_mode": self.audio_mode,
            "stimulus": None if self.is_catch else {
                k: entry.get(k) for k in ("id", "text", "file", "chime_file",
                                          "chime_to_message_s", "word_end_s", "duration_s",
                                          "word_end_status")},
            "stimulus_placeholder": self.placeholder,
            "stimulus_fallback": stim_fallback,
            "shift_delay_s": self.shift_delay,
            "shift_anchor": "trigger",
            "max_person_x": self.max_person_x,
            "stopped_halt": None if self.stopped_halt_x is None else {
                "x": self.stopped_halt_x, "speed": self.stopped_speed, "s": self.stopped_s},
            "catch_end_margin": self.catch_end_margin,
            "woz_pass_x": None if self.require_person else self.woz_pass_x,
            "config_warnings": list(warnings) + list(shift_notes),
        }
        if extra_params:
            params.update(extra_params)
        events.append(self._ev(now, "trial_start", type=self.request["type"],
                               message=self.request["message"], side=side,
                               stimulus_id=self.request["stimulus_id"], params=params))
        return events

    def _protected_changes(self, cfg):
        """Problems for request overrides that change the safety envelope."""
        return protected_override_problems(self.base_cfg, cfg)

    def _check_request(self, request):
        p = []
        if not isinstance(request, dict):
            return ["request is not a JSON object"]
        if not request.get("trial_id"):
            p.append("trial_id missing")
        if request.get("type") not in conv.TRIAL_TYPES:
            p.append("type must be one of %s" % (conv.TRIAL_TYPES,))
        try:
            msg = conv.check_message(request.get("message"))
            side = conv.check_side(request.get("side"))
            sid = request.get("stimulus_id")
            if sid is None:
                self.request["stimulus_id"] = conv.stimulus_id(msg, side)
            elif sid != conv.stimulus_id(msg, side):
                p.append("stimulus_id %s does not match message/side" % sid)
            self.request["message"], self.request["side"] = msg, side
        except ValueError as exc:
            p.append(str(exc))
        wi = request.get("walk_index")
        if isinstance(wi, bool) or not isinstance(wi, int) or wi < 1:
            p.append("walk_index must be an integer >= 1")
        ov = request.get("overrides")
        if ov is not None and not isinstance(ov, dict):
            p.append("overrides must be an object of dotted keys")
        return p

    @staticmethod
    def _make_marks(cfg):
        x0 = float(get(cfg, "corridor.start_x"))
        x1 = float(get(cfg, "corridor.goal_x"))
        step = float(get(cfg, "corridor.tape_step_x"))
        marks = set()
        k = 0
        while x0 + k * step <= x1 + 1e-9:
            marks.add(round(x0 + k * step, 6))
            k += 1
        marks.add(round(float(get(cfg, "trigger.start_trigger_x")), 6))
        return sorted(marks)

    # ================================================================== external inputs
    def abort(self, now, reason="operator", detail=None):
        """Operator / joystick abort (``/hri/abort``, ``/joy``). Returns events."""
        if not self.running or self.state == ABORT:
            return []
        self._now = float(now)
        self.audio_stop()
        extra = {"reason": str(reason)}
        if detail:
            extra["detail"] = str(detail)
        self.state = ABORT
        if str(reason) == "timeout":
            # the runner's own trial timeout: same as the controller's (normal braking)
            self._stop_dec = self.profile.dec if self.profile else None
            self._pending_outcome = "timeout"
        else:
            self._stop_dec = self.profile.dec_emergency if self.profile else None
            self._pending_outcome = "abort"
        return [self._ev(now, "abort", **extra)]

    def note_wall_fix(self, t, dy=None, dyaw=None):
        """A LiDAR wall fit measured at ``t`` (scan stamp) was fused into the odometry pose with
        the correction ``(dy, dyaw)`` (None: received before the trial, not fused). Feeds the
        ``pose_unverified`` check (``wall_fix_timeout_s``) and ``trial_end.wall_fixes``."""
        t = float(t)
        if self._t_wall_fix is None or t > self._t_wall_fix:
            self._t_wall_fix = t
        if dy is None or not self.running:
            return
        self.n_wall_fixes += 1
        self.last_wall_correction = [float(dy), float(dyaw or 0.0)]
        self.max_wall_correction[0] = max(self.max_wall_correction[0], abs(float(dy)))
        self.max_wall_correction[1] = max(self.max_wall_correction[1], abs(float(dyaw or 0.0)))

    def wall_fix_age(self, now):
        """s since the newest wall fix (None: none yet)."""
        return None if self._t_wall_fix is None else float(now) - self._t_wall_fix

    def fail(self, now, detail, reason="controller_error"):
        """End the trial at once, without waiting for the robot to come to rest: an exception in
        the node loop (``abort{reason: controller_error}``) or a node interrupt / shutdown
        (``reason="operator"``). Then ``trial_end{outcome: abort}`` (or the pending outcome of an
        abort already in progress). The command is set to zero; the zero tail follows as after
        any trial end; the node itself streams zeros as well."""
        if not self.running:
            return []
        self._now = float(now)
        self.audio_stop()
        self.v_cmd = self.w_cmd = 0.0
        ev = []
        if self.state != ABORT:
            ev.append(self._ev(now, "abort", reason=str(reason), detail=str(detail)))
            self._pending_outcome = "abort"
        self.state = ABORT
        if reason == "controller_error":
            self.invalid_reasons.append("controller error")
        return ev + self._finish(now, self._pending_outcome or "abort")

    def set_side(self, now, side):
        """Operator test: choose the pass side at the message trigger (before it). Only in
        APPROACH before the trigger; rebuilds the lateral plan for ``side``. Returns True when
        the side was applied."""
        if (not self.running or self.state != APPROACH or self.triggered
                or self.shift_started or self.plan is None):
            return False
        side = conv.check_side(side)
        if side != self.side:
            self.side = side
            self.plan = PassPlan.from_config(self.cfg, side)
        return True

    def manual_trigger(self, now):
        """Wizard-of-Oz trigger (``/hri/manual_trigger``): first = robot start, second = message,
        third (only without a person estimate, in PASS) = pass complete.
        Ignored (returns []) when ``trigger.mode`` is not ``manual``."""
        if not self.running or not self.manual:
            return []
        self._now = float(now)
        self._manual_count += 1
        events = []
        if self.is_catch:
            if not self.require_person and self.state == WAIT_PERSON:
                events += self._end_now(now, "catch_done")
            return events
        if self._pose is None:
            return events
        if self.state == WAIT_PERSON and not self.robot_started:
            events += self._robot_start(now)
        elif self.state == APPROACH and not self.triggered and not self.braking:
            if self.require_person and self._person is not None and \
                    self._person.x >= self.max_person_x:
                return events          # walk over: no message (step() halts the robot)
            events += self._trigger(now, "manual")
            events += self._maybe_shift(now)
        elif (self.state == PASS and not self.require_person and not self.pass_completed):
            events += self._pass_complete(now, "manual")
        return events

    def _pass_complete(self, now, mode):
        self.pass_completed = True
        self.plan.begin_return(self._pose[0])
        ev = [self._ev(now, "pass_complete",
                       person_x=None if self._person is None else self._person.x,
                       robot_x=self._pose[0], mode=mode)]
        if self.state in (MESSAGE, PASS):
            self.state = CLEAR
        return ev

    def audio_stop(self):
        """Stop the stimulus (safety stop / abort); later audio marks are not logged."""
        if self._audio_stopped_at is None and self.triggered:
            self._audio_stopped_at = self._now
        try:
            self.audio.stop()
        except Exception:
            pass

    # ================================================================== helpers
    def _person_age(self, now):
        # small negative ages (stamp a little ahead of now) count as 0; larger ones never get
        # here: such estimates are rejected in step() (future_stamp_tol)
        p = self._person
        return None if p is None else max(0.0, float(now) - p.stamp)

    def _fresh(self, now):
        age = self._person_age(now)
        return age is not None and age <= self.max_age

    def _gap(self):
        if self._person is None or self._pose is None:
            return None
        return self._person.x - self._pose[0]

    def _robot_start(self, now):
        self.robot_started = True
        self.state = APPROACH
        return [self._ev(now, "robot_start",
                         person_x=None if self._person is None else self._person.x,
                         robot_x=self._pose[0])]

    def _trigger(self, now, mode):
        self.triggered = True
        self.t_trigger = float(now)
        self.state = MESSAGE
        gap = self._gap()
        self.trigger_info = {"gap": gap, "person_x": None if self._person is None else
                             self._person.x, "robot_x": self._pose[0], "mode": mode}
        ev = [self._ev(now, "trigger", **self.trigger_info)]
        try:
            self._audio_timing = self.audio.play_stimulus(self.entry)
        except Exception as exc:  # never crash mid-trial
            self._audio_timing = None
            self.audio_failed = True
            ev.append(self._ev(now, "audio_error", reason="play_stimulus raised: %s" % exc,
                               file=self.entry.get("file")))
            self.invalid_reasons.append("audio error")
        ev += self._audio_events(now)
        return ev

    def _timing(self):
        if self._audio_timing is None:
            return None
        try:
            t = self.audio.timing()
        except Exception:
            t = None
        if t is not None:
            self._audio_timing = t
        return self._audio_timing

    def _audio_time(self, key):
        """Measured time of an audio mark; nominal when the audio failed; None while pending."""
        tm = self._timing()
        if tm is None:
            if self.audio_failed and self.t_trigger is not None:
                e = self.entry or {}
                c2m = float(e.get("chime_to_message_s") or 0.0)
                nom = {"chime_onset": self.t_trigger, "message_onset": self.t_trigger + c2m,
                       "t0": self.t_trigger + c2m + float(e.get("word_end_s") or 0.0),
                       "message_end": self.t_trigger + c2m + float(e.get("duration_s") or 0.0)}
                return nom[key]
            return None
        v = tm.get(key)
        if v is not None:
            return float(v)
        if tm.get("errors") or tm.get("finished"):
            nom = tm.get("nominal") or {}
            nv = nom.get(key)
            if nv is None and key == "message_end":
                nv = nom.get("t0")
            return None if nv is None else float(nv)
        return None

    def _audio_events(self, now):
        events = []
        tm = self._timing()
        if tm is None:
            return events
        errs = tm.get("errors") or []
        while self._audio_errors_seen < len(errs):
            events.append(self._ev(now, "audio_error", reason=errs[self._audio_errors_seen],
                                   file=tm.get("file")))
            self._audio_errors_seen += 1
            self.audio_failed = True
            if "audio error" not in self.invalid_reasons:
                self.invalid_reasons.append("audio error")
        for name, key in AUDIO_EVENTS:
            if name in self._audio_emitted:
                continue
            t = tm.get(key)
            if t is None or float(now) + 1e-9 < float(t):
                continue
            if self._audio_stopped_at is not None and float(t) > self._audio_stopped_at + 1e-9:
                continue
            self._audio_emitted.add(name)
            if name == "chime_onset":
                extra = {"file": tm.get("chime_file")}
            elif name == "message_onset":
                extra = {"file": tm.get("file"), "stimulus_id": tm.get("stimulus_id")}
            elif name == "t0":
                extra = {"word_end_s": tm.get("word_end_s")}
            else:
                extra = {"duration_s": tm.get("duration_s")}
            events.append(self._ev(float(t), name, **extra))
        return events

    def _audio_done(self, now):
        if not self.triggered:
            return True
        end = self._audio_time("message_end")
        if end is None:
            return False
        return float(now) + 1e-9 >= end

    def _shift_time(self):
        """Fixed delay after the trigger (same for every stimulus, see ``shift_delay``)."""
        if self.t_trigger is None:
            return None
        return self.t_trigger + (self.shift_delay or 0.0)

    def _maybe_shift(self, now):
        if self.state != MESSAGE or self.shift_started:
            return []
        ts = self._shift_time()
        if ts is None or float(now) + 1e-9 < ts:
            return []
        self.shift_started = True
        self.plan.begin_shift(self._pose[0])
        self.state = PASS
        return [self._ev(now, "shift_start", side=self.side, offset=self.plan.offset,
                         robot_x=self._pose[0])]

    def _crossings(self, now):
        """person_cross events for marks crossed between the previous and the new estimate."""
        p, q = self._prev_person, self._person
        events = []
        if p is None or q is None or q.stamp <= p.stamp:
            return events
        for m in self._marks:
            if m in self._marks_done:
                continue
            if p.x < m <= q.x:
                frac = (m - p.x) / (q.x - p.x)
                t = p.stamp + frac * (q.stamp - p.stamp)
                self._marks_done.add(m)
                events.append(self._ev(t, "person_cross", x=m))
        return events

    def _end_now(self, now, outcome, abort_reason=None, detail=None):
        """Emit (optional abort) + trial_end at once (robot already at rest)."""
        events = []
        if abort_reason is not None:
            extra = {"reason": abort_reason}
            if detail:
                extra["detail"] = detail
            events.append(self._ev(now, "abort", **extra))
            self.state = ABORT
        elif self.state not in (SAFETY_STOP, ABORT):
            self.state = STOP
        events += self._finish(now, outcome)
        return events

    def _finish(self, now, outcome):
        self.ended = True
        self.t_end = float(now)
        self.outcome = outcome
        if outcome not in VALID_OUTCOMES:
            self.invalid_reasons.append("outcome %s" % outcome)
        if self.halted is not None and self.halted not in self.invalid_reasons:
            self.invalid_reasons.append(self.halted)
        self.valid_auto = bool(outcome in VALID_OUTCOMES and not self.invalid_reasons)
        extra = {"outcome": outcome, "valid_auto": self.valid_auto,
                 "invalid_reasons": list(self.invalid_reasons)}
        if self.n_rejected_future or self.n_rejected_early:
            extra["rejected_person_estimates"] = {"future_stamp": self.n_rejected_future,
                                                  "before_start": self.n_rejected_early}
        if self.request is not None and not self.is_catch and self.plan is not None:
            extra["return_complete"] = bool(self.cleared)
            extra["min_edge_dist"] = self.min_edge_dist
        if self.wall_fix_timeout_s is not None or self.n_wall_fixes:
            extra["wall_fixes"] = {"n": self.n_wall_fixes,
                                   "last_correction": self.last_wall_correction,
                                   "max_abs_dy": self.max_wall_correction[0],
                                   "max_abs_dyaw": self.max_wall_correction[1]}
        return [self._ev(now, "trial_end", **extra)]

    def _at_rest(self, now):
        if self.v_cmd > 0.0:
            self._t_zero = None
            return False
        if self._t_zero is None:
            self._t_zero = float(now)
        if self._robot_v is not None and abs(self._robot_v) <= self.rest_speed:
            return True
        return float(now) - self._t_zero >= self.settle_s

    # ================================================================== control
    def _track_w(self, v):
        """Path-following turn rate (Stanley-like + curvature feed-forward), clipped to max_w."""
        return track_turn_rate(self._pose, v, self.plan, self.k_cross, self.k_heading,
                               self.v_soft, self.w_gate_v, self.max_w)

    def _cruise_command(self, dt, v_target=None):
        """Accel-limited speed towards cruise with the stop_x cap. Returns (v, braking)."""
        x = self._pose[0]
        # the robot may be faster than the command (drive lag, weaker braking): plan with the
        # larger of the commanded and the measured speed
        v_meas = self._robot_v if self._robot_v is not None else 0.0
        v_eff = max(self.v_cmd, v_meas)
        dec = self.profile.dec
        extra = max(v_eff * v_eff - self.v_cmd * self.v_cmd, 0.0) / (2.0 * dec)
        x_pred = x + v_eff * self.brake_lookahead_s + extra
        target = self.v_cruise if v_target is None else v_target
        v_try = self.profile.step(self.v_cmd, target, dt)
        # discrete-time stop cap: x + v dt + v^2 / (2 dec) <= stop_x, so the robot centre never
        # passes stop_x even though the command is held for one control period
        dist = max(self.stop_x - x_pred, 0.0)
        v_cap = -dec * dt + math.sqrt((dec * dt) ** 2 + 2.0 * dec * dist)
        braking = v_cap <= v_try + 1e-12
        v = min(v_try, v_cap, self.v_limit, self.v_cruise)
        return max(v, 0.0), braking

    def _safety(self, now):
        """(reason, edge_dist) when a safety stop is needed, else (None, None)."""
        if self._pose is None:
            return "pose_lost", None
        edge = None
        if self._person is not None:
            edge = float(rect_circle_distance(self._pose[0], self._pose[1], self._pose[2],
                                              self.L, self.W, self._person.x, self._person.y,
                                              self.radius))
        wall = _rect_wall_clearance_scalar(self._pose[0], self._pose[1], self._pose[2], self.L,
                                           self.W, self.corr_w, self.right_extra)
        if wall < self.wall_stop:
            return "wall_margin", edge
        if self.wall_fix_timeout_s is not None:
            age = self.wall_fix_age(now)
            if age is None or age > self.wall_fix_timeout_s:
                return "pose_unverified", edge
        if not self.require_person:
            if self._person is not None and self._fresh(now):
                inside, _ = in_protected_zone(self._pose, (self._person.x, self._person.y),
                                              self.cfg)
                if inside:
                    return "protected_zone", edge
            return None, None
        if self._person is None:
            return "person_lost", None
        age = self._person_age(now)
        if age > self.lost_timeout:
            return "person_lost", edge
        if age > self.max_age:
            return "person_stale", edge
        inside, _ = in_protected_zone(self._pose, (self._person.x, self._person.y), self.cfg)
        if inside:
            return "protected_zone", edge
        return None, None

    def step(self, now, robot_pose, robot_v=None, person=None):
        """One control step. ``robot_pose`` = (x, y, yaw) in the corridor frame (or None),
        ``robot_v`` = measured forward speed (or None), ``person`` = ``PersonEstimate`` /
        (x, y, stamp) / None. Returns ``(Command, events)``; ``self.row`` = trial CSV row."""
        now = float(now)
        self._now = now
        if self.state == IDLE:
            self.row = None
            return Command(0.0, 0.0, False), []
        if self.ended:
            self.row = None
            self.v_cmd = self.w_cmd = 0.0
            if now - self.t_end < self.zero_tail_s:
                return Command(0.0, 0.0, True), []
            self.state = IDLE
            return Command(0.0, 0.0, False), []

        dt = 1.0 / self.rate if self._last_now is None else min(max(now - self._last_now, 0.0), 0.25)
        self._last_now = now
        self._pose = None if robot_pose is None else (float(robot_pose[0]), float(robot_pose[1]),
                                                      float(robot_pose[2]))
        self._robot_v = _f(robot_v)
        new_p = _person_tuple(person)
        if new_p is not None and new_p.stamp > now + self.future_stamp_tol:
            self.n_rejected_future += 1          # clock problem: never treat as fresh
            new_p = None
        elif new_p is not None and new_p.stamp < self.t_start + self.person_holdoff_s:
            self.n_rejected_early += 1           # measured before this trial started
            new_p = None
        if new_p is not None and (self._person is None or new_p.stamp > self._person.stamp):
            self._prev_person = self._person
            self._person = new_p
            self._p_hist.append((new_p.stamp, new_p.x))
            while len(self._p_hist) > 1 and self._p_hist[1][0] <= new_p.stamp - self.stopped_s:
                self._p_hist.pop(0)
        elif new_p is not None and new_p.stamp == self._person.stamp:
            self._person = new_p
        events = []
        events += self._crossings(now)
        if self._fresh(now):
            self._t_last_fresh = now
        if self.triggered:
            events += self._audio_events(now)

        ref_y = None
        w = 0.0
        v = 0.0
        s = self.state

        # ---------------------------------------------------------- timeouts
        if s not in (SAFETY_STOP, ABORT) and now - self.t_start > self.trial_timeout:
            events.append(self._ev(now, "abort", reason="timeout"))
            self.audio_stop()
            self._pending_outcome = ("timeout" if (self.is_catch or self.triggered or
                                                   not self.robot_started) else "no_trigger")
            self.state = s = ABORT
            self._stop_dec = self.profile.dec if self.profile else None

        # ---------------------------------------------------------- safety (robot moving)
        if s in MOVING_STATES and not self.is_catch and (s != STOP or self.v_cmd > 0.0):
            reason, edge = self._safety(now)
            if reason is not None:
                self.safety_reason = reason
                events.append(self._ev(now, "safety_stop", reason=reason, edge_dist=edge))
                self.audio_stop()
                self.state = s = SAFETY_STOP
                self._stop_dec = self.profile.dec_emergency
                self._pending_outcome = "safety_stop"

        # ---------------------------------------------------------- states
        if s == WAIT_PERSON:
            v, w = 0.0, 0.0
            if self.is_catch:
                if self._catch_finished(now):
                    self.v_cmd = self.w_cmd = 0.0
                    self._write_row(now, None)
                    return Command(0.0, 0.0, True), events + self._end_now(now, "catch_done")
            elif (not self.manual and self._pose is not None and self._fresh(now)
                  and self._person.x >= self.start_trigger_x):
                events += self._robot_start(now)
                s = self.state
            if s == WAIT_PERSON and self.require_person and \
                    now - self._t_last_fresh > self.lost_timeout:
                self.v_cmd = self.w_cmd = 0.0
                self._write_row(now, None)
                return Command(0.0, 0.0, True), events + self._end_now(
                    now, "timeout", abort_reason="timeout", detail="person_lost")

        if s == STOP and self._pose is None:
            # at rest / rolling out with a zero command and no pose (odometry gap): hold zero,
            # wait for rest and the end of the audio (no path following without a pose)
            self.v_cmd = self.w_cmd = 0.0
            if self._at_rest(now):
                if not self.stop_logged:
                    self.stop_logged = True
                    events.append(self._ev(now, "stop", robot_x=None))
                if self._audio_done(now):
                    self._write_row(now, None)
                    return Command(0.0, 0.0, True), events + self._finish(now, self._outcome())
            self._write_row(now, None)
            return Command(0.0, 0.0, True), events

        if s in MOVING_STATES:
            # walk over before the trigger: stop approaching, never play the message
            if (s == APPROACH and not self.triggered and self.halted is None
                    and self.require_person and self._person is not None and self._fresh(now)
                    and self._person.x >= self.max_person_x):
                self.halted = "person past trigger.max_person_x %.2f before the trigger" \
                    % self.max_person_x
                self._pending_outcome = "no_trigger"
                self.braking = True
                self.state = s = STOP
            if (s == APPROACH and not self.triggered and self.halted is None
                    and self.require_person and self._fresh(now) and self._person_stopped()):
                self.halted = ("person stopped at x %.2f (>= trigger.stopped_halt_x %.2f) before "
                               "the trigger" % (self._person.x, self.stopped_halt_x))
                self._pending_outcome = "no_trigger"
                self.braking = True
                self.state = s = STOP
            if self.halted is not None:
                v_target = 0.0
            else:
                v_target = None if s != STOP else min(self.v_cruise, self.v_cmd)
            v, braking = self._cruise_command(dt, v_target)
            if braking and not self.braking:
                self.braking = True
            if self.braking and s != STOP:
                if s == APPROACH:
                    self._pending_outcome = "no_trigger"
                self.state = s = STOP
            # triggers / transitions (not while braking for stop_x)
            if s == APPROACH and not self.manual and self._fresh(now):
                gap = self._gap()
                if gap is not None and gap <= self.trigger_gap:
                    events += self._trigger(now, "auto")
                    s = self.state
            if s == MESSAGE:
                events += self._maybe_shift(now)
                s = self.state
            if (self.triggered and not self.pass_completed and self._person is not None
                    and self._fresh(now) and self._pose[0] - self._person.x >= self.ahead_margin):
                events += self._pass_complete(now, "person")
                s = self.state
            elif (self.triggered and not self.pass_completed and not self.require_person
                  and self.shift_started and self._pose[0] >= self.woz_pass_x):
                events += self._pass_complete(now, "fixed_x")
                s = self.state
            if (self.pass_completed and not self.cleared and self.plan.x_return_end is not None
                    and self._pose[0] >= self.plan.x_return_end):
                self.cleared = True
                events.append(self._ev(now, "clear"))
            w, ref_y = self._track_w(v)
            if s == STOP and v <= 0.0:
                w = 0.0
            self.v_cmd, self.w_cmd = v, w
            if s == STOP and self._at_rest(now):
                if not self.stop_logged:
                    self.stop_logged = True
                    events.append(self._ev(now, "stop", robot_x=self._pose[0]))
                if self._audio_done(now):
                    self._write_row(now, ref_y)
                    return Command(0.0, 0.0, True), events + self._finish(now, self._outcome())

        if s in (SAFETY_STOP, ABORT):
            dec = self._stop_dec if self._stop_dec else (
                self.profile.dec_emergency if self.profile else 1.0)
            v = self.profile.step(self.v_cmd, 0.0, dt, dec) if self.profile else 0.0
            w = 0.0
            if self._pose is not None and v > 0.0:
                # while braking, turn the heading back towards parallel to the walls: a stop
                # during the lateral shift leaves the robot angled towards a wall and braking
                # straight on carries the leading corner into it (bench 2026-12-09: 0.011 m).
                # But straightening swings the inner front corner towards the person's side
                # (review 2026-12-09: 6-16 cm). So the turn fraction is chosen that keeps the
                # largest smallest clearance (wall and last known person) over the braking.
                w = self._brake_turn(v, dec)
            self.v_cmd, self.w_cmd = v, w
            if self.plan is not None and self._pose is not None:
                ref_y = float(self.plan.ref_y(self._pose[0]))
            if self._at_rest(now):
                self._write_row(now, ref_y)
                return Command(0.0, 0.0, True), events + self._finish(
                    now, self._pending_outcome or ("abort" if s == ABORT else "safety_stop"))

        if s == WAIT_PERSON:
            self.v_cmd = self.w_cmd = 0.0
        self._write_row(now, ref_y)
        return Command(self.v_cmd, self.w_cmd, True), events

    def _brake_turn(self, v, dec):
        """Yaw rate while braking from ``v`` at ``dec``: of the fractions BRAKE_TURN_FRACTIONS of
        the straightening rate ``-k_heading * yaw``, the one whose predicted braking path keeps
        the largest minimum of (wall clearance - wall stop distance) and (clearance to the last
        known person, standing still), each counted only up to BRAKE_TURN_SAFE_CLEARANCE. The
        actuation lag (``brake_lookahead_s``) is run first with the previous command. Ties go to
        the smaller fraction: with both clearances safe the robot brakes straight."""
        x0, y0, yaw0 = self._pose
        p = self._person
        dt = 0.05
        n_lag = int(round(self.brake_lookahead_s / dt))
        n = n_lag + int(math.ceil(v / max(dec, 1e-3) / dt)) + 1
        best_c, best_w = None, 0.0
        for f in BRAKE_TURN_FRACTIONS:
            x, y, yaw, vv = x0, y0, yaw0, v
            worst = float("inf")
            w_first = None
            for k in range(n):
                wf = f * max(-self.max_w, min(self.max_w, -self.k_heading * wrap_angle(yaw)))
                if w_first is None:
                    w_first = wf
                if k < n_lag:
                    w, vk = self.w_cmd, self.v_cmd
                else:
                    w, vk = wf, vv
                    vv = max(0.0, vv - dec * dt)
                yaw += w * dt
                x += vk * math.cos(yaw) * dt
                y += vk * math.sin(yaw) * dt
                c = _rect_wall_clearance_scalar(x, y, yaw, self.L, self.W, self.corr_w,
                                                self.right_extra) - self.wall_stop
                if p is not None:
                    c = min(c, float(rect_circle_distance(x, y, yaw, self.L, self.W, p.x, p.y,
                                                          self.radius)))
                worst = min(worst, c)
            worst = min(worst, BRAKE_TURN_SAFE_CLEARANCE)
            if best_c is None or worst > best_c + 1e-3:
                best_c, best_w = worst, w_first
        return best_w

    def _person_stopped(self):
        """Person at/after ``trigger.stopped_halt_x`` whose speed over the last
        ``trigger.stopped_s`` is below ``trigger.stopped_speed`` (False while unknown)."""
        p = self._person
        if self.stopped_halt_x is None or p is None or p.x < self.stopped_halt_x:
            return False
        if not self._p_hist or self.stopped_s <= 0.0:
            return False
        t_ref, x_ref = self._p_hist[0]
        if p.stamp - t_ref < self.stopped_s - 1e-9:
            return False                          # not observed for a whole window yet
        return (p.x - x_ref) / (p.stamp - t_ref) < self.stopped_speed

    def _outcome(self):
        return ("completed" if self.pass_completed else
                "incomplete" if self.triggered else "no_trigger")

    def _catch_finished(self, now):
        """Catch trial end: the person crossed goal_x, or has stayed (fresh estimates) within
        catch_end_margin of it for catch_settle_s (participant standing at the goal line)."""
        p = self._person
        if p is None:
            return False
        if p.x >= self.goal_x:
            return True
        if p.x >= self.goal_x - self.catch_end_margin and self._fresh(now):
            if self._t_catch_zone is None:
                self._t_catch_zone = now
            return now - self._t_catch_zone >= self.catch_settle_s - 1e-9
        if p.x < self.goal_x - self.catch_end_margin:
            self._t_catch_zone = None
        return False

    # ================================================================== logging
    def _write_row(self, now, ref_y):
        p = self._person
        pose = self._pose
        edge = gap = None
        if p is not None and pose is not None:
            gap = p.x - pose[0]
            edge = float(rect_circle_distance(pose[0], pose[1], pose[2], self.L, self.W,
                                              p.x, p.y, self.radius))
            if not self.is_catch and self.robot_started:
                self.min_edge_dist = edge if self.min_edge_dist is None else \
                    min(self.min_edge_dist, edge)
        if ref_y is None and self.plan is not None and pose is not None and not self.is_catch:
            ref_y = float(self.plan.ref_y(pose[0]))
        self.row = {
            "t_trial": now - self.t_start,
            "t_ros": now,
            "state": self.state,
            "robot_x": None if pose is None else pose[0],
            "robot_y": None if pose is None else pose[1],
            "robot_yaw": None if pose is None else pose[2],
            "robot_v": self._robot_v,
            "cmd_v": self.v_cmd,
            "cmd_w": self.w_cmd,
            "ref_y": ref_y,
            "person_x": None if p is None else p.x,
            "person_y": None if p is None else p.y,
            "person_age": self._person_age(now),
            "gap_along": gap,
            "edge_dist": edge,
        }

    def state_message(self, now=None):
        """``/hri/state`` payload: state, trial_id, robot [x, y, yaw, v], person [x, y, age]."""
        now = self._now if now is None else float(now)
        pose = self._pose
        p = self._person
        return {
            "state": self.state,
            "trial_id": self.trial_id,
            "robot": None if pose is None else [pose[0], pose[1], pose[2], self._robot_v],
            "person": None if p is None else [p.x, p.y, max(0.0, now - p.stamp)],
        }
