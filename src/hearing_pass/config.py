"""Load, override and validate the experiment configuration (``config/experiment.yaml``).

Usage::

    from hearing_pass.config import load_config, parse_set_args, validate
    cfg = load_config()                                   # repo config/experiment.yaml
    cfg = load_config(overrides={"robot.v_robot": 0.7})   # dotted-key overrides
    cfg = load_config(overrides=parse_set_args(["robot.v_robot=0.7", "trigger.mode=manual"]))
    warnings = validate(cfg)                              # raises ConfigError if unusable
    v = cfg.get_path("robot.v_robot")

``load_config`` does not validate (simulations may legitimately exceed the real robot's limits);
call ``validate(cfg)`` / ``validate(cfg, allow_over_limit=True)`` explicitly, or pass
``check=True``. Unknown override keys are an error (a typo in ``--set`` must not be ignored).
"""
from __future__ import annotations

import copy
import math
import os

import yaml

from . import conventions as conv

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
DEFAULT_CONFIG_PATH = os.path.join(REPO_ROOT, "config", "experiment.yaml")

_MISSING = object()
_MISSING_SENTINEL = object()


class ConfigError(ValueError):
    """Raised for an unusable configuration or a bad override."""


class Config(dict):
    """Nested dict of the configuration with dotted-path access.

    ``cfg.get_path("robot.v_robot")``, ``cfg.set_path("robot.v_robot", 0.7)``.
    Sections are plain dicts. ``cfg.path`` is the YAML file it was loaded from (or None).
    """

    def __init__(self, *args, **kwargs):
        super(Config, self).__init__(*args, **kwargs)
        self.path = None

    def get_path(self, dotted: str, default=_MISSING):
        node = self
        for key in str(dotted).split("."):
            if isinstance(node, dict) and key in node:
                node = node[key]
            else:
                if default is _MISSING:
                    raise KeyError("config key not found: %s" % dotted)
                return default
        return node

    def has_path(self, dotted: str) -> bool:
        return self.get_path(dotted, _MISSING_SENTINEL) is not _MISSING_SENTINEL

    def set_path(self, dotted: str, value, create: bool = False) -> None:
        keys = str(dotted).split(".")
        node = self
        for i, key in enumerate(keys[:-1]):
            if key not in node or not isinstance(node[key], dict):
                if not create:
                    raise KeyError("config key not found: %s" % ".".join(keys[: i + 1]))
                node[key] = {}
            node = node[key]
        if keys[-1] not in node and not create:
            raise KeyError("config key not found: %s" % dotted)
        node[keys[-1]] = value

    def copy(self) -> "Config":
        new = Config(copy.deepcopy(dict(self)))
        new.path = self.path
        return new

    def to_dict(self) -> dict:
        """Deep plain-dict copy (safe for ``yaml.safe_dump`` and ``json.dumps``)."""
        return _plain(self)



def _plain(obj):
    if isinstance(obj, dict):
        return {str(k): _plain(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_plain(v) for v in obj]
    return obj


def parse_value(text: str):
    """YAML-typed value of a ``--set`` right-hand side: ``'1.2'`` -> 1.2, ``'true'`` -> True,
    ``'manual'`` -> ``'manual'``, ``'[1, 2]'`` -> [1, 2], ``''`` -> ``''``."""
    if text is None:
        return None
    s = str(text)
    if s.strip() == "":
        return ""
    try:
        return yaml.safe_load(s)
    except yaml.YAMLError:
        return s


def parse_set_args(items) -> dict:
    """``["robot.v_robot=1.2", "trigger.mode=manual"]`` -> ``{"robot.v_robot": 1.2, ...}``.

    Accepts None / an empty list. Items may also be given as ``--set=a.b=1`` or ``a.b = 1``.
    """
    out = {}
    for item in items or []:
        s = str(item).strip()
        if s.startswith("--set="):
            s = s[len("--set="):]
        if "=" not in s:
            raise ConfigError("override %r must look like section.key=value" % (item,))
        key, value = s.split("=", 1)
        key = key.strip()
        if not key or key.startswith(".") or key.endswith(".") or ".." in key:
            raise ConfigError("bad override key in %r" % (item,))
        out[key] = parse_value(value.strip())
    return out


def flatten(d: dict, prefix: str = "") -> dict:
    """``{"robot": {"v_robot": 1}}`` -> ``{"robot.v_robot": 1}`` (leaves are non-dicts)."""
    out = {}
    for k, v in d.items():
        key = "%s.%s" % (prefix, k) if prefix else str(k)
        if isinstance(v, dict) and v:
            out.update(flatten(v, key))
        else:
            out[key] = v
    return out


def _normalise_overrides(overrides) -> dict:
    if overrides is None:
        return {}
    if isinstance(overrides, (list, tuple)):
        return parse_set_args(overrides)
    if not isinstance(overrides, dict):
        raise ConfigError("overrides must be a dict or a list of 'a.b=value' strings")
    flat = {}
    for k, v in overrides.items():
        if "." not in str(k) and isinstance(v, dict):
            flat.update(flatten(v, str(k)))   # nested form {"robot": {"v_robot": 1.2}}
        else:
            flat[str(k)] = v
    return flat


def _coerce(old, new, key):
    """Keep the type of the existing value where that is unambiguous."""
    if isinstance(old, bool) or isinstance(new, bool):
        return new
    if isinstance(old, float) and isinstance(new, int):
        return float(new)
    if isinstance(old, (int, float)) and isinstance(new, str):
        try:
            return float(new) if isinstance(old, float) else int(new)
        except ValueError:
            return new  # e.g. a numeric option that also allows a keyword; validate() decides
    return new


def apply_overrides(cfg: Config, overrides, allow_new: bool = False) -> Config:
    """Return a copy of ``cfg`` with the overrides applied.

    ``overrides``: ``{"robot.v_robot": 1.2}``, nested ``{"robot": {"v_robot": 1.2}}``, or a list
    of ``"a.b=value"`` strings. Unknown keys raise ConfigError unless ``allow_new``.
    """
    new = cfg.copy() if isinstance(cfg, Config) else Config(copy.deepcopy(dict(cfg)))
    for key, value in _normalise_overrides(overrides).items():
        old = new.get_path(key, _MISSING_SENTINEL)
        if old is _MISSING_SENTINEL:
            if not allow_new:
                raise ConfigError("unknown config key in override: %s" % key)
            new.set_path(key, value, create=True)
            continue
        if isinstance(old, dict) and not isinstance(value, dict):
            raise ConfigError("override %s replaces a whole section with a value" % key)
        new.set_path(key, _coerce(old, value, key))
    return new


def load_config(path=None, overrides=None, check: bool = False,
                allow_over_limit: bool = False) -> Config:
    """Load ``path`` (default: repo ``config/experiment.yaml``) and apply ``overrides``.

    With ``check=True`` also run ``validate`` (raises ConfigError).
    """
    p = os.path.abspath(path) if path else DEFAULT_CONFIG_PATH
    if not os.path.isfile(p):
        raise ConfigError("config file not found: %s" % p)
    with open(p, "r") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ConfigError("config file %s does not contain a mapping" % p)
    cfg = Config(data)
    cfg.path = p
    if overrides:
        cfg = apply_overrides(cfg, overrides)
        cfg.path = p
    if check:
        validate(cfg, allow_over_limit=allow_over_limit)
    return cfg


def get(cfg, dotted: str, default=_MISSING):
    """``get_path`` that also works on a plain nested dict."""
    if isinstance(cfg, Config):
        return cfg.get_path(dotted, default)
    node = cfg
    for key in dotted.split("."):
        if isinstance(node, dict) and key in node:
            node = node[key]
        else:
            if default is _MISSING:
                raise KeyError("config key not found: %s" % dotted)
            return default
    return node


# --------------------------------------------------------------------------- validation

_REQUIRED_NUMBERS = [
    # key, must be > 0 (True) or >= 0 (False)
    ("corridor.width", True), ("corridor.length", True), ("corridor.behind", False),
    ("corridor.goal_x", None), ("corridor.start_x", None),
    ("robot.length", True), ("robot.width", True), ("robot.start_x", None),
    ("robot.start_y", None), ("robot.v_robot", True), ("robot.v_robot_limit", True),
    ("robot.acc_v", True), ("robot.dec_v", True), ("robot.dec_emergency", True),
    ("robot.offset", True), ("robot.shift_duration", True), ("robot.return_duration", True),
    ("robot.ahead_margin", True), ("robot.stop_x", None), ("robot.wall_margin_min", False),
    ("robot.max_w", True), ("robot.control_rate", True), ("robot.actuation_lag_s", False),
    ("trigger.start_trigger_x", None), ("trigger.trigger_gap", True),
    ("trigger.person_lost_timeout_s", True), ("trigger.trial_timeout_s", True),
    ("safety.front", False), ("safety.side", False), ("safety.rear", False),
    ("safety.max_person_age_s", True),
    ("person.radius", True),
]


def _is_number(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def corridor_x_range(cfg):
    """(x_begin, x_end) of the usable corridor: ``[-behind, length - behind]``."""
    behind = float(get(cfg, "corridor.behind"))
    return -behind, float(get(cfg, "corridor.length")) - behind


def swept_wall_clearance(cfg, n: int = 400) -> float:
    """Smallest robot-wall gap along the pre-defined path (shift, hold, return), with the robot
    heading following the path (yaw = atan(dy/dx)). Pure geometry, independent of timing."""
    import numpy as np                     # local imports: profiles/geometry import this module
    from .geometry import rect_wall_clearance
    from .profiles import PassPlan

    rx = float(get(cfg, "corridor.right_extra", 0.0) or 0.0)
    worst = None
    for side in ("L", "R"):
        plan = PassPlan.from_config(cfg, side)
        plan.begin_shift(0.0)
        plan.begin_return(plan.x_shift_end)
        xs = np.linspace(0.0, plan.x_return_end, n)
        y, dy = plan.ref(xs)
        if side == "R":
            y = y + rx / 2.0               # asymmetric corridor: shift into the symmetric frame
        c = rect_wall_clearance(xs, y, np.arctan(dy), float(get(cfg, "robot.length")),
                                float(get(cfg, "robot.width")),
                                float(get(cfg, "corridor.width")) + (rx if side == "R" else 0.0))
        m = float(np.min(c))
        worst = m if worst is None else min(worst, m)
    return worst


def validate(cfg, allow_over_limit: bool = False):
    """Check that ``cfg`` describes a usable, safe experiment.

    Raises ConfigError listing every problem found. Returns a list of warning strings
    (things that are legal but worth reading, e.g. the robot not being faster than the
    simulated person). ``allow_over_limit=True`` turns ``v_robot > v_robot_limit`` into a
    warning (simulation only; the pass controller must never set it on the robot).
    """
    errors = []
    warnings = []

    def num(key):
        return float(get(cfg, key))

    for key, positive in _REQUIRED_NUMBERS:
        v = get(cfg, key, _MISSING_SENTINEL)
        if v is _MISSING_SENTINEL:
            errors.append("missing key %s" % key)
        elif not _is_number(v):
            errors.append("%s must be a number, got %r" % (key, v))
        elif positive is True and v <= 0:
            errors.append("%s must be > 0, got %r" % (key, v))
        elif positive is False and v < 0:
            errors.append("%s must be >= 0, got %r" % (key, v))
    if errors:
        raise ConfigError("invalid config:\n  - " + "\n  - ".join(errors))

    width = num("corridor.width")
    half = width / 2.0
    x_begin, x_end = corridor_x_range(cfg)
    r_len, r_wid = num("robot.length"), num("robot.width")
    offset = num("robot.offset")
    radius = num("person.radius")

    # Lateral geometry at the pass offset.
    if offset + r_wid / 2.0 > half:
        errors.append("robot outside the corridor at the pass offset: offset %.3f + width/2 %.3f "
                      "> corridor half width %.3f" % (offset, r_wid / 2.0, half))
    wall_gap = half - offset - r_wid / 2.0
    if wall_gap < num("robot.wall_margin_min"):
        errors.append("robot-wall gap at offset is %.3f m < robot.wall_margin_min %.3f m "
                      "(corridor.width %.3f, robot.offset %.3f, robot.width %.3f)"
                      % (wall_gap, num("robot.wall_margin_min"), width, offset, r_wid))
    right_extra = float(get(cfg, "corridor.right_extra", 0.0) or 0.0)
    off_r = get(cfg, "robot.offset_right", None)
    if right_extra < 0.0 or right_extra > 0.5:
        errors.append("corridor.right_extra must be in [0, 0.5] m, got %r" % right_extra)
    if off_r is not None:
        gap_r = half + right_extra - float(off_r) - r_wid / 2.0
        if gap_r < num("robot.wall_margin_min"):
            errors.append("robot-wall gap at robot.offset_right is %.3f m < robot.wall_margin_min "
                          "%.3f m (corridor.width %.3f + right_extra %.3f, offset_right %.3f)"
                          % (gap_r, num("robot.wall_margin_min"), width, right_extra,
                             float(off_r), ))
    if abs(num("robot.start_y")) + r_wid / 2.0 > half:
        errors.append("robot start pose outside the corridor (robot.start_y)")
    if radius > half:
        errors.append("person.radius %.3f is wider than half the corridor %.3f" % (radius, half))

    # Speeds.
    v, v_lim = num("robot.v_robot"), num("robot.v_robot_limit")
    if v > v_lim + 1e-12:
        msg = "robot.v_robot %.3f > robot.v_robot_limit %.3f" % (v, v_lim)
        if allow_over_limit:
            warnings.append(msg + " (allowed: allow_over_limit=True, simulation only)")
        else:
            errors.append(msg)

    # Longitudinal layout.
    start_x, goal_x = num("corridor.start_x"), num("corridor.goal_x")
    stop_x, r_start = num("robot.stop_x"), num("robot.start_x")
    trig_x = num("trigger.start_trigger_x")
    if start_x < x_begin or start_x > x_end:
        errors.append("corridor.start_x %.3f outside the corridor [%.3f, %.3f]"
                      % (start_x, x_begin, x_end))
    if abs(start_x) > 1e-9:
        warnings.append("corridor.start_x is %.3f; the corridor frame puts the start line at x = 0"
                        % start_x)
    if goal_x > x_end:
        errors.append("corridor.goal_x %.3f beyond the corridor end %.3f (length - behind)"
                      % (goal_x, x_end))
    if goal_x <= start_x:
        errors.append("corridor.goal_x %.3f must be beyond corridor.start_x %.3f" % (goal_x, start_x))
    if r_start - r_len / 2.0 < x_begin - 1e-9:
        errors.append("robot start (rear at %.3f) behind the corridor begin %.3f"
                      % (r_start - r_len / 2.0, x_begin))
    if stop_x + r_len / 2.0 > x_end + 1e-9:
        errors.append("robot.stop_x %.3f beyond the corridor end: robot front at %.3f > %.3f"
                      % (stop_x, stop_x + r_len / 2.0, x_end))
    if stop_x <= r_start:
        errors.append("robot.stop_x %.3f must be ahead of robot.start_x %.3f" % (stop_x, r_start))
    if not (start_x <= trig_x <= goal_x):
        errors.append("trigger.start_trigger_x %.3f outside the walk [%.3f, %.3f]"
                      % (trig_x, start_x, goal_x))
    h0 = trig_x - r_start
    if h0 <= num("trigger.trigger_gap"):
        warnings.append("person is only %.2f m ahead of the robot at robot start, <= trigger_gap "
                        "%.2f: the message fires immediately" % (h0, num("trigger.trigger_gap")))
    if r_start + r_len / 2.0 > trig_x - radius:
        errors.append("robot start overlaps the person at the start trigger")

    # Options.
    mode = get(cfg, "trigger.mode", "auto")
    if mode not in conv.TRIGGER_MODES:
        errors.append("trigger.mode must be one of %s, got %r" % (conv.TRIGGER_MODES, mode))
    ss = get(cfg, "trigger.shift_start", "message_end")
    if not (ss in conv.SHIFT_START_OPTIONS or (_is_number(ss) and ss >= 0)):
        errors.append("trigger.shift_start must be one of %s or a number >= 0, got %r"
                      % (conv.SHIFT_START_OPTIONS, ss))
    am = get(cfg, "audio.mode", "log")
    if am not in conv.AUDIO_MODES:
        errors.append("audio.mode must be one of %s, got %r" % (conv.AUDIO_MODES, am))
    rport = get(cfg, "audio.remote_port", 5577)
    if not (_is_number(rport) and float(rport) == int(rport) and 1 <= int(rport) <= 65535):
        errors.append("audio.remote_port must be a TCP port 1..65535, got %r" % (rport,))
    rlat = get(cfg, "audio.remote_latency_s", 0.0)
    if not (_is_number(rlat) and 0.0 <= rlat <= 2.0):
        errors.append("audio.remote_latency_s must be in [0, 2] s, got %r" % (rlat,))
    ps = get(cfg, "robot_pose.source", "odom")
    if ps not in conv.ROBOT_POSE_SOURCES:
        errors.append("robot_pose.source must be one of %s, got %r" % (conv.ROBOT_POSE_SOURCES, ps))
    aps = get(cfg, "analysis.person_source", "camera")
    if aps not in conv.PERSON_SOURCES:
        errors.append("analysis.person_source must be one of %s, got %r" % (conv.PERSON_SOURCES, aps))
    b1w = get(cfg, "analysis.b1_window_s", 1.5)
    if not _is_number(b1w) or b1w <= 0:
        errors.append("analysis.b1_window_s must be > 0, got %r" % (b1w,))

    if errors:
        raise ConfigError("invalid config:\n  - " + "\n  - ".join(errors))

    # Warnings (legal, but the team should know).
    person_gap = offset - r_wid / 2.0 - radius
    side_zone = num("safety.side")
    if person_gap < side_zone:
        warnings.append("a person on the centre line is %.3f m from the robot side at the pass "
                        "offset, inside safety.side %.3f m: the pass needs the person to move "
                        "over by >= %.3f m first" % (person_gap, side_zone, side_zone - person_gap))
    swept = swept_wall_clearance(cfg)
    if swept < num("robot.wall_margin_min"):
        warnings.append("robot corners come within %.3f m of a wall during the min-jerk shift / "
                        "return (heading swing; static gap at offset %.3f m) < robot.wall_margin_min "
                        "%.3f: consider a longer robot.shift_duration / return_duration or a smaller "
                        "offset" % (swept, wall_gap, num("robot.wall_margin_min")))
    # the controller's own path follower (turn rate clipped to max_w) with the drive's actuation
    # lag (MODEL ESTIMATE): below the controller's wall_margin stop threshold every pass would end
    # in a wall_margin safety stop (or wall contact) -> refused; below wall_margin_min -> warning
    from .trial_logic import WALL_STOP_FRACTION, follower_wall_clearance  # local: circular
    lag = get(cfg, "robot.actuation_lag_s", 0.0)
    lag = float(lag) if _is_number(lag) and lag > 0 else 0.0
    tracked = min(follower_wall_clearance(cfg, lag_s=lag, side="L"),
                  follower_wall_clearance(cfg, lag_s=lag, side="R"))
    margin = num("robot.wall_margin_min")
    sharp = ("with the path follower (robot.max_w %.2f rad/s) and robot.actuation_lag_s %.2f s "
             "the robot corners come within %.3f m of a wall during the shift / return (static "
             "gap at offset %.3f m; MODEL ESTIMATE)" % (num("robot.max_w"), lag, tracked,
                                                         wall_gap))
    fix = ("lengthen robot.shift_duration and robot.return_duration (the path length is "
           "robot.v_robot x duration: a slower robot needs longer durations) or reduce "
           "robot.offset")
    if tracked < WALL_STOP_FRACTION * margin:
        raise ConfigError("invalid config:\n  - the pass path is too sharp for the robot: %s, "
                          "below the controller's wall_margin stop at %.3f m (%.2f x "
                          "robot.wall_margin_min): %s" % (sharp, WALL_STOP_FRACTION * margin,
                                                          WALL_STOP_FRACTION, fix))
    if tracked < margin:
        warnings.append("%s < robot.wall_margin_min %.3f: %s" % (sharp, margin, fix))
    v_h = get(cfg, "person_sim.v_h", None)
    if _is_number(v_h) and v <= v_h:
        warnings.append("robot.v_robot %.2f <= person_sim.v_h %.2f: a person walking at that speed "
                        "is never overtaken (outcome no_trigger / incomplete)" % (v, v_h))
    lhw = get(cfg, "analysis.lane_half_width", None)
    if _is_number(lhw) and abs(lhw - r_wid / 2.0) > 1e-6:
        warnings.append("analysis.lane_half_width %.3f differs from robot.width/2 %.3f"
                        % (lhw, r_wid / 2.0))
    return warnings
