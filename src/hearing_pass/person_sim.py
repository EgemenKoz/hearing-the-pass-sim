"""SIM-ONLY reactive kinematic person (task T5): ROS-free logic of ``scripts/person_model.py``.

Everything here is an ILLUSTRATIVE ASSUMPTION for rehearsing the experiment in Gazebo and for
testing the pipeline. None of these numbers describe real people; nothing produced with this
module is a result. Outputs made with it are SYNTHETIC.

Model (corridor frame, docs/INTERFACES.md section 1):

- The person stands at ``person_sim.start_x / start_y`` until ``start_walking(t)``; then walks in
  +x at ``v_h`` drawn once per trial from N(``v_h``, ``v_h_sd``). The walk ends (the person stops)
  at ``end_x`` (default ``corridor.goal_x``: the participant stops at the goal line).
- Lateral sway: an Ornstein-Uhlenbeck process (stationary sd ``noise_y_sd``, correlation time
  ``sway_tau_s``) that starts at 0 when the walk starts. It is drawn on a fixed time grid from
  the trial seed, so a trajectory is a deterministic function of (seed, walk start, message
  onset) and does not depend on the rate at which it is sampled.
- On ``message_onset`` the person reacts after a latency drawn from N(``latency_mean_s``,
  ``latency_sd_s``) (clipped at 0) with a minimum-jerk lateral shift over ``shift_duration_s``.
  Size: N(``response.<msg>.mean``, ``response.<msg>.sd``) (clipped at 0, and so that the person
  stays inside the corridor). Direction per message (``response.<msg>.direction``):
  ``away`` = away from the robot's pass side (I), ``as_told`` = as instructed (A: also away),
  ``random`` = left or right with p = 0.5 (P). With probability ``p_wrong_side`` the direction
  is flipped. With probability ``p_slow_down`` the person also slows to
  ``slow_down_factor * v_h`` (minimum-jerk over ``shift_duration_s``) and keeps that speed.
- Test mode ``step_into_path``: instead of the shift above, the person moves laterally onto the
  robot's pass lane (``side_sign * robot.offset``) and slows to ``step_speed_factor * v_h``
  (default 0 = stops). It starts ``latency`` after the message onset or, if ``step_at_x`` is set,
  when the person reaches ``step_at_x`` (whichever comes first; this also works when the robot
  never triggers a message). Used to check that the controller's safety layer stops the robot.

All random numbers of a trial are drawn at construction from ``numpy.random.RandomState(seed)``
in a fixed order (the legacy RandomState stream is frozen across numpy versions, so a seed gives
the same trial on the laptop and on the robot's numpy 1.17). ``trial_seed(trial_id, seed_base)``
derives the seed from the trial id.

Usage::

    from hearing_pass.config import load_config
    from hearing_pass.person_sim import person_params, PersonSim, trial_seed
    cfg = load_config()
    p = person_params(cfg, {"person_sim.v_h": 0.9, "person_sim.mode": "step_into_path"})
    sim = PersonSim(p, trial_seed("P003_B1_T04"), message="I", side="R")
    sim.start_walking(t=10.0)
    sim.on_message_onset(t=14.2)          # message/side default to the trial's
    x, y, vx, vy = sim.state(15.0)
    if sim.response_due(15.0): ev = sim.response_event()
"""
from __future__ import annotations

import copy
import math
import zlib

import numpy as np

from . import conventions as conv
from .config import ConfigError, Config, apply_overrides, flatten, get

MODES = ("normal", "step_into_path")
DIRECTION_RULES = ("away", "as_told", "random")

# SIM-ONLY knobs that are not (yet) in config/experiment.yaml. They can be set per trial with
# the same override mechanism as config keys ("person_sim.mode": "step_into_path", or the bare
# key "mode"). Illustrative assumptions, not measurements.
EXTRA_DEFAULTS = {
    "mode": "normal",           # normal | step_into_path
    "start_delay_s": 1.0,       # person starts walking this long after the trial_start event
    "end_x": None,              # the person stops here (None -> corridor.goal_x)
    "sway_tau_s": 1.0,          # correlation time of the lateral sway (s)
    "step_speed_factor": 0.0,   # step_into_path: speed after stepping in, fraction of v_h
    "step_at_x": None,          # step_into_path: also step in when the person reaches this x
    "seed": None,               # fixed seed for the trial (None -> trial_seed(trial_id, base))
    "wall_margin": 0.02,        # keep the person's edge at least this far from a wall (m)
    "grid_dt": 0.02,            # time grid of the sway process (s)
    "horizon_s": 120.0,         # sway is drawn for this long after the walk start (then held)
}

V_H_MIN = 0.1   # drawn walking speeds are clipped to at least this (m/s)

_PERSON_SIM_KEYS = ("v_h", "v_h_sd", "start_x", "start_y", "noise_y_sd", "latency_mean_s",
                    "latency_sd_s", "response", "shift_duration_s", "p_wrong_side", "p_slow_down",
                    "slow_down_factor")


def trial_seed(trial_id, seed_base=0) -> int:
    """Deterministic 32-bit seed for a trial: crc32 of the trial id plus ``seed_base``."""
    crc = zlib.crc32(str(trial_id).encode("utf-8")) & 0xFFFFFFFF
    return int((crc + 1000003 * int(seed_base)) % (2 ** 32))


# Arguments of launch/experiment_sim.launch that mirror config values (roslaunch cannot read
# YAML). make_corridor.py fills them in the generated *_from_config.launch wrapper from this
# table, person_model.py checks the running limiter and the robot spawn against it, and a test
# compares the launch file's own defaults with the config. robot_yaw is always 0 (facing +x).
SIM_LAUNCH_FROM_CONFIG = (
    ("robot_x", "robot.start_x"),
    ("robot_y", "robot.start_y"),
    ("max_v", "robot.v_robot_limit"),   # cmd_vel_limiter top speed
    ("acc_v", "robot.acc_v"),           # cmd_vel_limiter acceleration
    ("dec_v", "robot.dec_emergency"),   # the controller's emergency braking must not be clipped
    ("max_w", "robot.max_w"),           # cmd_vel_limiter turn rate
)
LIMITER_ARGS = ("max_v", "acc_v", "dec_v", "max_w")
SPAWN_TOL_M = 0.10


def sim_launch_values(cfg):
    """``[(launch arg, value from the config), ...]`` in the order of SIM_LAUNCH_FROM_CONFIG."""
    return [(arg, float(get(cfg, key))) for arg, key in SIM_LAUNCH_FROM_CONFIG]


def sim_setup_mismatches(cfg, robot_xy=None, limiter=None, spawn_tol=SPAWN_TOL_M, rel_tol=1e-6):
    """Differences between the running simulation and the config (list of messages, [] = ok).

    ``robot_xy``: the robot's (x, y) in the corridor frame at spawn, or None (not checked).
    ``limiter``: the cmd_vel_limiter parameters ``{"max_v": .., "acc_v": .., "dec_v": ..,
    "max_w": ..}`` (missing keys are not checked), or None (not checked). Values may be strings.
    """
    expected = dict(sim_launch_values(cfg))
    keys = dict(SIM_LAUNCH_FROM_CONFIG)
    out = []
    if robot_xy is not None:
        sx, sy = expected["robot_x"], expected["robot_y"]
        d = math.hypot(float(robot_xy[0]) - sx, float(robot_xy[1]) - sy)
        if d > spawn_tol:
            out.append("robot spawned at (%.2f, %.2f), %.2f m from robot.start_x/y = (%.2f, %.2f)"
                       % (float(robot_xy[0]), float(robot_xy[1]), d, sx, sy))
    if limiter:
        for arg in LIMITER_ARGS:
            if arg not in limiter or limiter[arg] in (None, ""):
                continue
            want = expected[arg]
            try:
                have = float(limiter[arg])
            except (TypeError, ValueError):
                out.append("cmd_vel_limiter %s = %r is not a number (config %s = %g)"
                           % (arg, limiter[arg], keys[arg], want))
                continue
            if abs(have - want) > rel_tol * max(1.0, abs(want)):
                note = ""
                if arg == "max_v" and have < want:
                    note = " (the sim robot is capped below the controller's limit)"
                out.append("cmd_vel_limiter %s = %g but config %s = %g%s"
                           % (arg, have, keys[arg], want, note))
    return out


def _strip_prefix(key):
    k = str(key)
    if k.startswith("person_sim."):
        return k[len("person_sim."):]
    return k


def split_overrides(overrides):
    """Split person overrides into (config overrides, extra knobs).

    ``overrides``: dict (flat dotted keys or nested) or None. Keys may be full config keys
    (``person_sim.v_h``, ``robot.offset``, ``person_sim.response.I.mean``), bare person_sim keys
    (``v_h``, ``response.I.mean``) or extra knobs (``mode``, ``person_sim.mode``, ...).
    Returns ``(cfg_overrides, extras)`` with ``cfg_overrides`` as flat dotted config keys.
    """
    if not overrides:
        return {}, {}
    if not isinstance(overrides, dict):
        raise ConfigError("person overrides must be a dict, got %r" % (overrides,))
    flat = {}
    for k, v in overrides.items():
        if isinstance(v, dict) and v and "." not in str(k):
            flat.update(flatten(v, str(k)))
        else:
            flat[str(k)] = v
    cfg_over, extras = {}, {}
    for k, v in flat.items():
        bare = _strip_prefix(k)
        if bare in EXTRA_DEFAULTS:
            extras[bare] = v
        elif k.split(".")[0] in _PERSON_SIM_KEYS:
            cfg_over["person_sim." + k] = v
        else:
            cfg_over[k] = v
    return cfg_over, extras


def person_params(cfg, overrides=None, ignore_unknown=False) -> dict:
    """Resolved parameters of the simulated person (plain dict) from the config + overrides.

    Unknown config keys raise ConfigError unless ``ignore_unknown`` (then they are skipped and
    listed in ``params["ignored_overrides"]``).
    """
    cfg_over, extras = split_overrides(overrides)
    ignored = []
    if cfg_over:
        base = cfg if isinstance(cfg, Config) else Config(copy.deepcopy(dict(cfg)))
        if ignore_unknown:
            ok = {}
            for k, v in cfg_over.items():
                if base.has_path(k):
                    ok[k] = v
                else:
                    ignored.append(k)
            cfg_over = ok
        cfg = apply_overrides(base, cfg_over)
    ps = get(cfg, "person_sim")
    p = {k: copy.deepcopy(ps[k]) for k in _PERSON_SIM_KEYS}
    for k in _PERSON_SIM_KEYS:
        if k != "response":
            p[k] = float(p[k])
    resp = {}
    for m in conv.MESSAGES:
        r = dict(p["response"][m])
        direction = str(r.get("direction", "away"))
        if direction not in DIRECTION_RULES:
            raise ConfigError("person_sim.response.%s.direction must be one of %s, got %r"
                              % (m, DIRECTION_RULES, direction))
        resp[m] = {"direction": direction, "mean": float(r["mean"]), "sd": float(r["sd"])}
    p["response"] = resp
    p.update(copy.deepcopy(EXTRA_DEFAULTS))
    p.update(extras)
    if p["mode"] not in MODES:
        raise ConfigError("person mode must be one of %s, got %r" % (MODES, p["mode"]))
    p["radius"] = float(get(cfg, "person.radius"))
    p["corridor_width"] = float(get(cfg, "corridor.width"))
    p["offset"] = float(get(cfg, "robot.offset"))
    if p["end_x"] is None:
        p["end_x"] = float(get(cfg, "corridor.goal_x"))
    for k in ("start_delay_s", "end_x", "sway_tau_s", "step_speed_factor", "wall_margin",
              "grid_dt", "horizon_s"):
        p[k] = float(p[k])
    if p["step_at_x"] is not None:
        p["step_at_x"] = float(p["step_at_x"])
    if p["seed"] is not None:
        p["seed"] = int(p["seed"])
    for k in ("v_h_sd", "noise_y_sd", "latency_sd_s", "shift_duration_s", "grid_dt", "sway_tau_s"):
        if p[k] < 0 or (k in ("shift_duration_s", "grid_dt", "sway_tau_s") and p[k] <= 0):
            raise ConfigError("person_sim %s must be %s 0, got %r"
                              % (k, ">" if k in ("shift_duration_s", "grid_dt", "sway_tau_s")
                                 else ">=", p[k]))
    for k in ("p_wrong_side", "p_slow_down"):
        if not 0.0 <= p[k] <= 1.0:
            raise ConfigError("person_sim.%s must be in [0, 1], got %r" % (k, p[k]))
    if not 0.0 <= p["slow_down_factor"] <= 1.0 or not 0.0 <= p["step_speed_factor"] <= 1.0:
        raise ConfigError("slow_down_factor and step_speed_factor must be in [0, 1]")
    p["ignored_overrides"] = ignored
    return p


def _mj(u):
    """Minimum-jerk position 0 -> 1 for u in [0, 1] (clipped)."""
    u = min(max(u, 0.0), 1.0)
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def _mj_rate(u):
    """d/du of ``_mj`` (0 outside [0, 1])."""
    if u <= 0.0 or u >= 1.0:
        return 0.0
    return 30.0 * u * u * (1.0 - u) * (1.0 - u)


def _mj_int(u):
    """Integral of ``_mj`` from 0 to u (u >= 0): 2.5 u^4 - 3 u^5 + u^6, then + (u - 1)."""
    if u <= 0.0:
        return 0.0
    if u >= 1.0:
        return 0.5 + (u - 1.0)
    return u ** 4 * (2.5 + u * (-3.0 + u))


class PersonSim(object):
    """One simulated walk (SIM-ONLY). See the module docstring for the model.

    ``params`` from ``person_params``; ``seed`` an int (``params["seed"]`` wins if set);
    ``message``/``side`` of the trial (side is needed for ``away`` / ``as_told`` responses and
    for ``step_into_path``; it may also be given at ``on_message_onset``).
    """

    def __init__(self, params, seed, message=None, side=None, trial_type="robot", trial_id=None):
        self.p = params
        self.seed = int(params["seed"]) if params.get("seed") is not None else int(seed)
        self.message = None if message is None else conv.check_message(message)
        self.side = None if side is None else conv.check_side(side)
        self.trial_type = trial_type
        self.trial_id = trial_id
        self.mode = params["mode"]
        rs = np.random.RandomState(self.seed % (2 ** 32))
        # Fixed draw order (do not reorder: it defines the trial for a seed).
        z_v, z_lat, z_shift = rs.standard_normal(3)
        u_dir, u_wrong, u_slow = rs.random_sample(3)
        self.v_h = max(params["v_h"] + params["v_h_sd"] * float(z_v), V_H_MIN)
        self.latency = max(params["latency_mean_s"] + params["latency_sd_s"] * float(z_lat), 0.0)
        self._z_shift = float(z_shift)
        self._u_dir, self._u_wrong, self._u_slow = float(u_dir), float(u_wrong), float(u_slow)
        self._sway = self._draw_sway(rs)
        self.x0 = params["start_x"]
        self.y0 = params["start_y"]
        half = params["corridor_width"] / 2.0 - params["radius"] - params["wall_margin"]
        self.y_limit = max(half, 0.0)
        self.t_walk = None
        self.t_onset = None
        self.response = None          # dict once the message arrived (or step_at_x reached)
        self.t_response = None        # time the response starts
        self.reported = False

    # ------------------------------------------------------------------ random parts
    def _draw_sway(self, rs):
        """Draw the sway innovations now (fixed stream order); the OU recursion runs lazily."""
        p = self.p
        n = int(math.ceil(p["horizon_s"] / p["grid_dt"])) + 1
        self._sway_z = rs.standard_normal(n)
        return None

    def _sway_grid(self):
        if self._sway is None:
            p = self.p
            z = self._sway_z
            s = np.zeros(len(z))
            sd = p["noise_y_sd"]
            if sd > 0.0:
                a = math.exp(-p["grid_dt"] / p["sway_tau_s"])
                b = sd * math.sqrt(1.0 - a * a)
                acc = 0.0
                for k in range(1, len(z)):
                    acc = a * acc + b * float(z[k])
                    s[k] = acc
            self._sway = s
        return self._sway

    def sway(self, tau):
        """Lateral sway at ``tau`` seconds after the walk start (linear interpolation)."""
        if tau <= 0.0:
            return 0.0
        grid = self._sway_grid()
        g = tau / self.p["grid_dt"]
        i = int(g)
        if i >= len(grid) - 1:
            return float(grid[-1])
        f = g - i
        return float(grid[i] * (1.0 - f) + grid[i + 1] * f)

    # ------------------------------------------------------------------ events
    def start_walking(self, t):
        """The person starts walking at time ``t`` (only the first call counts)."""
        if self.t_walk is None:
            self.t_walk = float(t)
            if self.mode == "step_into_path" and self.p.get("step_at_x") is not None:
                d = self.p["step_at_x"] - self.x0
                if d > 0.0 and self.p["step_at_x"] < self.p["end_x"]:
                    self._plan_response(self.t_walk + d / self.v_h, cause="step_at_x")
                elif d <= 0.0:
                    self._plan_response(self.t_walk, cause="step_at_x")

    def on_message_onset(self, t, message=None, side=None):
        """Message onset at time ``t``. Returns the planned response dict (first onset only)."""
        if message is not None:
            self.message = conv.check_message(message)
        if side is not None:
            self.side = conv.check_side(side)
        if self.t_onset is None:
            self.t_onset = float(t)
            t_resp = self.t_onset + self.latency
            if self.response is None or t_resp < self.t_response:
                self._plan_response(t_resp, cause="message")
        return self.response

    def _plan_response(self, t_resp, cause):
        p = self.p
        if self.side is None:
            raise ValueError("PersonSim needs the trial side to plan a response")
        sgn = conv.side_sign(self.side)
        if self.mode == "step_into_path":
            target = conv.lane_y(self.side, p["offset"])
            target = min(max(target, -self.y_limit), self.y_limit)
            dy = target - self.y0
            rule = "step_into_path"
            intended = sgn
            wrong = True
            slow = p["step_speed_factor"] < 1.0
            factor = p["step_speed_factor"]
        else:
            if self.message is None:
                raise ValueError("PersonSim needs the message to plan a response")
            r = p["response"][self.message]
            rule = r["direction"]
            if rule == "random":
                intended = 1 if self._u_dir < 0.5 else -1
            else:                                   # away / as_told: away from the robot side
                intended = -sgn
            flip = self._u_wrong < p["p_wrong_side"]
            d = -intended if flip else intended
            mag = max(r["mean"] + r["sd"] * self._z_shift, 0.0)
            # stay inside the corridor
            room = self.y_limit - d * self.y0
            mag = min(mag, max(room, 0.0))
            dy = d * mag
            wrong = (d == sgn) and mag > 0.0
            slow = self._u_slow < p["p_slow_down"]
            factor = p["slow_down_factor"] if slow else 1.0
        self.t_response = float(t_resp)
        self.response = {
            "cause": cause, "rule": rule, "dy": float(dy), "factor": float(factor),
            "wrong_side": bool(wrong), "slow_down": bool(slow),
            "intended_sign": int(intended),
        }

    # ------------------------------------------------------------------ kinematics
    def _x_unclamped(self, t):
        if self.t_walk is None or t <= self.t_walk:
            return self.x0
        x = self.x0 + self.v_h * (t - self.t_walk)
        r = self.response
        if r is not None and r["factor"] < 1.0 and t > self.t_response:
            t_s = max(self.t_response, self.t_walk)
            T = self.p["shift_duration_s"]
            x -= self.v_h * (1.0 - r["factor"]) * T * _mj_int((t - t_s) / T)
        return x

    def _vx_unclamped(self, t):
        if self.t_walk is None or t <= self.t_walk:
            return 0.0
        v = self.v_h
        r = self.response
        if r is not None and r["factor"] < 1.0 and t > self.t_response:
            t_s = max(self.t_response, self.t_walk)
            v *= 1.0 - (1.0 - r["factor"]) * _mj((t - t_s) / self.p["shift_duration_s"])
        return v

    def t_end_walk(self):
        """Time the person reaches ``end_x`` (None if not walking / never)."""
        if self.t_walk is None:
            return None
        end_x = self.p["end_x"]
        if self.x0 >= end_x:
            return self.t_walk
        # monotone x(t): bisection on the closed form
        lo, hi = self.t_walk, self.t_walk + 1.0
        for _ in range(60):
            if self._x_unclamped(hi) >= end_x:
                break
            lo, hi = hi, self.t_walk + 2.0 * (hi - self.t_walk)
        else:
            return None
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if self._x_unclamped(mid) >= end_x:
                hi = mid
            else:
                lo = mid
        return hi

    def state(self, t):
        """``(x, y, vx, vy)`` at time ``t`` (corridor frame)."""
        t = float(t)
        x = self._x_unclamped(t)
        vx = self._vx_unclamped(t)
        end_x = self.p["end_x"]
        if self.x0 >= end_x:
            x, vx = self.x0, 0.0           # already at / past the end: stands still
        elif x >= end_x:
            x, vx = end_x, 0.0
        tau = 0.0 if self.t_walk is None else t - self.t_walk
        y = self.y0 + self.sway(tau)
        vy = 0.0
        r = self.response
        if r is not None and t > self.t_response:
            T = self.p["shift_duration_s"]
            u = (t - self.t_response) / T
            y += r["dy"] * _mj(u)
            vy = r["dy"] * _mj_rate(u) / T
        if y > self.y_limit:
            y, vy = self.y_limit, 0.0
        elif y < -self.y_limit:
            y, vy = -self.y_limit, 0.0
        return x, y, vx, vy

    def position(self, t):
        x, y, _, _ = self.state(t)
        return x, y

    # ------------------------------------------------------------------ reporting
    def response_due(self, t):
        """True once the response has started and has not been reported yet."""
        return (not self.reported and self.response is not None
                and float(t) >= self.t_response)

    def response_event(self, responded=True):
        """Extra fields of the ``person_response`` event (marks it reported).

        ``latency_s`` is measured from the message onset (None without a message, e.g. a catch
        trial or a step triggered by ``step_at_x``); ``shift_m`` the planned lateral shift size;
        ``direction`` ``left`` (+y) / ``right`` (-y) / ``none``. Also logs the drawn trial values
        (seed, v_h, mode) so that the simulated walk can be reproduced.
        """
        self.reported = True
        r = self.response
        if r is None:
            fields = {"latency_s": None, "shift_m": 0.0, "direction": "none",
                      "wrong_side": False, "slow_down": False, "rule": None, "cause": None,
                      "t_response": None, "speed_factor": 1.0}
        else:
            dy = r["dy"]
            fields = {
                "latency_s": (round(self.t_response - self.t_onset, 6)
                              if r["cause"] == "message" else None),
                "shift_m": round(abs(dy), 6),
                "direction": "left" if dy > 0 else ("right" if dy < 0 else "none"),
                "wrong_side": r["wrong_side"], "slow_down": r["slow_down"],
                "rule": r["rule"], "cause": r["cause"], "t_response": self.t_response,
                "speed_factor": r["factor"],
            }
        fields.update({
            "responded": bool(responded and r is not None),
            "message": self.message, "side": self.side, "mode": self.mode,
            "seed": self.seed, "v_h": round(self.v_h, 6),
            "latency_draw_s": round(self.latency, 6),
            "t_walk_start": self.t_walk, "t_message_onset": self.t_onset,
            "sim_only": True,
        })
        return fields

    def summary(self):
        """Drawn values of this trial (for logs)."""
        return {"seed": self.seed, "mode": self.mode, "v_h": self.v_h, "latency_s": self.latency,
                "message": self.message, "side": self.side, "trial_id": self.trial_id,
                "trial_type": self.trial_type, "start_x": self.x0, "start_y": self.y0,
                "end_x": self.p["end_x"]}
