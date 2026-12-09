"""Frame, sign and naming conventions (docs/INTERFACES.md section 1 and 3.1).

Corridor frame: x along the walking direction (x = 0 at the participant start line), y lateral,
+y = participant's LEFT, y = 0 on the centre line.

Side ``R`` = the robot passes on the participant's right -> robot lane y = -offset.
Side ``L`` -> robot lane y = +offset. ``side_sign`` is the sign of the robot's lane y.
B1 is signed so that positive = away from the robot's pass side:
``B1 = -side_sign * (y(t0 + w) - y(t0))``.

The canonical message texts live in ``stimuli/manifest.yaml`` (owned by T3); the texts here are
the contract defaults from INTERFACES.md, used for logging and as a cross-check.
"""
from __future__ import annotations

SIDES = ("L", "R")
MESSAGES = ("P", "I", "A")
TRIAL_TYPES = ("robot", "catch")

MESSAGE_NAMES = {"P": "presence", "I": "intent", "A": "action"}

# Exact texts from docs/INTERFACES.md section 1 (keyed by (message, side)).
MESSAGE_TEXTS = {
    ("P", "R"): "Approaching behind you.",
    ("P", "L"): "Approaching behind you.",
    ("I", "R"): "Passing on your right.",
    ("I", "L"): "Passing on your left.",
    ("A", "R"): "Please move to your left.",
    ("A", "L"): "Please move to your right.",
}

STIMULUS_IDS = tuple("%s_%s" % (m, s) for m in MESSAGES for s in ("R", "L"))

# Controller states (docs/IMPLEMENTATION_TASKS.md T4).
STATES = ("IDLE", "WAIT_PERSON", "APPROACH", "MESSAGE", "PASS", "CLEAR", "STOP",
          "SAFETY_STOP", "ABORT")

# Event names (docs/INTERFACES.md section 3.1).
EVENTS = ("trial_request", "trial_start", "person_cross", "robot_start", "trigger",
          "chime_onset", "message_onset", "t0", "message_end", "shift_start",
          "pass_complete", "clear", "stop", "safety_stop", "abort", "audio_error",
          "person_response", "trial_end")

# no_trigger is an OUTCOME only (trial_end), never an abort reason: a walk-over or a person
# faster than the robot ends through STOP; a controller timeout before the trigger is
# abort{reason: timeout} + trial_end{outcome: no_trigger}.
OUTCOMES = ("completed", "catch_done", "incomplete", "safety_stop", "abort", "no_trigger",
            "timeout")
SAFETY_REASONS = ("protected_zone", "person_stale", "person_lost", "wall_margin", "pose_lost",
                  "pose_unverified")
ABORT_REASONS = ("operator", "joystick", "timeout", "request_invalid", "controller_error")

TRIGGER_MODES = ("auto", "manual")
SHIFT_START_OPTIONS = ("message_end", "t0", "trigger")  # or a float: s after message_onset
AUDIO_MODES = ("log", "aplay", "remote", "sound_play")
ROBOT_POSE_SOURCES = ("sim_truth", "odom")
PERSON_SOURCES = ("camera", "robot")


def check_side(side: str) -> str:
    """Return ``side`` upper-cased if it is ``L`` or ``R``; raise ValueError otherwise."""
    s = str(side).strip().upper()
    if s not in SIDES:
        raise ValueError("side must be one of %s, got %r" % (SIDES, side))
    return s


def check_message(msg: str) -> str:
    """Return ``msg`` upper-cased if it is ``P``, ``I`` or ``A``; raise ValueError otherwise."""
    m = str(msg).strip().upper()
    if m not in MESSAGES:
        raise ValueError("message must be one of %s, got %r" % (MESSAGES, msg))
    return m


def side_sign(side: str) -> int:
    """Sign of the robot's lane y: ``R`` -> -1, ``L`` -> +1."""
    return -1 if check_side(side) == "R" else 1


def lane_y(side: str, offset: float) -> float:
    """Robot lane y during the pass (``side_sign * |offset|``)."""
    return side_sign(side) * abs(float(offset))


def b1_sign(side: str) -> int:
    """Factor that turns a lateral displacement into B1 (positive = away from the robot)."""
    return -side_sign(side)


def b1_value(side: str, y_t0: float, y_tw: float) -> float:
    """B1 = -side_sign * (y(t0 + w) - y(t0))."""
    return b1_sign(side) * (float(y_tw) - float(y_t0))


def away_sign(side: str) -> int:
    """Lateral direction (sign of dy) that moves the person away from the robot's pass side."""
    return -side_sign(side)


def stimulus_id(msg: str, side: str) -> str:
    """``stimulus_id('I', 'R') -> 'I_R'``."""
    return "%s_%s" % (check_message(msg), check_side(side))


def parse_stimulus_id(sid: str):
    """``'I_R' -> ('I', 'R')``; raises ValueError for anything else."""
    parts = str(sid).strip().split("_")
    if len(parts) != 2:
        raise ValueError("stimulus_id must look like 'I_R', got %r" % (sid,))
    return check_message(parts[0]), check_side(parts[1])


def message_text(msg: str, side: str) -> str:
    """Contract text of a message (the manifest is the source of truth for the recordings)."""
    return MESSAGE_TEXTS[(check_message(msg), check_side(side))]


def instructed_direction(msg: str, side: str):
    """Lateral sign the message asks for: ``A`` -> away from the robot; ``P``/``I`` -> None."""
    return away_sign(side) if check_message(msg) == "A" else None
