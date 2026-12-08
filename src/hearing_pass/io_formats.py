"""File names, column lists and small CSV / JSON helpers for every file in docs/INTERFACES.md
section 4 (stdlib only: runs on the robot without pandas).

Session folder ``data/P###/``; synthetic (sim) sessions use ``data/SYNTHETIC_P###/`` and every
file name inside starts with ``SYNTHETIC_``::

    from hearing_pass import io_formats as iof
    d = iof.session_dir("data", 3, synthetic=True, create=True)   # data/SYNTHETIC_P003
    path = os.path.join(d, iof.trial_csv_name(4, synthetic=True))  # SYNTHETIC_trial_04.csv
    with iof.CsvWriter(path, iof.TRIAL_COLUMNS) as w:
        w.write_row({"t_trial": 0.0, "state": "APPROACH", "person_x": None})
    rows = iof.read_csv(path, typed=True)

Value formatting: None / NaN -> empty cell; bool -> ``true`` / ``false``; float -> ``%.6f``
(trailing zeros kept, enough for ROS time in s); dict / list -> compact JSON.
"""
from __future__ import annotations

import csv
import json
import math
import os

SYNTHETIC_PREFIX = "SYNTHETIC_"
LF = chr(10)   # line ending of every text file written here (repo convention: LF on all platforms)

SCHEDULE_COLUMNS = ["participant", "seed", "block", "trial", "walk_index", "type", "message",
                    "side", "stimulus_id", "code"]
TRIAL_COLUMNS = ["t_trial", "t_ros", "state", "robot_x", "robot_y", "robot_yaw", "robot_v",
                 "cmd_v", "cmd_w", "ref_y", "person_x", "person_y", "person_age", "gap_along",
                 "edge_dist"]
EVENTS_COLUMNS = ["participant", "block", "trial", "walk_index", "trial_id", "event", "t_ros",
                  "t_trial", "data"]
RESPONSES_COLUMNS = ["participant", "block", "trial", "walk_index", "trial_id", "type", "message",
                     "side", "stimulus_id", "code", "code_correct", "comfort", "side_answer",
                     "valid", "valid_auto", "outcome", "repeat_of", "note"]
PERSON_TRACK_LOG_COLUMNS = ["t_ros", "x", "y", "confidence"]
# tracking/track_video.py output (video time); not listed in INTERFACES section 4, see LIB.md.
PERSON_TRACK_COLUMNS = ["t_video", "x", "y", "confidence"]
SESSION_JSON_KEYS = ["participant", "seed", "mode", "setting", "git_commit", "config",
                     "manifest_hash", "f1", "start_time", "end_time"]

COLUMNS = {
    "schedule": SCHEDULE_COLUMNS,
    "trial": TRIAL_COLUMNS,
    "events": EVENTS_COLUMNS,
    "responses": RESPONSES_COLUMNS,
    "person_track_log": PERSON_TRACK_LOG_COLUMNS,
    "person_track": PERSON_TRACK_COLUMNS,
}

# Event fields that are columns of events.csv; everything else goes into ``data`` as JSON.
_EVENT_BASE_KEYS = ("t", "trial_id", "event")


# --------------------------------------------------------------------------- names

def participant_tag(participant, synthetic: bool = False) -> str:
    """``3 -> 'P003'``; synthetic -> ``'SYNTHETIC_P003'``."""
    tag = "P%03d" % int(participant)
    return SYNTHETIC_PREFIX + tag if synthetic else tag


def synthetic_name(name: str, synthetic: bool = False) -> str:
    """Add the ``SYNTHETIC_`` prefix to a bare file name (idempotent)."""
    if synthetic and not str(name).startswith(SYNTHETIC_PREFIX):
        return SYNTHETIC_PREFIX + name
    return name


def is_synthetic_name(path: str) -> bool:
    """True when the file name or its session folder carries the SYNTHETIC_ prefix."""
    p = os.path.normpath(str(path))
    return (os.path.basename(p).startswith(SYNTHETIC_PREFIX)
            or os.path.basename(os.path.dirname(p)).startswith(SYNTHETIC_PREFIX))


def session_dir(data_dir, participant, synthetic: bool = False, create: bool = False) -> str:
    """``data_dir/P###`` (or ``data_dir/SYNTHETIC_P###``); creates it with ``create=True``."""
    d = os.path.join(str(data_dir), participant_tag(participant, synthetic))
    if create and not os.path.isdir(d):
        os.makedirs(d)
    return d


def trial_id(participant, block, trial) -> str:
    """``trial_id(3, 1, 4) -> 'P003_B1_T04'`` (format of the INTERFACES example)."""
    return "P%03d_B%d_T%02d" % (int(participant), int(block), int(trial))


def parse_trial_id(tid: str):
    """``'P003_B1_T04' -> (3, 1, 4)``. Extra ``_suffix`` parts (e.g. repeats) are ignored."""
    parts = str(tid).split("_")
    if parts and parts[0] == "SYNTHETIC":
        parts = parts[1:]
    try:
        p, b, t = parts[0], parts[1], parts[2]
        if p[0] != "P" or b[0] != "B" or t[0] != "T":
            raise ValueError
        return int(p[1:]), int(b[1:]), int(t[1:])
    except (IndexError, ValueError):
        raise ValueError("trial_id must look like 'P003_B1_T04', got %r" % (tid,))


def schedule_csv_name(participant, synthetic: bool = False) -> str:
    return synthetic_name("schedule_P%03d.csv" % int(participant), synthetic)


def schedule_json_name(participant, synthetic: bool = False) -> str:
    return synthetic_name("schedule_P%03d.json" % int(participant), synthetic)


def session_json_name(synthetic: bool = False) -> str:
    return synthetic_name("session.json", synthetic)


def trial_csv_name(walk_index, synthetic: bool = False) -> str:
    """``trial_04.csv`` (``##`` = walk_index, 2 digits, more when > 99)."""
    return synthetic_name("trial_%02d.csv" % int(walk_index), synthetic)


def events_csv_name(synthetic: bool = False) -> str:
    return synthetic_name("events.csv", synthetic)


def responses_csv_name(synthetic: bool = False) -> str:
    return synthetic_name("responses.csv", synthetic)


def person_track_log_name(synthetic: bool = False) -> str:
    return synthetic_name("person_track_log.csv", synthetic)


def notes_name(synthetic: bool = False) -> str:
    return synthetic_name("notes.md", synthetic)


def session_paths(data_dir, participant, synthetic: bool = False) -> dict:
    """All fixed per-session paths (trial files: use ``trial_csv_name``)."""
    d = session_dir(data_dir, participant, synthetic)
    j = os.path.join
    return {
        "dir": d,
        "session_json": j(d, session_json_name(synthetic)),
        "events_csv": j(d, events_csv_name(synthetic)),
        "responses_csv": j(d, responses_csv_name(synthetic)),
        "person_track_log": j(d, person_track_log_name(synthetic)),
        "notes": j(d, notes_name(synthetic)),
        "schedule_csv": j(d, schedule_csv_name(participant, synthetic)),
        "schedule_json": j(d, schedule_json_name(participant, synthetic)),
    }


# --------------------------------------------------------------------------- values

def format_value(v) -> str:
    """Cell text for a value (see module docstring)."""
    if v is None:
        return ""
    if isinstance(v, bool):
        return "true" if v else "false"
    if hasattr(v, "dtype") and hasattr(v, "item") and getattr(v, "ndim", 1) == 0:
        return format_value(v.item())  # numpy scalar -> Python scalar
    if isinstance(v, float):
        if math.isnan(v) or math.isinf(v):
            return ""
        return "%.6f" % v
    if isinstance(v, (dict, list, tuple)):
        return json.dumps(v, sort_keys=True, separators=(",", ":"), default=_json_default)
    return str(v)


def parse_value(s):
    """Inverse of ``format_value`` for typed reading: ``''`` -> None, ``true``/``false`` -> bool,
    ints, floats; anything else stays a string (JSON is not decoded here)."""
    if s is None:
        return None
    t = str(s)
    if t == "":
        return None
    low = t.lower()
    if low == "true":
        return True
    if low == "false":
        return False
    body = t[1:] if t[:1] in "+-" else t
    if len(body) > 1 and body[0] == "0" and body[1].isdigit():
        return t  # leading zero (e.g. digit code '0472'): keep the text
    try:
        return int(t)
    except ValueError:
        pass
    try:
        return float(t)
    except ValueError:
        return t


def _json_default(o):
    if hasattr(o, "tolist"):
        return o.tolist()
    if hasattr(o, "item"):
        return o.item()
    raise TypeError("not JSON serialisable: %r" % (o,))


# --------------------------------------------------------------------------- CSV

class CsvWriter(object):
    """Row-by-row CSV writer with a fixed column list.

    ``append=True`` continues an existing file (resume) after checking its header; a new or empty
    file gets the header. Rows are dicts (missing keys -> empty; unknown keys -> ValueError) or
    sequences of len(columns). ``flush=True`` flushes after every row (crash-safe logs).
    """

    def __init__(self, path, columns, append: bool = False, flush: bool = True):
        self.path = str(path)
        self.columns = list(columns)
        self.flush_each = flush
        exists = os.path.isfile(self.path) and os.path.getsize(self.path) > 0
        if append and exists:
            with open(self.path, "r", newline="") as f:
                header = next(csv.reader(f), [])
            if header != self.columns:
                raise ValueError("%s has columns %s, expected %s" % (self.path, header, self.columns))
            self._f = open(self.path, "a", newline="")
            self._w = csv.writer(self._f, lineterminator="\n")
        else:
            self._f = open(self.path, "w", newline="")
            self._w = csv.writer(self._f, lineterminator="\n")
            self._w.writerow(self.columns)
            self._f.flush()

    def write_row(self, row) -> None:
        if isinstance(row, dict):
            unknown = [k for k in row if k not in self.columns]
            if unknown:
                raise ValueError("unknown columns for %s: %s" % (os.path.basename(self.path),
                                                                 unknown))
            cells = [format_value(row.get(c)) for c in self.columns]
        else:
            row = list(row)
            if len(row) != len(self.columns):
                raise ValueError("row has %d values, expected %d" % (len(row), len(self.columns)))
            cells = [format_value(v) for v in row]
        self._w.writerow(cells)
        if self.flush_each:
            self._f.flush()

    def write_rows(self, rows) -> None:
        for r in rows:
            self.write_row(r)

    def close(self) -> None:
        if not self._f.closed:
            self._f.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False


def write_csv(path, columns, rows) -> None:
    """Write a whole CSV (header + rows) in one go."""
    with CsvWriter(path, columns, append=False, flush=False) as w:
        w.write_rows(rows)


def append_csv_row(path, columns, row) -> None:
    """Append one row, creating the file with its header if needed."""
    with CsvWriter(path, columns, append=True, flush=True) as w:
        w.write_row(row)


def read_header(path) -> list:
    with open(str(path), "r", newline="") as f:
        return next(csv.reader(f), [])


def read_csv(path, columns=None, typed: bool = False) -> list:
    """Rows as a list of dicts. ``columns``: expected header (ValueError when different).
    ``typed=True`` converts cells with ``parse_value``."""
    with open(str(path), "r", newline="") as f:
        reader = csv.DictReader(f)
        header = list(reader.fieldnames or [])
        if columns is not None and header != list(columns):
            raise ValueError("%s has columns %s, expected %s" % (path, header, list(columns)))
        rows = []
        for r in reader:
            rows.append({k: (parse_value(v) if typed else v) for k, v in r.items()})
    return rows


def check_columns(path, kind_or_columns) -> bool:
    """True when the file's header equals ``COLUMNS[kind]`` (or the given list)."""
    cols = COLUMNS[kind_or_columns] if isinstance(kind_or_columns, str) else kind_or_columns
    return read_header(path) == list(cols)


# --------------------------------------------------------------------------- events

def make_event(t, trial_id_, event, **extra) -> dict:
    """Event dict ``{"t": t, "trial_id": ..., "event": ..., **extra}`` (INTERFACES section 3.1)."""
    ev = {"t": float(t), "trial_id": trial_id_, "event": str(event)}
    for k in extra:
        if k in _EVENT_BASE_KEYS:
            raise ValueError("extra field %r clashes with an event base key" % k)
    ev.update(extra)
    return ev


def event_to_json(ev: dict) -> str:
    return json.dumps(ev, sort_keys=True, separators=(",", ":"), default=_json_default)


def event_from_json(text: str) -> dict:
    ev = json.loads(text)
    for k in _EVENT_BASE_KEYS:
        if k not in ev:
            raise ValueError("event JSON without %r: %s" % (k, text))
    return ev


# --------------------------------------------------------------------------- /hri/wall_pose

def wall_pose_json(stamp, y, yaw, quality, width=None) -> str:
    """``/hri/wall_pose`` payload (std_msgs/String, INTERFACES section 3): the LiDAR wall fit of
    one scan, ``{"stamp": <scan time s>, "y": <robot y m>, "yaw": <robot yaw rad>,
    "quality": 0..1, "width": <measured corridor width m or null>}`` (corridor frame)."""
    return json.dumps({"stamp": float(stamp), "y": float(y), "yaw": float(yaw),
                       "quality": float(quality),
                       "width": None if width is None else float(width)},
                      sort_keys=True, separators=(",", ":"))


def parse_wall_pose(text):
    """``/hri/wall_pose`` payload -> dict with float ``stamp, y, yaw, quality`` (``width`` may
    be None), or None when the text is not a valid wall fit."""
    try:
        d = json.loads(text)
        out = {k: float(d[k]) for k in ("stamp", "y", "yaw", "quality")}
    except (ValueError, TypeError, KeyError, AttributeError):
        return None
    if not all(math.isfinite(v) for v in out.values()) or out["stamp"] <= 0.0:
        return None
    w = d.get("width")
    out["width"] = None if w is None else float(w)
    return out


def event_extra(ev: dict) -> dict:
    """The extra fields of an event (everything but t, trial_id, event)."""
    return {k: v for k, v in ev.items() if k not in _EVENT_BASE_KEYS}


def event_csv_row(ev: dict, participant, block, trial, walk_index, t_trial_start=None) -> dict:
    """events.csv row for an event dict; ``t_trial`` = t - t_trial_start (empty if unknown)."""
    t = float(ev["t"])
    return {
        "participant": int(participant), "block": int(block), "trial": int(trial),
        "walk_index": int(walk_index), "trial_id": ev.get("trial_id"), "event": ev["event"],
        "t_ros": t,
        "t_trial": None if t_trial_start is None else t - float(t_trial_start),
        "data": event_extra(ev),
    }


def read_events(path) -> list:
    """events.csv rows with typed numbers and ``data`` decoded from JSON."""
    rows = read_csv(path, columns=EVENTS_COLUMNS)
    out = []
    for r in rows:
        d = {k: parse_value(v) for k, v in r.items() if k not in ("data", "trial_id", "event")}
        d["trial_id"] = r["trial_id"]
        d["event"] = r["event"]
        d["data"] = json.loads(r["data"]) if r["data"] else {}
        out.append(d)
    return out


# --------------------------------------------------------------------------- JSON

def write_json(path, obj) -> None:
    """Pretty, key-sorted JSON (written to a temp file, then renamed). LF line endings on every
    platform (repo convention; a plain text-mode open would write CRLF on Windows)."""
    tmp = str(path) + ".tmp"
    with open(tmp, "w", newline=LF) as f:
        json.dump(obj, f, indent=2, sort_keys=True, default=_json_default)
        f.write("\n")
    os.replace(tmp, str(path))


def read_json(path):
    with open(str(path), "r") as f:
        return json.load(f)
