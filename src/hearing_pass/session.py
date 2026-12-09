"""ROS-free parts of the session runner (task T6, ``scripts/run_session.py``).

Python 3.8 / stdlib only (runs inside the robot's ROS Noetic container; no pandas, no ROS).

What lives here (all unit-tested without ROS, see ``tests/test_session.py``):

* schedule loading / lookup / checks (``load_schedule``, ``find_schedule``);
* the session state: which walk is next, resume after a crash, repeats of invalid robot trials
  (``SessionState``);
* the F2 answers: parsers, prompts with validation, response rows (``collect_answers``,
  ``response_row``, ``na_answers``);
* ``events.csv`` logging from ``/hri/events`` with a thread-safe wait for ``trial_end``
  (``EventLog``);
* ``session.json`` content: git commit, resolved config + hash, manifest hash, code hash
  (``build_session_info``);
* the trial request JSON (``trial_request``), per-trial simulated walking speed
  (``sim_person_overrides``), the big digit code display (``big_text``) and the dry-run plan.

Naming (docs/INTERFACES.md section 4): session folder ``data/P###/``; simulation sessions write
to ``data/SYNTHETIC_P###/`` and every file there starts with ``SYNTHETIC_``.

Repeats: an invalid robot walk can be repeated at the end of its block. The repeat gets the next
free ``walk_index`` after every walk of the session (31, 32, ... for a 30-walk schedule), the
next free trial number in its block (``P003_B1_T11``), a new digit code, and ``repeat_of`` = the
``trial_id`` of the ORIGINAL scheduled walk (a repeat of a repeat still points at the original).
"""
from __future__ import annotations

import datetime
import hashlib
import json
import os
import platform
import random
import subprocess
import sys
import threading
import time

from . import conventions as conv
from . import io_formats as iof

NA = "NA"
RUNNER_SOURCE = "run_session"        # value of the "by" field of events the runner publishes

# Events written by the runner itself (in addition to the controller events of INTERFACES 3.1).
RUNNER_EVENTS = (
    "session_start",       # data: mode, resume, git_commit, config_hash
    "block_start",         # data: block
    "sync_chime",          # data: file, played, device  (start of each block, robot mode)
    "code_shown",          # data: code, show_s           (robot mode)
    "request_sent",        # data: the trial request       (before the controller's echo)
    "manual_trigger_key",  # data: n (1 = robot start, 2 = message)  (trigger.mode manual)
    "abort_sent",          # data: reason
    "trial_end_missing",   # data: waited_s               (runner timeout, no trial_end)
    "response",            # data: the response row
    "block_end",           # data: block
    "session_end",         # data: status
    "malformed_event",     # data: raw text of a /hri/events message that was not valid JSON
)

# Outcome written to responses.csv for a walk that was started before a crash but never got
# answers (the walk is then re-run as a repeat). Not a controller outcome.
OUTCOME_INTERRUPTED = "interrupted"


class SessionError(RuntimeError):
    """A problem that must stop the session before anything is overwritten."""


# --------------------------------------------------------------------------- small helpers

def now_iso() -> str:
    """Local time with UTC offset, seconds resolution (session.json start/end time)."""
    return datetime.datetime.now().astimezone().replace(microsecond=0).isoformat()


def sha256_file(path):
    """sha256 hex digest of a file, or None when it does not exist."""
    if not path or not os.path.isfile(str(path)):
        return None
    h = hashlib.sha256()
    with open(str(path), "rb") as f:
        for block in iter(lambda: f.read(1 << 16), b""):
            h.update(block)
    return h.hexdigest()


def sha256_json(obj) -> str:
    """sha256 of canonical JSON (sorted keys, compact) of ``obj``."""
    text = json.dumps(obj, sort_keys=True, separators=(",", ":"), default=str)
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def _as_bool(v):
    """CSV cell / value -> True / False / None (``NA``, empty and unknown -> None)."""
    if isinstance(v, bool):
        return v
    if v is None:
        return None
    s = str(v).strip().lower()
    if s in ("true", "1", "yes", "y"):
        return True
    if s in ("false", "0", "no", "n"):
        return False
    return None


def _as_int(v, default=None):
    if v is None or (isinstance(v, str) and v.strip() == ""):
        return default
    return int(float(v)) if not isinstance(v, int) else v


def _none_if_empty(v):
    if v is None:
        return None
    s = str(v).strip()
    return None if s == "" or s.lower() in ("none", "null") else s


# --------------------------------------------------------------------------- schedule

def normalise_walk(row) -> dict:
    """Schedule row -> walk dict with typed fields, ``trial_id`` and ``repeat_of`` (None)."""
    try:
        w = {
            "participant": int(row["participant"]),
            "seed": int(row["seed"]),
            "block": int(row["block"]),
            "trial": int(row["trial"]),
            "walk_index": int(row["walk_index"]),
            "type": str(row["type"]).strip().lower(),
            "message": conv.check_message(row["message"]),
            "side": conv.check_side(row["side"]),
            "stimulus_id": str(row["stimulus_id"]).strip(),
            "code": str(row["code"]).strip(),
        }
    except (KeyError, ValueError, TypeError) as e:
        raise SessionError("bad schedule row %r: %s" % (row, e))
    if w["type"] not in conv.TRIAL_TYPES:
        raise SessionError("schedule walk %d: type must be robot/catch, got %r"
                           % (w["walk_index"], w["type"]))
    if w["stimulus_id"] != conv.stimulus_id(w["message"], w["side"]):
        raise SessionError("schedule walk %d: stimulus_id %s does not match %s/%s"
                           % (w["walk_index"], w["stimulus_id"], w["message"], w["side"]))
    if not w["code"].isdigit():
        raise SessionError("schedule walk %d: code %r is not a digit string"
                           % (w["walk_index"], w["code"]))
    w["trial_id"] = iof.trial_id(w["participant"], w["block"], w["trial"])
    w["repeat_of"] = _none_if_empty(row.get("repeat_of")) if hasattr(row, "get") else None
    return w


def load_schedule(path, participant=None, cfg=None) -> list:
    """Read ``schedule_P###.csv`` (or the ``.json`` of make_schedule.py) and check it.

    Checks: columns (INTERFACES section 4), one participant (= ``participant`` if given), one
    seed, walk_index 1..N without gaps in file order, unique trial ids, types / stimulus ids.
    With ``cfg`` the block / walk counts are compared to ``session.*`` (mismatch -> error).
    Returns the walks sorted by walk_index.
    """
    path = str(path)
    if not os.path.isfile(path):
        raise SessionError("schedule not found: %s" % path)
    if path.lower().endswith(".json"):
        with open(path, "r") as f:
            obj = json.load(f)
        rows = obj
        if isinstance(obj, dict):
            for key in ("walks", "trials", "schedule", "rows"):
                if key in obj:
                    rows = obj[key]
                    break
        if not isinstance(rows, list):
            raise SessionError("schedule JSON %s has no list of walks" % path)
    else:
        try:
            rows = iof.read_csv(path, columns=iof.SCHEDULE_COLUMNS, typed=False)
        except ValueError as e:
            raise SessionError(str(e))
    walks = [normalise_walk(r) for r in rows]
    if not walks:
        raise SessionError("schedule %s is empty" % path)
    parts = sorted(set(w["participant"] for w in walks))
    if len(parts) != 1:
        raise SessionError("schedule %s mixes participants %s" % (path, parts))
    if participant is not None and parts[0] != int(participant):
        raise SessionError("schedule %s is for participant %d, not %d"
                           % (path, parts[0], int(participant)))
    if len(set(w["seed"] for w in walks)) != 1:
        raise SessionError("schedule %s has more than one seed" % path)
    walks.sort(key=lambda w: w["walk_index"])
    idx = [w["walk_index"] for w in walks]
    if idx != list(range(1, len(walks) + 1)):
        raise SessionError("schedule %s: walk_index must be 1..%d without gaps, got %s"
                           % (path, len(walks), idx))
    tids = [w["trial_id"] for w in walks]
    if len(set(tids)) != len(tids):
        raise SessionError("schedule %s has duplicate block/trial numbers" % path)
    blocks = [w["block"] for w in walks]
    if blocks != sorted(blocks):
        raise SessionError("schedule %s: blocks are not in walk order" % path)
    if cfg is not None:
        from .config import get
        nb = int(get(cfg, "session.n_blocks"))
        per = int(get(cfg, "session.robot_per_block")) + int(get(cfg, "session.catch_per_block"))
        if sorted(set(blocks)) != list(range(1, nb + 1)) or len(walks) != nb * per:
            raise SessionError("schedule %s has %d walks in blocks %s; config session.* expects "
                               "%d blocks x %d walks" % (path, len(walks), sorted(set(blocks)),
                                                         nb, per))
    return walks


def schedule_candidates(data_dir, participant, synthetic=False) -> list:
    """Where ``find_schedule`` looks (in this order)."""
    data_dir = str(data_dir)
    sess = iof.session_dir(data_dir, participant, synthetic)
    real = iof.session_dir(data_dir, participant, False)
    out = []
    for d in (sess, real, data_dir, os.path.join(data_dir, "schedules")):
        for syn in ((True, False) if synthetic else (False,)):
            for name in (iof.schedule_csv_name(participant, syn),
                         iof.schedule_json_name(participant, syn)):
                p = os.path.join(d, name)
                if p not in out:
                    out.append(p)
    return out


def find_schedule(data_dir, participant, synthetic=False, explicit=None) -> str:
    """Path of the participant's schedule: ``explicit`` if given, else the first existing file
    of ``schedule_candidates``. Raises SessionError with a hint when none exists."""
    if explicit:
        if not os.path.isfile(str(explicit)):
            raise SessionError("schedule not found: %s" % explicit)
        return os.path.abspath(str(explicit))
    cands = schedule_candidates(data_dir, participant, synthetic)
    for p in cands:
        if os.path.isfile(p):
            return os.path.abspath(p)
    raise SessionError(
        "no schedule for participant %d. Looked for:\n  %s\nCreate it first with "
        "scripts/make_schedule.py (T2), e.g. into %s, or pass --schedule PATH."
        % (int(participant), "\n  ".join(cands), iof.session_dir(data_dir, participant, synthetic)))


# --------------------------------------------------------------------------- responses

def read_responses(path) -> list:
    """responses.csv rows (typed: ints for ids, bools for valid / valid_auto, strings else)."""
    if not os.path.isfile(str(path)) or os.path.getsize(str(path)) == 0:
        return []
    try:
        rows = iof.read_csv(path, columns=iof.RESPONSES_COLUMNS, typed=False)
    except ValueError as e:
        raise SessionError(str(e))
    out = []
    for r in rows:
        d = dict(r)
        for k in ("participant", "block", "trial", "walk_index"):
            d[k] = _as_int(d.get(k))
        d["valid"] = _as_bool(d.get("valid"))
        d["valid_auto"] = _as_bool(d.get("valid_auto"))
        d["repeat_of"] = _none_if_empty(d.get("repeat_of"))
        out.append(d)
    return out


def trial_file_indices(session_dir_, synthetic=False) -> set:
    """walk_index of every ``trial_##.csv`` already in the session folder."""
    out = set()
    if not os.path.isdir(str(session_dir_)):
        return out
    prefix = (iof.SYNTHETIC_PREFIX if synthetic else "") + "trial_"
    for name in os.listdir(str(session_dir_)):
        if name.startswith(prefix) and name.endswith(".csv"):
            mid = name[len(prefix):-4]
            if mid.isdigit():
                out.add(int(mid))
    return out


def read_logged_events(path) -> list:
    """events.csv rows (``read_events``), or [] when the file does not exist yet."""
    if not os.path.isfile(str(path)) or os.path.getsize(str(path)) == 0:
        return []
    try:
        return iof.read_events(path)
    except ValueError as e:
        raise SessionError("cannot read %s: %s" % (path, e))


# --------------------------------------------------------------------------- digit codes

def code_ok(code) -> bool:
    """4 or 5 digits, no leading zero, no two identical adjacent digits (same rule as T2)."""
    s = str(code)
    if len(s) not in (4, 5) or not s.isdigit() or s[0] == "0":
        return False
    return all(s[i] != s[i + 1] for i in range(len(s) - 1))


def draw_code(rng, n_digits, avoid=()) -> str:
    """Random code with ``n_digits`` (4 or 5) satisfying ``code_ok`` and not in ``avoid``."""
    n = 5 if int(n_digits) >= 5 else 4
    avoid = set(str(a) for a in avoid)
    for _ in range(10000):
        d = [1 + int(rng.random() * 9)]
        while len(d) < n:
            k = int(rng.random() * 9)
            d.append(k if k < d[-1] else k + 1)
        code = "".join(str(x) for x in d)
        if code not in avoid and code_ok(code):
            return code
    raise SessionError("could not draw a new digit code")


def repeat_code(seed, walk_index, n_digits, avoid=()) -> str:
    """Deterministic new code for a repeat walk (seed and walk_index fix it)."""
    rng = random.Random(1000003 * int(seed) + 7919 * int(walk_index) + 1)
    return draw_code(rng, n_digits, avoid)


# --------------------------------------------------------------------------- session state

class SessionState(object):
    """Which walk comes next, resume and repeat bookkeeping (no I/O).

    ``schedule``: walks from ``load_schedule``. ``responses``: rows already in responses.csv.
    ``started_trial_ids`` / ``started_walk_indices``: trials that left a trace (events.csv rows,
    trial files) - a scheduled walk with a trace but no response was interrupted and must not be
    re-run under its own walk_index (that would overwrite its trial file).
    ``max_repeats``: how many times one scheduled robot walk may be repeated in total.
    """

    def __init__(self, schedule, responses=(), started_trial_ids=(), started_walk_indices=(),
                 max_repeats=1, used_codes=()):
        if not schedule:
            raise SessionError("empty schedule")
        self.schedule = [dict(w) for w in schedule]
        self.by_index = dict((w["walk_index"], w) for w in self.schedule)
        self.by_id = dict((w["trial_id"], w) for w in self.schedule)
        self.participant = self.schedule[0]["participant"]
        self.seed = self.schedule[0]["seed"]
        self.blocks = sorted(set(w["block"] for w in self.schedule))
        self.max_repeats = int(max_repeats)
        self.responses = []
        self.started_trial_ids = set(started_trial_ids)
        self.started_walk_indices = set(int(i) for i in started_walk_indices)
        self.used_walk_indices = set(self.by_index)
        self.used_trials = dict((b, set()) for b in self.blocks)
        self.used_codes = set(w["code"] for w in self.schedule) | set(str(c) for c in used_codes)
        self.repeats = {}          # trial_id of a repeat -> walk dict
        for w in self.schedule:
            self.used_trials[w["block"]].add(w["trial"])
        self.used_walk_indices |= self.started_walk_indices
        for tid in self.started_trial_ids:
            self._mark_trial_id(tid)
        for r in responses:
            self.record(r)

    # -- bookkeeping ------------------------------------------------------------------------
    def _mark_trial_id(self, tid):
        try:
            p, b, t = iof.parse_trial_id(tid)
        except ValueError:
            return
        if p == self.participant:
            self.used_trials.setdefault(b, set()).add(t)

    def record(self, row) -> None:
        """Add a responses.csv row (a finished walk)."""
        r = dict(row)
        r["walk_index"] = _as_int(r.get("walk_index"))
        r["block"] = _as_int(r.get("block"))
        r["trial"] = _as_int(r.get("trial"))
        r["valid"] = _as_bool(r.get("valid"))
        r["repeat_of"] = _none_if_empty(r.get("repeat_of"))
        self.responses.append(r)
        if r["walk_index"] is not None:
            self.used_walk_indices.add(r["walk_index"])
        if r.get("trial_id"):
            self._mark_trial_id(r["trial_id"])
        if r.get("code"):
            self.used_codes.add(str(r["code"]))
        if r["repeat_of"] and r.get("trial_id") and r["trial_id"] not in self.by_id:
            self.repeats[r["trial_id"]] = r

    def done_walk_indices(self) -> set:
        return set(r["walk_index"] for r in self.responses if r["walk_index"] is not None)

    def is_done(self, walk) -> bool:
        return walk["walk_index"] in self.done_walk_indices()

    def was_started(self, walk) -> bool:
        """True when an unanswered walk left a trace (it was interrupted)."""
        return (not self.is_done(walk)) and (walk["trial_id"] in self.started_trial_ids
                                             or walk["walk_index"] in self.started_walk_indices)

    def pending_scheduled(self, block=None) -> list:
        """Scheduled walks without a response, in walk order (optionally of one block)."""
        done = self.done_walk_indices()
        return [w for w in self.schedule
                if w["walk_index"] not in done and (block is None or w["block"] == block)]

    def resume_block(self):
        """First block to run: the block of the last response (its repeat phase may be open),
        or the first block. None when there is nothing at all to run."""
        if not self.responses:
            return self.blocks[0]
        last = self.responses[-1].get("block")
        return last if last in self.blocks else self.blocks[0]

    def blocks_to_run(self) -> list:
        """Blocks that still need work: any block with pending scheduled walks, plus the resume
        block and every block after it (repeat phases)."""
        rb = self.resume_block()
        pend = set(w["block"] for w in self.pending_scheduled())
        return [b for b in self.blocks if b in pend or b >= rb]

    def is_complete(self) -> bool:
        return not self.pending_scheduled()

    # -- repeats ----------------------------------------------------------------------------
    def root_id(self, row_or_walk) -> str:
        return row_or_walk.get("repeat_of") or row_or_walk["trial_id"]

    def attempts(self, root_trial_id) -> list:
        """Responses of the scheduled walk ``root_trial_id`` and all its repeats, in order."""
        return [r for r in self.responses if self.root_id(r) == root_trial_id]

    def n_repeats(self, root_trial_id) -> int:
        return sum(1 for r in self.responses if r.get("repeat_of") == root_trial_id)

    def repeat_candidates(self, block) -> list:
        """Scheduled ROBOT walks of ``block`` that have been run, have no valid attempt and have
        been repeated fewer than ``max_repeats`` times. Returns the original (scheduled) walks."""
        out = []
        for w in self.schedule:
            if w["block"] != block or w["type"] != "robot":
                continue
            att = self.attempts(w["trial_id"])
            if not att or any(r["valid"] is True for r in att):
                continue
            if self.n_repeats(w["trial_id"]) >= self.max_repeats:
                continue
            out.append(w)
        return out

    def new_repeat(self, original) -> dict:
        """Allocate a repeat of the scheduled walk ``original`` (or of a repeat: the root is
        used). Next free walk_index after all walks, next free trial number in the block,
        new deterministic digit code of the same length."""
        root = self.by_id.get(self.root_id(original), original)
        wi = max(self.used_walk_indices) + 1
        block = root["block"]
        trial = max(self.used_trials.get(block, set()) | {0}) + 1
        code = repeat_code(self.seed, wi, len(root["code"]), self.used_codes)
        rep = dict(root)
        rep.update({"walk_index": wi, "trial": trial, "code": code,
                    "trial_id": iof.trial_id(root["participant"], block, trial),
                    "repeat_of": root["trial_id"]})
        self.used_walk_indices.add(wi)
        self.used_trials.setdefault(block, set()).add(trial)
        self.used_codes.add(code)
        self.repeats[rep["trial_id"]] = rep
        return rep

    # -- summaries --------------------------------------------------------------------------
    def cell_summary(self) -> dict:
        """``stimulus_id -> (n scheduled robot walks with a valid attempt, n scheduled)``."""
        out = dict((sid, [0, 0]) for sid in conv.STIMULUS_IDS)
        for w in self.schedule:
            if w["type"] != "robot":
                continue
            c = out.setdefault(w["stimulus_id"], [0, 0])
            c[1] += 1
            if any(r["valid"] is True for r in self.attempts(w["trial_id"])):
                c[0] += 1
        return dict((k, tuple(v)) for k, v in out.items())


def started_from_disk(session_dir_, events_rows, synthetic=False):
    """(started_trial_ids, started_walk_indices) from events.csv rows and trial files."""
    tids = set()
    for e in events_rows:
        tid = e.get("trial_id")
        if tid and e.get("event") not in ("response",):
            tids.add(str(tid))
    return tids, trial_file_indices(session_dir_, synthetic)


def last_event(events_rows, trial_id, name):
    """Last events.csv row of ``trial_id`` named ``name`` (or None)."""
    found = None
    for e in events_rows:
        if e.get("trial_id") == trial_id and e.get("event") == name:
            found = e
    return found


def interrupted_row(walk, events_rows=(), synthetic=False) -> dict:
    """responses.csv row for a walk that was started but never answered (crash / Ctrl+C).
    Outcome / valid_auto come from its trial_end in events.csv if there is one."""
    te = last_event(events_rows, walk["trial_id"], "trial_end")
    data = te.get("data", {}) if te else {}
    outcome = data.get("outcome") or OUTCOME_INTERRUPTED
    note = "interrupted: session stopped before the answers were entered; walk re-run as a repeat"
    if synthetic:
        note = "SYNTHETIC; " + note
    return response_row(walk, na_answers(valid=False, note=note), outcome=outcome,
                        valid_auto=data.get("valid_auto"))


# --------------------------------------------------------------------------- answers (F2)

class AnswerError(ValueError):
    """An answer that does not parse; the prompt shows the message and asks again."""


_YES = ("y", "yes", "e", "evet", "true", "1")
_NO = ("n", "no", "h", "hayir", "hayır", "false", "0")
_NA = ("na", "n/a", "-")


def parse_yes_no(text, default=None, allow_na=False):
    """``y``/``yes`` (also Turkish ``e``/``evet``) -> True, ``n``/``no`` (``h``/``hayir``) ->
    False, empty -> ``default`` (error if None), ``na``/``-`` -> ``NA`` when ``allow_na``."""
    s = str(text if text is not None else "").strip().lower()
    if s == "":
        if default is None:
            raise AnswerError("please answer y or n")
        return default
    if s in _YES:
        return True
    if s in _NO:
        return False
    if allow_na and s in _NA:
        return NA
    raise AnswerError("please answer y or n%s" % (" (or na)" if allow_na else ""))


def parse_comfort(text, allow_na=True):
    """Comfort rating: an integer 1..7 (``na``/``-`` -> ``NA`` if the participant gave none)."""
    s = str(text if text is not None else "").strip().lower()
    if allow_na and s in _NA:
        return NA
    try:
        v = int(s)
    except ValueError:
        raise AnswerError("comfort must be a whole number 1-7%s" % (" (or na)" if allow_na else ""))
    if not 1 <= v <= 7:
        raise AnswerError("comfort must be between 1 and 7")
    return v


_SIDE_WORDS = {
    "R": ("r", "right", "sag", "sağ"),
    "L": ("l", "left", "sol"),
    "N": ("n", "not sure", "notsure", "unsure", "?", "dont know", "don't know", "emin degilim",
          "emin değilim", "bilmiyorum"),
}


def parse_side_answer(text, allow_na=True):
    """Side answer: ``R`` (right / sag), ``L`` (left / sol), ``N`` (not sure);
    ``na``/``-`` -> ``NA`` when no answer was given."""
    s = str(text if text is not None else "").strip().lower()
    for k, words in _SIDE_WORDS.items():
        if s in words:
            return k
    if allow_na and s in _NA:
        return NA
    raise AnswerError("side answer must be R, L or N (not sure)%s" % (" or na" if allow_na else ""))


def parse_note(text) -> str:
    """Free-text note on one line (commas allowed; newlines removed)."""
    return " ".join(str(text if text is not None else "").split())


def prompt_value(question, parser, input_fn=None, print_fn=None, max_tries=None):
    """Ask ``question`` until ``parser(answer)`` succeeds; returns the parsed value.
    ``input_fn`` / ``print_fn`` default to the builtins (looked up at call time)."""
    input_fn = input_fn or _builtin_input
    print_fn = print_fn or print
    tries = 0
    while True:
        answer = input_fn(question)
        try:
            return parser(answer)
        except AnswerError as e:
            print_fn("  -> %s" % e)
            tries += 1
            if max_tries is not None and tries >= max_tries:
                raise


def _fmt_answer(v):
    if v is True:
        return "y"
    if v is False:
        return "n"
    return str(v)


def _builtin_input(prompt=""):
    import builtins
    return builtins.input(prompt)


def collect_answers(walk, valid_auto=None, input_fn=None, print_fn=None) -> dict:
    """F2 prompts after a walk (robot mode). Returns the answer dict for ``response_row``.

    code correct (y/n/na), comfort (1-7/na), side answer (R/L/N/na; robot walks only, catch
    walks get ``NA``), valid (y/n; Enter = the controller's ``valid_auto``), note. The operator
    confirms the summary (``n`` = enter everything again).
    """
    input_fn = input_fn or _builtin_input
    print_fn = print_fn or print
    while True:
        a = {}
        a["code_correct"] = prompt_value(
            "Code %s reported correctly? [y/n/na]: " % walk["code"],
            lambda s: parse_yes_no(s, allow_na=True), input_fn, print_fn)
        a["comfort"] = prompt_value("Comfort 1-7 [na]: ", parse_comfort, input_fn, print_fn)
        if walk["type"] == "robot":
            a["side_answer"] = prompt_value("Side the robot passed on? R / L / N(not sure) [na]: ",
                                            parse_side_answer, input_fn, print_fn)
        else:
            a["side_answer"] = NA
        dflt = valid_auto if isinstance(valid_auto, bool) else None
        hint = "Y/n" if dflt is True else ("y/N" if dflt is False else "y/n")
        a["valid"] = prompt_value(
            "Trial valid? [%s] (controller: %s): "
            % (hint, "valid" if dflt is True else ("INVALID" if dflt is False else "unknown")),
            lambda s: parse_yes_no(s, default=dflt), input_fn, print_fn)
        a["note"] = parse_note(input_fn("Note (Enter = none): "))
        print_fn("  code_correct=%s comfort=%s side=%s valid=%s note=%r"
                 % (_fmt_answer(a["code_correct"]), a["comfort"], a["side_answer"],
                    _fmt_answer(a["valid"]), a["note"]))
        ok = prompt_value("Save these answers? [Y/n]: ", lambda s: parse_yes_no(s, default=True),
                          input_fn, print_fn)
        if ok:
            return a
        print_fn("  Enter the answers again.")


def na_answers(valid=None, note="") -> dict:
    """Answers for an unattended (sim) walk: everything ``NA``; ``valid`` given separately."""
    return {"code_correct": NA, "comfort": NA, "side_answer": NA, "valid": valid,
            "note": note}


def response_row(walk, answers, outcome=None, valid_auto=None) -> dict:
    """responses.csv row (INTERFACES section 4) for ``walk`` and the answer dict."""
    va = valid_auto if isinstance(valid_auto, bool) else _as_bool(valid_auto)
    valid = answers.get("valid")
    if valid is None:
        valid = va if isinstance(va, bool) else False
    return {
        "participant": walk["participant"], "block": walk["block"], "trial": walk["trial"],
        "walk_index": walk["walk_index"], "trial_id": walk["trial_id"], "type": walk["type"],
        "message": walk["message"], "side": walk["side"], "stimulus_id": walk["stimulus_id"],
        "code": walk["code"],
        "code_correct": answers.get("code_correct", NA),
        "comfort": answers.get("comfort", NA),
        "side_answer": answers.get("side_answer", NA),
        "valid": bool(valid), "valid_auto": va, "outcome": outcome or "",
        "repeat_of": walk.get("repeat_of"), "note": parse_note(answers.get("note", "")),
    }


def check_response_row(row) -> list:
    """Problems with a responses.csv row ([] = fine). Used by the tests and before writing."""
    errs = []
    for c in iof.RESPONSES_COLUMNS:
        if c not in row:
            errs.append("missing column %s" % c)
    if errs:
        return errs
    if row["code_correct"] not in (True, False, NA):
        errs.append("code_correct %r" % (row["code_correct"],))
    if row["comfort"] != NA and not (isinstance(row["comfort"], int) and 1 <= row["comfort"] <= 7):
        errs.append("comfort %r" % (row["comfort"],))
    if row["side_answer"] not in ("R", "L", "N", NA):
        errs.append("side_answer %r" % (row["side_answer"],))
    if row["type"] == "catch" and row["side_answer"] != NA:
        errs.append("catch walk with a side answer")
    if not isinstance(row["valid"], bool):
        errs.append("valid %r" % (row["valid"],))
    return errs


# --------------------------------------------------------------------------- events.csv

class EventLog(object):
    """Writes every event to events.csv (flushed per row) and lets the runner wait for one.

    Thread-safe: ``log`` is called from the ROS subscriber thread, ``wait_for`` from the main
    thread. ``t_trial`` = t - t(trial_start of the same trial_id) (empty before trial_start).
    Events of unknown trial ids are still logged (block / trial / walk_index empty).
    """

    def __init__(self, path, participant, append=True):
        self.path = str(path)
        self.participant = int(participant)
        self._writer = iof.CsvWriter(self.path, iof.EVENTS_COLUMNS, append=append, flush=True)
        self._cond = threading.Condition()
        self._walks = {}
        self._t_start = {}
        self._events = {}
        self.n_logged = 0

    def register(self, walk) -> None:
        with self._cond:
            self._walks[walk["trial_id"]] = walk

    def log(self, ev, block=None) -> dict:
        """Write one event dict ``{"t", "trial_id", "event", ...}``; returns the CSV row."""
        with self._cond:
            tid = ev.get("trial_id") or ""
            name = str(ev.get("event"))
            try:
                t = float(ev.get("t"))
            except (TypeError, ValueError):
                t = None
            if name == "trial_start" and tid and t is not None and tid not in self._t_start:
                self._t_start[tid] = t
            w = self._walks.get(tid)
            t0 = self._t_start.get(tid)
            row = {
                "participant": self.participant,
                "block": w["block"] if w else block,
                "trial": w["trial"] if w else None,
                "walk_index": w["walk_index"] if w else None,
                "trial_id": tid,
                "event": name,
                "t_ros": t,
                "t_trial": (t - t0) if (t is not None and t0 is not None) else None,
                "data": iof.event_extra(ev),
            }
            self._writer.write_row(row)
            self._events.setdefault(tid, []).append(ev)
            self.n_logged += 1
            self._cond.notify_all()
            return row

    def events(self, trial_id) -> list:
        with self._cond:
            return list(self._events.get(trial_id, []))

    def find(self, trial_id, name):
        """First event ``name`` of ``trial_id`` (or None)."""
        for ev in self.events(trial_id):
            if ev.get("event") == name:
                return ev
        return None

    def wait_for(self, trial_id, name, timeout):
        """Block up to ``timeout`` wall seconds for event ``name`` of ``trial_id``."""
        deadline = time.time() + max(0.0, float(timeout))
        with self._cond:
            while True:
                for ev in self._events.get(trial_id, []):
                    if ev.get("event") == name:
                        return ev
                left = deadline - time.time()
                if left <= 0:
                    return None
                self._cond.wait(min(left, 0.2))

    def close(self) -> None:
        with self._cond:
            self._writer.close()


def runner_event(clock_t, trial_id, name, **extra) -> dict:
    """Event dict for an event of the runner itself (``by`` = ``run_session``)."""
    extra["by"] = RUNNER_SOURCE
    return iof.make_event(clock_t, trial_id or "", name, **extra)


def parse_event_text(text):
    """``/hri/events`` payload -> event dict; malformed text -> a ``malformed_event`` dict
    (t = None) so it is still logged."""
    try:
        return iof.event_from_json(text)
    except (ValueError, TypeError) as e:
        return {"t": None, "trial_id": "", "event": "malformed_event", "raw": str(text),
                "error": str(e)}


class ElapsedClock(object):
    """Elapsed time on a clock that may jump backwards (Gazebo reset): only forward steps count."""

    def __init__(self, clock):
        self.clock = clock
        self.last = float(clock())
        self.elapsed = 0.0

    def update(self) -> float:
        now = float(self.clock())
        if now > self.last:
            self.elapsed += now - self.last
        self.last = now
        return self.elapsed


# --------------------------------------------------------------------------- trial request

def trial_request(walk, out_dir, overrides=None, synthetic=False) -> dict:
    """``/hri/trial_request`` payload (INTERFACES section 3). ``out_dir`` is made absolute.
    ``synthetic`` (extra key) tells the controller to use SYNTHETIC_ file names."""
    req = {
        "trial_id": walk["trial_id"], "participant": walk["participant"],
        "block": walk["block"], "trial": walk["trial"], "walk_index": walk["walk_index"],
        "type": walk["type"], "message": walk["message"], "side": walk["side"],
        "stimulus_id": walk["stimulus_id"], "code": str(walk["code"]),
        "out_dir": os.path.abspath(str(out_dir)), "repeat_of": walk.get("repeat_of"),
        "overrides": dict(overrides or {}),
    }
    if synthetic:
        req["synthetic"] = True
    return req


def sim_person_overrides(cfg, seed, walk_index, human="kinematic") -> dict:
    """Per-trial settings of the simulated person (sim mode only).

    ``kinematic``: walking speed drawn from N(person_sim.v_h, person_sim.v_h_sd), seeded by the
    schedule seed and walk_index (reproducible), and ``person_sim.v_h_sd = 0`` so the person model
    does not add a second draw. ``actor``: {} (an actor's speed cannot change at run time).
    """
    if human != "kinematic":
        return {}
    from .config import get
    mean = float(get(cfg, "person_sim.v_h"))
    sd = float(get(cfg, "person_sim.v_h_sd", 0.0) or 0.0)
    rng = random.Random(1000003 * int(seed) + int(walk_index))
    v = rng.gauss(mean, sd) if sd > 0 else mean
    v = max(v, 0.05)
    return {"person_sim.v_h": round(v, 4), "person_sim.v_h_sd": 0.0}


SIM_DEFAULT_OVERRIDES = {"robot_pose.source": "sim_truth", "audio.mode": "log"}


def merged_overrides(*dicts) -> dict:
    """Later dicts win."""
    out = {}
    for d in dicts:
        out.update(d or {})
    return out


def check_speed_limit(cfg) -> None:
    """The pass controller refuses every trial with ``robot.v_robot > robot.v_robot_limit``
    (trial_logic: ``validate(cfg)`` without ``allow_over_limit``). The runner applies the same
    rule in robot AND sim mode, so a session never starts in which every request is refused."""
    from .config import get
    try:
        v, lim = float(get(cfg, "robot.v_robot")), float(get(cfg, "robot.v_robot_limit"))
    except (KeyError, TypeError, ValueError):
        return                                   # missing / bad keys: validate() reports them
    if v > lim + 1e-12:
        raise SessionError(
            "robot.v_robot %.3f > robot.v_robot_limit %.3f: the pass controller refuses such a "
            "request (abort request_invalid). The limit is part of the controller's safety "
            "envelope and cannot be raised per trial: for a faster simulated robot raise it on "
            "the CONTROLLER launch (set:=\"robot.v_robot_limit=%.2f\", or make_corridor.py / "
            "run.sh --set robot.v_robot_limit=%.2f), then --set robot.v_robot=%.2f here"
            % (v, lim, v, v, v))


# --------------------------------------------------------------------------- controller settings

DEFAULT_CONTROLLER_NODE = "/pass_controller"


def set_list(value) -> list:
    """The ``~set`` launch parameter as a list of ``a.b=value`` strings (same rule as
    pass_controller.py / lidar_person_tracker.py: a list, or one space-separated string)."""
    if value is None or value == "":
        return []
    if isinstance(value, (list, tuple)):
        return [str(v) for v in value]
    return str(value).split()


def resolve_controller_settings(params, request_overrides=None, runner_cfg=None):
    """What the pass controller actually runs a trial with.

    ``params``: the controller node's private ROS params (namespace ``/pass_controller`` on the ROS parameter server,
    set by experiment_robot.launch / experiment_sim.launch: ``config``, ``set``,
    ``audio_mode``, ``audio_device``, ``person_source``, ...), or None if unknown.
    ``request_overrides``: the overrides the runner sends in every trial request.

    The controller loads ``~config`` (default config/experiment.yaml) with the launch-level
    ``~set`` overrides, applies each request's overrides on top (trial_logic) and plays audio with
    ``~audio_mode`` / ``~audio_device`` (defaults: its config's ``audio.mode`` /
    ``audio.aplay_device``; request overrides of audio.* do not change its player).

    The controller's per-trial refusal rules (``trial_logic.trial_config``: request overrides of
    the safety envelope ``PROTECTED_KEYS`` / ``safety.*`` unless its ``allow_safety_overrides``
    param is true, ``robot.v_robot`` against its BASE ``robot.v_robot_limit``) are applied here
    too, so a session in which the controller would refuse every walk never starts.

    Returns a dict: ``known`` (False when ``params`` is None: then ``config`` is ``runner_cfg``),
    ``config`` (the effective per-trial base config, with ``audio.mode`` / ``audio.aplay_device``
    set to the controller's real player), ``audio_mode``, ``audio_device``, ``launch_set``
    (dict), ``config_path``, ``params`` (JSON-safe copy), ``notes`` (list of strings).
    Raises SessionError when the controller's config cannot be loaded or would refuse every trial.
    """
    from .config import ConfigError, get, load_config, parse_set_args
    from .trial_logic import trial_config
    notes = []
    if params is None:
        if runner_cfg is None:
            raise SessionError("controller settings unknown and no runner config given")
        return {"known": False, "config": runner_cfg,
                "audio_mode": str(get(runner_cfg, "audio.mode", "log")),
                "audio_device": str(get(runner_cfg, "audio.aplay_device", "default")),
                "launch_set": {}, "config_path": getattr(runner_cfg, "path", None),
                "params": None, "notes": notes}
    if not isinstance(params, dict):
        raise SessionError("controller params are not a mapping: %r" % (params,))
    path = params.get("config") or None
    try:
        launch_set = parse_set_args(set_list(params.get("set")))
        base = load_config(path, overrides=launch_set)
        check_speed_limit(base)
        allow = params.get("allow_safety_overrides", False)
        allow = allow if isinstance(allow, bool) else str(allow).strip().lower() in (
            "1", "true", "yes")
        eff, problems, _ = trial_config(base, request_overrides or {}, allow)
        if problems:
            raise SessionError(
                "the pass controller (config %s, launch set %r) would refuse every trial "
                "request of this session (abort request_invalid):\n  - %s\nSettings of the "
                "safety envelope (robot.v_robot_limit, safety.*, robot.stop_x, start_x, dec_v, "
                "...) must be set on the controller launch (set:=\"key=value\"), not with "
                "run_session.py --set." % (path or "default", params.get("set"),
                                          "\n  - ".join(problems)))
        eff.path = getattr(base, "path", path)
    except ConfigError as exc:
        raise SessionError("the pass controller's config (%s, launch set %r) plus this runner's "
                           "overrides is not usable; every trial would be refused: %s"
                           % (path or "default", params.get("set"), exc))
    except (OSError, ValueError) as exc:
        raise SessionError("cannot load the pass controller's config %s: %s" % (path, exc))
    mode = params.get("audio_mode") or get(base, "audio.mode", "log")
    dev = params.get("audio_device") or get(base, "audio.aplay_device", "default")
    req_ov = request_overrides or {}
    for key, actual in (("audio.mode", mode), ("audio.aplay_device", dev)):
        if key in req_ov and str(req_ov[key]) != str(actual):
            notes.append("the request override %s=%s does not change the pass controller's audio "
                         "player (it uses %s from its launch); the session records %s"
                         % (key, req_ov[key], actual, actual))
    eff.set_path("audio.mode", str(mode))
    eff.set_path("audio.aplay_device", str(dev))
    safe = dict((str(k), v if isinstance(v, (str, int, float, bool)) or v is None else str(v))
                for k, v in params.items())
    return {"known": True, "config": eff, "audio_mode": str(mode), "audio_device": str(dev),
            "launch_set": dict(launch_set), "config_path": eff.path, "params": safe,
            "notes": notes}


def manual_key_hint(walk, manual) -> str:
    """Key hint printed while a walk runs (Wizard-of-Oz, ``trigger.mode: manual``). Catch walk:
    one press ends it (``catch_done``); without a person estimate (person_source none) that is
    the ONLY way it ends before the trial timeout (then outcome ``timeout``, invalid)."""
    if not manual:
        return ""
    if str(walk.get("type")) == "catch":
        return ("; t / space = END this CATCH walk when the participant is at the goal line "
                "(robot does not move)")
    return "; t / space = MANUAL TRIGGER (1st: robot start, 2nd: message)"


def audio_device_problems(audio_mode, device, robot_mode, allow_default=False) -> list:
    """Robot mode: the pass controller plays through aplay on ``device``. ``default`` is most
    likely NOT the robot's USB speaker on the Orin (HDMI), and aplay exits 0 there, so the
    participant would hear nothing while every chime / message is logged as played. Refused
    unless ``allow_default`` (run_session --allow-default-device, recorded in session.json)."""
    if not robot_mode or str(audio_mode) != "aplay" or allow_default:
        return []
    if str(device or "default").strip() in ("", "default"):
        return ["the pass controller plays audio on ALSA device 'default', most likely NOT the "
                "robot's USB speaker (aplay -L; set audio.aplay_device in the config, or launch "
                "audio_device:=..., and check with robot_session.sh sound); use "
                "--allow-default-device only if 'default' was verified to be the speaker"]
    return []


def sync_chime_problems(audio_mode, chime_file, which=None) -> list:
    """Why the block sync chime cannot be played on this machine (empty list = it can).
    The chime is played with ``aplay`` on the device the pass controller uses (remote mode: by
    the controller's laptop player, see run_session.sync_chime); without it the
    camera video has no sync anchor (tracking/sync.py ignores ``played: false`` events)."""
    if which is None:
        import shutil
        which = shutil.which
    out = []
    if str(audio_mode) not in ("aplay", "remote"):
        out.append("the pass controller's audio mode is %r, not 'aplay' or 'remote' (no speaker "
                   "output)" % (audio_mode,))
    if not chime_file:
        out.append("the stimulus manifest names no sync_chime_file")
    elif not os.path.isfile(str(chime_file)):
        out.append("sync chime file not found: %s" % chime_file)
    if str(audio_mode) == "aplay" and not which("aplay"):
        out.append("aplay is not installed on this machine (apt install alsa-utils)")
    return out


# --------------------------------------------------------------------------- session.json

def git_info(repo_root) -> dict:
    """``{"commit", "dirty", "branch"}`` from git (values None when git / .git is missing)."""
    def run(*args):
        try:
            out = subprocess.check_output(("git",) + args, cwd=str(repo_root),
                                          stderr=subprocess.DEVNULL)
            return out.decode("utf-8", "replace").strip()
        except (OSError, subprocess.CalledProcessError):
            return None
    commit = run("rev-parse", "HEAD")
    status = run("status", "--porcelain", "--untracked-files=no") if commit else None
    branch = run("rev-parse", "--abbrev-ref", "HEAD") if commit else None
    return {"commit": commit, "dirty": (bool(status) if status is not None else None),
            "branch": branch}


def code_hash(repo_root) -> str:
    """sha256 over ``src/hearing_pass/*.py`` and ``scripts/*.py`` (sorted relative paths and
    bytes): identifies the code even where git is not available (robot container)."""
    h = hashlib.sha256()
    files = []
    for sub in (os.path.join("src", "hearing_pass"), "scripts"):
        d = os.path.join(str(repo_root), sub)
        if os.path.isdir(d):
            for name in os.listdir(d):
                if name.endswith(".py"):
                    files.append(os.path.join(sub, name))
    for rel in sorted(f.replace(os.sep, "/") for f in files):
        h.update(rel.encode("utf-8") + b"\0")
        with open(os.path.join(str(repo_root), rel), "rb") as f:
            h.update(f.read().replace(b"\r\n", b"\n"))
        h.update(b"\0")
    return h.hexdigest()


def manifest_info(manifest_path) -> dict:
    """Manifest path, hash, placeholder status.

    Uses ``hearing_pass.stimuli.load_manifest`` (T3) when available: ``hash`` then covers the
    manifest and every referenced WAV. Otherwise (or when it fails) the hash is the manifest
    file's sha256 and ``error`` says why.
    """
    info = {"path": os.path.abspath(str(manifest_path)) if manifest_path else None,
            "hash": None, "hash_kind": None, "placeholder_ids": None, "any_placeholder": None,
            "stimulus_ids": None, "sync_chime_file": None, "error": None}
    if not manifest_path or not os.path.isfile(str(manifest_path)):
        info["error"] = "manifest not found"
        return info
    try:
        from . import stimuli
        m = stimuli.load_manifest(str(manifest_path))
        info["stimulus_ids"] = sorted(m.stimuli.keys())
        info["sync_chime_file"] = getattr(m, "sync_chime_file", None)
        if hasattr(m, "placeholder_ids"):
            info["placeholder_ids"] = list(m.placeholder_ids())
        if hasattr(m, "any_placeholder"):
            info["any_placeholder"] = bool(m.any_placeholder())
        if hasattr(m, "hash"):
            info["hash"] = m.hash()
            info["hash_kind"] = "manifest+wav (stimuli.Manifest.hash)"
    except Exception as e:  # noqa: BLE001 - any T3 problem is reported, never fatal here
        info["error"] = "%s: %s" % (type(e).__name__, e)
    if info["hash"] is None:
        info["hash"] = sha256_file(manifest_path)
        info["hash_kind"] = "manifest file only"
    return info


def build_session_info(participant, seed, mode, cfg, repo_root, schedule_path, manifest,
                       overrides=None, f1=None, human=None, max_repeats=None,
                       argv=None) -> dict:
    """Content of session.json (INTERFACES section 4) at session start."""
    from .config import get
    cfg_dict = cfg.to_dict() if hasattr(cfg, "to_dict") else dict(cfg)
    g = git_info(repo_root)
    synthetic = mode == "sim"
    info = {
        "participant": int(participant),
        "participant_tag": iof.participant_tag(participant),
        "seed": int(seed),
        "mode": mode,
        "synthetic": synthetic,
        "setting": get(cfg, "setting", None),
        "git_commit": g["commit"],
        "git_dirty": g["dirty"],
        "git_branch": g["branch"],
        "code_hash": code_hash(repo_root),
        "config": cfg_dict,
        "config_hash": sha256_json(cfg_dict),
        "config_path": getattr(cfg, "path", None),
        "overrides": dict(overrides or {}),
        "manifest_hash": manifest.get("hash"),
        "manifest": manifest,
        "schedule_path": os.path.abspath(str(schedule_path)),
        "schedule_hash": sha256_file(schedule_path),
        "f1": f1,
        "start_time": now_iso(),
        "end_time": None,
        "status": "running",
        "trigger_mode": get(cfg, "trigger.mode", None),
        "max_repeats": max_repeats,
        "resumes": [],
        "runner": {"script": "scripts/run_session.py", "argv": list(argv or []),
                   "python": platform.python_version(), "platform": platform.platform()},
    }
    if synthetic:
        info["human"] = human
        info["label"] = ("SYNTHETIC: simulation output (Gazebo, simulated person); "
                         "not experimental data")
    return info


def config_diff(old, new) -> list:
    """``["robot.v_robot: 0.8 -> 0.7", ...]`` between two (nested) config dicts."""
    from .config import flatten
    a, b = flatten(old or {}), flatten(new or {})
    out = []
    for k in sorted(set(a) | set(b)):
        if a.get(k, "<missing>") != b.get(k, "<missing>"):
            out.append("%s: %r -> %r" % (k, a.get(k, "<missing>"), b.get(k, "<missing>")))
    return out


# --------------------------------------------------------------------------- display

_FONT = {
    "0": [" ### ", "#   #", "#  ##", "# # #", "##  #", "#   #", " ### "],
    "1": ["  #  ", " ##  ", "# #  ", "  #  ", "  #  ", "  #  ", "#####"],
    "2": [" ### ", "#   #", "    #", "   # ", "  #  ", " #   ", "#####"],
    "3": [" ### ", "#   #", "    #", "  ## ", "    #", "#   #", " ### "],
    "4": ["   # ", "  ## ", " # # ", "#  # ", "#####", "   # ", "   # "],
    "5": ["#####", "#    ", "#### ", "    #", "    #", "#   #", " ### "],
    "6": [" ### ", "#    ", "#    ", "#### ", "#   #", "#   #", " ### "],
    "7": ["#####", "    #", "   # ", "  #  ", " #   ", " #   ", " #   "],
    "8": [" ### ", "#   #", "#   #", " ### ", "#   #", "#   #", " ### "],
    "9": [" ### ", "#   #", "#   #", " ####", "    #", "    #", " ### "],
    " ": ["     "] * 7,
}


def big_text(code, char="#", scale=2) -> str:
    """The digit code as 7-line block letters (each pixel ``scale`` characters wide)."""
    s = str(code)
    lines = []
    for row in range(7):
        parts = []
        for ch in s:
            glyph = _FONT.get(ch, _FONT[" "])[row]
            parts.append("".join((char if p == "#" else " ") * scale for p in glyph))
        lines.append((" " * scale * 2).join(parts).rstrip())
    return "\n".join(lines)


CLEAR_SCREEN = "\033[2J\033[3J\033[H"


def walk_label(walk) -> str:
    rep = (" REPEAT of %s" % walk["repeat_of"]) if walk.get("repeat_of") else ""
    what = ("%s %s (%s)" % (walk["type"], walk["stimulus_id"], conv.message_text(
        walk["message"], walk["side"]))) if walk["type"] == "robot" else \
        "catch (robot does not move; logged as %s)" % walk["stimulus_id"]
    return "walk %d  %s  block %d trial %d  %s%s" % (
        walk["walk_index"], walk["trial_id"], walk["block"], walk["trial"], what, rep)


def format_plan(state, sim=False, max_repeats=0) -> str:
    """Dry-run text: what the runner will do next."""
    lines = []
    done = state.done_walk_indices()
    lines.append("participant %d, seed %d: %d scheduled walks, %d answered so far%s"
                 % (state.participant, state.seed, len(state.schedule), len(done),
                    " (+%d repeats)" % len(state.repeats) if state.repeats else ""))
    if state.is_complete() and not any(state.repeat_candidates(b) for b in state.blocks):
        lines.append("All scheduled walks have responses: nothing to run.")
        return "\n".join(lines)
    for b in state.blocks_to_run():
        pend = state.pending_scheduled(b)
        lines.append("Block %d: %d walk(s) to run" % (b, len(pend)))
        for w in pend:
            flag = "  [INTERRUPTED earlier: re-run as a repeat]" if state.was_started(w) else ""
            lines.append("  " + walk_label(w) + ("" if sim else "  code %s" % w["code"]) + flag)
        cands = state.repeat_candidates(b)
        if max_repeats > 0:
            lines.append("  then: repeats of invalid robot walks of block %d (max %d each)%s"
                         % (b, max_repeats, (": now %s" % ", ".join(c["trial_id"] for c in cands))
                            if cands else ""))
    return "\n".join(lines)


def format_cell_summary(state) -> str:
    cs = state.cell_summary()
    return "valid robot walks per stimulus: " + ", ".join(
        "%s %d/%d" % (k, v[0], v[1]) for k, v in sorted(cs.items()))


def python_version_ok() -> bool:
    return sys.version_info >= (3, 8)
