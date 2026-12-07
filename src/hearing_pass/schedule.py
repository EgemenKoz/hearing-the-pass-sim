"""Trial schedule of one participant (task T2; ROS-free, Python 3.8, stdlib only).

A session is ``n_blocks`` blocks of ``robot_per_block`` robot walks plus ``catch_per_block``
catch walks (config ``session.*``; default 3 x (8 + 2) = 30 walks). Rows follow
docs/INTERFACES.md section 4: ``participant, seed, block, trial, walk_index, type, message, side,
stimulus_id, code``.

Constraints (checked by ``check_schedule``):

* every message x side cell appears exactly ``n_blocks * robot_per_block / 6`` times over the
  session's robot walks (default 4);
* within each block every message appears floor(r/3) or ceil(r/3) times (default 2 or 3) and each
  side exactly r/2 times (default 4);
* no message more than ``MAX_MESSAGE_RUN`` (2) and no side more than ``MAX_SIDE_RUN`` (3) times in
  a row. Runs are counted over the ROBOT walks of the whole session in walk order: they continue
  across block boundaries (the session is continuous) and catch walks are transparent (they
  neither break nor extend a run, because the participant hears nothing on a catch walk);
* catch walks are never the first walk of a block and never adjacent in walk order (also not
  across a block boundary);
* catch walks carry a message / side for logging only: over the session the catch walks cover
  the 6 cells as evenly as possible (default: each cell exactly once);
* every walk has a digit code of 4 or 5 digits: first digit 1-9 (no leading zero, so spreadsheet
  tools cannot strip it), no two identical adjacent digits, all codes unique in the session.
  ``code_digits='mixed'`` (default) gives half of the walks of every message x side cell (and
  of the catch walks) a 4-digit code and the other half a 5-digit code, so code difficulty is
  balanced across conditions.

Randomness: one ``random.Random(seed)`` and only its ``random()`` method (Mersenne Twister,
identical output on every platform and Python 3.x version); shuffles and draws are implemented
here instead of using ``random.shuffle`` / ``randrange`` so the stream cannot change with the
Python version. Never ``hash()``, never numpy. The order of the robot walks is drawn by
rejection sampling: a uniform random permutation of the session's 24 cell tokens is accepted
only when it satisfies all block and run constraints, so the accepted schedule is uniformly
distributed over all valid orders. Catch positions are drawn uniformly from the valid position
sets of each block.

Usage::

    from hearing_pass.schedule import generate_schedule, check_schedule, write_schedule
    rows = generate_schedule(3)                 # seed defaults to the participant ID
    assert check_schedule(rows) == []
    csv_path, json_path = write_schedule(rows, "data/P003")
"""
from __future__ import annotations

import io
import json
import os

from . import conventions as conv
from . import io_formats as iof

SCHEDULE_VERSION = 1          # bump when the algorithm changes (written into the JSON)
MAX_MESSAGE_RUN = 2
MAX_SIDE_RUN = 3
CODE_DIGITS_OPTIONS = ("mixed", "4", "5")
DEFAULT_MAX_ATTEMPTS = 2000000

# Fixed cell order (never iterate over a set or dict whose order could differ).
CELLS = tuple((m, s) for m in conv.MESSAGES for s in conv.SIDES)


class ScheduleError(ValueError):
    """Raised for impossible parameters, a failed search or an invalid schedule file."""


# --------------------------------------------------------------------------- random helpers

def _randbelow(rng, n: int) -> int:
    """Integer in [0, n) from ``rng.random()`` only (stable across Python versions)."""
    if n <= 0:
        raise ValueError("n must be positive")
    k = int(rng.random() * n)
    return k if k < n else n - 1


def _shuffle(rng, seq: list) -> None:
    """In-place Fisher-Yates shuffle driven by ``rng.random()``."""
    for i in range(len(seq) - 1, 0, -1):
        j = _randbelow(rng, i + 1)
        seq[i], seq[j] = seq[j], seq[i]


def _make_rng(seed: int):
    import random
    return random.Random(int(seed))


# --------------------------------------------------------------------------- parameters

_DEFAULT_SESSION = {}


def _default_session() -> dict:
    """``session`` section of the repo config/experiment.yaml (loaded once per process)."""
    if not _DEFAULT_SESSION:
        from .config import load_config
        _DEFAULT_SESSION.update(dict(load_config()["session"]))
    return _DEFAULT_SESSION


def session_params(cfg=None, n_blocks=None, robot_per_block=None, catch_per_block=None) -> dict:
    """Block / session sizes from config ``session.*`` (explicit arguments win; ``cfg=None``
    reads the repo's config/experiment.yaml)."""
    def pick(explicit, key):
        if explicit is not None:
            return int(explicit)
        sess = _default_session() if cfg is None else cfg["session"]
        return int(sess[key])

    p = {
        "n_blocks": pick(n_blocks, "n_blocks"),
        "robot_per_block": pick(robot_per_block, "robot_per_block"),
        "catch_per_block": pick(catch_per_block, "catch_per_block"),
    }
    _check_params(p)
    return p


def _check_params(p: dict) -> None:
    nb, r, c = p["n_blocks"], p["robot_per_block"], p["catch_per_block"]
    if nb < 1 or r < 0 or c < 0 or r + c < 1:
        raise ScheduleError("bad session sizes: %r" % (p,))
    if r % len(conv.SIDES) != 0:
        raise ScheduleError("robot_per_block (%d) must be even (each side r/2 times per block)" % r)
    if (nb * r) % len(CELLS) != 0:
        raise ScheduleError("n_blocks * robot_per_block (%d) must be a multiple of %d so every "
                            "message x side cell appears equally often" % (nb * r, len(CELLS)))
    # catch: not first, not adjacent -> at most ceil((walks_per_block - 1) / 2)
    walks = r + c
    if c > walks // 2:
        raise ScheduleError("catch_per_block (%d) too large for %d walks per block (catch walks "
                            "may not be first or adjacent)" % (c, walks))


def _message_bounds(r: int):
    lo = r // len(conv.MESSAGES)
    hi = lo if r % len(conv.MESSAGES) == 0 else lo + 1
    return lo, hi


# --------------------------------------------------------------------------- constraints

def _max_run(values) -> int:
    best = run = 0
    prev = object()
    for v in values:
        run = run + 1 if v == prev else 1
        prev = v
        best = max(best, run)
    return best


def _robot_order_ok(tokens, nb: int, r: int) -> bool:
    """Block counts and run constraints for a flat list of (message, side) robot walks."""
    # Runs first, with early exit (this is the hot loop of the rejection sampler).
    m_run = s_run = 0
    prev_m = prev_s = None
    for m, s in tokens:
        m_run = m_run + 1 if m == prev_m else 1
        s_run = s_run + 1 if s == prev_s else 1
        if m_run > MAX_MESSAGE_RUN or s_run > MAX_SIDE_RUN:
            return False
        prev_m, prev_s = m, s
    lo, hi = _message_bounds(r)
    half = r // 2
    for b in range(nb):
        blk = tokens[b * r:(b + 1) * r]
        for m in conv.MESSAGES:
            n = sum(1 for t in blk if t[0] == m)
            if n < lo or n > hi:
                return False
        if sum(1 for t in blk if t[1] == "L") != half:
            return False
    return True


def _catch_position_sets(walks: int, c: int) -> list:
    """All valid sets of catch positions (1-based trial numbers) in one block, in a fixed order."""
    out = []

    def rec(start, chosen):
        if len(chosen) == c:
            out.append(tuple(chosen))
            return
        for pos in range(start, walks + 1):
            if chosen and pos - chosen[-1] < 2:
                continue
            rec(pos + 1, chosen + [pos])

    rec(2, [])  # position 1 (first walk of a block) is never a catch walk
    return out


# --------------------------------------------------------------------------- codes

def _draw_code(rng, digits: int) -> str:
    d = [1 + _randbelow(rng, 9)]
    while len(d) < digits:
        k = _randbelow(rng, 9)          # one of the 9 digits different from the previous one
        d.append(k if k < d[-1] else k + 1)
    return "".join(str(x) for x in d)


def code_ok(code) -> bool:
    """4 or 5 digits, no leading zero, no two identical adjacent digits."""
    s = str(code)
    if len(s) not in (4, 5) or not s.isdigit() or s[0] == "0":
        return False
    return all(s[i] != s[i + 1] for i in range(len(s) - 1))


def _code_lengths(rng, rows: list, code_digits: str) -> list:
    """Code length per walk. 'mixed': within each cell (and among catch walks) half 4, half 5."""
    if code_digits in ("4", "5"):
        return [int(code_digits)] * len(rows)
    groups = []
    keys = [("robot",) + cell for cell in CELLS] + [("catch",)]
    for key in keys:
        idx = [i for i, row in enumerate(rows)
               if (row["type"] == "catch" and key == ("catch",))
               or (row["type"] == "robot" and key[0] == "robot"
                   and (row["message"], row["side"]) == key[1:])]
        groups.append(idx)
    lengths = [0] * len(rows)
    for idx in groups:
        n = len(idx)
        if n == 0:
            continue
        n4 = n // 2
        if n % 2 == 1 and _randbelow(rng, 2) == 0:
            n4 += 1
        lens = [4] * n4 + [5] * (n - n4)
        _shuffle(rng, lens)
        for i, ln in zip(idx, lens):
            lengths[i] = ln
    return lengths


# --------------------------------------------------------------------------- generator

def generate_schedule(participant, seed=None, cfg=None, n_blocks=None, robot_per_block=None,
                      catch_per_block=None, code_digits: str = "mixed",
                      max_attempts: int = DEFAULT_MAX_ATTEMPTS) -> list:
    """Schedule rows (dicts with the SCHEDULE_COLUMNS keys) of one participant.

    ``seed`` defaults to the participant ID. Same (participant, seed, sizes, code_digits) ->
    identical rows on every platform and Python version.
    """
    participant = int(participant)
    if participant < 1 or participant > 999:
        raise ScheduleError("participant must be 1..999 (zero-padded to 3 digits), got %r"
                            % (participant,))
    seed = participant if seed is None else int(seed)
    if seed < 0:
        raise ScheduleError("seed must be >= 0 (random.seed ignores the sign), got %r" % (seed,))
    code_digits = str(code_digits)
    if code_digits not in CODE_DIGITS_OPTIONS:
        raise ScheduleError("code_digits must be one of %s" % (CODE_DIGITS_OPTIONS,))
    p = session_params(cfg, n_blocks, robot_per_block, catch_per_block)
    nb, r, c = p["n_blocks"], p["robot_per_block"], p["catch_per_block"]
    walks = r + c
    rng = _make_rng(seed)

    # 1) robot walks: rejection sampling over uniform permutations of the cell tokens.
    per_cell = nb * r // len(CELLS)
    tokens = [cell for cell in CELLS for _ in range(per_cell)]
    for _attempt in range(int(max_attempts)):
        _shuffle(rng, tokens)
        if _robot_order_ok(tokens, nb, r):
            break
    else:
        raise ScheduleError("no valid robot-walk order found in %d attempts" % max_attempts)
    robot_tokens = list(tokens)

    # 2) catch positions per block (uniform over valid position sets).
    pos_sets = _catch_position_sets(walks, c)
    if not pos_sets:
        raise ScheduleError("no valid catch positions for %d walks with %d catch" % (walks, c))
    catch_pos = [pos_sets[_randbelow(rng, len(pos_sets))] for _ in range(nb)]

    # 3) logging-only message / side of catch walks: cells as evenly as possible.
    n_catch = nb * c
    catch_tokens = []
    while len(catch_tokens) < n_catch:
        batch = list(CELLS)
        _shuffle(rng, batch)
        catch_tokens.extend(batch)
    catch_tokens = catch_tokens[:n_catch]

    # 4) assemble rows
    rows = []
    ri = ci = 0
    walk_index = 0
    for b in range(nb):
        for t in range(1, walks + 1):
            walk_index += 1
            if t in catch_pos[b]:
                typ, (m, s) = "catch", catch_tokens[ci]
                ci += 1
            else:
                typ, (m, s) = "robot", robot_tokens[ri]
                ri += 1
            rows.append({
                "participant": participant, "seed": seed, "block": b + 1, "trial": t,
                "walk_index": walk_index, "type": typ, "message": m, "side": s,
                "stimulus_id": conv.stimulus_id(m, s), "code": "",
            })

    # 5) digit codes
    lengths = _code_lengths(rng, rows, code_digits)
    used = set()
    for row, ln in zip(rows, lengths):
        while True:
            code = _draw_code(rng, ln)
            if code not in used:
                break
        used.add(code)
        row["code"] = code

    problems = check_schedule(rows, nb, r, c)
    if problems:  # cannot happen unless the code above is broken
        raise ScheduleError("generated schedule violates constraints: %s" % "; ".join(problems))
    return rows


def schedule_from_config(cfg, participant, seed=None, **kwargs) -> list:
    """``generate_schedule`` with the session sizes from ``cfg``."""
    return generate_schedule(participant, seed=seed, cfg=cfg, **kwargs)


# --------------------------------------------------------------------------- checks

def check_schedule(rows, n_blocks=None, robot_per_block=None, catch_per_block=None,
                   cfg=None) -> list:
    """List of human-readable constraint violations (empty list = valid).

    Sizes default to ``cfg`` / config ``session.*`` (see ``session_params``).
    """
    p = session_params(cfg, n_blocks, robot_per_block, catch_per_block)
    nb, r, c = p["n_blocks"], p["robot_per_block"], p["catch_per_block"]
    walks = r + c
    errs = []
    rows = list(rows)
    if len(rows) != nb * walks:
        return ["expected %d walks, found %d" % (nb * walks, len(rows))]

    # identity / numbering
    parts = set(str(row["participant"]) for row in rows)
    seeds = set(str(row["seed"]) for row in rows)
    if len(parts) != 1:
        errs.append("more than one participant: %s" % sorted(parts))
    if len(seeds) != 1:
        errs.append("more than one seed: %s" % sorted(seeds))
    for i, row in enumerate(rows):
        exp_b, exp_t = i // walks + 1, i % walks + 1
        if (int(row["walk_index"]), int(row["block"]), int(row["trial"])) != (i + 1, exp_b, exp_t):
            errs.append("row %d: walk_index/block/trial %s/%s/%s, expected %d/%d/%d"
                        % (i + 1, row["walk_index"], row["block"], row["trial"],
                           i + 1, exp_b, exp_t))
        if row["type"] not in conv.TRIAL_TYPES:
            errs.append("walk %d: bad type %r" % (i + 1, row["type"]))
        if row["message"] not in conv.MESSAGES or row["side"] not in conv.SIDES:
            errs.append("walk %d: bad message/side %r/%r" % (i + 1, row["message"], row["side"]))
            continue
        if row["stimulus_id"] != conv.stimulus_id(row["message"], row["side"]):
            errs.append("walk %d: stimulus_id %r does not match %s/%s"
                        % (i + 1, row["stimulus_id"], row["message"], row["side"]))
    if errs:
        return errs

    robot = [row for row in rows if row["type"] == "robot"]
    catch = [row for row in rows if row["type"] == "catch"]

    # session cell counts
    per_cell = nb * r // len(CELLS)
    for cell in CELLS:
        n = sum(1 for row in robot if (row["message"], row["side"]) == cell)
        if n != per_cell:
            errs.append("cell %s_%s appears %d times, expected %d" % (cell + (n, per_cell)))

    # per-block counts
    lo, hi = _message_bounds(r)
    for b in range(1, nb + 1):
        blk = [row for row in rows if int(row["block"]) == b]
        rb = [row for row in blk if row["type"] == "robot"]
        cb = [row for row in blk if row["type"] == "catch"]
        if len(rb) != r or len(cb) != c:
            errs.append("block %d: %d robot / %d catch, expected %d / %d"
                        % (b, len(rb), len(cb), r, c))
        for m in conv.MESSAGES:
            n = sum(1 for row in rb if row["message"] == m)
            if n < lo or n > hi:
                errs.append("block %d: message %s %d times, expected %d..%d" % (b, m, n, lo, hi))
        for s in conv.SIDES:
            n = sum(1 for row in rb if row["side"] == s)
            if n != r // 2:
                errs.append("block %d: side %s %d times, expected %d" % (b, s, n, r // 2))
        for row in cb:
            if int(row["trial"]) == 1:
                errs.append("block %d: catch walk is first" % b)

    # runs over robot walks, across blocks, catch transparent
    mr = _max_run([row["message"] for row in robot])
    sr = _max_run([row["side"] for row in robot])
    if mr > MAX_MESSAGE_RUN:
        errs.append("a message repeats %d times in a row (max %d)" % (mr, MAX_MESSAGE_RUN))
    if sr > MAX_SIDE_RUN:
        errs.append("a side repeats %d times in a row (max %d)" % (sr, MAX_SIDE_RUN))

    # catch walks never adjacent in walk order (also across blocks)
    for a, b2 in zip(rows, rows[1:]):
        if a["type"] == "catch" and b2["type"] == "catch":
            errs.append("catch walks %s and %s are back to back" % (a["walk_index"],
                                                                     b2["walk_index"]))

    # catch logging cells as even as possible
    if catch:
        counts = [sum(1 for row in catch if (row["message"], row["side"]) == cell)
                  for cell in CELLS]
        if max(counts) - min(counts) > 1:
            errs.append("catch walks cover the cells unevenly: %s" % counts)

    # codes
    codes = [str(row["code"]) for row in rows]
    for row, code in zip(rows, codes):
        if not code_ok(code):
            errs.append("walk %s: bad code %r" % (row["walk_index"], code))
    if len(set(codes)) != len(codes):
        errs.append("codes are not unique")
    return errs


def validate_schedule(rows, **kwargs) -> None:
    """Raise ScheduleError listing every violation (see ``check_schedule``)."""
    problems = check_schedule(rows, **kwargs)
    if problems:
        raise ScheduleError("invalid schedule:\n  " + "\n  ".join(problems))


# --------------------------------------------------------------------------- files

def _normalise_row(row) -> dict:
    """Typed row: ints for participant/seed/block/trial/walk_index, strings elsewhere."""
    out = {}
    for k in iof.SCHEDULE_COLUMNS:
        if k not in row:
            raise ScheduleError("schedule row without %r: %r" % (k, row))
        v = row[k]
        if k in ("participant", "seed", "block", "trial", "walk_index"):
            out[k] = int(v)
        else:
            out[k] = "" if v is None else str(v)
    return out


def schedule_meta(rows, code_digits=None, cfg=None) -> dict:
    """Metadata block of the JSON file."""
    nb = max(int(row["block"]) for row in rows)
    walks = len(rows) // nb
    c = sum(1 for row in rows if row["type"] == "catch") // nb
    meta = {
        "participant": int(rows[0]["participant"]),
        "seed": int(rows[0]["seed"]),
        "schedule_version": SCHEDULE_VERSION,
        "generator": "scripts/make_schedule.py (hearing_pass.schedule)",
        "rng": "python random.Random(seed).random() (Mersenne Twister)",
        "n_blocks": nb,
        "robot_per_block": walks - c,
        "catch_per_block": c,
        "n_walks": len(rows),
        "constraints": {
            "max_message_run": MAX_MESSAGE_RUN,
            "max_side_run": MAX_SIDE_RUN,
            "runs": "robot walks only, across block boundaries, catch walks transparent",
            "catch": "not first in a block, never back to back",
        },
    }
    if code_digits is not None:
        meta["code_digits"] = str(code_digits)
    return meta


def schedule_csv_text(rows) -> str:
    """CSV text exactly as written to schedule_P###.csv (LF line endings)."""
    import csv
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(iof.SCHEDULE_COLUMNS)
    for row in rows:
        r = _normalise_row(row)
        w.writerow([iof.format_value(r[k]) for k in iof.SCHEDULE_COLUMNS])
    return buf.getvalue()


def schedule_json_obj(rows, meta=None) -> dict:
    obj = dict(meta or schedule_meta(rows))
    obj["columns"] = list(iof.SCHEDULE_COLUMNS)
    obj["walks"] = [_normalise_row(row) for row in rows]
    return obj


def _write_text(path: str, text: str) -> None:
    tmp = path + ".tmp"
    with io.open(tmp, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    os.replace(tmp, path)


def schedule_paths(out_dir, participant, synthetic: bool = False):
    """(csv_path, json_path) inside ``out_dir``."""
    return (os.path.join(str(out_dir), iof.schedule_csv_name(participant, synthetic)),
            os.path.join(str(out_dir), iof.schedule_json_name(participant, synthetic)))


def write_schedule(rows, out_dir, participant=None, synthetic: bool = False, meta=None):
    """Write ``schedule_P###.csv`` and ``.json`` (LF, UTF-8) into ``out_dir`` (created).
    Returns (csv_path, json_path). ``synthetic=True`` adds the SYNTHETIC_ prefix."""
    rows = [_normalise_row(row) for row in rows]
    if participant is None:
        participant = rows[0]["participant"]
    out_dir = str(out_dir)
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    csv_path, json_path = schedule_paths(out_dir, participant, synthetic)
    obj = schedule_json_obj(rows, meta)
    if synthetic:
        obj["synthetic"] = True
    _write_text(csv_path, schedule_csv_text(rows))
    _write_text(json_path, json.dumps(obj, indent=2, sort_keys=True) + "\n")
    return csv_path, json_path


def read_schedule(path) -> list:
    """Rows from a schedule CSV or JSON (``{"walks": [...]}`` or a plain list), typed:
    ints for participant/seed/block/trial/walk_index, the code stays a string."""
    path = str(path)
    if path.lower().endswith(".json"):
        with io.open(path, "r", encoding="utf-8") as f:
            obj = json.load(f)
        walks = obj["walks"] if isinstance(obj, dict) else obj
        return [_normalise_row(row) for row in walks]
    rows = iof.read_csv(path, columns=iof.SCHEDULE_COLUMNS, typed=False)
    return [_normalise_row(row) for row in rows]


def format_table(rows) -> str:
    """Plain-text table for printing."""
    lines = ["walk block trial type   msg side stimulus code"]
    for row in rows:
        lines.append("%4s %5s %5s %-6s %3s %4s %-8s %s" % (
            row["walk_index"], row["block"], row["trial"], row["type"], row["message"],
            row["side"], row["stimulus_id"], row["code"]))
    return "\n".join(lines)
