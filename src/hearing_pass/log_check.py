"""Check one session folder after a walk or a session (ROS-free, Python 3.8, stdlib only).

Reads the files of docs/INTERFACES.md section 4 (events.csv, responses.csv, trial_##.csv,
schedule_P###.csv) and says, per walk, whether the message, the side the robot passed on and the
route / pass result are logged and agree with each other, and whether every planned walk has one
complete, valid attempt. It only reads; see docs/LOG_CHECK.md.

A walk is identified by its trial_id. Catch walks (robot does not move) are listed, not checked.
"""
from __future__ import annotations

import csv
import os

from . import conventions as conv
from . import io_formats as iof

# Five-walk plan of the pilot: one Presence walk (either side), Intent and Action on both sides.
PILOT_PLAN = ("P", "I_L", "I_R", "A_L", "A_R")

# Smallest |robot_y| (m) in trial_##.csv that counts as "the robot moved to a side".
MIN_LATERAL_M = 0.10


class LogCheckError(Exception):
    """The log or the plan cannot be read (not the same as "something is missing")."""


def parse_plan(text) -> list:
    """``'pilot5'`` or a comma list of ``P`` / ``I`` / ``A`` (any side) and ``I_L`` etc."""
    if str(text).strip().lower() == "pilot5":
        return list(PILOT_PLAN)
    out = []
    for item in str(text).split(","):
        item = item.strip().upper()
        if not item:
            continue
        if item not in conv.MESSAGES and item not in conv.STIMULUS_IDS:
            raise LogCheckError("unknown plan item %r (use pilot5, schedule, or items like "
                                "P, I_L, A_R)" % item)
        out.append(item)
    if not out:
        raise LogCheckError("the plan is empty")
    return out


def _session_file(session_dir, name):
    """Path of ``name`` or ``SYNTHETIC_name`` in the folder, or None."""
    found = [p for p in (os.path.join(session_dir, n)
                         for n in (name, iof.synthetic_name(name, True))) if os.path.isfile(p)]
    if len(found) > 1:
        raise LogCheckError("%s exists both with and without the SYNTHETIC_ prefix in %s"
                            % (name, session_dir))
    return found[0] if found else None


def _read(path, reader):
    """Rows of a log file; [] when it does not exist or is empty."""
    if path is None or os.path.getsize(path) == 0:
        return []
    try:
        return reader(path)
    except (ValueError, TypeError, OSError, csv.Error) as exc:
        raise LogCheckError("cannot read %s: %s" % (path, exc))


def schedule_plan(session_dir) -> list:
    """Plan items of the robot walks in the folder's schedule_P###.csv."""
    names = sorted(n for n in os.listdir(session_dir) if n.endswith(".csv") and
                   (n.startswith("schedule_") or n.startswith("SYNTHETIC_schedule_")))
    if len(names) != 1:
        raise LogCheckError("--plan schedule needs exactly one schedule_*.csv in %s, found %d"
                            % (session_dir, len(names)))
    rows = _read(os.path.join(session_dir, names[0]),
                 lambda p: iof.read_csv(p, columns=iof.SCHEDULE_COLUMNS))
    items = [r["stimulus_id"] for r in rows if r["type"] == "robot"]
    return parse_plan(",".join(items))


def _lateral_problem(session_dir, walk_index, side):
    """Why trial_##.csv does not show the robot passing on ``side`` (None: it does)."""
    try:
        name = iof.trial_csv_name(walk_index)
    except (TypeError, ValueError):
        return "route: no walk_index, so the trial_##.csv file cannot be found"
    path = _session_file(session_dir, name)
    if path is None:
        return "route: %s is missing" % name
    rows = _read(path, lambda p: iof.read_csv(p, columns=iof.TRIAL_COLUMNS, typed=True))
    ys = [r["robot_y"] for r in rows if isinstance(r["robot_y"], (int, float))]
    if not ys:
        return "route: %s has no robot positions" % name
    peak = max(ys, key=abs)
    if abs(peak) < MIN_LATERAL_M:
        return "route: the robot never left the centre line (%s)" % name
    if side in conv.SIDES and (peak > 0) != (conv.side_sign(side) > 0):
        return "route: %s shows the robot on the other side than %s" % (name, side)
    return None


def check_walk(session_dir, trial_id, events, response) -> dict:
    """One walk. ``events``: its events.csv rows; ``response``: its responses.csv row or None.
    Returns ``{"trial_id", "type", "stimulus_id", "valid", "problems"}``."""
    problems = []
    named = {}
    for e in events:
        named.setdefault(e["event"], []).append(e["data"])

    def one(name):
        if len(named.get(name, [])) > 1:
            problems.append("log: %s is logged %d times" % (name, len(named[name])))
        return named.get(name, [{}])[0]

    r = response or {}
    start = one("trial_start")
    end = one("trial_end")
    request = named.get("trial_request", [{}])[0]
    kind = start.get("type") or r.get("type") or request.get("type")
    out = {"trial_id": trial_id, "type": kind, "stimulus_id": None,
           "valid": str(r.get("valid")).lower() == "true", "problems": problems}
    if kind == "catch":
        return out
    if response is None:
        problems.append("result: no row in responses.csv")
    if "trial_start" not in named:
        problems.append("log: no trial_start event")

    # message and side: every place that records them must be filled in and agree
    values = {}
    for field in ("message", "side", "stimulus_id"):
        seen = [(src, d.get(field)) for src, d in (("responses.csv", response),
                                                   ("trial_start", start)) if d]
        for src, v in seen:
            if not v:
                problems.append("%s: empty in %s" % (field, src))
        distinct = sorted(set(str(v) for _, v in seen if v))
        if len(distinct) > 1:
            problems.append("%s: responses.csv and trial_start disagree (%s)"
                            % (field, " / ".join(distinct)))
        values[field] = distinct[0] if len(distinct) == 1 else None
        if not seen:
            problems.append("%s: not logged" % field)
    message, side, sid = values["message"], values["side"], values["stimulus_id"]
    if message not in conv.MESSAGES or side not in conv.SIDES:
        message = side = None
    elif sid != conv.stimulus_id(message, side):
        problems.append("stimulus_id: %s does not match message %s, side %s"
                        % (sid, message, side))
    else:
        out["stimulus_id"] = sid

    # was that message really played, with the right words
    onset = one("message_onset")
    if "message_onset" not in named:
        problems.append("message: no message_onset event (the message did not start)")
    elif sid and onset.get("stimulus_id") != sid:
        problems.append("message: the player started %s, the walk is %s"
                        % (onset.get("stimulus_id"), sid))
    if "audio_error" in named:
        problems.append("message: audio_error (%s)" % named["audio_error"][0].get("reason"))
    params = start.get("params") or {}
    if start and params.get("audio_mode") == "log":
        problems.append("message: audio mode 'log', nothing was played")
    if params.get("stimulus_placeholder"):
        problems.append("message: a placeholder sound was used")
    text = (params.get("stimulus") or {}).get("text")
    if start and message:
        if not text:
            problems.append("message: the spoken text is not logged")
        elif text.strip() != conv.message_text(message, side):
            problems.append("message: logged text %r, but %s with the robot on side %s must be %r"
                            % (text, conv.MESSAGE_NAMES[message], side,
                               conv.message_text(message, side)))

    # side the controller drove, route and pass result
    shift = one("shift_start")
    if "shift_start" not in named:
        problems.append("route: no shift_start event (the robot did not move to a side)")
    elif side and shift.get("side") != side:
        problems.append("side: the robot moved to side %s, the message was chosen for side %s"
                        % (shift.get("side"), side))
    problem = _lateral_problem(session_dir,
                               r.get("walk_index") or (events[0]["walk_index"] if events else None),
                               side)
    if problem:
        problems.append(problem)
    if "pass_complete" not in named:
        problems.append("result: no pass_complete event")
    outcome = end.get("outcome")
    if outcome != "completed":
        problems.append("result: trial_end outcome is %s" % (outcome or "not logged"))
    elif response is not None and r.get("outcome") != outcome:
        problems.append("result: responses.csv says %r, trial_end says %r"
                        % (r.get("outcome"), outcome))
    return out


def check_session(session_dir, plan) -> dict:
    """Check a session folder against ``plan`` (list of plan items, see ``parse_plan``).

    Returns ``{"walks", "missing", "problems", "complete"}``. ``complete`` is True when every
    plan item is covered by a robot walk without problems that is marked valid, and no other walk
    marked valid (or without a responses.csv row) has a problem. Walks marked invalid are listed
    but do not count.
    """
    session_dir = str(session_dir)
    if not os.path.isdir(session_dir):
        raise LogCheckError("session folder not found: %s" % session_dir)
    events = _read(_session_file(session_dir, iof.events_csv_name()), iof.read_events)
    responses = _read(_session_file(session_dir, iof.responses_csv_name()),
                      lambda p: iof.read_csv(p, columns=iof.RESPONSES_COLUMNS))
    problems = []
    if not events:
        problems.append("events.csv is missing or empty")
    if not responses:
        problems.append("responses.csv is missing or empty")
    people = sorted(set(str(row["participant"]) for row in events + responses))
    if len(people) > 1:
        problems.append("more than one participant in this folder: %s" % ", ".join(people))

    order, by_trial, answers = [], {}, {}
    for e in events:
        tid = e["trial_id"]
        if not tid:
            continue                      # session / block events
        if tid not in by_trial:
            order.append(tid)
        by_trial.setdefault(tid, []).append(e)
    for row in responses:
        tid = row["trial_id"]
        if tid in answers:
            problems.append("%s has more than one row in responses.csv" % tid)
        answers[tid] = row
        if tid not in by_trial:
            order.append(tid)
    walks = [check_walk(session_dir, tid, by_trial.get(tid, []), answers.get(tid))
             for tid in order]

    good = [w["stimulus_id"] for w in walks
            if w["type"] != "catch" and w["valid"] and not w["problems"]]
    missing = []
    # exact items (I_L) first, so that an any-side item (P) takes what is left
    for item in sorted(plan, key=lambda i: "_" not in i):
        match = next((s for s in good if s == item or s.split("_")[0] == item), None)
        if match is None:
            missing.append(item)
        else:
            good.remove(match)
    bad = any(w["problems"] and (w["valid"] or w["trial_id"] not in answers) for w in walks)
    doubled = any("more than one" in p for p in problems)
    return {"walks": walks, "missing": missing, "problems": problems,
            "complete": not (missing or bad or doubled)}


def format_report(result) -> str:
    """Plain-text report of ``check_session``."""
    lines = ["WARNING: %s" % p for p in result["problems"]]
    for w in result["walks"]:
        if w["type"] == "catch":
            lines.append("%s  catch walk, not checked" % w["trial_id"])
            continue
        state = "OK" if not w["problems"] else "PROBLEM"
        if not w["valid"]:
            state += " (not marked valid, does not count)"
        lines.append("%s  %s  %s" % (w["trial_id"], w["stimulus_id"] or "?", state))
        lines += ["    - %s" % p for p in w["problems"]]
    if result["missing"]:
        lines.append("Planned walks without a complete, valid log: %s"
                     % ", ".join(result["missing"]))
    lines.append("RESULT: %s" % ("complete" if result["complete"] else "NOT complete"))
    return "\n".join(lines)
