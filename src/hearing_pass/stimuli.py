"""Stimulus manifest (``stimuli/manifest.yaml``): loading, validation and WAV header facts.

Contract: docs/INTERFACES.md section 2 (``stimuli.py``). The manifest format is defined by task T3
(see ``stimuli/README.md`` and ``docs/reference/T3.md``).

Runs on the robot (Python 3.8.10, ROS container) and on the laptop. Imports: stdlib (``wave``,
``hashlib``, ...) and PyYAML only. No numpy, no ROS.

Usage::

    from hearing_pass.stimuli import load_manifest
    m = load_manifest()                      # repo stimuli/manifest.yaml
    e = m.stimuli["I_R"]                     # dict: id, message, side, text, file, chime_file,
                                             #   chime_to_message_s, word_end_s, duration_s, ...
    m.sync_chime_file                        # absolute path of the sync chime WAV
    if m.is_placeholder(e): ...              # placeholder audio or placeholder word_end_s
    m.any_placeholder()                      # True while any placeholder is still in use
    m.hash()                                 # sha256 of the manifest + every referenced WAV

Every file path in an entry is resolved relative to the folder of the manifest and returned as an
absolute path. ``duration_s`` (message) and ``chime_duration_s`` are read from the WAV headers.
"""
from __future__ import annotations

import hashlib
import os
import wave

import yaml

from . import conventions

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
DEFAULT_MANIFEST_PATH = os.path.join(REPO_ROOT, "stimuli", "manifest.yaml")

PLACEHOLDER_PREFIX = "PLACEHOLDER_"
WORD_END_STATUSES = ("PLACEHOLDER", "measured")
ALLOWED_SAMPLE_RATES = (44100, 48000)
ALLOWED_SIDES = ("L", "R", "none")

# Keys every stimulus entry must provide (chime_file / chime_to_message_s may come from the
# top-level defaults of the same name).
REQUIRED_ENTRY_KEYS = ("id", "message", "side", "text", "file", "chime_file",
                       "chime_to_message_s", "word_end_s")


class ManifestError(ValueError):
    """The manifest is malformed, or (with ``check_files=True``) a referenced WAV is unusable."""


# --------------------------------------------------------------------------------------------
# WAV header facts (stdlib only)
# --------------------------------------------------------------------------------------------

def wav_info(path):
    """Header facts of a PCM WAV file.

    Returns a dict ``path, channels, sample_rate, sample_width_bytes, bits, n_frames,
    duration_s``. Raises ``ManifestError`` if the file is missing or not a readable PCM WAV.
    """
    if not os.path.isfile(path):
        raise ManifestError("WAV file not found: %s" % path)
    try:
        w = wave.open(path, "rb")
    except (wave.Error, EOFError) as exc:
        raise ManifestError("not a readable PCM WAV file: %s (%s)" % (path, exc))
    try:
        channels = w.getnchannels()
        rate = w.getframerate()
        width = w.getsampwidth()
        n = w.getnframes()
    finally:
        w.close()
    return {
        "path": path,
        "channels": int(channels),
        "sample_rate": int(rate),
        "sample_width_bytes": int(width),
        "bits": int(width) * 8,
        "n_frames": int(n),
        "duration_s": (float(n) / float(rate)) if rate else 0.0,
    }


def wav_duration(path):
    """Duration of a WAV file in seconds (from the header)."""
    return wav_info(path)["duration_s"]


def wav_format_problems(info):
    """List of human-readable format violations (empty = mono, 44.1/48 kHz, 16-bit, non-empty)."""
    probs = []
    if info["channels"] != 1:
        probs.append("%d channels (must be mono)" % info["channels"])
    if info["sample_rate"] not in ALLOWED_SAMPLE_RATES:
        probs.append("sample rate %d Hz (must be 44100 or 48000)" % info["sample_rate"])
    if info["bits"] != 16:
        probs.append("%d-bit samples (must be 16-bit PCM)" % info["bits"])
    if info["n_frames"] <= 0:
        probs.append("no audio frames")
    return probs


# --------------------------------------------------------------------------------------------
# Manifest
# --------------------------------------------------------------------------------------------

def _is_placeholder_name(path):
    return bool(path) and os.path.basename(str(path)).upper().startswith(PLACEHOLDER_PREFIX)


def _as_bool(value, key, where):
    if isinstance(value, bool):
        return value
    raise ManifestError("%s: '%s' must be true or false, got %r" % (where, key, value))


def _as_float(value, key, where):
    if isinstance(value, bool) or value is None:
        raise ManifestError("%s: '%s' must be a number, got %r" % (where, key, value))
    try:
        return float(value)
    except (TypeError, ValueError):
        raise ManifestError("%s: '%s' must be a number, got %r" % (where, key, value))


class Manifest(object):
    """A loaded stimulus manifest.

    Attributes:
        path            absolute path of the manifest file
        base_dir        folder the relative file paths are resolved against
        stimuli         dict ``stimulus_id -> entry`` (ordered P_R, P_L, I_R, I_L, A_R, A_L)
        chime_file      absolute path of the top-level chime (or None)
        sync_chime_file absolute path of the sync chime (or None)
        placeholder     top-level placeholder flag of the manifest file
        raw             the parsed YAML (dict)
    """

    def __init__(self, path, raw, stimuli, chime_file, sync_chime_file, placeholder,
                 sync_chime_placeholder=False, chime_placeholder=False):
        self.path = path
        self.base_dir = os.path.dirname(path)
        self.raw = raw
        self.stimuli = stimuli
        self.chime_file = chime_file
        self.sync_chime_file = sync_chime_file
        self.placeholder = bool(placeholder)
        self.chime_placeholder = bool(chime_placeholder)
        self.sync_chime_placeholder = bool(sync_chime_placeholder)

    # -- lookup -------------------------------------------------------------------------------
    def __getitem__(self, stimulus_id):
        return self.stimuli[stimulus_id]

    def __contains__(self, stimulus_id):
        return stimulus_id in self.stimuli

    def __iter__(self):
        return iter(self.stimuli)

    def __len__(self):
        return len(self.stimuli)

    def get(self, stimulus_id, default=None):
        return self.stimuli.get(stimulus_id, default)

    def entry(self, message, side):
        """Entry for message ``P/I/A`` and side ``L/R``."""
        return self.stimuli[conventions.stimulus_id(message, side)]

    # -- placeholders -------------------------------------------------------------------------
    def placeholder_reasons(self, entry):
        """Why an entry (dict, stimulus id or file path) counts as a placeholder; [] if real."""
        if isinstance(entry, str):
            if entry in self.stimuli:
                entry = self.stimuli[entry]
            else:
                return ["file name starts with %s" % PLACEHOLDER_PREFIX] \
                    if _is_placeholder_name(entry) else []
        reasons = []
        if self.placeholder:
            reasons.append("manifest flag placeholder: true")
        if entry.get("placeholder"):
            reasons.append("entry flag placeholder: true")
        if _is_placeholder_name(entry.get("file")):
            reasons.append("message file %s" % os.path.basename(entry["file"]))
        if _is_placeholder_name(entry.get("chime_file")):
            reasons.append("chime file %s" % os.path.basename(entry["chime_file"]))
        if str(entry.get("word_end_status", "PLACEHOLDER")) != "measured":
            reasons.append("word_end_s not measured (word_end_status: %s)"
                           % entry.get("word_end_status", "missing"))
        return reasons

    def is_placeholder(self, entry):
        """True if the entry (dict, stimulus id or path) uses placeholder audio or timing."""
        return bool(self.placeholder_reasons(entry))

    def sync_chime_is_placeholder(self):
        return self.placeholder or self.sync_chime_placeholder or \
            _is_placeholder_name(self.sync_chime_file)

    def chime_is_placeholder(self):
        return self.placeholder or self.chime_placeholder or _is_placeholder_name(self.chime_file)

    def placeholder_ids(self):
        """Stimulus ids that still use a placeholder (audio or word_end_s)."""
        return [sid for sid, e in self.stimuli.items() if self.is_placeholder(e)]

    def any_placeholder(self):
        """True while anything in the manifest is a placeholder (stimuli, chime, sync chime)."""
        return bool(self.placeholder_ids()) or self.chime_is_placeholder() or \
            (self.sync_chime_file is not None and self.sync_chime_is_placeholder())

    # -- files --------------------------------------------------------------------------------
    def files(self):
        """Sorted list of every distinct absolute WAV path the manifest references."""
        out = set()
        for e in self.stimuli.values():
            out.add(e["file"])
            out.add(e["chime_file"])
        for p in (self.chime_file, self.sync_chime_file):
            if p:
                out.add(p)
        return sorted(out)

    def hash(self):
        """sha256 hex digest of the manifest file and the bytes of every referenced WAV.

        Files are hashed in sorted order of their path relative to the manifest folder, so the
        hash does not depend on where the repository is checked out. A missing file contributes
        its name and the marker ``<missing>``.
        """
        h = hashlib.sha256()
        with open(self.path, "rb") as f:
            h.update(f.read())
        rel = sorted((os.path.relpath(p, self.base_dir).replace(os.sep, "/"), p)
                     for p in self.files())
        for name, p in rel:
            h.update(b"\0" + name.encode("utf-8") + b"\0")
            if os.path.isfile(p):
                with open(p, "rb") as f:
                    for block in iter(lambda: f.read(1 << 16), b""):
                        h.update(block)
            else:
                h.update(b"<missing>")
        return h.hexdigest()

    def to_dict(self):
        """Plain dict of the resolved manifest (for session.json)."""
        return {
            "path": self.path,
            "placeholder": self.placeholder,
            "chime_file": self.chime_file,
            "sync_chime_file": self.sync_chime_file,
            "stimuli": dict((k, dict(v)) for k, v in self.stimuli.items()),
        }


def _resolve(base_dir, p):
    if p is None or p == "":
        return None
    p = os.path.expanduser(str(p))
    if not os.path.isabs(p):
        p = os.path.join(base_dir, p)
    return os.path.normpath(p)


def manifest_path_from_config(cfg=None):
    """Absolute manifest path from ``audio.manifest`` (relative paths = relative to the repo)."""
    p = None
    if cfg is not None:
        try:
            p = cfg["audio"]["manifest"]
        except (KeyError, TypeError):
            p = None
    if not p:
        return DEFAULT_MANIFEST_PATH
    p = os.path.expanduser(str(p))
    if not os.path.isabs(p):
        p = os.path.join(REPO_ROOT, p)
    return os.path.normpath(p)


def load_manifest(path=None, check_files=True):
    """Load and validate ``stimuli/manifest.yaml``.

    ``path``: manifest file, or a config (dict with ``audio.manifest``), or None for the repo
    default. With ``check_files=True`` (default; what the robot uses) every referenced WAV must
    exist and be readable, otherwise ``ManifestError``; with ``check_files=False`` (used by
    ``scripts/stimuli_check.py`` to report problems) unreadable files get ``duration_s = None``.

    Structural problems always raise ``ManifestError``: missing / unknown / duplicate stimulus
    ids, id not matching message and side, missing keys, non-numeric or negative timing values.
    Content checks (texts, durations, levels) are in ``check_manifest`` and
    ``scripts/stimuli_check.py``.
    """
    if path is None:
        path = DEFAULT_MANIFEST_PATH
    elif isinstance(path, dict):
        path = manifest_path_from_config(path)
    path = os.path.abspath(os.path.expanduser(str(path)))
    if not os.path.isfile(path):
        raise ManifestError("manifest not found: %s" % path)
    with open(path, "r", encoding="utf-8") as f:
        try:
            raw = yaml.safe_load(f)
        except yaml.YAMLError as exc:
            raise ManifestError("manifest is not valid YAML: %s (%s)" % (path, exc))
    if not isinstance(raw, dict):
        raise ManifestError("manifest must be a YAML mapping: %s" % path)
    base_dir = os.path.dirname(path)

    top_placeholder = _as_bool(raw.get("placeholder", False), "placeholder", "manifest")
    top_chime = raw.get("chime_file")
    top_c2m = raw.get("chime_to_message_s")
    sync = raw.get("sync_chime_file")
    chime_ph = _as_bool(raw.get("chime_placeholder", False), "chime_placeholder", "manifest")
    sync_ph = _as_bool(raw.get("sync_chime_placeholder", False), "sync_chime_placeholder",
                       "manifest")

    items = raw.get("stimuli")
    if not isinstance(items, list) or not items:
        raise ManifestError("manifest: 'stimuli' must be a non-empty list of entries")

    found = {}
    for i, item in enumerate(items):
        where = "stimuli[%d]" % i
        if not isinstance(item, dict):
            raise ManifestError("%s must be a mapping" % where)
        e = dict(item)
        if "chime_file" not in e and top_chime is not None:
            e["chime_file"] = top_chime
        if "chime_to_message_s" not in e and top_c2m is not None:
            e["chime_to_message_s"] = top_c2m
        missing = [k for k in REQUIRED_ENTRY_KEYS if k not in e or e[k] is None]
        if missing:
            raise ManifestError("%s (%s): missing %s" % (where, e.get("id"), ", ".join(missing)))
        sid = str(e["id"]).strip()
        where = "stimulus %s" % sid
        if sid not in conventions.STIMULUS_IDS:
            raise ManifestError("%s: unknown id (expected one of %s)"
                                % (where, ", ".join(conventions.STIMULUS_IDS)))
        if sid in found:
            raise ManifestError("%s: duplicate id" % where)
        msg = str(e["message"]).strip().upper()
        side = str(e["side"]).strip()
        side = side.upper() if side.upper() in ("L", "R") else side.lower()
        if msg not in conventions.MESSAGES:
            raise ManifestError("%s: message must be P, I or A, got %r" % (where, e["message"]))
        if side not in ALLOWED_SIDES:
            raise ManifestError("%s: side must be L, R or none, got %r" % (where, e["side"]))
        if "%s_%s" % (msg, side) != sid:
            raise ManifestError("%s: id does not match message %s / side %s" % (where, msg, side))
        c2m = _as_float(e["chime_to_message_s"], "chime_to_message_s", where)
        we = _as_float(e["word_end_s"], "word_end_s", where)
        if c2m < 0:
            raise ManifestError("%s: chime_to_message_s must be >= 0" % where)
        if we <= 0:
            raise ManifestError("%s: word_end_s must be > 0" % where)
        status = str(e.get("word_end_status", "PLACEHOLDER"))
        if status not in WORD_END_STATUSES:
            raise ManifestError("%s: word_end_status must be one of %s, got %r"
                                % (where, WORD_END_STATUSES, status))
        e.update({
            "id": sid,
            "message": msg,
            "side": side,
            "text": str(e["text"]),
            "file": _resolve(base_dir, e["file"]),
            "chime_file": _resolve(base_dir, e["chime_file"]),
            "chime_to_message_s": c2m,
            "word_end_s": we,
            "word_end_status": status,
            "placeholder": _as_bool(e.get("placeholder", False), "placeholder", where),
        })
        for key, dkey in (("file", "duration_s"), ("chime_file", "chime_duration_s")):
            try:
                e[dkey] = wav_duration(e[key])
            except ManifestError:
                if check_files:
                    raise
                e[dkey] = None
        found[sid] = e

    absent = [s for s in conventions.STIMULUS_IDS if s not in found]
    if absent:
        raise ManifestError("manifest: missing stimulus ids %s" % ", ".join(absent))
    stimuli = dict((s, found[s]) for s in conventions.STIMULUS_IDS)  # insertion-ordered

    sync_file = _resolve(base_dir, sync)
    if check_files and sync_file is not None:
        wav_info(sync_file)  # raises if missing / unreadable
    chime_file = _resolve(base_dir, top_chime)
    if check_files and chime_file is not None:
        wav_info(chime_file)
    return Manifest(path, raw, stimuli, chime_file, sync_file, top_placeholder,
                    sync_chime_placeholder=sync_ph, chime_placeholder=chime_ph)


def check_manifest(manifest):
    """Content checks that need no audio analysis. Returns ``(errors, warnings)`` (lists of str).

    Errors: text differs from the contract text (docs/INTERFACES.md section 1), file missing or
    not mono / 44.1-48 kHz / 16-bit, ``word_end_s >= duration``, two different texts sharing one
    file, chime file or ``chime_to_message_s`` not identical for all stimuli (every trial must be
    the same). Warnings: ``chime_to_message_s`` shorter than the chime, mixed sample rates,
    missing sync chime.
    Placeholders are not reported here (see ``Manifest.placeholder_reasons``).
    """
    errors, warnings = [], []
    infos = {}

    def info_of(p, what):
        if p in infos:
            return infos[p]
        try:
            inf = wav_info(p)
        except ManifestError as exc:
            errors.append("%s: %s" % (what, exc))
            infos[p] = None
            return None
        for prob in wav_format_problems(inf):
            errors.append("%s: %s: %s" % (what, os.path.basename(p), prob))
        infos[p] = inf
        return inf

    file_texts = {}
    for sid, e in manifest.stimuli.items():
        msg, side = e["message"], e["side"]
        if side in conventions.SIDES:
            want = conventions.message_text(msg, side)
            if e["text"].strip() != want:
                errors.append("%s: text %r differs from the contract text %r"
                              % (sid, e["text"], want))
        file_texts.setdefault(e["file"], set()).add(e["text"].strip())
        inf = info_of(e["file"], "%s message" % sid)
        if inf is not None and e["word_end_s"] >= inf["duration_s"]:
            errors.append("%s: word_end_s %.3f s is not before the end of the file (%.3f s)"
                          % (sid, e["word_end_s"], inf["duration_s"]))
        cinf = info_of(e["chime_file"], "%s chime" % sid)
        if cinf is not None and e["chime_to_message_s"] < cinf["duration_s"]:
            warnings.append("%s: chime_to_message_s %.3f s is shorter than the chime (%.3f s): "
                            "chime and message overlap" % (sid, e["chime_to_message_s"],
                                                           cinf["duration_s"]))
    for p, texts in file_texts.items():
        if len(texts) > 1:
            errors.append("file %s is used for different texts: %s"
                          % (os.path.basename(p), " / ".join(sorted(texts))))

    chimes = set(e["chime_file"] for e in manifest.stimuli.values())
    if len(chimes) > 1:
        errors.append("stimuli use different chime files (%s); the protocol uses ONE chime for "
                      "every message" % ", ".join(sorted(os.path.basename(c) for c in chimes)))
    if manifest.chime_file is not None and chimes != set([manifest.chime_file]):
        errors.append("an entry's chime_file differs from the top-level chime_file")
    c2ms = set(round(e["chime_to_message_s"], 6) for e in manifest.stimuli.values())
    if len(c2ms) > 1:
        errors.append("chime_to_message_s differs between stimuli (%s); every trial must use "
                      "the same value" % ", ".join("%.3f" % v for v in sorted(c2ms)))

    if manifest.sync_chime_file is None:
        warnings.append("no sync_chime_file in the manifest (needed for video sync)")
    else:
        info_of(manifest.sync_chime_file, "sync chime")
    if manifest.chime_file is not None:
        info_of(manifest.chime_file, "chime")

    rates = set(i["sample_rate"] for i in infos.values() if i is not None)
    if len(rates) > 1:
        warnings.append("mixed sample rates %s; use one rate for every file"
                        % ", ".join(str(r) for r in sorted(rates)))
    return errors, warnings
