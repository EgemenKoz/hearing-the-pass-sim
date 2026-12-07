#!/usr/bin/env python3
"""Check the stimulus manifest and its WAV files before a session (task T3).

Checks:
  * the manifest parses, has the 6 stimuli P_R P_L I_R I_L A_R A_L, texts match the contract
  * every file exists and is mono, 44.1 or 48 kHz, 16-bit PCM; one sample rate for all files
  * durations; word_end_s < duration; word_end_s close to the audible end of the speech
    (the direction word is the last word of every message; tolerance --word-end-tol)
  * one chime and one chime_to_message_s for every stimulus; chime_to_message_s >= chime length
  * peak level (dBFS), clipping, whole-file RMS and speech-gated RMS (dBFS), leading silence
  * loudness spread across the message files (gated RMS; warning above --max-spread-db)
  * placeholders still in use (warning, or error with --strict)

Exit code: 0 = all OK, 1 = warnings only, 2 = errors (with --strict, placeholders are errors).
Run with --strict before every real session; the printed manifest hash goes into the lab notes.

Usage:
    python scripts/stimuli_check.py                       # manifest from config audio.manifest
    python scripts/stimuli_check.py --strict              # real study: placeholders = error
    python scripts/stimuli_check.py --manifest stimuli/manifest.yaml --json /tmp/stim.json
    python scripts/stimuli_check.py --max-spread-db 1.0 --word-end-tol 0.15 --quiet

Runs on the laptop and on the robot (Python 3.8, numpy >= 1.17, PyYAML; no pandas, no ROS).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import wave

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from hearing_pass import stimuli as stim  # noqa: E402

FRAME_S = 0.010              # analysis frame for gating / onset / end detection (s)
GATE_REL_DB = 30.0           # frames within this of the loudest frame count as "sound"
GATE_ABS_DB = -60.0          # ... and must be above this absolute level (dBFS)
PEAK_WARN_DB = -1.0          # peak above this: clipping risk on the speaker chain
PEAK_LOW_DB = -20.0          # peak below this: recording too quiet
LEAD_WARN_S = 0.10           # sound starting later than this after the file start

EXIT_OK, EXIT_WARN, EXIT_ERROR = 0, 1, 2


def db(x):
    """20*log10(x) with -inf for 0."""
    return 20.0 * math.log10(x) if x > 0 else float("-inf")


def read_samples(path):
    """Mono 16-bit WAV -> float64 array in [-1, 1) and the sample rate. None if not 16-bit mono."""
    w = wave.open(path, "rb")
    try:
        if w.getsampwidth() != 2 or w.getnchannels() != 1:
            return None, w.getframerate()
        rate = w.getframerate()
        raw = w.readframes(w.getnframes())
    finally:
        w.close()
    x = np.frombuffer(raw, dtype="<i2").astype(np.float64) / 32768.0
    return x, rate


def analyse_samples(x, rate):
    """Level and timing facts of a float signal (full scale = 1.0).

    Returns dict: peak_dbfs, n_clipped, rms_dbfs (whole file), active_rms_dbfs (frames within
    GATE_REL_DB of the loudest 10 ms frame and above GATE_ABS_DB), sound_onset_s, sound_end_s
    (start of the first / end of the last such frame; 10 ms resolution), duration_s.
    """
    n = len(x)
    out = {"duration_s": n / float(rate) if rate else 0.0, "peak_dbfs": float("-inf"),
           "n_clipped": 0, "rms_dbfs": float("-inf"), "active_rms_dbfs": float("-inf"),
           "sound_onset_s": None, "sound_end_s": None}
    if n == 0:
        return out
    ax = np.abs(x)
    out["peak_dbfs"] = db(float(ax.max()))
    out["n_clipped"] = int(np.sum(ax >= 32767.0 / 32768.0))
    out["rms_dbfs"] = db(math.sqrt(float(np.mean(x * x))))
    fl = max(1, int(round(FRAME_S * rate)))
    nf = int(math.ceil(n / float(fl)))
    pad = np.zeros(nf * fl, dtype=np.float64)
    pad[:n] = x
    frames = pad.reshape(nf, fl)
    ms = np.mean(frames * frames, axis=1)
    fdb = np.array([db(math.sqrt(float(v))) for v in ms])
    thr = max(GATE_ABS_DB, float(fdb.max()) - GATE_REL_DB)
    active = np.nonzero(fdb > thr)[0]
    if len(active):
        out["active_rms_dbfs"] = db(math.sqrt(float(np.mean(ms[active]))))
        out["sound_onset_s"] = active[0] * fl / float(rate)
        out["sound_end_s"] = min(n, (active[-1] + 1) * fl) / float(rate)
    return out


def analyse_wav(path):
    """``wav_info`` header facts plus ``analyse_samples`` levels (levels None if not 16-bit mono)."""
    info = stim.wav_info(path)
    x, rate = read_samples(path)
    if x is not None:
        info.update(analyse_samples(x, rate))
    return info


def _fmt_db(v):
    return "  -inf" if v is None or v == float("-inf") else "%6.1f" % v


def _fmt_s(v):
    return "   -  " if v is None else "%6.3f" % v


def run_checks(manifest_path=None, strict=False, max_spread_db=1.0, word_end_tol=0.15):
    """Run every check. Returns a report dict with ``errors``, ``warnings``, ``placeholders``,
    ``files`` (per-file analysis), ``stimuli`` (per-stimulus rows), ``hash`` and ``exit_code``."""
    report = {"manifest": manifest_path, "strict": bool(strict), "errors": [], "warnings": [],
              "placeholders": [], "files": {}, "stimuli": [], "hash": None,
              "loudness_spread_db": None}
    errors, warnings = report["errors"], report["warnings"]
    try:
        m = stim.load_manifest(manifest_path, check_files=False)
    except stim.ManifestError as exc:
        errors.append("manifest: %s" % exc)
        report["exit_code"] = EXIT_ERROR
        return report
    report["manifest"] = m.path

    e2, w2 = stim.check_manifest(m)
    errors.extend(e2)
    warnings.extend(w2)

    def ana(p):
        if p in report["files"]:
            return report["files"][p]
        try:
            a = analyse_wav(p)
        except stim.ManifestError:
            a = None  # already reported by check_manifest
        report["files"][p] = a
        return a

    # per stimulus
    msg_levels = {}
    for sid, e in m.stimuli.items():
        a = ana(e["file"])
        row = {"id": sid, "file": os.path.basename(e["file"]), "text": e["text"],
               "duration_s": e.get("duration_s"), "word_end_s": e["word_end_s"],
               "word_end_status": e["word_end_status"],
               "chime_to_message_s": e["chime_to_message_s"],
               "placeholder": m.is_placeholder(e)}
        if a is not None and "peak_dbfs" in a:
            row.update({"peak_dbfs": a["peak_dbfs"], "active_rms_dbfs": a["active_rms_dbfs"],
                        "sound_onset_s": a["sound_onset_s"], "sound_end_s": a["sound_end_s"]})
            if a["sound_end_s"] is None:
                errors.append("%s: file is silent" % sid)
            else:
                msg_levels[e["file"]] = a["active_rms_dbfs"]
                if a["sound_onset_s"] > LEAD_WARN_S:
                    warnings.append("%s: sound starts %.3f s after the file start (message_onset "
                                    "is stamped at the file start); trim leading silence"
                                    % (sid, a["sound_onset_s"]))
                d = e["word_end_s"] - a["sound_end_s"]
                if abs(d) > word_end_tol:
                    warnings.append("%s: word_end_s %.3f s is %+.3f s from the audible end of the "
                                    "speech (%.3f s); the direction word is the last word, re-measure"
                                    % (sid, e["word_end_s"], d, a["sound_end_s"]))
        report["stimuli"].append(row)

    # levels of every distinct file
    for p in m.files():
        a = ana(p)
        if a is None or "peak_dbfs" not in a:
            continue
        name = os.path.basename(p)
        if a["n_clipped"] > 0:
            warnings.append("%s: %d clipped samples (peak %.2f dBFS)"
                            % (name, a["n_clipped"], a["peak_dbfs"]))
        elif a["peak_dbfs"] > PEAK_WARN_DB:
            warnings.append("%s: peak %.2f dBFS above %.1f dBFS (clipping risk)"
                            % (name, a["peak_dbfs"], PEAK_WARN_DB))
        if a["peak_dbfs"] < PEAK_LOW_DB:
            warnings.append("%s: peak %.1f dBFS is very low (normalise the recording)"
                            % (name, a["peak_dbfs"]))

    if len(msg_levels) >= 2:
        vals = list(msg_levels.values())
        spread = max(vals) - min(vals)
        report["loudness_spread_db"] = spread
        if spread > max_spread_db:
            loud = max(msg_levels, key=msg_levels.get)
            quiet = min(msg_levels, key=msg_levels.get)
            warnings.append("loudness spread across messages %.2f dB (gated RMS) > %.2f dB: "
                            "%s %.1f dBFS vs %s %.1f dBFS; normalise the recordings"
                            % (spread, max_spread_db, os.path.basename(loud), msg_levels[loud],
                               os.path.basename(quiet), msg_levels[quiet]))

    # placeholders
    ph = []
    for sid, e in m.stimuli.items():
        r = m.placeholder_reasons(e)
        if r:
            ph.append("%s: %s" % (sid, "; ".join(r)))
    if m.chime_is_placeholder():
        ph.append("chime: %s" % (os.path.basename(m.chime_file) if m.chime_file else "flag"))
    if m.sync_chime_file is not None and m.sync_chime_is_placeholder():
        ph.append("sync chime: %s" % os.path.basename(m.sync_chime_file))
    report["placeholders"] = ph
    if ph:
        target = errors if strict else warnings
        target.append("PLACEHOLDERS IN USE (%d): not valid for the real study%s"
                      % (len(ph), "" if strict else " (use --strict for real sessions)"))

    report["hash"] = m.hash()
    report["exit_code"] = EXIT_ERROR if errors else (EXIT_WARN if warnings else EXIT_OK)
    return report


def print_report(report, quiet=False, out=sys.stdout):
    w = out.write
    w("Stimulus check: %s%s\n" % (report["manifest"], "  [--strict]" if report["strict"] else ""))
    if report["placeholders"]:
        bar = "!" * 78 + "\n"
        w(bar)
        w("!!  PLACEHOLDER STIMULI IN USE - these are generated beeps / unmeasured times.\n")
        w("!!  Do NOT run real participants. Record the messages (stimuli/README.md).\n")
        for p in report["placeholders"]:
            w("!!    %s\n" % p)
        w(bar)
    if not quiet and report["stimuli"]:
        w("\n%-4s %-24s %6s %6s %6s %6s %6s %6s %s\n" % (
            "id", "file", "dur_s", "wend_s", "snd_on", "snd_end", "peak", "rmsG", "text"))
        for r in report["stimuli"]:
            w("%-4s %-24s %s %s %s %s %s %s %s%s\n" % (
                r["id"], r["file"][:24], _fmt_s(r.get("duration_s")), _fmt_s(r["word_end_s"]),
                _fmt_s(r.get("sound_onset_s")), _fmt_s(r.get("sound_end_s")),
                _fmt_db(r.get("peak_dbfs")), _fmt_db(r.get("active_rms_dbfs")), r["text"],
                "" if r["word_end_status"] == "measured" else "  [word_end PLACEHOLDER]"))
        w("\n%-30s %4s %6s %3s %6s %6s %6s %6s\n" % (
            "file", "ch", "rate", "bit", "dur_s", "peak", "rms", "rmsG"))
        for p, a in sorted(report["files"].items()):
            if a is None:
                w("%-30s MISSING / UNREADABLE\n" % os.path.basename(p)[:30])
                continue
            w("%-30s %4d %6d %3d %s %s %s %s\n" % (
                os.path.basename(p)[:30], a["channels"], a["sample_rate"], a["bits"],
                _fmt_s(a["duration_s"]), _fmt_db(a.get("peak_dbfs")), _fmt_db(a.get("rms_dbfs")),
                _fmt_db(a.get("active_rms_dbfs"))))
        if report["loudness_spread_db"] is not None:
            w("loudness spread across message files (gated RMS): %.2f dB\n"
              % report["loudness_spread_db"])
        w("(levels in dBFS; rmsG = RMS of the 10 ms frames within %.0f dB of the loudest frame)\n"
          % GATE_REL_DB)
    w("\n")
    for e in report["errors"]:
        w("ERROR: %s\n" % e)
    for e in report["warnings"]:
        w("WARN:  %s\n" % e)
    if report["hash"]:
        w("manifest hash (sha256 of manifest + WAVs): %s\n" % report["hash"])
    status = {EXIT_OK: "OK", EXIT_WARN: "WARNINGS", EXIT_ERROR: "ERRORS"}[report["exit_code"]]
    w("result: %s (%d errors, %d warnings) -> exit %d\n" % (
        status, len(report["errors"]), len(report["warnings"]), report["exit_code"]))


def _default_manifest(config_path):
    try:
        from hearing_pass.config import load_config
        return stim.manifest_path_from_config(load_config(config_path))
    except Exception:  # noqa: BLE001 - fall back to the repo default if the config is unusable
        return stim.DEFAULT_MANIFEST_PATH


def _json_safe(obj):
    if isinstance(obj, float) and (math.isinf(obj) or math.isnan(obj)):
        return None
    if isinstance(obj, dict):
        return dict((k, _json_safe(v)) for k, v in obj.items())
    if isinstance(obj, (list, tuple)):
        return [_json_safe(v) for v in obj]
    return obj


def main(argv=None):
    ap = argparse.ArgumentParser(description="Check stimuli/manifest.yaml and its WAV files.")
    ap.add_argument("--manifest", default=None,
                    help="manifest path (default: audio.manifest from the config)")
    ap.add_argument("--config", default=None, help="config file (default config/experiment.yaml)")
    ap.add_argument("--strict", action="store_true",
                    help="real study: placeholders are errors (exit 2)")
    ap.add_argument("--max-spread-db", type=float, default=1.0,
                    help="warn if gated RMS differs by more than this across messages (dB)")
    ap.add_argument("--word-end-tol", type=float, default=0.15,
                    help="warn if word_end_s differs from the audible end by more than this (s)")
    ap.add_argument("--json", default=None, help="also write the report as JSON to this path")
    ap.add_argument("--quiet", action="store_true", help="only print problems and the result")
    args = ap.parse_args(argv)

    path = args.manifest or _default_manifest(args.config)
    report = run_checks(path, strict=args.strict, max_spread_db=args.max_spread_db,
                        word_end_tol=args.word_end_tol)
    print_report(report, quiet=args.quiet)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump(_json_safe(report), f, indent=2, sort_keys=True)
            f.write("\n")
    return report["exit_code"]


if __name__ == "__main__":
    sys.exit(main())
