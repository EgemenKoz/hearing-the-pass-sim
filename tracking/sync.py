#!/usr/bin/env python3
r"""Align the camera track (video time) to the robot event log (ROS time) -> person_track_log.csv.

Every robot trial plays the chime before its message, and the session runner plays the sync chime
at the start of each block; all of them are in events.csv (``chime_onset`` and the sync event) and
all of them are audible in the phone video. sync.py finds those chimes in the video's sound track
(matched filter against the chime WAVs of the stimuli manifest), matches the detected onsets to
the logged events, and fits ``t_ros = t_video + offset`` (``--fit-drift``: ``t_ros = a*t_video + b``).

    python tracking/sync.py --events data/P003/events.csv \
        --video video/P003_block1.mp4 --track video/P003_block1_person_track.csv \
        [--video video/P003_block2.mp4 --track video/P003_block2_person_track.csv ...]

    # manual: offset = t_ros - t_video, e.g. read off the clap frame and the sync event
    python tracking/sync.py --events E.csv --track T.csv --offset 1733580000.123
    python tracking/sync.py --events E.csv --track T.csv --manual-video-time 12.40 \
        --manual-event sync_chime [--manual-event-index 0]

Options: --manifest (default from config audio.manifest), --sync-wav / --chime-wav (template WAVs
instead of the manifest), --anchors both|chime|sync, --sync-events sync_chime,sync,
--detector matched|energy, --min-ncc 0.4, --tol 0.10 (s), --min-matches 2, --offset-hint +
--search (restrict the offset), --audio-wav (already extracted audio, time 0 = video time 0),
--append (add to an existing person_track_log.csv), --out.

Outputs (next to events.csv unless --out): person_track_log.csv (t_ros, x, y, confidence;
INTERFACES section 4) and person_track_log.sync.json with the method, offset(s), matched anchors and
residuals. SYNTHETIC_ prefix when the events file / session folder is synthetic.

Needs ffmpeg / ffprobe on PATH only to read the sound of a video (not for --audio-wav / --offset).
"""
from __future__ import annotations

import argparse
import datetime
import os
import shutil
import subprocess
import sys
import tempfile
import wave

_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (os.path.join(_HERE, "..", "src"), os.path.join(_HERE, "..")):
    _p = os.path.abspath(_p)
    if _p not in sys.path:
        sys.path.insert(0, _p)

import numpy as np  # noqa: E402

FFMPEG_MISSING = ("ffmpeg / ffprobe not found on PATH. Install ffmpeg (Windows: winget install "
                  "ffmpeg; Ubuntu: sudo apt install ffmpeg), or extract the audio yourself and pass "
                  "--audio-wav, or give a manual --offset.")
DEFAULT_SYNC_EVENTS = ("sync_chime", "sync")
CHIME_EVENT = "chime_onset"


# --------------------------------------------------------------------------- audio I/O

def read_wav(path):
    """Mono float64 samples in [-1, 1] and the sample rate (PCM 8/16/24/32 bit; float WAV via
    scipy when available). Multi-channel files are averaged."""
    try:
        with wave.open(str(path), "rb") as w:
            sr, nch, sw, n = w.getframerate(), w.getnchannels(), w.getsampwidth(), w.getnframes()
            raw = w.readframes(n)
        if sw == 1:
            a = (np.frombuffer(raw, dtype=np.uint8).astype(np.float64) - 128.0) / 128.0
        elif sw == 2:
            a = np.frombuffer(raw, dtype="<i2").astype(np.float64) / 32768.0
        elif sw == 3:
            b = np.frombuffer(raw, dtype=np.uint8).reshape(-1, 3).astype(np.int32)
            v = b[:, 0] | (b[:, 1] << 8) | (b[:, 2] << 16)
            v = np.where(v >= 1 << 23, v - (1 << 24), v)
            a = v.astype(np.float64) / float(1 << 23)
        elif sw == 4:
            a = np.frombuffer(raw, dtype="<i4").astype(np.float64) / float(1 << 31)
        else:
            raise ValueError("unsupported sample width %d" % sw)
        a = a.reshape(-1, nch).mean(axis=1)
        return a, int(sr)
    except wave.Error:
        try:
            from scipy.io import wavfile
        except ImportError:
            raise SystemExit("%s is not PCM WAV and scipy is not installed" % path)
        sr, a = wavfile.read(str(path))
        a = np.asarray(a, dtype=np.float64)
        if a.ndim == 2:
            a = a.mean(axis=1)
        return a, int(sr)


def write_wav_pcm16(path, samples, sr):
    """Mono 16-bit PCM WAV (used by tests and for the extracted sound track)."""
    a = np.clip(np.asarray(samples, dtype=np.float64), -1.0, 1.0)
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(int(sr))
        w.writeframes((a * 32767.0).round().astype("<i2").tobytes())


def resample(x, sr_from, sr_to):
    if int(sr_from) == int(sr_to):
        return np.asarray(x, dtype=np.float64)
    try:
        from math import gcd

        from scipy.signal import resample_poly
        g = gcd(int(sr_from), int(sr_to))
        return resample_poly(x, int(sr_to) // g, int(sr_from) // g)
    except ImportError:
        n = int(round(len(x) * float(sr_to) / sr_from))
        return np.interp(np.arange(n) * float(sr_from) / sr_to, np.arange(len(x)), x)


def stream_start_times(video):
    """(video_start_s, audio_start_s) from ffprobe; raises SystemExit without ffprobe."""
    import json
    if shutil.which("ffprobe") is None:
        raise SystemExit(FFMPEG_MISSING)
    res = subprocess.run(["ffprobe", "-v", "error", "-show_entries",
                          "stream=index,codec_type,start_time", "-of", "json", str(video)],
                         check=True, stdout=subprocess.PIPE, universal_newlines=True)
    v = a = None
    for s in json.loads(res.stdout).get("streams", []):
        st = s.get("start_time")
        st = float(st) if st not in (None, "N/A") else 0.0
        if s.get("codec_type") == "video" and v is None:
            v = st
        if s.get("codec_type") == "audio" and a is None:
            a = st
    if a is None:
        raise SystemExit("%s has no audio stream: use a manual --offset" % video)
    return (v or 0.0), a


def extract_audio(video, sr, warnings=None):
    """Decode the first audio stream to mono PCM at ``sr`` with ffmpeg. Returns (samples,
    audio_to_video_s) where video time = sample / sr + audio_to_video_s. Without ffprobe the
    stream start times are unknown: audio_to_video_s = 0 and a warning is appended."""
    if shutil.which("ffmpeg") is None:
        raise SystemExit(FFMPEG_MISSING)
    if shutil.which("ffprobe") is None:
        v0 = a0 = 0.0
        if warnings is not None:
            warnings.append("%s: ffprobe not found, assumed audio and video streams start "
                            "together (check with the clap, see tracking/README.md)"
                            % os.path.basename(str(video)))
    else:
        v0, a0 = stream_start_times(video)
    tmpdir = tempfile.mkdtemp(prefix="hp_sync_")
    out = os.path.join(tmpdir, "audio.wav")
    try:
        subprocess.run(["ffmpeg", "-nostdin", "-v", "error", "-y", "-i", str(video), "-map",
                        "0:a:0", "-vn", "-ac", "1", "-ar", str(int(sr)), "-c:a", "pcm_s16le",
                        out], check=True)
        x, _ = read_wav(out)
    finally:
        shutil.rmtree(tmpdir, ignore_errors=True)
    return x, a0 - v0


# --------------------------------------------------------------------------- onset detection

def normalized_xcorr(x, template, block=1 << 18):
    """Normalised cross-correlation (Pearson r of the zero-mean template with each audio window),
    length len(x) - len(template) + 1; values in [-1, 1]. Computed block-wise with FFTs, so long
    recordings need little memory. Windows with (near) digital silence get 0."""
    x = np.asarray(x, dtype=np.float64)
    t = np.asarray(template, dtype=np.float64)
    L = t.size
    if x.size < L:
        return np.zeros(0)
    t = t - t.mean()
    tn = np.sqrt(np.sum(t * t))
    if tn == 0:
        raise ValueError("template is silent")
    nout = x.size - L + 1
    n = 1
    while n < block + L:
        n *= 2
    T = np.conj(np.fft.rfft(t, n))
    corr = np.empty(nout)
    step = n - L + 1
    for s0 in range(0, nout, step):
        seg = x[s0:s0 + n]
        c = np.fft.irfft(np.fft.rfft(seg, n) * T, n)
        m = min(step, nout - s0)
        corr[s0:s0 + m] = c[:m]
    c1 = np.concatenate([[0.0], np.cumsum(x)])
    c2 = np.concatenate([[0.0], np.cumsum(x * x)])
    s1 = c1[L:] - c1[:-L]
    s2 = c2[L:] - c2[:-L]
    var = np.maximum(s2 - s1 * s1 / L, 0.0)
    den = tn * np.sqrt(var)
    floor = 1e-10 * L  # window RMS below ~1e-5 full scale: treat as silence
    with np.errstate(divide="ignore", invalid="ignore"):
        r = np.where(var > floor, corr / den, 0.0)
    return np.clip(r, -1.0, 1.0)


def _pick_peaks(score, thr, min_sep):
    """Greedy non-maximum suppression: highest scores first, at least ``min_sep`` samples apart."""
    cand = np.flatnonzero(score >= thr)
    if cand.size == 0:
        return []
    order = cand[np.argsort(-score[cand], kind="stable")]
    taken = []
    for i in order:
        if all(abs(int(i) - j) >= min_sep for j in taken):
            taken.append(int(i))
    return sorted(taken)


def detect_onsets_matched(x, sr, template, min_ncc=0.4, min_sep_s=None):
    """Times (s, from sample 0 of ``x``) where the template starts, with their NCC score.

    The returned time is the position of the template's first sample (the moment aplay starts the
    WAV, which is what ``chime_onset`` logs), refined to sub-sample precision by a parabola
    through the NCC peak. ``min_sep_s`` defaults to the template duration."""
    r = normalized_xcorr(x, template)
    if r.size == 0:
        return []
    min_sep = int(round((min_sep_s if min_sep_s is not None else len(template) / float(sr)) * sr))
    out = []
    for i in _pick_peaks(r, float(min_ncc), max(1, min_sep)):
        d = 0.0
        if 0 < i < r.size - 1:
            a, b, c = r[i - 1], r[i], r[i + 1]
            den = a - 2 * b + c
            if den < 0:
                d = float(np.clip(0.5 * (a - c) / den, -0.5, 0.5))
        out.append(((i + d) / float(sr), float(r[i])))
    return out


def detect_onsets_energy(x, sr, frame_s=0.005, k=8.0, min_sep_s=1.0):
    """Energy onsets (no template): first frame of each rise of the short-time RMS above
    median + k * MAD (robust noise floor). Returns (time_s, rms / threshold) pairs."""
    x = np.asarray(x, dtype=np.float64)
    m = max(1, int(round(frame_s * sr)))
    nfr = x.size // m
    if nfr < 3:
        return []
    rms = np.sqrt(np.mean(x[: nfr * m].reshape(nfr, m) ** 2, axis=1))
    med = np.median(rms)
    mad = np.median(np.abs(rms - med)) * 1.4826
    thr = med + k * max(mad, 1e-6 * max(rms.max(), 1e-12))
    above = rms > thr
    out, last = [], -1e9
    for i in np.flatnonzero(above[1:] & ~above[:-1]) + 1:
        t = i * m / float(sr)
        if t - last >= min_sep_s:
            out.append((t, float(rms[i] / thr)))
            last = t
    if above[0]:
        out.insert(0, (0.0, float(rms[0] / thr)))
    return out


# --------------------------------------------------------------------------- matching

def _match(d, e, offset, tol):
    """One-to-one greedy matching of detections (+offset) to events within ``tol`` (closest
    first). Returns list of (i_det, j_ev, residual = e - (d + offset))."""
    d = np.asarray(d, float)
    e = np.asarray(e, float)
    if d.size == 0 or e.size == 0:
        return []
    R = e[None, :] - (d[:, None] + offset)
    ii, jj = np.nonzero(np.abs(R) <= tol)
    if ii.size == 0:
        return []
    order = np.argsort(np.abs(R[ii, jj]), kind="stable")
    used_i, used_j, out = set(), set(), []
    for k in order:
        i, j = int(ii[k]), int(jj[k])
        if i not in used_i and j not in used_j:
            used_i.add(i)
            used_j.add(j)
            out.append((i, j, float(R[i, j])))
    return out


def match_offset(groups, tol=0.10, offset_hint=None, search_s=None, refine_iter=3):
    """Find the offset (t_ros = t_video + offset) that matches the most detections to events.

    ``groups``: list of (detection_times, event_times) pairs (one per template); candidates are
    all pairwise differences, optionally restricted to |o - offset_hint| <= search_s. Ties in the
    number of matches go to the smaller residual sum. Returns a dict with ``offset``,
    ``n_matched``, ``matches`` (per group list of (i_det, j_ev, residual)), ``rms_s``,
    ``runner_up`` (best count with an offset more than 2 tol away) and ``ambiguous``.
    """
    groups = [(np.asarray(d, float), np.asarray(e, float)) for d, e in groups]
    cands = []
    for d, e in groups:
        for dv in d:
            for ev in e:
                o = ev - dv
                if offset_hint is not None and search_s is not None and \
                        abs(o - offset_hint) > search_s:
                    continue
                cands.append(o)
    if not cands:
        return None

    def score(o):
        ms = [_match(d, e, o, tol) for d, e in groups]
        n = sum(len(m) for m in ms)
        res = sum(abs(r) for m in ms for _, _, r in m)
        return n, res, ms

    scored = []
    for o in sorted(set(round(c, 9) for c in cands)):
        n, res, _ = score(o)
        scored.append((n, res, o))
    scored.sort(key=lambda s: (-s[0], s[1]))
    best_n, _, best_o = scored[0]
    o = best_o
    for _ in range(refine_iter):
        _, _, ms = score(o)
        rs = [r for m in ms for _, _, r in m]
        if not rs:
            break
        o = o + float(np.mean(rs))
    n, _, ms = score(o)
    rs = np.array([r for m in ms for _, _, r in m], float)
    runner = [s for s in scored if abs(s[2] - o) > 2 * tol]
    runner_n = runner[0][0] if runner else 0
    return {"offset": float(o), "n_matched": int(n), "matches": ms,
            "rms_s": float(np.sqrt(np.mean(rs ** 2))) if rs.size else None,
            "max_abs_s": float(np.max(np.abs(rs))) if rs.size else None,
            "runner_up_n": int(runner_n), "ambiguous": bool(runner_n >= n and n > 0)}


def fit_drift(t_video, t_ros):
    """Least squares t_ros = a * t_video + b. Returns (a, b, rms_s)."""
    tv = np.asarray(t_video, float)
    tr = np.asarray(t_ros, float)
    tv0 = tv.mean()
    A = np.stack([tv - tv0, np.ones_like(tv)], axis=1)
    (a, b0), _, _, _ = np.linalg.lstsq(A, tr, rcond=None)
    b = b0 - a * tv0
    res = tr - (a * tv + b)
    return float(a), float(b), float(np.sqrt(np.mean(res ** 2)))


def convert_track(rows, offset, scale=1.0):
    """person_track rows (t_video, x, y, confidence) -> person_track_log rows (t_ros, ...)."""
    out = []
    for r in rows:
        out.append({"t_ros": float(scale) * float(r["t_video"]) + float(offset),
                    "x": r.get("x"), "y": r.get("y"), "confidence": r.get("confidence")})
    return out


# --------------------------------------------------------------------------- events / manifest

def load_anchor_events(events_csv, names):
    """Events whose name is in ``names`` -> list of dicts (t_ros, event, trial_id, file).
    Events logged with ``played: false`` (sound not actually played) are left out."""
    from hearing_pass import io_formats as iof
    out = []
    for r in iof.read_events(events_csv):
        if (r.get("data") or {}).get("played") is False:
            continue
        if r["event"] in names and r.get("t_ros") is not None:
            out.append({"t_ros": float(r["t_ros"]), "event": r["event"],
                        "trial_id": r.get("trial_id"),
                        "file": (r.get("data") or {}).get("file")})
    out.sort(key=lambda a: a["t_ros"])
    return out


def manifest_templates(manifest_path):
    """(sync_chime_path or None, {basename: path} of message chime files) from the manifest.

    Uses ``hearing_pass.stimuli.load_manifest`` (INTERFACES section 2) when it exists, else reads
    the YAML directly (keys ``sync_chime_file`` and per-stimulus ``chime_file``)."""
    sync, chimes = None, {}
    try:
        from hearing_pass.stimuli import load_manifest
    except ImportError:
        load_manifest = None
    if load_manifest is not None:
        m = load_manifest(manifest_path)
        sync = getattr(m, "sync_chime_file", None)
        top = getattr(m, "chime_file", None)
        if top:
            chimes[os.path.basename(top)] = top
        for entry in getattr(m, "stimuli", {}).values():
            cf = entry.get("chime_file")
            if cf:
                chimes[os.path.basename(cf)] = cf
        return sync, chimes
    import yaml
    with open(str(manifest_path), "r") as f:
        y = yaml.safe_load(f) or {}
    base = os.path.dirname(os.path.abspath(manifest_path))

    def res(p):
        return p if os.path.isabs(p) else os.path.normpath(os.path.join(base, p))
    sc = y.get("sync_chime_file") or y.get("sync_chime")
    sync = res(sc) if isinstance(sc, str) else None
    st = y.get("stimuli", {})
    entries = st.values() if isinstance(st, dict) else st
    for entry in entries or []:
        if isinstance(entry, dict) and entry.get("chime_file"):
            p = res(entry["chime_file"])
            chimes[os.path.basename(p)] = p
    if isinstance(y.get("chime_file"), str):
        p = res(y["chime_file"])
        chimes[os.path.basename(p)] = p
    return sync, chimes


def build_anchor_groups(anchors, sync_wav, chime_templates, default_chime, use, sync_events):
    """Group anchor events by template WAV (realpath). Returns {template_path: [anchor, ...]}."""
    groups = {}
    for a in anchors:
        if a["event"] == CHIME_EVENT:
            if use not in ("both", "chime"):
                continue
            tpl = None
            if a.get("file"):
                tpl = chime_templates.get(os.path.basename(str(a["file"])))
            tpl = tpl or default_chime
        elif a["event"] in sync_events:
            if use not in ("both", "sync"):
                continue
            tpl = sync_wav
        else:
            continue
        if tpl is None:
            continue
        groups.setdefault(os.path.realpath(tpl), []).append(a)
    return groups


# --------------------------------------------------------------------------- one source

def sync_source(audio, sr, audio_to_video, groups, detector="matched", min_ncc=0.4, tol=0.10,
                offset_hint=None, search_s=None):
    """Detect onsets per template group and match them. Returns (result dict, detections)."""
    det_groups, detections, keys = [], {}, []
    for tpl, anchors in sorted(groups.items()):
        if detector == "matched":
            t_wav, t_sr = read_wav(tpl)
            t_wav = resample(t_wav, t_sr, sr)
            d = detect_onsets_matched(audio, sr, t_wav, min_ncc)
        else:
            d = detect_onsets_energy(audio, sr)
        dt = [t + audio_to_video for t, _ in d]
        detections[tpl] = [{"t_video": t + audio_to_video, "score": s} for t, s in d]
        det_groups.append((dt, [a["t_ros"] for a in anchors]))
        keys.append(tpl)
    res = match_offset(det_groups, tol, offset_hint, search_s)
    if res is None:
        return None, detections
    pairs = []
    for k, (d, _), m in zip(keys, det_groups, res["matches"]):
        for i, j, r in m:
            a = groups[k][j]
            pairs.append({"template": os.path.basename(k), "t_video": float(d[i]),
                          "t_ros": a["t_ros"], "event": a["event"], "trial_id": a["trial_id"],
                          "score": detections[k][i]["score"], "residual_ms": 1000.0 * r})
    pairs.sort(key=lambda p: p["t_video"])
    res = dict(res)
    res.pop("matches")
    res["pairs"] = pairs
    res["n_detections"] = int(sum(len(d) for d, _ in det_groups))
    res["n_anchor_events"] = int(sum(len(e) for _, e in det_groups))
    return res, detections


# --------------------------------------------------------------------------- main

def build_parser():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--events", required=True, help="events.csv of the session")
    ap.add_argument("--track", action="append", default=[], required=True,
                    help="person_track.csv from track_video.py (repeat per video)")
    ap.add_argument("--video", action="append", default=[], help="video of each --track")
    ap.add_argument("--audio-wav", action="append", default=[],
                    help="already extracted sound of each --track (time 0 = video time 0)")
    ap.add_argument("--offset", action="append", type=float, default=[],
                    help="manual offset t_ros - t_video (s) of each --track")
    ap.add_argument("--manual-video-time", type=float,
                    help="video time (s) of a logged event (e.g. clap / sync chime frame)")
    ap.add_argument("--manual-event", default="sync_chime", help="event name for the manual pair")
    ap.add_argument("--manual-event-index", type=int, default=0,
                    help="which occurrence of --manual-event (0 = first)")
    ap.add_argument("--manifest", help="stimuli manifest (default: config audio.manifest)")
    ap.add_argument("--sync-wav", help="sync chime WAV (instead of the manifest)")
    ap.add_argument("--chime-wav", help="message chime WAV (instead of the manifest)")
    ap.add_argument("--anchors", choices=("both", "chime", "sync"), default="both")
    ap.add_argument("--sync-events", default=",".join(DEFAULT_SYNC_EVENTS),
                    help="comma-separated event names of the sync chime")
    ap.add_argument("--detector", choices=("matched", "energy"), default="matched")
    ap.add_argument("--sr", type=int, default=16000, help="analysis sample rate (Hz)")
    ap.add_argument("--min-ncc", type=float, default=0.4, help="matched-filter threshold")
    ap.add_argument("--tol", type=float, default=0.10, help="match tolerance (s)")
    ap.add_argument("--min-matches", type=int, default=2)
    ap.add_argument("--max-rms-ms", type=float, default=30.0, help="warn above this residual RMS")
    ap.add_argument("--offset-hint", type=float, help="approximate offset (s)")
    ap.add_argument("--search", type=float, help="search +- this around --offset-hint (s)")
    ap.add_argument("--fit-drift", action="store_true",
                    help="fit t_ros = a*t_video + b (needs >= 3 matches over >= 60 s)")
    ap.add_argument("--append", action="store_true", help="merge into an existing output file")
    ap.add_argument("--allow-overlap", action="store_true",
                    help="allow sources whose time ranges overlap")
    ap.add_argument("--synthetic", action="store_true", help="force the SYNTHETIC_ prefix")
    ap.add_argument("--out", help="output CSV (default: <events dir>/person_track_log.csv)")
    ap.add_argument("--config", help="config YAML (default config/experiment.yaml)")
    return ap


def _resolve_templates(args, cfg):
    sync_wav, chime_tpls, default_chime, manifest = args.sync_wav, {}, args.chime_wav, None
    if not (sync_wav and default_chime):
        from hearing_pass.config import REPO_ROOT, get
        manifest = args.manifest or get(cfg, "audio.manifest", None)
        if manifest and not os.path.isabs(manifest) and not os.path.exists(manifest):
            manifest = os.path.join(REPO_ROOT, manifest)
        if manifest and os.path.exists(manifest):
            m_sync, chime_tpls = manifest_templates(manifest)
            sync_wav = sync_wav or m_sync
            if default_chime is None and chime_tpls:
                default_chime = sorted(chime_tpls.values())[0]
        else:
            manifest = None
    if default_chime:
        chime_tpls.setdefault(os.path.basename(default_chime), default_chime)
    return sync_wav, chime_tpls, default_chime, manifest


def main(argv=None):
    args = build_parser().parse_args(argv)
    from hearing_pass import io_formats as iof
    from hearing_pass.config import load_config
    cfg = load_config(args.config)

    n = len(args.track)
    for name, lst in (("--video", args.video), ("--audio-wav", args.audio_wav),
                      ("--offset", args.offset)):
        if lst and len(lst) != n:
            raise SystemExit("%s given %d times but --track %d times" % (name, len(lst), n))
    if args.manual_video_time is not None and n != 1:
        raise SystemExit("--manual-video-time works with exactly one --track")

    synthetic = args.synthetic or iof.is_synthetic_name(args.events)
    out = args.out or os.path.join(os.path.dirname(os.path.abspath(args.events)),
                                   iof.person_track_log_name(synthetic))
    sidecar = os.path.splitext(out)[0] + ".sync.json"
    sync_events = tuple(s.strip() for s in args.sync_events.split(",") if s.strip())

    from tracking.track_video import read_track_csv
    sources, all_rows, warnings = [], [], []
    templates = None
    for k in range(n):
        track = read_track_csv(args.track[k])
        info = {"track": os.path.basename(args.track[k]), "n_rows": len(track)}
        if args.offset:
            info.update(method="manual_offset", offset=float(args.offset[k]), scale=1.0)
        elif args.manual_video_time is not None:
            ev = load_anchor_events(args.events, (args.manual_event,))
            if len(ev) <= args.manual_event_index:
                raise SystemExit("events.csv has %d '%s' events" % (len(ev), args.manual_event))
            a = ev[args.manual_event_index]
            info.update(method="manual_pair", offset=a["t_ros"] - args.manual_video_time,
                        scale=1.0, manual_pair={"t_video": args.manual_video_time,
                                                "event": a["event"], "trial_id": a["trial_id"],
                                                "t_ros": a["t_ros"]})
        else:
            if templates is None:
                templates = (_resolve_templates(args, cfg) if args.detector == "matched"
                             else (None, {}, None, None))
            sync_wav, chime_tpls, default_chime, manifest = templates
            anchors = load_anchor_events(args.events, sync_events + (CHIME_EVENT,))
            if args.detector == "energy":  # one group, no template: every selected anchor
                sel = [a for a in anchors
                       if (a["event"] == CHIME_EVENT and args.anchors in ("both", "chime"))
                       or (a["event"] in sync_events and args.anchors in ("both", "sync"))]
                groups = {"energy": sel} if sel else {}
            else:
                groups = build_anchor_groups(anchors, sync_wav, chime_tpls, default_chime,
                                             args.anchors, sync_events)
            if not groups:
                raise SystemExit("no anchor events with a template: events.csv needs '%s' / %s "
                                 "events and a chime WAV (--manifest, --chime-wav, --sync-wav); "
                                 "or use --offset" % (CHIME_EVENT, list(sync_events)))
            if args.audio_wav:
                x, sr0 = read_wav(args.audio_wav[k])
                audio, a2v = resample(x, sr0, args.sr), 0.0
                src_desc = {"audio_wav": os.path.basename(args.audio_wav[k])}
            elif args.video:
                audio, a2v = extract_audio(args.video[k], args.sr, warnings)
                src_desc = {"video": os.path.basename(args.video[k])}
            else:
                raise SystemExit("give --video, --audio-wav or --offset for each --track")
            res, _ = sync_source(audio, args.sr, a2v, groups, args.detector, args.min_ncc,
                                 args.tol, args.offset_hint, args.search)
            if res is None or res["n_matched"] < args.min_matches:
                raise SystemExit("sync failed for %s: %s matched anchors (need %d). Check the "
                                 "chime is audible, lower --min-ncc, or use --offset."
                                 % (args.track[k], 0 if res is None else res["n_matched"],
                                    args.min_matches))
            if res["ambiguous"]:
                raise SystemExit("sync ambiguous for %s: another offset matches as many anchors; "
                                 "give --offset-hint/--search" % args.track[k])
            info.update(src_desc)
            info.update(method="chime_%s" % args.detector, offset=res["offset"], scale=1.0,
                        audio_to_video_s=a2v, n_matched=res["n_matched"],
                        n_detections=res["n_detections"], n_anchor_events=res["n_anchor_events"],
                        residual_rms_ms=1000.0 * res["rms_s"],
                        residual_max_ms=1000.0 * res["max_abs_s"],
                        runner_up_matches=res["runner_up_n"], pairs=res["pairs"],
                        templates={os.path.basename(t): t for t in groups},
                        manifest=templates[3], min_ncc=args.min_ncc, tol_s=args.tol)
            if any(os.path.basename(t).upper().startswith("PLACEHOLDER") for t in groups):
                warnings.append("%s: synced with PLACEHOLDER chime WAVs (valid only if the robot "
                                "played the same placeholder files)" % info["track"])
            if args.fit_drift:
                tv = [p["t_video"] for p in res["pairs"]]
                tr = [p["t_ros"] for p in res["pairs"]]
                if len(tv) >= 3 and max(tv) - min(tv) >= 60.0:
                    a, b, rms = fit_drift(tv, tr)
                    info.update(scale=a, offset=b, drift_ppm=(a - 1.0) * 1e6,
                                drift_fit_rms_ms=1000.0 * rms)
                else:
                    warnings.append("%s: --fit-drift needs >= 3 matches over >= 60 s; offset only"
                                    % info["track"])
            by_event = {}
            for p in res["pairs"]:
                by_event.setdefault(p["event"], []).append(p["residual_ms"])
            info["mean_residual_ms_by_event"] = {k: float(np.mean(v)) for k, v in by_event.items()}
            means = list(info["mean_residual_ms_by_event"].values())
            if len(means) > 1 and max(means) - min(means) > args.max_rms_ms:
                warnings.append("%s: mean residuals differ between event types %s - different "
                                "playback latency? consider --anchors chime"
                                % (info["track"], info["mean_residual_ms_by_event"]))
            if info["residual_rms_ms"] > args.max_rms_ms:
                warnings.append("%s: residual RMS %.1f ms above %.1f ms"
                                % (info["track"], info["residual_rms_ms"], args.max_rms_ms))
        rows = convert_track(track, info["offset"], info["scale"])
        if rows:
            info["t_ros_range"] = [rows[0]["t_ros"], rows[-1]["t_ros"]]
        sources.append(info)
        all_rows.extend(rows)
        print("%s: %s offset %.6f s scale %.9f%s" % (
            info["track"], info["method"], info["offset"], info["scale"],
            "" if "n_matched" not in info else
            ", %d anchors, residual RMS %.1f ms" % (info["n_matched"], info["residual_rms_ms"])))

    previous = []
    if args.append and os.path.exists(out):
        previous = iof.read_csv(out, columns=iof.PERSON_TRACK_LOG_COLUMNS, typed=True)
        old = iof.read_json(sidecar) if os.path.exists(sidecar) else {}
        sources = list(old.get("sources", [])) + sources
    ranges = sorted([tuple(s["t_ros_range"]) for s in sources if "t_ros_range" in s])
    for (a0, a1), (b0, b1) in zip(ranges, ranges[1:]):
        if b0 <= a1 and not args.allow_overlap:
            raise SystemExit("sources overlap in log time (%.3f-%.3f and %.3f-%.3f): same video "
                             "twice? use --allow-overlap to keep both" % (a0, a1, b0, b1))
    merged = sorted(list(previous) + all_rows, key=lambda r: r["t_ros"])
    iof.write_csv(out, iof.PERSON_TRACK_LOG_COLUMNS, merged)
    iof.write_json(sidecar, {
        "created": datetime.datetime.now().isoformat(timespec="seconds"),
        "events": os.path.basename(args.events), "output": os.path.basename(out),
        "model": "t_ros = scale * t_video + offset", "synthetic": bool(synthetic),
        "sources": sources, "warnings": warnings, "columns": iof.PERSON_TRACK_LOG_COLUMNS,
    })
    for w in warnings:
        print("WARNING: " + w)
    print("person track in log time: %d rows -> %s" % (len(merged), out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
