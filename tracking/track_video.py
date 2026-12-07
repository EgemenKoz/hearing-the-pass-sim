#!/usr/bin/env python3
r"""Track the participant in the fixed phone video: MediaPipe Pose -> ground point -> corridor (x, y).

    python tracking/track_video.py --video video/P003_block1.mp4 \
        --calib video/P003_block1_calibration.json [--out video/P003_block1_person_track.csv]

Per frame: MediaPipe Pose (CPU) gives body landmarks. The ground point is the midpoint of the two
ankles (both visibility >= --min-vis). Fallback when the ankles are hidden: the hip midpoint
brought down to the floor - 'geometric' (hip point mapped to the floor and corrected for
--hip-height with the camera position stored in the calibration, calibrate.py --camera-xyz) or
'image' (hip midpoint + ratio x (hip - shoulder) image vector, the ratio learnt from recent frames
with visible ankles). With a camera position, ankle points are also corrected for --ankle-height.
The pixel is mapped with the calibration homography (and its lens undistortion, if any); points
outside the corridor (walls +- --outside-margin) and implausible jumps (> --max-speed) are
rejected; the track is smoothed with a time-aware Savitzky-Golay filter (local polynomial over
+-window/2 seconds, correct for the variable frame rate of phone videos) and never across gaps
longer than --max-gap.

Video time comes from the container timestamps (CAP_PROP_POS_MSEC, or --timestamps ffprobe), never
from frame_index / fps: phones record with a variable frame rate.

Outputs:
  <out>                 person_track.csv   t_video, x, y, confidence  (every frame; x, y empty and
                                           confidence 0 when there is no valid position)
  <out stem>_raw.csv    per frame: pose source, pixel, unsmoothed x/y, status (for checking)
  <out stem>.json       run metadata: video, calibration, parameters, mediapipe version, counts

Accuracy check (person standing still on known tape marks; see tracking/README.md):
    python tracking/track_video.py --track-csv person_track.csv --check-marks marks.csv
marks.csv columns: t_start, t_end, x, y (video time window and the true mark position).

Needs: opencv, mediapipe (pip install mediapipe). New mediapipe releases without
mp.solutions need the Tasks model file: --model pose_landmarker_full.task.
"""
from __future__ import annotations

import argparse
import collections
import csv
import datetime
import json
import math
import os
import subprocess
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (os.path.join(_HERE, "..", "src"), os.path.join(_HERE, "..")):
    _p = os.path.abspath(_p)
    if _p not in sys.path:
        sys.path.insert(0, _p)

import numpy as np  # noqa: E402

from tracking import homography as hg  # noqa: E402

# MediaPipe Pose landmark indices (33-point BlazePose topology)
L_SHOULDER, R_SHOULDER = 11, 12
L_HIP, R_HIP = 23, 24
L_ANKLE, R_ANKLE = 27, 28
N_LANDMARKS = 33

MEDIAPIPE_MISSING = ("mediapipe is not installed. Install it on the analysis laptop with\n"
                     "    pip install mediapipe\n"
                     "(CPU only is fine). Tests and calibrate.py / sync.py do not need it.")

RAW_COLUMNS = ["frame", "t_video", "n_poses", "source", "u", "v", "x_raw", "y_raw",
               "confidence", "status"]

DEFAULTS = {
    "min_vis": 0.5, "fallback": "auto", "fallback_conf_factor": 0.5, "leg_torso_ratio": 1.7,
    "ankle_height": 0.08, "hip_height": 0.90, "outside_margin": 0.10, "max_speed": 3.0,
    "smooth": "savgol", "window_s": 0.5, "polyorder": 2, "max_gap_s": 0.3,
}


# --------------------------------------------------------------------------- per-frame logic

def ground_pixel(lm, width, height, min_vis=0.5, leg_torso_ratio=1.7):
    """Ground-contact pixel from one pose. ``lm``: (33, 3) normalised x, y, visibility.

    Returns a dict {"source": "ankles"|"hips", "u", "v", "conf", "hip_uv", "ratio"} or None.
    ``ratio`` (ankle frames only) = |ankle_mid - hip_mid| / |hip_mid - shoulder_mid| in pixels,
    used to learn the image fallback. For "hips", (u, v) is the image-fallback estimate
    (None when the shoulders are not visible) and ``hip_uv`` the raw hip midpoint.
    """
    a = np.asarray(lm, dtype=float)
    if a.shape[0] < N_LANDMARKS or a.shape[1] < 3:
        raise ValueError("landmarks must be (33, 3)")
    px = a[:, :2] * np.array([float(width), float(height)])
    vis = a[:, 2]

    def mid(i, j):
        return (px[i] + px[j]) / 2.0, min(vis[i], vis[j])

    hip, hip_v = mid(L_HIP, R_HIP)
    sho, sho_v = mid(L_SHOULDER, R_SHOULDER)
    ank, ank_v = mid(L_ANKLE, R_ANKLE)
    hips_ok = hip_v >= min_vis
    sho_ok = sho_v >= min_vis
    torso = float(np.hypot(*(hip - sho)))
    if ank_v >= min_vis:
        ratio = None
        if hips_ok and sho_ok and torso > 1.0:
            ratio = float(np.hypot(*(ank - hip))) / torso
        return {"source": "ankles", "u": float(ank[0]), "v": float(ank[1]), "conf": float(ank_v),
                "hip_uv": (float(hip[0]), float(hip[1])) if hips_ok else None, "ratio": ratio}
    if hips_ok:
        u = v = None
        conf = float(hip_v)
        if sho_ok and torso > 1.0:
            g = hip + float(leg_torso_ratio) * (hip - sho)
            u, v = float(g[0]), float(g[1])
            conf = float(min(hip_v, sho_v))
        return {"source": "hips", "u": u, "v": v, "conf": conf,
                "hip_uv": (float(hip[0]), float(hip[1])), "ratio": None}
    return None


class GroundTracker(object):
    """Turns per-frame pose candidates into raw corridor positions (no smoothing).

    ``mapper``: callable (N, 2) pixels -> (N, 2) floor points (``hg.FloorMapper.to_floor``).
    ``camera_xyz``: lens position (corridor frame) or None. ``cfg``: experiment config (corridor
    bounds). Parameters: see DEFAULTS.
    """

    def __init__(self, mapper, cfg, width, height, camera_xyz=None, **params):
        self.p = dict(DEFAULTS)
        unknown = [k for k in params if k not in DEFAULTS]
        if unknown:
            raise ValueError("unknown tracker parameters: %s" % unknown)
        self.p.update(params)
        if self.p["fallback"] not in ("auto", "image", "geometric", "none"):
            raise ValueError("fallback must be auto|image|geometric|none")
        if self.p["fallback"] == "geometric" and camera_xyz is None:
            raise ValueError("fallback 'geometric' needs the camera position (calibrate.py "
                             "--camera-xyz)")
        self.mapper, self.cfg = mapper, cfg
        self.w, self.h = width, height
        self.camera_xyz = camera_xyz
        self.fallback = self.p["fallback"]
        if self.fallback == "auto":
            self.fallback = "geometric" if camera_xyz is not None else "image"
        self.ratios = collections.deque(maxlen=90)
        self.last = None  # (t, x, y) of the last accepted point
        self.counts = collections.Counter()

    def _ratio(self):
        if len(self.ratios) >= 5:
            return float(np.median(self.ratios))
        return float(self.p["leg_torso_ratio"])

    def _candidate(self, lm):
        g = ground_pixel(lm, self.w, self.h, self.p["min_vis"], self._ratio())
        if g is None:
            return None
        cam = self.camera_xyz
        if g["source"] == "ankles":
            if g["ratio"] is not None:
                self.ratios.append(g["ratio"])
            xy = self.mapper(np.array([[g["u"], g["v"]]]))[0]
            if cam is not None:
                xy = hg.floor_from_elevated(xy, cam, self.p["ankle_height"])
            return dict(g, xy=xy, conf=g["conf"])
        if self.fallback == "none":
            return None
        conf = g["conf"] * float(self.p["fallback_conf_factor"])
        if self.fallback == "geometric":
            xy = self.mapper(np.array([g["hip_uv"]]))[0]
            xy = hg.floor_from_elevated(xy, cam, self.p["hip_height"])
            u, v = g["hip_uv"]
            return dict(g, u=u, v=v, xy=xy, conf=conf, source="hips_geometric")
        if g["u"] is None:
            return None
        xy = self.mapper(np.array([[g["u"], g["v"]]]))[0]
        return dict(g, xy=xy, conf=conf, source="hips_image")

    def update(self, frame, t, poses):
        """One frame. ``poses``: list of (33, 3) landmark arrays (may be empty).
        Returns a raw-row dict (RAW_COLUMNS)."""
        row = {"frame": frame, "t_video": float(t), "n_poses": len(poses), "source": "",
               "u": None, "v": None, "x_raw": None, "y_raw": None, "confidence": 0.0,
               "status": "no_pose"}
        cands = []
        for lm in poses:
            c = self._candidate(lm)
            if c is not None and np.all(np.isfinite(c["xy"])):
                cands.append(c)
        if poses and not cands:
            row["status"] = "low_visibility"
        inside = [c for c in cands
                  if hg.inside_corridor(c["xy"], self.cfg, self.p["outside_margin"])[0]]
        if cands and not inside:
            c = cands[0]
            row.update(source=c["source"], u=c["u"], v=c["v"], x_raw=float(c["xy"][0]),
                       y_raw=float(c["xy"][1]), status="outside")
        if inside:
            if self.last is not None:
                inside.sort(key=lambda c: math.hypot(c["xy"][0] - self.last[1],
                                                     c["xy"][1] - self.last[2]))
            else:
                inside.sort(key=lambda c: -c["conf"])
            c = inside[0]
            row.update(source=c["source"], u=c["u"], v=c["v"], x_raw=float(c["xy"][0]),
                       y_raw=float(c["xy"][1]))
            ok = True
            if self.last is not None:
                dt = t - self.last[0]
                d = math.hypot(c["xy"][0] - self.last[1], c["xy"][1] - self.last[2])
                # gate only while the last accepted point is recent (re-acquire after 0.5 s)
                if 0 < dt <= 0.5 and d / dt > self.p["max_speed"]:
                    ok = False
            if ok:
                row.update(confidence=float(c["conf"]), status="ok")
                self.last = (float(t), float(c["xy"][0]), float(c["xy"][1]))
            else:
                row["status"] = "speed_gate"
        self.counts[row["status"]] += 1
        if row["status"] == "ok":
            self.counts["source_" + row["source"]] += 1
        return row


# --------------------------------------------------------------------------- smoothing

def segments(t, valid, max_gap_s):
    """Index arrays of runs of valid samples with no time gap > max_gap_s."""
    idx = np.flatnonzero(np.asarray(valid, bool))
    if idx.size == 0:
        return []
    tt = np.asarray(t, float)[idx]
    cuts = np.flatnonzero(np.diff(tt) > max_gap_s) + 1
    return [s for s in np.split(idx, cuts)]


def local_poly_smooth(t, v, window_s, order):
    """Time-aware Savitzky-Golay: at each sample, least-squares polynomial of ``order`` through
    the samples within +-window_s/2 (in time), evaluated at that sample. For uniform sampling and
    an odd number of samples per window this equals scipy.signal.savgol_filter (interior)."""
    t = np.asarray(t, float)
    v = np.asarray(v, float)
    out = np.empty_like(v)
    half = window_s / 2.0
    lo = np.searchsorted(t, t - half - 1e-9, side="left")
    hi = np.searchsorted(t, t + half + 1e-9, side="right")
    for i in range(t.size):
        tt = t[lo[i]:hi[i]] - t[i]
        vv = v[lo[i]:hi[i]]
        deg = min(int(order), tt.size - 1)
        if deg <= 0:
            out[i] = vv.mean()
            continue
        A = np.vander(tt, deg + 1, increasing=True)
        coef, _, _, _ = np.linalg.lstsq(A, vv, rcond=None)
        out[i] = coef[0]
    return out


def smooth_track(t, x, y, valid, method="savgol", window_s=0.5, order=2, max_gap_s=0.3):
    """Smooth x and y within gap-free segments. ``method``: savgol | moving_average | none.
    Returns (xs, ys) with NaN where not valid."""
    t = np.asarray(t, float)
    xs = np.full(t.shape, np.nan)
    ys = np.full(t.shape, np.nan)
    for seg in segments(t, valid, max_gap_s):
        tx, vx, vy = t[seg], np.asarray(x, float)[seg], np.asarray(y, float)[seg]
        if method == "none":
            xs[seg], ys[seg] = vx, vy
        elif method == "savgol":
            xs[seg] = local_poly_smooth(tx, vx, window_s, order)
            ys[seg] = local_poly_smooth(tx, vy, window_s, order)
        elif method == "moving_average":
            xs[seg] = local_poly_smooth(tx, vx, window_s, 0)
            ys[seg] = local_poly_smooth(tx, vy, window_s, 0)
        else:
            raise ValueError("smooth must be savgol | moving_average | none")
    return xs, ys


def finalize_rows(raw_rows, method="savgol", window_s=0.5, order=2, max_gap_s=0.3):
    """person_track.csv rows (t_video, x, y, confidence) from raw rows (one per frame)."""
    t = np.array([r["t_video"] for r in raw_rows], float)
    ok = np.array([r["status"] == "ok" for r in raw_rows], bool)
    x = np.array([np.nan if r["x_raw"] is None else r["x_raw"] for r in raw_rows], float)
    y = np.array([np.nan if r["y_raw"] is None else r["y_raw"] for r in raw_rows], float)
    xs, ys = smooth_track(t, x, y, ok, method, window_s, order, max_gap_s)
    rows = []
    for i, r in enumerate(raw_rows):
        good = ok[i] and np.isfinite(xs[i]) and np.isfinite(ys[i])
        rows.append({"t_video": float(t[i]),
                     "x": float(xs[i]) if good else None,
                     "y": float(ys[i]) if good else None,
                     "confidence": float(r["confidence"]) if good else 0.0})
    return rows


# --------------------------------------------------------------------------- files

def write_track_csv(path, rows):
    from hearing_pass import io_formats as iof
    iof.write_csv(path, iof.PERSON_TRACK_COLUMNS, rows)


def read_track_csv(path):
    """person_track.csv -> list of dicts with floats (None for empty x / y)."""
    from hearing_pass import io_formats as iof
    rows = iof.read_csv(path, columns=iof.PERSON_TRACK_COLUMNS)
    out = []
    for r in rows:
        out.append({"t_video": float(r["t_video"]),
                    "x": float(r["x"]) if r["x"] != "" else None,
                    "y": float(r["y"]) if r["y"] != "" else None,
                    "confidence": float(r["confidence"]) if r["confidence"] != "" else 0.0})
    return out


def read_marks_csv(path):
    with open(str(path), "r", newline="") as f:
        rows = list(csv.DictReader(f))
    need = {"t_start", "t_end", "x", "y"}
    if rows and not need.issubset(rows[0].keys()):
        raise ValueError("%s needs columns t_start,t_end,x,y" % path)
    return [{k: float(r[k]) for k in ("t_start", "t_end", "x", "y")} for r in rows]


def accuracy_check(track_rows, marks):
    """For each mark (person standing on a known tape position during [t_start, t_end] video
    time): median tracked x, y in that window and the error. Returns a summary dict."""
    per = []
    for m in marks:
        sel = [r for r in track_rows if m["t_start"] <= r["t_video"] <= m["t_end"]
               and r["x"] is not None and r["y"] is not None]
        if not sel:
            per.append(dict(m, n=0, x_hat=None, y_hat=None, err_x_cm=None, err_y_cm=None,
                            err_cm=None))
            continue
        xh = float(np.median([r["x"] for r in sel]))
        yh = float(np.median([r["y"] for r in sel]))
        ex, ey = (xh - m["x"]) * 100.0, (yh - m["y"]) * 100.0
        per.append(dict(m, n=len(sel), x_hat=xh, y_hat=yh, err_x_cm=ex, err_y_cm=ey,
                        err_cm=float(math.hypot(ex, ey)),
                        sd_y_cm=float(np.std([r["y"] for r in sel]) * 100.0)))
    good = [p for p in per if p["err_cm"] is not None]

    def rms(key):
        return float(np.sqrt(np.mean([p[key] ** 2 for p in good]))) if good else None
    return {"marks": per, "n_marks": len(per), "n_tracked": len(good),
            "rms_cm": rms("err_cm"), "rms_y_cm": rms("err_y_cm"), "rms_x_cm": rms("err_x_cm"),
            "max_cm": max([p["err_cm"] for p in good]) if good else None,
            "mean_y_bias_cm": float(np.mean([p["err_y_cm"] for p in good])) if good else None}


def print_accuracy(acc, out=None):
    out = out or sys.stdout
    out.write("\n   x_true  y_true   x_hat   y_hat  err_x  err_y  err_cm   n\n")
    for p in acc["marks"]:
        if p["err_cm"] is None:
            out.write("  %6.2f  %6.2f   (no track in %.1f-%.1f s)\n"
                      % (p["x"], p["y"], p["t_start"], p["t_end"]))
            continue
        out.write("  %6.2f  %6.2f  %6.3f  %6.3f  %5.1f  %5.1f  %6.1f  %3d\n"
                  % (p["x"], p["y"], p["x_hat"], p["y_hat"], p["err_x_cm"], p["err_y_cm"],
                     p["err_cm"], p["n"]))
    if acc["n_tracked"]:
        out.write("RMS %.1f cm (lateral y: %.1f cm, mean y bias %+.1f cm, along x: %.1f cm), "
                  "max %.1f cm, %d/%d marks tracked\n"
                  % (acc["rms_cm"], acc["rms_y_cm"], acc["mean_y_bias_cm"], acc["rms_x_cm"],
                     acc["max_cm"], acc["n_tracked"], acc["n_marks"]))


# --------------------------------------------------------------------------- video + mediapipe

class PoseDetector(object):
    """Thin MediaPipe adapter (imported lazily). ``detect(frame_bgr, t_ms)`` -> list of (33, 3)
    arrays (normalised x, y, visibility). Legacy ``mp.solutions.pose`` (single person) when
    available and no --model is given; otherwise the Tasks PoseLandmarker in VIDEO mode."""

    def __init__(self, model=None, complexity=1, min_det=0.5, min_track=0.5, num_poses=2):
        try:
            import mediapipe as mp
        except ImportError:
            raise SystemExit(MEDIAPIPE_MISSING)
        self.mp = mp
        self.version = getattr(mp, "__version__", "unknown")
        self.last_ms = -1
        legacy = getattr(getattr(mp, "solutions", None), "pose", None)
        if model is None and legacy is not None:
            self.kind = "solutions.pose(model_complexity=%d)" % complexity
            self._pose = legacy.Pose(static_image_mode=False, model_complexity=int(complexity),
                                     smooth_landmarks=False, enable_segmentation=False,
                                     min_detection_confidence=min_det,
                                     min_tracking_confidence=min_track)
            self._tasks = None
        else:
            if model is None:
                raise SystemExit("this mediapipe version has no mp.solutions.pose: pass "
                                 "--model <pose_landmarker_full.task> (MediaPipe Pose Landmarker "
                                 "model file)")
            from mediapipe.tasks import python as mpt
            from mediapipe.tasks.python import vision
            opts = vision.PoseLandmarkerOptions(
                base_options=mpt.BaseOptions(model_asset_path=str(model)),
                running_mode=vision.RunningMode.VIDEO, num_poses=int(num_poses),
                min_pose_detection_confidence=min_det, min_pose_presence_confidence=min_det,
                min_tracking_confidence=min_track)
            self._tasks = vision.PoseLandmarker.create_from_options(opts)
            self.kind = "tasks.PoseLandmarker(%s, num_poses=%d)" % (os.path.basename(str(model)),
                                                                    num_poses)

    def detect(self, frame_bgr, t_ms):
        import cv2
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        if self._tasks is None:
            res = self._pose.process(rgb)
            if not res.pose_landmarks:
                return []
            return [np.array([[l.x, l.y, l.visibility] for l in res.pose_landmarks.landmark])]
        ms = int(round(t_ms))
        if ms <= self.last_ms:
            ms = self.last_ms + 1  # Tasks API needs strictly increasing timestamps
        self.last_ms = ms
        img = self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb)
        res = self._tasks.detect_for_video(img, ms)
        out = []
        for pose in (res.pose_landmarks or []):
            rows = []
            for l in pose:
                vis = getattr(l, "visibility", None)
                if vis is None:
                    vis = getattr(l, "presence", None)
                rows.append([l.x, l.y, 1.0 if vis is None else vis])
            out.append(np.array(rows))
        return out


def ffprobe_frame_times(video):
    """Presentation times (s) of all video frames relative to the video stream start."""
    try:
        meta = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0",
                               "-show_entries", "stream=start_time", "-of", "json", str(video)],
                              check=True, stdout=subprocess.PIPE, universal_newlines=True)
        res = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0",
                              "-show_entries", "frame=best_effort_timestamp_time", "-of",
                              "csv=p=0", str(video)],
                             check=True, stdout=subprocess.PIPE, universal_newlines=True)
    except (OSError, subprocess.CalledProcessError) as e:
        raise SystemExit("ffprobe failed (%s): install ffmpeg or use --timestamps opencv" % e)
    start = float(json.loads(meta.stdout)["streams"][0].get("start_time") or 0.0)
    times = [float(s.strip().strip(",")) - start for s in res.stdout.split("\n")
             if s.strip().strip(",") not in ("", "N/A")]
    return times


def iter_frames(video, timestamps="opencv"):
    """Yield (frame_index, t_video_s, frame_bgr)."""
    import cv2
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise SystemExit("cannot open video %s" % video)
    times = ffprobe_frame_times(video) if timestamps == "ffprobe" else None
    i = 0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            if times is not None:
                if i >= len(times):
                    raise SystemExit("ffprobe listed %d frames but OpenCV decodes more" % len(times))
                t = times[i]
            else:
                t = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
            yield i, t, frame
            i += 1
    finally:
        cap.release()


def check_timestamps(t):
    """(ok, stats) - container timestamps must be finite and strictly increasing."""
    t = np.asarray(t, float)
    dt = np.diff(t)
    stats = {"n_frames": int(t.size)}
    if t.size >= 2:
        stats.update(t_first=float(t[0]), t_last=float(t[-1]), dt_median=float(np.median(dt)),
                     dt_min=float(dt.min()), dt_max=float(dt.max()),
                     fps_median=float(1.0 / np.median(dt)) if np.median(dt) > 0 else None,
                     n_non_increasing=int(np.sum(dt <= 0)))
    ok = bool(np.all(np.isfinite(t)) and (t.size < 2 or np.all(dt > 0)))
    return ok, stats


def _sha1(path):
    import hashlib
    h = hashlib.sha1()
    with open(str(path), "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


# --------------------------------------------------------------------------- main

def build_parser():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--video", help="tripod video")
    ap.add_argument("--calib", help="calibration JSON from calibrate.py")
    ap.add_argument("--out", help="person_track.csv path (default <video>_person_track.csv)")
    ap.add_argument("--track-csv", help="skip tracking, only run --check-marks on this track")
    ap.add_argument("--check-marks", help="accuracy check: CSV t_start,t_end,x,y")
    ap.add_argument("--timestamps", choices=("opencv", "ffprobe"), default="opencv")
    ap.add_argument("--start", type=float, default=None, help="first video time to track (s)")
    ap.add_argument("--end", type=float, default=None, help="last video time to track (s)")
    ap.add_argument("--model", help="MediaPipe Tasks .task model (needed without mp.solutions)")
    ap.add_argument("--complexity", type=int, default=1, choices=(0, 1, 2))
    ap.add_argument("--min-det", type=float, default=0.5, help="pose detection confidence")
    ap.add_argument("--min-track", type=float, default=0.5, help="pose tracking confidence")
    ap.add_argument("--min-vis", type=float, default=DEFAULTS["min_vis"])
    ap.add_argument("--fallback", choices=("auto", "image", "geometric", "none"),
                    default=DEFAULTS["fallback"])
    ap.add_argument("--leg-torso-ratio", type=float, default=DEFAULTS["leg_torso_ratio"])
    ap.add_argument("--fallback-conf-factor", type=float,
                    default=DEFAULTS["fallback_conf_factor"])
    ap.add_argument("--ankle-height", type=float, default=DEFAULTS["ankle_height"])
    ap.add_argument("--hip-height", type=float, default=DEFAULTS["hip_height"])
    ap.add_argument("--outside-margin", type=float, default=DEFAULTS["outside_margin"])
    ap.add_argument("--max-speed", type=float, default=DEFAULTS["max_speed"])
    ap.add_argument("--smooth", choices=("savgol", "moving_average", "none"),
                    default=DEFAULTS["smooth"])
    ap.add_argument("--window", type=float, default=DEFAULTS["window_s"], help="smoothing window (s)")
    ap.add_argument("--polyorder", type=int, default=DEFAULTS["polyorder"])
    ap.add_argument("--max-gap", type=float, default=DEFAULTS["max_gap_s"],
                    help="never smooth across gaps longer than this (s)")
    ap.add_argument("--overlay", help="optional MP4 with the ground point drawn (visual check)")
    ap.add_argument("--config", help="config YAML (default config/experiment.yaml)")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    return ap


def run_tracking(args, cfg):
    import cv2
    calib = hg.load_calibration(args.calib)
    mapper = hg.FloorMapper(calib)
    cap = cv2.VideoCapture(str(args.video))
    if not cap.isOpened():
        raise SystemExit("cannot open video %s" % args.video)
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps_nominal = cap.get(cv2.CAP_PROP_FPS)
    cap.release()
    mapper.check_image_size(width, height)
    if mapper.camera_xyz is None:
        print("WARNING: no camera position in the calibration (calibrate.py --camera-xyz): ankle "
              "points are not corrected for their height (bias mainly along x, up to ~0.2 m at "
              "the start line; lateral y is affected much less) and the hip fallback uses the "
              "image method")
    params = {"min_vis": args.min_vis, "fallback": args.fallback,
              "fallback_conf_factor": args.fallback_conf_factor,
              "leg_torso_ratio": args.leg_torso_ratio, "ankle_height": args.ankle_height,
              "hip_height": args.hip_height, "outside_margin": args.outside_margin,
              "max_speed": args.max_speed, "smooth": args.smooth, "window_s": args.window,
              "polyorder": args.polyorder, "max_gap_s": args.max_gap}
    tracker = GroundTracker(mapper.to_floor, cfg, width, height, mapper.camera_xyz, **params)
    det = PoseDetector(args.model, args.complexity, args.min_det, args.min_track)
    writer = None
    if args.overlay:
        writer = cv2.VideoWriter(args.overlay, cv2.VideoWriter_fourcc(*"mp4v"),
                                 fps_nominal or 30.0, (width, height))
    raw, times = [], []
    for i, t, frame in iter_frames(args.video, args.timestamps):
        times.append(t)
        if (args.start is not None and t < args.start) or (args.end is not None and t > args.end):
            continue
        row = tracker.update(i, t, det.detect(frame, t * 1000.0))
        raw.append(row)
        if writer is not None:
            if row["u"] is not None:
                col = (0, 255, 0) if row["status"] == "ok" else (0, 0, 255)
                cv2.circle(frame, (int(row["u"]), int(row["v"])), 8, col, 2)
            if row["status"] == "ok":
                cv2.putText(frame, "t=%.3f x=%.2f y=%+.2f %s" % (t, row["x_raw"], row["y_raw"],
                                                                 row["source"]),
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
            writer.write(frame)
        if i % 300 == 0:
            print("  frame %d  t=%.1f s  %s" % (i, t, row["status"]))
    if writer is not None:
        writer.release()
    ts_ok, ts_stats = check_timestamps(times)
    if not ts_ok:
        raise SystemExit("video timestamps are not strictly increasing (%s); rerun with "
                         "--timestamps ffprobe" % ts_stats)
    return raw, tracker, det, params, calib, ts_stats, (width, height, fps_nominal)


def main(argv=None):
    args = build_parser().parse_args(argv)
    from hearing_pass import io_formats as iof
    from hearing_pass.config import load_config, parse_set_args
    cfg = load_config(args.config, overrides=parse_set_args(args.set))

    if args.track_csv:
        if not args.check_marks:
            raise SystemExit("--track-csv is only used with --check-marks")
        rows = read_track_csv(args.track_csv)
        out_track = args.track_csv
    else:
        if not (args.video and args.calib):
            raise SystemExit("give --video and --calib (or --track-csv with --check-marks)")
        for p in (args.video, args.calib):
            if not os.path.isfile(p):
                raise SystemExit("file not found: %s" % p)
        out_track = args.out or os.path.join(
            os.path.dirname(os.path.abspath(args.video)),
            os.path.splitext(os.path.basename(args.video))[0] + "_person_track.csv")
        raw, tracker, det, params, calib, ts_stats, (w, h, fps) = run_tracking(args, cfg)
        rows = finalize_rows(raw, args.smooth, args.window, args.polyorder, args.max_gap)
        write_track_csv(out_track, rows)
        stem = os.path.splitext(out_track)[0]
        iof.write_csv(stem + "_raw.csv", RAW_COLUMNS, raw)
        n_ok = sum(1 for r in rows if r["x"] is not None)
        meta = {
            "created": datetime.datetime.now().isoformat(timespec="seconds"),
            "video": os.path.basename(args.video), "video_sha1": _sha1(args.video),
            "image_size": [w, h], "fps_nominal": fps, "timestamps": args.timestamps,
            "timestamp_stats": ts_stats, "calibration": os.path.basename(args.calib),
            "calibration_rms_cm": calib.get("errors", {}).get("rms_cm"),
            "camera_xyz": calib.get("camera_xyz"), "undistorted": bool(calib.get("intrinsics")),
            "detector": det.kind, "mediapipe_version": det.version,
            "min_det": args.min_det, "min_track": args.min_track, "params": params,
            "fallback_used": tracker.fallback, "counts": dict(tracker.counts),
            "n_frames": len(rows), "n_valid": n_ok,
            "valid_fraction": (n_ok / float(len(rows))) if rows else 0.0,
            "synthetic": iof.is_synthetic_name(out_track),
            "columns": iof.PERSON_TRACK_COLUMNS,
        }
        iof.write_json(stem + ".json", meta)
        print("track: %d frames, %d valid (%.1f %%) -> %s" % (len(rows), n_ok,
                                                             100.0 * meta["valid_fraction"],
                                                             out_track))
    if args.check_marks:
        acc = accuracy_check(rows, read_marks_csv(args.check_marks))
        print_accuracy(acc)
        iof.write_json(os.path.splitext(out_track)[0] + "_accuracy.json", acc)
    return 0


if __name__ == "__main__":
    sys.exit(main())
