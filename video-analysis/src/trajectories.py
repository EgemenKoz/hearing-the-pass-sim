"""Per-walk lateral trajectory of the participant on the floor plane (cm).

Coordinates (person's frame; participant walks toward the camera):
  lat  > 0  : participant's LEFT  (image right)
  lat  < 0  : participant's RIGHT (image left)
  depth     : distance from the camera along the corridor (cm)

Foot point = mean of both ankle keypoints (COCO 15, 16), treated as 8 cm above
the floor. Falls back to a single ankle if only one is confident.
"""
import json
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.signal import savgol_filter

from calibrate import to_floor

ANKLE_H_CM = 8.0
KP_CONF = 0.5


def participant_track(d):
    t = d["track"]
    ids, cnt = np.unique(t, return_counts=True)
    # longest track; tie-break by mean box height (participant is the closest person)
    h = np.array([np.mean(d["box"][t == i][:, 3] - d["box"][t == i][:, 1]) for i in ids])
    return ids[np.lexsort((-h, -cnt))[0]]


def walk_trajectory(npz_path, calib):
    d = np.load(npz_path)
    fps = float(d["fps"])
    tid = participant_track(d)
    m = d["track"] == tid
    fr = d["frame"][m]
    kp = d["kp"][m]
    la, ra = kp[:, 15], kp[:, 16]
    H = calib["height"]
    rows = []
    for f, l, r in zip(fr, la, ra):
        pts = [p for p in (l, r) if p[2] >= KP_CONF and p[1] < H - 5]
        if not pts:
            continue
        x = np.mean([p[0] for p in pts]); y = np.mean([p[1] for p in pts])
        lat_img, depth = to_floor(x, y, calib, h_cm=ANKLE_H_CM)
        rows.append(dict(frame=int(f), t=f / fps, x_px=x, y_px=y, n_ankles=len(pts),
                         lat=float(lat_img), depth=float(depth)))
    df = pd.DataFrame(rows).sort_values("frame").reset_index(drop=True)
    # drop implausible jumps (keypoint swaps / occlusion by robot)
    if len(df) > 5:
        med = df["lat"].rolling(9, center=True, min_periods=3).median()
        df = df[(df["lat"] - med).abs() < 25].reset_index(drop=True)
    # resample to a uniform 30 Hz grid and smooth (Savitzky-Golay, ~0.5 s)
    if len(df) > 15:
        tt = np.arange(df.t.min(), df.t.max(), 1 / 30)
        lat = np.interp(tt, df.t, df.lat)
        dep = np.interp(tt, df.t, df.depth)
        w = 15
        out = pd.DataFrame(dict(t=tt, lat_raw=lat, depth_raw=dep,
                                lat=savgol_filter(lat, w, 2), depth=savgol_filter(dep, w, 2)))
        # forward speed (cm/s), positive toward the camera
        out["speed"] = -np.gradient(savgol_filter(dep, 31, 2), tt)
        return out, fps
    return None, fps
