"""Image -> corridor-floor geometry for the fixed phone camera (pure numpy; OpenCV only lazily).

Corridor frame (docs/INTERFACES.md section 1): x along the walking direction, x = 0 at the start
line, y lateral, +y = participant's left, walls at y = +-width/2.

Contents:

* ``tape_grid(cfg)``: the floor-tape intersections (calibration points) from ``config/experiment.yaml``.
* ``fit_homography(uv, xy)``: normalised DLT + Gauss-Newton refinement of the geometric error on
  the floor (metres); optional RANSAC (OpenCV) to drop mis-clicks.
* ``apply_homography`` / ``invert_homography``: map pixels <-> floor points.
* ``reprojection_errors``: per-point and RMS error in cm, plus leave-one-out errors.
* ``undistort_pixels``: lens undistortion of pixel coordinates with an OpenCV camera matrix.
* ``floor_from_elevated``: correct a floor-mapped point that was really ``h`` metres above the floor
  (ankle, hip) when the camera position is known.
* ``inside_corridor``: reject points outside the corridor.
* ``save_calibration`` / ``load_calibration``: the JSON written by ``calibrate.py``.

Example::

    H, info = fit_homography(uv, xy)
    xy_hat = apply_homography(H, uv)
    err = reprojection_errors(H, uv, xy)       # err["rms_cm"], err["per_point_cm"]
"""
from __future__ import annotations

import datetime
import json
import os

import numpy as np

CALIBRATION_FORMAT = "hearing_pass.tracking.homography/1"
INTRINSICS_FORMAT = "hearing_pass.tracking.intrinsics/1"


# --------------------------------------------------------------------------- calibration points

def _frange(lo, hi, step):
    """Values lo, lo+step, ... <= hi (+1e-9), rounded to 1e-6 (no float creep)."""
    if step <= 0:
        raise ValueError("step must be > 0")
    n = int(np.floor((hi - lo) / step + 1e-9))
    return [round(lo + k * step, 6) for k in range(n + 1)]


def tape_grid(cfg, include_walls: bool = True):
    """Floor-tape intersections of the measurement section, as a list of (x, y) in metres.

    Cross lines every ``corridor.tape_step_x`` from ``start_x`` to ``goal_x``; lateral ticks every
    ``corridor.tape_step_y`` symmetric about y = 0 strictly inside the walls; with
    ``include_walls`` also the points where each cross line meets the wall base (y = +-width/2).
    Order: by x, then by y (right wall first, i.e. increasing y).
    """
    from hearing_pass.config import get
    width = float(get(cfg, "corridor.width"))
    x0 = float(get(cfg, "corridor.start_x"))
    x1 = float(get(cfg, "corridor.goal_x"))
    sx = float(get(cfg, "corridor.tape_step_x"))
    sy = float(get(cfg, "corridor.tape_step_y"))
    half = width / 2.0
    ys_pos = [v for v in _frange(0.0, half, sy) if v < half - 1e-6]
    ys = sorted(set([-v for v in ys_pos] + ys_pos))
    if include_walls:
        ys = [-round(half, 6)] + ys + [round(half, 6)]
    pts = []
    for x in _frange(x0, x1, sx):
        for y in ys:
            pts.append((x, y))
    return pts


# --------------------------------------------------------------------------- homography

def _as_pts(a, name):
    p = np.asarray(a, dtype=float)
    if p.ndim != 2 or p.shape[1] != 2:
        raise ValueError("%s must be an (N, 2) array, got shape %s" % (name, p.shape))
    return p


def _normaliser(p):
    """Hartley normalisation: centroid to 0, mean distance sqrt(2)."""
    c = p.mean(axis=0)
    d = np.sqrt(((p - c) ** 2).sum(axis=1)).mean()
    s = np.sqrt(2.0) / d if d > 0 else 1.0
    return np.array([[s, 0.0, -s * c[0]], [0.0, s, -s * c[1]], [0.0, 0.0, 1.0]])


def apply_homography(H, pts):
    """Map (N, 2) points with the 3x3 homography ``H``; returns (N, 2) (NaN where w ~ 0)."""
    p = np.asarray(pts, dtype=float)
    single = p.ndim == 1
    p = p.reshape(-1, 2)
    hom = np.hstack([p, np.ones((p.shape[0], 1))]) @ np.asarray(H, dtype=float).T
    w = hom[:, 2:3]
    with np.errstate(divide="ignore", invalid="ignore"):
        out = hom[:, :2] / w
    out[np.abs(w[:, 0]) < 1e-12] = np.nan
    return out[0] if single else out


def invert_homography(H):
    Hi = np.linalg.inv(np.asarray(H, dtype=float))
    return Hi / Hi[2, 2]


def _dlt(src, dst):
    Ts, Td = _normaliser(src), _normaliser(dst)
    s = apply_homography(Ts, src)
    d = apply_homography(Td, dst)
    rows = []
    for (u, v), (x, y) in zip(s, d):
        rows.append([-u, -v, -1.0, 0.0, 0.0, 0.0, x * u, x * v, x])
        rows.append([0.0, 0.0, 0.0, -u, -v, -1.0, y * u, y * v, y])
    A = np.asarray(rows)
    _, sv, vt = np.linalg.svd(A)
    Hn = vt[-1].reshape(3, 3)
    H = np.linalg.inv(Td) @ Hn @ Ts
    return H / H[2, 2], sv


def _refine(H, src, dst, iters=20):
    """Gauss-Newton on the floor-plane residuals (metres), h33 fixed to 1."""
    h = (H / H[2, 2]).ravel()[:8].copy()
    u, v = src[:, 0], src[:, 1]
    for _ in range(iters):
        w = h[6] * u + h[7] * v + 1.0
        x = (h[0] * u + h[1] * v + h[2]) / w
        y = (h[3] * u + h[4] * v + h[5]) / w
        r = np.concatenate([x - dst[:, 0], y - dst[:, 1]])
        z = np.zeros_like(u)
        Jx = np.stack([u / w, v / w, 1.0 / w, z, z, z, -x * u / w, -x * v / w], axis=1)
        Jy = np.stack([z, z, z, u / w, v / w, 1.0 / w, -y * u / w, -y * v / w], axis=1)
        J = np.vstack([Jx, Jy])
        step, _, _, _ = np.linalg.lstsq(J, -r, rcond=None)
        h = h + step
        if np.max(np.abs(step)) < 1e-14 * (1.0 + np.max(np.abs(h))):
            break
    return np.append(h, 1.0).reshape(3, 3)


def fit_homography(uv, xy, method: str = "dlt", ransac_thresh_m: float = 0.05,
                   refine: bool = True):
    """Homography image (u, v) px -> floor (x, y) m.

    ``method``: ``dlt`` (all points) or ``ransac`` (OpenCV RANSAC with threshold
    ``ransac_thresh_m`` on the floor, then a DLT + refinement on the inliers).
    Returns ``(H, info)``; ``info`` = {"method", "inliers" (bool list), "n_points", "n_inliers"}.
    Raises ``ValueError`` for < 4 points or a degenerate (near collinear) point set.
    """
    src, dst = _as_pts(uv, "uv"), _as_pts(xy, "xy")
    if src.shape[0] != dst.shape[0]:
        raise ValueError("uv and xy have different lengths")
    n = src.shape[0]
    if n < 4:
        raise ValueError("need at least 4 point pairs, got %d" % n)
    inl = np.ones(n, dtype=bool)
    if method == "ransac":
        import cv2  # lazy: only needed for RANSAC
        _, mask = cv2.findHomography(src.astype(np.float64), dst.astype(np.float64),
                                     cv2.RANSAC, float(ransac_thresh_m))
        if mask is None:
            raise ValueError("RANSAC failed (degenerate points?)")
        inl = mask.ravel().astype(bool)
        if inl.sum() < 4:
            raise ValueError("RANSAC kept only %d inliers" % int(inl.sum()))
    elif method != "dlt":
        raise ValueError("method must be 'dlt' or 'ransac'")
    s, d = src[inl], dst[inl]
    for p, name in ((s, "uv"), (d, "xy")):
        c = p - p.mean(axis=0)
        sv = np.linalg.svd(c, compute_uv=False)
        if sv[-1] < 1e-6 * max(sv[0], 1e-12):
            raise ValueError("%s points are (nearly) collinear: the homography is undefined" % name)
    H, _ = _dlt(s, d)
    if refine:
        H = _refine(H, s, d)
    return H, {"method": method, "inliers": inl.tolist(), "n_points": int(n),
               "n_inliers": int(inl.sum())}


def reprojection_errors(H, uv, xy, inliers=None, loo: bool = True):
    """Floor-plane errors |H(uv) - xy| in cm.

    Returns {"per_point_cm", "rms_cm", "max_cm", "mean_cm", and with ``loo`` and >= 5 inlier points
    "loo_per_point_cm", "loo_rms_cm"} - the leave-one-out error refits H without each point and
    measures that point, an honest estimate of the error at positions that were not clicked.
    RMS / max / mean use inliers only.
    """
    src, dst = _as_pts(uv, "uv"), _as_pts(xy, "xy")
    inl = np.ones(src.shape[0], dtype=bool) if inliers is None else np.asarray(inliers, bool)
    e = np.sqrt(((apply_homography(H, src) - dst) ** 2).sum(axis=1)) * 100.0
    ei = e[inl]
    out = {"per_point_cm": [float(v) for v in e],
           "rms_cm": float(np.sqrt(np.mean(ei ** 2))),
           "max_cm": float(ei.max()), "mean_cm": float(ei.mean())}
    idx = np.flatnonzero(inl)
    if loo and idx.size >= 5:
        loo_e = [None] * src.shape[0]
        vals = []
        for i in idx:
            keep = idx[idx != i]
            try:
                Hi, _ = fit_homography(src[keep], dst[keep])
            except ValueError:
                continue
            ev = float(np.sqrt(((apply_homography(Hi, src[i]) - dst[i]) ** 2).sum()) * 100.0)
            loo_e[i] = ev
            vals.append(ev)
        out["loo_per_point_cm"] = loo_e
        out["loo_rms_cm"] = float(np.sqrt(np.mean(np.square(vals)))) if vals else None
    return out


# --------------------------------------------------------------------------- lens / height

def undistort_pixels(uv, camera_matrix, dist_coeffs):
    """Undistorted pixel coordinates (same camera matrix as output projection). Needs OpenCV."""
    import cv2
    p = np.asarray(uv, dtype=np.float64).reshape(-1, 1, 2)
    K = np.asarray(camera_matrix, dtype=np.float64)
    D = np.asarray(dist_coeffs, dtype=np.float64).ravel()
    out = cv2.undistortPoints(p, K, D, P=K)
    return out.reshape(-1, 2)


def floor_from_elevated(xy_floor, camera_xyz, height):
    """Correct floor-mapped points for a body point that is ``height`` m above the floor.

    The homography maps the image ray through a 3D point Q (at height h) to where that ray meets
    the floor, P = C + (Q - C) * Hc / (Hc - h), with camera centre C = (cx, cy, Hc). So
    Q_xy = C_xy + (P_xy - C_xy) * (Hc - h) / Hc. ``height`` may be a scalar or an array.
    """
    p = np.asarray(xy_floor, dtype=float)
    cx, cy, cz = [float(v) for v in camera_xyz]
    if cz <= 0:
        raise ValueError("camera height must be > 0")
    h = np.asarray(height, dtype=float)
    if np.any(h >= cz):
        raise ValueError("body-point height must be below the camera")
    k = (cz - h) / cz
    c = np.array([cx, cy])
    if k.ndim == 0:
        return c + (p - c) * float(k)
    return c + (p - c) * k.reshape(-1, 1)


def inside_corridor(xy, cfg, margin: float = 0.10):
    """Boolean mask: point within the walls (|y| <= width/2 + margin) and the usable corridor
    length (x in [-behind - margin, length - behind + margin]). NaN -> False."""
    from hearing_pass.config import get
    p = np.asarray(xy, dtype=float).reshape(-1, 2)
    half = float(get(cfg, "corridor.width")) / 2.0
    behind = float(get(cfg, "corridor.behind"))
    length = float(get(cfg, "corridor.length"))
    with np.errstate(invalid="ignore"):
        ok = ((np.abs(p[:, 1]) <= half + margin)
              & (p[:, 0] >= -behind - margin) & (p[:, 0] <= length - behind + margin))
    return ok & np.all(np.isfinite(p), axis=1)


# --------------------------------------------------------------------------- files

def save_calibration(path, H, uv, xy, image_size, errors, video=None, frame_time_s=None,
                     inliers=None, method="dlt", intrinsics=None, camera_xyz=None, extra=None):
    """Write the calibration JSON read by ``track_video.py`` (key-sorted, LF)."""
    from hearing_pass import io_formats as iof
    obj = {
        "format": CALIBRATION_FORMAT,
        "created": datetime.datetime.now().isoformat(timespec="seconds"),
        "video": None if video is None else os.path.basename(str(video)),
        "frame_time_s": frame_time_s,
        "image_size": [int(image_size[0]), int(image_size[1])],
        "H_image_to_corridor": np.asarray(H, dtype=float).tolist(),
        "method": method,
        "points": [{"u": float(a[0]), "v": float(a[1]), "x": float(b[0]), "y": float(b[1]),
                    "inlier": bool(True if inliers is None else inliers[i]),
                    "error_cm": float(errors["per_point_cm"][i])}
                   for i, (a, b) in enumerate(zip(np.asarray(uv), np.asarray(xy)))],
        "errors": {k: v for k, v in errors.items() if k != "per_point_cm"},
        "undistorted": intrinsics is not None,
        "intrinsics": intrinsics,
        "camera_xyz": None if camera_xyz is None else [float(v) for v in camera_xyz],
        "units": "pixels -> metres (corridor frame)",
    }
    if extra:
        obj.update(extra)
    iof.write_json(path, obj)
    return obj


def load_calibration(path):
    """Read a calibration JSON; returns the dict with ``H`` (3x3 numpy array) added."""
    with open(str(path), "r") as f:
        obj = json.load(f)
    if obj.get("format") != CALIBRATION_FORMAT:
        raise ValueError("%s is not a tracking calibration file (format %r)"
                         % (path, obj.get("format")))
    obj["H"] = np.asarray(obj["H_image_to_corridor"], dtype=float)
    return obj


def load_intrinsics(path):
    with open(str(path), "r") as f:
        obj = json.load(f)
    if obj.get("format") != INTRINSICS_FORMAT:
        raise ValueError("%s is not a camera-intrinsics file (format %r)"
                         % (path, obj.get("format")))
    return obj


class FloorMapper(object):
    """Pixel -> corridor mapping from a calibration dict (applies the lens undistortion that was
    used at calibration time, so clicks and tracked pixels go through the same model)."""

    def __init__(self, calib):
        self.calib = calib
        self.H = np.asarray(calib.get("H", calib["H_image_to_corridor"]), dtype=float)
        intr = calib.get("intrinsics")
        self.K = None if not intr else np.asarray(intr["camera_matrix"], dtype=float)
        self.D = None if not intr else np.asarray(intr["dist_coeffs"], dtype=float)
        self.image_size = tuple(calib["image_size"])
        cam = calib.get("camera_xyz")
        self.camera_xyz = None if cam is None else tuple(float(v) for v in cam)

    def check_image_size(self, width, height):
        if (int(width), int(height)) != (int(self.image_size[0]), int(self.image_size[1])):
            raise ValueError("video is %dx%d but the calibration was made on %dx%d: calibrate on "
                             "a frame of this camera setup" % (width, height, self.image_size[0],
                                                               self.image_size[1]))

    def to_floor(self, uv):
        p = np.asarray(uv, dtype=float).reshape(-1, 2)
        if self.K is not None:
            p = undistort_pixels(p, self.K, self.D)
        return apply_homography(self.H, p)
