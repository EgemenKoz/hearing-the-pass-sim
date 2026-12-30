"""Floor calibration from the tile grid (33 cm tiles).

Assumes a static camera looking down the corridor with negligible roll, so that
image rows are lines of constant depth on the floor. Then, for a floor point
(x, y) in image pixels:

    X_lateral = (x - x_vp) * Hc / (y - y_h)      [cm, + = image right]
    Z_depth   = f * Hc / (y - y_h)               [cm from camera]

where (x_vp, y_h) is the vanishing point of the corridor direction, Hc the
camera height above the floor and f the focal length in pixels.

Hc is recovered from the tile width: at row y the spacing between adjacent
longitudinal grout lines is dx = 33 * (y - y_h) / Hc. f is recovered from the
spacing of transverse grout lines (also 33 cm apart).
"""
import json
import sys

import cv2
import numpy as np

TILE_CM = 33.0


def median_background(path, n=25):
    cap = cv2.VideoCapture(path)
    N = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    frames = []
    for i in np.linspace(0, N - 1, n).astype(int):
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(i))
        ok, f = cap.read()
        if ok:
            frames.append(f)
    return np.median(np.stack(frames), axis=0).astype(np.uint8)


def detect_segments(img, y0):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    g = cv2.GaussianBlur(g, (3, 3), 0)
    lsd = cv2.createLineSegmentDetector(cv2.LSD_REFINE_STD)
    segs = lsd.detect(g)[0].reshape(-1, 4)
    keep = []
    for x1, y1, x2, y2 in segs:
        if min(y1, y2) < y0:
            continue
        L = np.hypot(x2 - x1, y2 - y1)
        if L < 40:
            continue
        keep.append((x1, y1, x2, y2, L))
    return np.array(keep)


def vanishing_point(segs):
    """Least-squares intersection of near-vertical (longitudinal) segments, RANSAC."""
    ang = np.degrees(np.arctan2(segs[:, 3] - segs[:, 1], segs[:, 2] - segs[:, 0])) % 180
    lon = segs[(ang > 25) & (ang < 155)]
    # homogeneous lines
    p1 = np.c_[lon[:, 0], lon[:, 1], np.ones(len(lon))]
    p2 = np.c_[lon[:, 2], lon[:, 3], np.ones(len(lon))]
    lines = np.cross(p1, p2)
    lines /= np.linalg.norm(lines[:, :2], axis=1, keepdims=True)
    rng = np.random.default_rng(0)
    best, best_in = None, None
    for _ in range(2000):
        i, j = rng.choice(len(lines), 2, replace=False)
        v = np.cross(lines[i], lines[j])
        if abs(v[2]) < 1e-9:
            continue
        v = v / v[2]
        d = np.abs(lines @ v)
        inl = d < 3.0
        if best_in is None or inl.sum() > best_in.sum():
            best, best_in = v, inl
    # refine: minimise sum of weighted distances
    A = lines[best_in][:, :2]
    b = -lines[best_in][:, 2]
    w = lon[best_in][:, 4]
    vp = np.linalg.lstsq(A * w[:, None], b * w, rcond=None)[0]
    return vp, lon[best_in], lon


def tile_scale(lon_inliers, vp, y_ref):
    """x-intercepts of longitudinal lines at y_ref -> pixel width of one tile."""
    xs = []
    for x1, y1, x2, y2, L in lon_inliers:
        # line through vp and segment midpoint
        mx, my = (x1 + x2) / 2, (y1 + y2) / 2
        t = (y_ref - vp[1]) / (my - vp[1])
        xs.append(vp[0] + t * (mx - vp[0]))
    xs = np.sort(np.array(xs))
    # cluster
    cl = [[xs[0]]]
    for x in xs[1:]:
        if x - cl[-1][-1] < 15:
            cl[-1].append(x)
        else:
            cl.append([x])
    centers = np.array([np.mean(c) for c in cl if len(c) >= 2])
    diffs = np.diff(centers)
    # candidate widths: pick w that makes all diffs ~ integer multiples
    best_w, best_err = None, 1e9
    for w in np.arange(60, 400, 0.5):
        k = np.round(diffs / w)
        ok = k >= 1
        if ok.sum() < 3:
            continue
        err = np.mean(np.abs(diffs[ok] - k[ok] * w) / w) + 0.02 * np.mean(k[ok])
        if err < best_err:
            best_w, best_err = w, err
    return best_w, centers, best_err


def transverse_rows(segs, vp, x_lo, x_hi):
    ang = np.degrees(np.arctan2(segs[:, 3] - segs[:, 1], segs[:, 2] - segs[:, 0])) % 180
    tr = segs[(ang < 8) | (ang > 172)]
    ys = []
    for x1, y1, x2, y2, L in tr:
        mx = (x1 + x2) / 2
        if x_lo < mx < x_hi:
            ys.append((y1 + y2) / 2)
    ys = np.sort(np.array(ys))
    if len(ys) == 0:
        return np.array([])
    cl = [[ys[0]]]
    for y in ys[1:]:
        if y - cl[-1][-1] < 8:
            cl[-1].append(y)
        else:
            cl.append([y])
    return np.array([np.mean(c) for c in cl])


def calibrate(path, debug_png=None):
    bg = median_background(path)
    H, W = bg.shape[:2]
    segs = detect_segments(bg, y0=int(H * 0.55))
    vp, lon_in, lon_all = vanishing_point(segs)
    y_ref = H - 150
    w_px, centers, err = tile_scale(lon_in, vp, y_ref)
    Hc = TILE_CM * (y_ref - vp[1]) / w_px  # camera height, cm

    # focal length from transverse lines: Z_i = f*Hc/(y_i - y_h), consecutive dZ = 33
    rows = transverse_rows(segs, vp, W * 0.25, W * 0.75)
    rows = rows[rows > vp[1] + 150]
    f_est = None
    if len(rows) >= 3:
        inv = 1.0 / (rows - vp[1])  # Z = f*Hc*inv
        d = np.abs(np.diff(np.sort(inv)))
        # each gap should be k*33/(f*Hc); find unit u
        best_u, best_e = None, 1e9
        for u in np.linspace(d.min() * 0.5, d.max(), 4000):
            k = np.round(d / u)
            ok = k >= 1
            if ok.sum() < 2:
                continue
            e = np.mean(np.abs(d[ok] - k[ok] * u) / u) + 0.02 * np.mean(k[ok])
            if e < best_e:
                best_u, best_e = u, e
        f_est = TILE_CM / (best_u * Hc)

    calib = dict(
        video=path, width=W, height=H,
        x_vp=float(vp[0]), y_h=float(vp[1]),
        tile_px_at_ref=float(w_px), y_ref=float(y_ref), fit_err=float(err),
        cam_height_cm=float(Hc), focal_px=None if f_est is None else float(f_est),
        n_lon_lines=int(len(lon_in)),
    )

    if debug_png:
        d = bg.copy()
        for x1, y1, x2, y2, L in lon_in:
            cv2.line(d, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
        # draw predicted 33cm grid on floor
        for k in range(-6, 7):
            xr = vp[0] + k * w_px  # at y_ref
            cv2.line(d, (int(vp[0]), int(vp[1])), (int(xr + (xr - vp[0]) * 0.2), int(y_ref + (y_ref - vp[1]) * 0.2)), (0, 0, 255), 1)
        if f_est:
            for z in np.arange(100, 3000, TILE_CM):
                y = vp[1] + f_est * Hc / z
                if y < H:
                    cv2.line(d, (0, int(y)), (W, int(y)), (255, 0, 0), 1)
        cv2.circle(d, (int(vp[0]), int(vp[1])), 8, (0, 0, 255), -1)
        cv2.imwrite(debug_png, d)
    return calib


def to_floor(x, y, c, h_cm=0.0):
    """Image point -> floor coords (X lateral cm, + = image right; Z depth cm).
    h_cm: height of the point above the floor (e.g. ankle ~8 cm)."""
    dy = np.asarray(y) - c["y_h"]
    Heff = c["cam_height_cm"] - h_cm
    X = (np.asarray(x) - c["x_vp"]) * Heff / dy
    Z = (c["focal_px"] or 1500.0) * Heff / dy
    return X, Z


if __name__ == "__main__":
    c = calibrate(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
    print(json.dumps(c, indent=1))
