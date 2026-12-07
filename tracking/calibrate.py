#!/usr/bin/env python3
"""Floor calibration of the fixed phone camera: image pixels -> corridor (x, y) in metres.

Homography mode (default). A frame of the tripod video is shown; click the floor-tape
intersections. In the default *guided* mode the program asks for the grid points one by one
(taken from config/experiment.yaml: cross lines every corridor.tape_step_x from start_x to goal_x,
lateral ticks every corridor.tape_step_y, plus the wall bases), so no typing is needed:

    python tracking/calibrate.py --video video/P003_block1.mp4 [--frame-time 2.0]
        keys: left click = place the requested point, s = skip (not visible), u = undo,
              Enter/q = finish (>= 4 points), Esc = abort

    python tracking/calibrate.py --video V.mp4 --free       # click any point, type "x y" in the terminal
    python tracking/calibrate.py --points-csv pts.csv --image-size 1920x1080 --out calib.json
                                                            # non-interactive: CSV columns u,v,x,y

Options: --ransac [--ransac-thresh 0.05] drops mis-clicks; --intrinsics cam.json applies lens
undistortion (see below); --camera-xyz X Y Z stores the measured camera position (corridor frame,
lens height Z) used by track_video.py for the ankle / hip height correction; --no-walls leaves the
wall-base points out of the guided list; --set key=value overrides config entries.

Output: JSON (default <video>_calibration.json) with the homography, the clicked points (raw pixels),
image size, video name, per-point / RMS / leave-one-out errors in cm; the clicked points as
<out>_points.csv; an overlay PNG (<out>.png) with the reprojected tape grid for the records.

Lens calibration helper (only needed for a wide / ultra-wide lens or when the homography RMS stays
above ~2 cm with a clear pattern - edge points worse than centre points):

    python tracking/calibrate.py --checkerboard board.mp4 --board 9x6 --square 0.025 --out cam.json

(film a printed checkerboard with the SAME phone, lens, resolution and zoom; --board is the number
of INNER corners per row x column, --square the square size in metres).
"""
from __future__ import annotations

import argparse
import csv
import datetime
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (os.path.join(_HERE, "..", "src"), os.path.join(_HERE, "..")):
    _p = os.path.abspath(_p)
    if _p not in sys.path:
        sys.path.insert(0, _p)

import numpy as np  # noqa: E402

from tracking import homography as hg  # noqa: E402


# --------------------------------------------------------------------------- helpers (no GUI)

def read_points_csv(path):
    """Rows with columns u, v, x, y -> (uv (N,2), xy (N,2))."""
    uv, xy = [], []
    with open(str(path), "r", newline="") as f:
        reader = csv.DictReader(f)
        need = {"u", "v", "x", "y"}
        if not need.issubset(set(reader.fieldnames or [])):
            raise ValueError("%s needs columns u,v,x,y (has %s)" % (path, reader.fieldnames))
        for r in reader:
            if not (r["u"] or "").strip():
                continue
            uv.append((float(r["u"]), float(r["v"])))
            xy.append((float(r["x"]), float(r["y"])))
    return np.asarray(uv, dtype=float).reshape(-1, 2), np.asarray(xy, dtype=float).reshape(-1, 2)


def write_points_csv(path, uv, xy):
    with open(str(path), "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["u", "v", "x", "y"])
        for (u, v), (x, y) in zip(uv, xy):
            w.writerow(["%.2f" % u, "%.2f" % v, "%.4f" % x, "%.4f" % y])


def parse_size(text):
    try:
        w, h = text.lower().split("x")
        return int(w), int(h)
    except ValueError:
        raise argparse.ArgumentTypeError("size must look like 1920x1080")


def calibrate_points(uv_raw, xy, image_size, method="dlt", ransac_thresh=0.05, intrinsics=None):
    """Fit and evaluate the homography. ``uv_raw``: clicked pixels on the raw frame; with
    ``intrinsics`` they are undistorted first. Returns (H, info, errors)."""
    uv_raw = np.asarray(uv_raw, dtype=float).reshape(-1, 2)
    uv = uv_raw
    if intrinsics is not None:
        if tuple(intrinsics["image_size"]) != tuple(image_size):
            raise ValueError("intrinsics were made at %s, the frame is %s"
                             % (intrinsics["image_size"], list(image_size)))
        uv = hg.undistort_pixels(uv_raw, intrinsics["camera_matrix"], intrinsics["dist_coeffs"])
    H, info = hg.fit_homography(uv, xy, method=method, ransac_thresh_m=ransac_thresh)
    errors = hg.reprojection_errors(H, uv, xy, inliers=info["inliers"])
    return H, info, errors


def report(uv, xy, errors, info, max_rms_cm, out=None):
    out = out or sys.stdout
    out.write("\n  #        u        v       x       y   err_cm   loo_cm  inlier\n")
    loo = errors.get("loo_per_point_cm") or [None] * len(uv)
    for i, ((u, v), (x, y)) in enumerate(zip(uv, xy)):
        lo = "     -" if loo[i] is None else "%6.2f" % loo[i]
        out.write("%3d %8.1f %8.1f %7.3f %7.3f  %6.2f   %s   %s\n"
                  % (i, u, v, x, y, errors["per_point_cm"][i], lo,
                     "yes" if info["inliers"][i] else "NO"))
    out.write("\nRMS %.2f cm, max %.2f cm, mean %.2f cm" % (errors["rms_cm"], errors["max_cm"],
                                                           errors["mean_cm"]))
    if errors.get("loo_rms_cm") is not None:
        out.write(", leave-one-out RMS %.2f cm" % errors["loo_rms_cm"])
    out.write("  (%d/%d points used)\n" % (info["n_inliers"], info["n_points"]))
    if errors["rms_cm"] > max_rms_cm or (errors.get("loo_rms_cm") or 0) > 2 * max_rms_cm:
        out.write("WARNING: error above %.1f cm - check clicks / tape coordinates, consider "
                  "--ransac or lens undistortion (--intrinsics)\n" % max_rms_cm)


def default_out(video, suffix):
    stem = os.path.splitext(os.path.basename(video))[0]
    return os.path.join(os.path.dirname(os.path.abspath(video)), stem + suffix)


# --------------------------------------------------------------------------- video / GUI

def read_frame(video, t_s):
    import cv2
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise SystemExit("cannot open video %s" % video)
    cap.set(cv2.CAP_PROP_POS_MSEC, float(t_s) * 1000.0)
    ok, frame = cap.read()
    t_real = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
    cap.release()
    if not ok:
        raise SystemExit("cannot read a frame at %.2f s from %s" % (t_s, video))
    return frame, t_real


def _fit_scale(w, h, max_w=1600, max_h=900):
    return min(1.0, float(max_w) / w, float(max_h) / h)


def click_points(frame, targets=None, free=False):
    """Interactive clicking. ``targets``: list of (x, y) asked in order (guided mode); ``free``:
    any point, coordinates typed in the terminal. Returns (uv list, xy list)."""
    import cv2
    h, w = frame.shape[:2]
    scale = _fit_scale(w, h)
    win = "calibrate (left click, s=skip, u=undo, Enter/q=finish, Esc=abort)"
    state = {"uv": [], "xy": [], "skipped": [], "mouse": None, "clicked": None}
    order = list(targets or [])

    def cb(event, x, y, flags, param):
        state["mouse"] = (x / scale, y / scale)
        if event == cv2.EVENT_LBUTTONDOWN:
            state["clicked"] = (x / scale, y / scale)

    cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(win, cb)
    pos = 0
    while True:
        disp = cv2.resize(frame, (int(w * scale), int(h * scale)))
        for (u, v), (x, y) in zip(state["uv"], state["xy"]):
            p = (int(u * scale), int(v * scale))
            cv2.circle(disp, p, 4, (0, 0, 255), -1)
            cv2.putText(disp, "%.1f,%.2f" % (x, y), (p[0] + 5, p[1] - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        if not free:
            if pos >= len(order):
                msg = "all points done: Enter to finish, u to undo"
            else:
                msg = "click x=%.2f y=%+.2f  (%d/%d)  [+y = participant's left]" % (
                    order[pos][0], order[pos][1], pos + 1, len(order))
        else:
            msg = "click a tape intersection, then type 'x y' in the terminal"
        cv2.rectangle(disp, (0, 0), (disp.shape[1], 24), (0, 0, 0), -1)
        cv2.putText(disp, msg, (6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
        if state["mouse"] is not None:  # 4x magnifier for precise clicks
            mu, mv = int(state["mouse"][0]), int(state["mouse"][1])
            r = 20
            x0, y0 = max(0, mu - r), max(0, mv - r)
            patch = frame[y0:min(h, mv + r), x0:min(w, mu + r)]
            if patch.size:
                zoom = cv2.resize(patch, (patch.shape[1] * 4, patch.shape[0] * 4),
                                  interpolation=cv2.INTER_NEAREST)
                cz = ((mu - x0) * 4, (mv - y0) * 4)
                cv2.drawMarker(zoom, cz, (0, 0, 255), cv2.MARKER_CROSS, 20, 1)
                zh, zw = zoom.shape[:2]
                if zh < disp.shape[0] - 30 and zw < disp.shape[1]:
                    disp[30:30 + zh, disp.shape[1] - zw:] = zoom
        cv2.imshow(win, disp)
        key = cv2.waitKey(30) & 0xFF
        if state["clicked"] is not None:
            c = state["clicked"]
            state["clicked"] = None
            if free:
                txt = input("corridor coordinates 'x y' for pixel (%.1f, %.1f) (empty = ignore): "
                            % c).strip()
                if txt:
                    try:
                        x, y = [float(t) for t in txt.replace(",", " ").split()]
                        state["uv"].append(c)
                        state["xy"].append((x, y))
                    except ValueError:
                        print("  ignored: type two numbers")
            elif pos < len(order):
                state["uv"].append(c)
                state["xy"].append(order[pos])
                pos += 1
        if key == ord("s") and not free and pos < len(order):
            state["skipped"].append(order[pos])
            pos += 1
        elif key == ord("u"):
            if state["uv"]:
                state["uv"].pop()
                last = state["xy"].pop()
                if not free:
                    pos = order.index(last)
                    state["skipped"] = [s for s in state["skipped"] if order.index(s) < pos]
        elif key in (13, 10, ord("q")):
            if len(state["uv"]) >= 4:
                break
            print("need at least 4 points (have %d)" % len(state["uv"]))
        elif key == 27:
            cv2.destroyAllWindows()
            raise SystemExit("aborted")
    cv2.destroyAllWindows()
    return state["uv"], state["xy"]


def draw_overlay(frame, H, uv_used, xy, cfg, intrinsics, path, title):
    """Save a PNG with the reprojected tape grid (green) and the clicked points (red)."""
    import cv2
    img = frame.copy()
    if intrinsics is not None:
        img = cv2.undistort(img, np.asarray(intrinsics["camera_matrix"]),
                            np.asarray(intrinsics["dist_coeffs"]))
    Hi = hg.invert_homography(H)
    for gx, gy in hg.tape_grid(cfg, include_walls=True):
        p = hg.apply_homography(Hi, np.array([[gx, gy]]))[0]
        if np.all(np.isfinite(p)):
            cv2.drawMarker(img, (int(round(p[0])), int(round(p[1]))), (0, 255, 0),
                           cv2.MARKER_TILTED_CROSS, 14, 2)
    for (u, v) in uv_used:
        cv2.circle(img, (int(round(u)), int(round(v))), 5, (0, 0, 255), 2)
    cv2.putText(img, title, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    cv2.imwrite(str(path), img)


# --------------------------------------------------------------------------- checkerboard

def checkerboard_intrinsics(source, board, square, every_s=0.5, max_views=60):
    """Camera matrix + distortion from a checkerboard video (or a folder of images)."""
    import cv2
    cols, rows = board
    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * float(square)
    frames = []
    if os.path.isdir(source):
        for name in sorted(os.listdir(source)):
            if name.lower().endswith((".png", ".jpg", ".jpeg", ".bmp")):
                frames.append(cv2.imread(os.path.join(source, name)))
    else:
        cap = cv2.VideoCapture(str(source))
        if not cap.isOpened():
            raise SystemExit("cannot open %s" % source)
        next_t = 0.0
        while True:
            ok, fr = cap.read()
            if not ok:
                break
            t = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
            if t + 1e-6 >= next_t:
                frames.append(fr)
                next_t = t + every_s
        cap.release()
    obj_pts, img_pts, size = [], [], None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    for fr in frames:
        if fr is None:
            continue
        gray = cv2.cvtColor(fr, cv2.COLOR_BGR2GRAY)
        size = (gray.shape[1], gray.shape[0])
        ok, corners = cv2.findChessboardCorners(gray, (cols, rows), None)
        if ok:
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), crit)
            obj_pts.append(objp)
            img_pts.append(corners)
    if len(obj_pts) > max_views:
        idx = np.linspace(0, len(obj_pts) - 1, max_views).round().astype(int)
        obj_pts = [obj_pts[i] for i in idx]
        img_pts = [img_pts[i] for i in idx]
    if len(obj_pts) < 8:
        raise SystemExit("board found in only %d views (need >= 8): film the board at many "
                         "angles and positions, check --board (inner corners)" % len(obj_pts))
    rms, K, D, _, _ = cv2.calibrateCamera(obj_pts, img_pts, size, None, None)
    return {"format": hg.INTRINSICS_FORMAT,
            "created": datetime.datetime.now().isoformat(timespec="seconds"),
            "source": os.path.basename(os.path.normpath(str(source))),
            "image_size": [int(size[0]), int(size[1])], "camera_matrix": K.tolist(),
            "dist_coeffs": D.ravel().tolist(), "rms_px": float(rms), "n_views": len(obj_pts),
            "board_inner_corners": [cols, rows], "square_m": float(square)}


# --------------------------------------------------------------------------- main

def build_parser():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog="See tracking/README.md.")
    ap.add_argument("--video", help="tripod video (a frame is shown for clicking)")
    ap.add_argument("--image", help="still image instead of a video frame")
    ap.add_argument("--frame-time", type=float, default=1.0,
                    help="video time (s) of the frame to click (default 1.0; pick an empty corridor)")
    ap.add_argument("--points-csv", help="non-interactive: CSV with columns u,v,x,y (raw pixels)")
    ap.add_argument("--image-size", type=parse_size, help="WxH, needed with --points-csv and no video")
    ap.add_argument("--free", action="store_true", help="click any point and type its x y")
    ap.add_argument("--no-walls", action="store_true", help="guided list without wall-base points")
    ap.add_argument("--ransac", action="store_true", help="RANSAC (drops mis-clicks)")
    ap.add_argument("--ransac-thresh", type=float, default=0.05, help="RANSAC threshold (m)")
    ap.add_argument("--intrinsics", help="camera JSON from --checkerboard (lens undistortion)")
    ap.add_argument("--camera-xyz", type=float, nargs=3, metavar=("X", "Y", "Z"),
                    help="measured lens position in the corridor frame (m), Z = height")
    ap.add_argument("--max-rms-cm", type=float, default=2.0, help="warn above this RMS (cm)")
    ap.add_argument("--out", help="output JSON")
    ap.add_argument("--config", help="config YAML (default config/experiment.yaml)")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                    help="config override, e.g. corridor.tape_step_y=0.25")
    ap.add_argument("--checkerboard", help="lens calibration: checkerboard video or image folder")
    ap.add_argument("--board", default="9x6", help="inner corners COLSxROWS (default 9x6)")
    ap.add_argument("--square", type=float, default=0.025, help="square size (m)")
    ap.add_argument("--every", type=float, default=0.5, help="checkerboard sampling period (s)")
    return ap


def main(argv=None):
    args = build_parser().parse_args(argv)
    from hearing_pass.config import load_config, parse_set_args
    cfg = load_config(args.config, overrides=parse_set_args(args.set))

    if args.checkerboard:
        cols, rows = parse_size(args.board)
        out = args.out or default_out(args.checkerboard, "_intrinsics.json")
        intr = checkerboard_intrinsics(args.checkerboard, (cols, rows), args.square, args.every)
        from hearing_pass import io_formats as iof
        iof.write_json(out, intr)
        print("intrinsics: %d views, reprojection RMS %.3f px -> %s"
              % (intr["n_views"], intr["rms_px"], out))
        if intr["rms_px"] > 1.0:
            print("WARNING: RMS above 1 px - use sharper, better lit, more varied board views")
        return 0

    intrinsics = hg.load_intrinsics(args.intrinsics) if args.intrinsics else None
    frame, frame_t, source = None, None, args.video or args.image
    if args.video:
        frame, frame_t = read_frame(args.video, args.frame_time)
    elif args.image:
        import cv2
        frame = cv2.imread(args.image)
        if frame is None:
            raise SystemExit("cannot read image %s" % args.image)
    if frame is not None:
        image_size = (frame.shape[1], frame.shape[0])
    elif args.image_size:
        image_size = args.image_size
    else:
        raise SystemExit("give --video, --image or --image-size")
    if args.image_size and tuple(args.image_size) != tuple(image_size):
        raise SystemExit("--image-size %s does not match the frame %s"
                         % (args.image_size, image_size))

    if args.points_csv:
        uv, xy = read_points_csv(args.points_csv)
    else:
        if frame is None:
            raise SystemExit("interactive mode needs --video or --image")
        targets = None if args.free else hg.tape_grid(cfg, include_walls=not args.no_walls)
        uv, xy = click_points(frame, targets, free=args.free)
        uv, xy = np.asarray(uv, float), np.asarray(xy, float)

    out = args.out or (default_out(source, "_calibration.json") if source
                       else os.path.abspath("calibration.json"))
    H, info, errors = calibrate_points(uv, xy, image_size,
                                       method="ransac" if args.ransac else "dlt",
                                       ransac_thresh=args.ransac_thresh, intrinsics=intrinsics)
    report(uv, xy, errors, info, args.max_rms_cm)
    hg.save_calibration(out, H, uv, xy, image_size, errors, video=source, frame_time_s=frame_t,
                        inliers=info["inliers"], method=info["method"], intrinsics=intrinsics,
                        camera_xyz=args.camera_xyz,
                        extra={"config_corridor": dict(cfg["corridor"])})
    stem = os.path.splitext(out)[0]
    if not args.points_csv:
        write_points_csv(stem + "_points.csv", uv, xy)
    if frame is not None:
        uv_used = uv if intrinsics is None else hg.undistort_pixels(
            uv, intrinsics["camera_matrix"], intrinsics["dist_coeffs"])
        draw_overlay(frame, H, uv_used, xy, cfg, intrinsics, stem + ".png",
                     "RMS %.2f cm (%d pts)" % (errors["rms_cm"], info["n_inliers"]))
    print("calibration -> %s" % out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
