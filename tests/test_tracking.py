"""Tests for tracking/ (T8): homography, ground point, smoothing, onset detection, sync, file formats.

No mediapipe, no ffmpeg, no ROS: the camera is a synthetic pinhole model, audio is synthetic.
"""
import ast
import json
import math
import os
import re

import numpy as np
import pytest

from hearing_pass import io_formats as iof
from tracking import calibrate, sync
from tracking import homography as hg
from tracking import track_video as tv

TRACKING_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tracking")

# --------------------------------------------------------------------------- synthetic camera

CAM = (7.4, 0.0, 2.0)  # lens at the far end (beyond the robot's stop), 2 m high, looking back
K = np.array([[1000.0, 0.0, 960.0], [0.0, 1000.0, 540.0], [0.0, 0.0, 1.0]])
W, H_IMG = 1920, 1080


def _rotation(pitch_deg=27.0):
    p = math.radians(pitch_deg)
    zc = np.array([-math.cos(p), 0.0, -math.sin(p)])  # optical axis: towards -x, down
    xc = np.array([0.0, 1.0, 0.0])                    # image right = +y
    yc = np.cross(zc, xc)                              # image down
    return np.vstack([xc, yc, zc])


R = _rotation()


def project(xyz):
    """World points (N, 3) -> pixels (N, 2) of the synthetic camera."""
    p = np.atleast_2d(np.asarray(xyz, float))
    pc = (R @ (p - np.asarray(CAM)).T).T
    uv = (K @ (pc / pc[:, 2:3]).T).T
    return uv[:, :2]


def project_floor(xy):
    xy = np.atleast_2d(np.asarray(xy, float))
    return project(np.hstack([xy, np.zeros((xy.shape[0], 1))]))


def test_synthetic_camera_sees_the_section(cfg):
    uv = project_floor(hg.tape_grid(cfg))
    assert np.all((uv[:, 0] > 0) & (uv[:, 0] < W) & (uv[:, 1] > 0) & (uv[:, 1] < H_IMG))


# --------------------------------------------------------------------------- homography

def test_tape_grid_from_config(cfg):
    pts = hg.tape_grid(cfg)
    xs = sorted(set(p[0] for p in pts))
    ys = sorted(set(p[1] for p in pts))
    assert xs == [0.0, 1.0, 2.0, 3.0, 4.0, 5.0]
    assert ys == [-0.875, -0.5, 0.0, 0.5, 0.875]
    assert len(pts) == 30
    inner = hg.tape_grid(cfg, include_walls=False)
    assert sorted(set(p[1] for p in inner)) == [-0.5, 0.0, 0.5]


def test_homography_exact_synthetic(cfg):
    xy = np.array(hg.tape_grid(cfg))
    uv = project_floor(xy)
    H, info = hg.fit_homography(uv, xy)
    err = hg.reprojection_errors(H, uv, xy)
    assert err["rms_cm"] < 1e-4 and err["max_cm"] < 1e-4
    assert err["loo_rms_cm"] < 1e-4
    assert info["n_inliers"] == len(xy)


def test_homography_with_click_noise_below_1cm(cfg):
    rs = np.random.RandomState(7)
    xy = np.array(hg.tape_grid(cfg))
    uv = project_floor(xy) + rs.normal(0.0, 0.5, size=(len(xy), 2))  # 0.5 px click noise
    H, _ = hg.fit_homography(uv, xy)
    err = hg.reprojection_errors(H, uv, xy)
    assert err["rms_cm"] < 1.0
    # error at positions that were NOT clicked (dense floor grid of the walk section)
    gx, gy = np.meshgrid(np.linspace(0, 5, 21), np.linspace(-0.6, 0.6, 7))
    test_xy = np.stack([gx.ravel(), gy.ravel()], axis=1)
    est = hg.apply_homography(H, project_floor(test_xy))
    e = np.sqrt(((est - test_xy) ** 2).sum(axis=1)) * 100
    assert e.max() < 1.0


def test_homography_minimum_four_points():
    xy = np.array([[0, -0.5], [0, 0.5], [5, -0.5], [5, 0.5]], float)
    H, _ = hg.fit_homography(project_floor(xy), xy)
    mid = np.array([[2.5, 0.1]])
    assert np.allclose(hg.apply_homography(H, project_floor(mid)), mid, atol=1e-6)


def test_mapping_round_trip(cfg):
    xy = np.array(hg.tape_grid(cfg))
    uv = project_floor(xy)
    H, _ = hg.fit_homography(uv, xy)
    Hi = hg.invert_homography(H)
    assert np.allclose(hg.apply_homography(Hi, hg.apply_homography(H, uv)), uv, atol=1e-6)
    assert np.allclose(hg.apply_homography(Hi, xy), uv, atol=1e-4)
    single = hg.apply_homography(H, uv[3])
    assert single.shape == (2,) and np.allclose(single, xy[3], atol=1e-6)


def test_degenerate_points_raise():
    xy = np.array([[0, 0], [1, 0], [2, 0], [3, 0], [4, 0]], float)
    with pytest.raises(ValueError):
        hg.fit_homography(project_floor(xy), xy)
    with pytest.raises(ValueError):
        hg.fit_homography(np.zeros((3, 2)), np.zeros((3, 2)))


def test_ransac_rejects_misclick(cfg):
    pytest.importorskip("cv2")
    xy = np.array(hg.tape_grid(cfg))
    uv = project_floor(xy)
    uv[5] += [40.0, -25.0]  # one wrong click
    H, info = hg.fit_homography(uv, xy, method="ransac", ransac_thresh_m=0.05)
    assert info["inliers"][5] is False and info["n_inliers"] == len(xy) - 1
    err = hg.reprojection_errors(H, uv, xy, inliers=info["inliers"])
    assert err["rms_cm"] < 0.01 and err["per_point_cm"][5] > 5.0


def test_floor_from_elevated_corrects_body_height(cfg):
    xy = np.array(hg.tape_grid(cfg))
    H, _ = hg.fit_homography(project_floor(xy), xy)
    truth = np.array([[1.3, -0.42], [3.7, 0.31], [0.2, 0.6]])
    for h in (0.08, 0.9):
        pts3 = np.hstack([truth, np.full((3, 1), h)])
        naive = hg.apply_homography(H, project(pts3))
        assert np.abs(naive - truth).max() > 0.005  # the uncorrected point is off
        fixed = hg.floor_from_elevated(naive, CAM, h)
        assert np.allclose(fixed, truth, atol=1e-6)
    one = hg.floor_from_elevated(hg.apply_homography(H, project([[2.0, 0.3, 0.08]]))[0], CAM, 0.08)
    assert np.allclose(one, [2.0, 0.3], atol=1e-6)
    with pytest.raises(ValueError):
        hg.floor_from_elevated(truth, CAM, 2.5)


def test_inside_corridor(cfg):
    pts = [[1.0, 0.0], [1.0, 0.95], [1.0, 1.2], [-3.0, 0.0], [7.5, 0.0], [7.65, 0.0],
           [float("nan"), 0.0]]
    ok = hg.inside_corridor(pts, cfg, margin=0.10)
    assert ok.tolist() == [True, True, False, False, True, False, False]


def test_save_load_calibration_and_mapper(tmp_path, cfg):
    xy = np.array(hg.tape_grid(cfg))
    uv = project_floor(xy)
    H, info = hg.fit_homography(uv, xy)
    err = hg.reprojection_errors(H, uv, xy)
    path = str(tmp_path / "calib.json")
    hg.save_calibration(path, H, uv, xy, (W, H_IMG), err, video="SYNTHETIC_cam.mp4",
                        camera_xyz=CAM)
    c = hg.load_calibration(path)
    assert c["image_size"] == [W, H_IMG] and len(c["points"]) == len(xy)
    assert c["errors"]["rms_cm"] < 1e-3 and c["camera_xyz"] == list(CAM)
    m = hg.FloorMapper(c)
    assert np.allclose(m.to_floor(uv), xy, atol=1e-6)
    m.check_image_size(W, H_IMG)
    with pytest.raises(ValueError):
        m.check_image_size(1280, 720)
    with pytest.raises(ValueError):
        bad = str(tmp_path / "bad.json")
        iof.write_json(bad, {"format": "something else"})
        hg.load_calibration(bad)


def test_calibrate_cli_points_csv(tmp_path, cfg, capsys):
    rs = np.random.RandomState(3)
    xy = np.array(hg.tape_grid(cfg))
    uv = project_floor(xy) + rs.normal(0, 0.3, size=(len(xy), 2))
    pts = str(tmp_path / "pts.csv")
    calibrate.write_points_csv(pts, uv, xy)
    out = str(tmp_path / "calib.json")
    rc = calibrate.main(["--points-csv", pts, "--image-size", "%dx%d" % (W, H_IMG), "--out", out,
                         "--camera-xyz", "7.4", "0", "2"])
    assert rc == 0
    c = hg.load_calibration(out)
    assert c["errors"]["rms_cm"] < 1.0 and c["errors"]["loo_rms_cm"] < 1.0
    assert c["camera_xyz"] == [7.4, 0.0, 2.0]
    assert "RMS" in capsys.readouterr().out
    uv2, xy2 = calibrate.read_points_csv(pts)
    assert np.allclose(xy2, xy) and np.allclose(uv2, uv, atol=0.01)


# --------------------------------------------------------------------------- ground point

def make_landmarks(ankle_xyz=None, hip_xyz=None, shoulder_xyz=None, vis=0.9, ankle_vis=None,
                   half_width=0.1):
    """33 x 3 normalised landmarks of a synthetic person (only the used joints are set)."""
    lm = np.zeros((33, 3))
    lm[:, 2] = 0.0

    def put(i, j, xyz, v):
        if xyz is None:
            return
        x, y, z = xyz
        for k, dy in ((i, half_width), (j, -half_width)):
            uv = project([[x, y + dy, z]])[0]
            lm[k] = [uv[0] / W, uv[1] / H_IMG, v]
    put(tv.L_ANKLE, tv.R_ANKLE, ankle_xyz, vis if ankle_vis is None else ankle_vis)
    put(tv.L_HIP, tv.R_HIP, hip_xyz, vis)
    put(tv.L_SHOULDER, tv.R_SHOULDER, shoulder_xyz, vis)
    return lm


def person(x, y, vis=0.9, ankle_vis=None):
    return make_landmarks((x, y, 0.08), (x, y, 0.9), (x, y, 1.4), vis, ankle_vis)


def test_ground_pixel_sources():
    g = tv.ground_pixel(person(2.0, 0.2), W, H_IMG)
    assert g["source"] == "ankles" and g["conf"] == pytest.approx(0.9)
    exp = project([[2.0, 0.2, 0.08]])[0]
    assert g["u"] == pytest.approx(exp[0], abs=0.5) and g["v"] == pytest.approx(exp[1], abs=0.5)
    assert g["ratio"] > 1.0
    g = tv.ground_pixel(person(2.0, 0.2, ankle_vis=0.2), W, H_IMG)
    assert g["source"] == "hips" and g["u"] is not None and g["hip_uv"] is not None
    assert tv.ground_pixel(np.zeros((33, 3)), W, H_IMG) is None


def _mapper(cfg):
    xy = np.array(hg.tape_grid(cfg))
    H, _ = hg.fit_homography(project_floor(xy), xy)
    return lambda uv: hg.apply_homography(H, uv)


def test_tracker_ankles_and_geometric_fallback(cfg):
    trk = tv.GroundTracker(_mapper(cfg), cfg, W, H_IMG, camera_xyz=CAM)
    r = trk.update(0, 0.0, [person(1.5, -0.3)])
    assert r["status"] == "ok" and r["source"] == "ankles"
    assert r["x_raw"] == pytest.approx(1.5, abs=1e-3) and r["y_raw"] == pytest.approx(-0.3, abs=1e-3)
    r = trk.update(1, 0.033, [person(1.53, -0.3, ankle_vis=0.1)])
    assert r["status"] == "ok" and r["source"] == "hips_geometric"
    assert r["x_raw"] == pytest.approx(1.53, abs=1e-3) and r["y_raw"] == pytest.approx(-0.3, abs=1e-3)
    assert r["confidence"] == pytest.approx(0.45)
    assert trk.update(2, 0.066, [])["status"] == "no_pose"
    assert trk.update(3, 0.1, [np.zeros((33, 3))])["status"] == "low_visibility"


def test_tracker_image_fallback_and_rejections(cfg):
    trk = tv.GroundTracker(_mapper(cfg), cfg, W, H_IMG, camera_xyz=None)
    assert trk.fallback == "image"
    for k in range(10):  # learn the leg/torso ratio from frames with ankles
        trk.update(k, k / 30.0, [person(1.0 + k * 0.03, 0.0)])
    r = trk.update(10, 10 / 30.0, [person(1.3, 0.0, ankle_vis=0.1)])
    assert r["status"] == "ok" and r["source"] == "hips_image"
    # without a camera position nothing corrects for the ankle height: the image fallback must
    # agree with what the ankles give at the same place (both carry the same height bias in x)
    ref = tv.GroundTracker(_mapper(cfg), cfg, W, H_IMG).update(0, 0.0, [person(1.3, 0.0)])
    assert ref["x_raw"] < 1.3 - 0.1  # the bias that --camera-xyz removes (see README)
    assert abs(r["y_raw"]) < 0.02 and abs(r["x_raw"] - ref["x_raw"]) < 0.03
    # a jump of 2 m in one frame is rejected by the speed gate
    assert trk.update(11, 11 / 30.0, [person(3.3, 0.0)])["status"] == "speed_gate"
    # a person outside the corridor (behind a wall) is rejected
    far = tv.GroundTracker(_mapper(cfg), cfg, W, H_IMG)
    assert far.update(0, 0.0, [person(2.0, 1.4)])["status"] == "outside"
    # with two poses, the one nearest the previous position wins
    trk2 = tv.GroundTracker(_mapper(cfg), cfg, W, H_IMG, camera_xyz=CAM)
    trk2.update(0, 0.0, [person(2.0, 0.0)])
    r = trk2.update(1, 0.033, [person(4.0, 0.5), person(2.03, 0.01)])
    assert r["x_raw"] == pytest.approx(2.03, abs=0.02)
    with pytest.raises(ValueError):
        tv.GroundTracker(_mapper(cfg), cfg, W, H_IMG, fallback="geometric")
    with pytest.raises(ValueError):
        tv.GroundTracker(_mapper(cfg), cfg, W, H_IMG, bogus=1)


# --------------------------------------------------------------------------- smoothing

def test_local_poly_reproduces_quadratics_with_vfr():
    rs = np.random.RandomState(1)
    t = np.cumsum(rs.uniform(0.025, 0.045, size=200))  # variable frame rate
    v = 0.3 + 0.8 * t - 0.05 * t ** 2
    out = tv.local_poly_smooth(t, v, 0.5, 2)
    assert np.allclose(out, v, atol=1e-9)


def test_local_poly_equals_savgol_for_uniform_sampling():
    signal = pytest.importorskip("scipy.signal")
    rs = np.random.RandomState(2)
    t = np.arange(300) / 30.0
    v = np.sin(t) + rs.normal(0, 0.02, t.size)
    ours = tv.local_poly_smooth(t, v, 14 / 30.0, 2)  # 15 samples per window
    ref = signal.savgol_filter(v, 15, 2)
    assert np.allclose(ours[7:-7], ref[7:-7], atol=1e-9)


def test_smooth_track_respects_gaps_and_invalid():
    t = np.arange(100) / 30.0
    x = t.copy()
    y = np.where(t > 1.5, 0.3, 0.0)
    valid = np.ones(100, bool)
    valid[40:55] = False  # 0.5 s gap
    xs, ys = tv.smooth_track(t, x, y, valid, "savgol", 0.5, 2, 0.3)
    assert np.all(np.isnan(xs[40:55])) and np.all(np.isfinite(xs[valid]))
    assert np.allclose(xs[valid], x[valid], atol=1e-9)
    # the step at 1.5 s lies inside the gap: segments are smoothed separately, so no blur
    assert np.allclose(ys[:40], 0.0) and np.allclose(ys[55:], 0.3)
    xr, _ = tv.smooth_track(t, x, y, valid, "none")
    assert np.allclose(xr[valid], x[valid])
    xm, _ = tv.smooth_track(t, x, y, valid, "moving_average", 0.2)
    assert np.isfinite(xm[valid]).all()
    with pytest.raises(ValueError):
        tv.smooth_track(t, x, y, valid, "kalman")


def test_track_csv_format_and_finalize(tmp_path, cfg):
    trk = tv.GroundTracker(_mapper(cfg), cfg, W, H_IMG, camera_xyz=CAM)
    raw = []
    t = 0.0
    rs = np.random.RandomState(4)
    for k in range(60):
        t += rs.uniform(0.03, 0.037)
        poses = [] if 20 <= k < 30 else [person(0.5 + t, -0.1)]
        raw.append(trk.update(k, t, poses))
    rows = tv.finalize_rows(raw)
    assert len(rows) == 60
    assert all(rows[k]["x"] is None and rows[k]["confidence"] == 0.0 for k in range(20, 30))
    assert abs(rows[5]["y"] + 0.1) < 2e-3
    path = str(tmp_path / "SYNTHETIC_cam_person_track.csv")
    tv.write_track_csv(path, rows)
    assert iof.read_header(path) == iof.PERSON_TRACK_COLUMNS == ["t_video", "x", "y",
                                                                  "confidence"]
    back = tv.read_track_csv(path)
    assert back[25]["x"] is None and back[5]["x"] == pytest.approx(rows[5]["x"], abs=1e-6)
    iof.write_csv(str(tmp_path / "raw.csv"), tv.RAW_COLUMNS, raw)
    assert iof.read_header(str(tmp_path / "raw.csv")) == tv.RAW_COLUMNS


def test_accuracy_check(tmp_path):
    rows = [{"t_video": k * 0.1, "x": 2.0 + 0.01, "y": 0.5 - 0.02, "confidence": 0.9}
            for k in range(50)]
    rows += [{"t_video": 5.0 + k * 0.1, "x": None, "y": None, "confidence": 0.0}
             for k in range(10)]
    marks = str(tmp_path / "marks.csv")
    with open(marks, "w") as f:
        f.write("t_start,t_end,x,y\n1.0,3.0,2.0,0.5\n5.0,5.9,4.0,0.0\n")
    acc = tv.accuracy_check(rows, tv.read_marks_csv(marks))
    assert acc["n_tracked"] == 1 and acc["n_marks"] == 2
    assert acc["rms_cm"] == pytest.approx(math.hypot(1.0, 2.0), abs=1e-6)
    assert acc["mean_y_bias_cm"] == pytest.approx(-2.0, abs=1e-6)


def test_mediapipe_missing_message():
    assert "pip install mediapipe" in tv.MEDIAPIPE_MISSING


def test_check_timestamps():
    ok, st = tv.check_timestamps([0.0, 0.033, 0.07, 0.1])
    assert ok and st["n_non_increasing"] == 0
    ok, st = tv.check_timestamps([0.0, 0.033, 0.033, 0.1])
    assert not ok and st["n_non_increasing"] == 1


# --------------------------------------------------------------------------- audio / onsets

SR = 16000


def chime(sr=SR, dur=0.35):
    """Synthetic two-tone chime with a decay (stands in for the manifest chime WAV)."""
    t = np.arange(int(dur * sr)) / float(sr)
    env = np.exp(-t / 0.12) * np.minimum(1.0, t / 0.003)
    return 0.5 * env * (np.sin(2 * np.pi * 880 * t) + 0.6 * np.sin(2 * np.pi * 1320 * t))


def render(onsets, length_s, tpl, noise=0.01, gain=0.3, seed=0, other=True):
    rs = np.random.RandomState(seed)
    x = rs.normal(0, noise, int(length_s * SR))
    for t0 in onsets:
        i = int(round(t0 * SR))
        x[i:i + tpl.size] += gain * tpl[: max(0, min(tpl.size, x.size - i))]
    if other:  # speech-like distractor (noise bursts) that must not be detected as a chime
        for t0 in (3.0, 11.0):
            i = int(t0 * SR)
            x[i:i + 8000] += rs.normal(0, 0.1, 8000)
    return x


def test_matched_filter_onsets_known_delay():
    tpl = chime()
    true = [1.2345, 7.8901, 15.5]
    x = render(true, 20.0, tpl)
    det = sync.detect_onsets_matched(x, SR, tpl, min_ncc=0.4)
    assert len(det) == 3
    for (t, score), t_true in zip(det, true):
        assert abs(t - t_true) < 0.001 and score > 0.5


def test_energy_onsets_known_delay():
    tpl = chime()
    x = render([2.0, 9.0], 14.0, tpl, other=False, noise=0.002)
    det = sync.detect_onsets_energy(x, SR, min_sep_s=1.0)
    assert [round(t, 2) for t, _ in det] == [2.0, 9.0]


def test_normalized_xcorr_blockwise_matches_direct():
    rs = np.random.RandomState(5)
    x = rs.normal(0, 1, 5000)
    t = rs.normal(0, 1, 300)
    r_block = sync.normalized_xcorr(x, t, block=512)
    r_full = sync.normalized_xcorr(x, t, block=1 << 14)
    tz = t - t.mean()
    k = 1234
    w = x[k:k + 300]
    direct = np.dot(w - w.mean(), tz) / (np.linalg.norm(tz) * np.linalg.norm(w - w.mean()))
    assert np.allclose(r_block, r_full, atol=1e-9) and r_full[k] == pytest.approx(direct, abs=1e-9)
    assert np.all(sync.normalized_xcorr(np.zeros(1000), t) == 0.0)


def test_wav_round_trip_and_resample(tmp_path):
    p = str(tmp_path / "a.wav")
    sync.write_wav_pcm16(p, chime(), SR)
    a, sr = sync.read_wav(p)
    assert sr == SR and np.allclose(a, chime(), atol=1e-4)
    b = sync.resample(a, SR, 8000)
    assert abs(len(b) - len(a) // 2) <= 1


def test_match_offset_with_false_and_missing_detections():
    offset = 1733580000.25
    ev = np.array([1733580010.0, 1733580035.5, 1733580061.2, 1733580090.9, 1733580122.4])
    rs = np.random.RandomState(6)
    det = list(ev - offset + rs.normal(0, 0.004, ev.size))
    del det[2]          # one chime not detected
    det.append(50.0)    # one false detection
    res = sync.match_offset([(sorted(det), ev)], tol=0.1)
    assert res["n_matched"] == 4 and not res["ambiguous"]
    assert abs(res["offset"] - offset) < 0.005
    assert res["rms_s"] < 0.01
    # a single anchor per side is ambiguous when another pairing works equally well
    amb = sync.match_offset([([10.0], [100.0, 200.0])], tol=0.1)
    assert amb["ambiguous"]
    hint = sync.match_offset([([10.0], [100.0, 200.0])], tol=0.1, offset_hint=190.0, search_s=5)
    assert hint["offset"] == pytest.approx(190.0) and not hint["ambiguous"]


def test_fit_drift_and_convert():
    tvid = np.array([10.0, 100.0, 200.0, 400.0])
    a, b, rms = sync.fit_drift(tvid, 1.00005 * tvid + 5000.0)
    assert a == pytest.approx(1.00005, abs=1e-9) and b == pytest.approx(5000.0, abs=1e-6)
    rows = sync.convert_track([{"t_video": 1.0, "x": 1.0, "y": None, "confidence": 0.0}], 10.0)
    assert rows == [{"t_ros": 11.0, "x": 1.0, "y": None, "confidence": 0.0}]


# --------------------------------------------------------------------------- sync CLI

def _write_session(tmp_path, onsets_ros):
    d = tmp_path / "SYNTHETIC_P900"
    d.mkdir()
    events = str(d / iof.events_csv_name(synthetic=True))
    with iof.CsvWriter(events, iof.EVENTS_COLUMNS) as w:
        w.write_row(iof.event_csv_row(iof.make_event(onsets_ros[0] - 0.5, "P900_B1_T00",
                                                     "sync_chime", file="sync.wav"),
                                      900, 1, 0, 0))
        w.write_row(iof.event_csv_row(iof.make_event(onsets_ros[0], "P900_B1_T00", "sync_chime",
                                                     file="sync.wav"), 900, 1, 0, 0))
        for k, t in enumerate(onsets_ros[1:], start=1):
            tid = iof.trial_id(900, 1, k)
            w.write_row(iof.event_csv_row(iof.make_event(t - 0.1, tid, "trigger", gap=2.0),
                                          900, 1, k, k))
            w.write_row(iof.event_csv_row(iof.make_event(t, tid, "chime_onset",
                                                         file="/root/x/chime.wav"), 900, 1, k, k))
    return d, events


def test_sync_cli_chime_matching(tmp_path):
    offset = 1733580000.0
    t_video_onsets = [3.0, 14.2, 31.7, 47.05]
    onsets_ros = [t + offset for t in t_video_onsets]
    d, events = _write_session(tmp_path, onsets_ros)
    tpl = chime()
    chime_wav = str(tmp_path / "chime.wav")
    sync.write_wav_pcm16(chime_wav, tpl, SR)
    audio = str(tmp_path / "SYNTHETIC_cam.wav")
    sync.write_wav_pcm16(audio, render(t_video_onsets, 55.0, tpl, seed=9), SR)
    track = str(tmp_path / "SYNTHETIC_cam_person_track.csv")
    tv.write_track_csv(track, [{"t_video": 0.5 * k, "x": 0.1 * k, "y": 0.0, "confidence": 0.9}
                               for k in range(100)] +
                       [{"t_video": 50.0, "x": None, "y": None, "confidence": 0.0}])
    rc = sync.main(["--events", events, "--track", track, "--audio-wav", audio,
                    "--chime-wav", chime_wav, "--sync-wav", chime_wav])
    assert rc == 0
    out = str(d / "SYNTHETIC_person_track_log.csv")
    assert iof.read_header(out) == iof.PERSON_TRACK_LOG_COLUMNS == ["t_ros", "x", "y",
                                                                     "confidence"]
    rows = iof.read_csv(out, typed=True)
    assert len(rows) == 101 and rows[-1]["x"] is None
    assert abs(rows[10]["t_ros"] - (5.0 + offset)) < 0.002
    side = iof.read_json(str(d / "SYNTHETIC_person_track_log.sync.json"))
    src = side["sources"][0]
    assert side["synthetic"] is True and src["method"] == "chime_matched"
    assert src["n_matched"] == 4 and abs(src["offset"] - offset) < 0.002
    assert src["residual_rms_ms"] < 2.0
    assert {p["event"] for p in src["pairs"]} == {"sync_chime", "chime_onset"}
    assert set(src["mean_residual_ms_by_event"]) == {"sync_chime", "chime_onset"}


def test_anchor_events_skip_unplayed(tmp_path):
    events = str(tmp_path / "events.csv")
    with iof.CsvWriter(events, iof.EVENTS_COLUMNS) as w:
        w.write_row(iof.event_csv_row(iof.make_event(10.0, "", "sync_chime", played=False),
                                      1, 1, 0, 0))
        w.write_row(iof.event_csv_row(iof.make_event(20.0, "", "sync_chime", played=True),
                                      1, 2, 0, 0))
        w.write_row(iof.event_csv_row(iof.make_event(30.0, "P001_B2_T01", "chime_onset",
                                                     file="/a/b/chime.wav"), 1, 2, 1, 1))
        w.write_row(iof.event_csv_row(iof.make_event(31.0, "P001_B2_T01", "t0"), 1, 2, 1, 1))
    a = sync.load_anchor_events(events, ("sync_chime", "chime_onset"))
    assert [x["t_ros"] for x in a] == [20.0, 30.0] and a[1]["file"] == "/a/b/chime.wav"
    groups = sync.build_anchor_groups(a, "/s/sync.wav", {"chime.wav": "/c/chime.wav"}, None,
                                      "both", ("sync_chime",))
    assert sorted(len(v) for v in groups.values()) == [1, 1]
    only = sync.build_anchor_groups(a, "/s/sync.wav", {"chime.wav": "/c/chime.wav"}, None,
                                    "chime", ("sync_chime",))
    assert len(only) == 1 and list(only.values())[0][0]["event"] == "chime_onset"


def test_sync_cli_manual_offset_and_append(tmp_path):
    d, events = _write_session(tmp_path, [1000.0, 1010.0])
    t1 = str(tmp_path / "a_person_track.csv")
    t2 = str(tmp_path / "b_person_track.csv")
    tv.write_track_csv(t1, [{"t_video": 1.0, "x": 1.0, "y": 0.1, "confidence": 0.8}])
    tv.write_track_csv(t2, [{"t_video": 1.0, "x": 2.0, "y": 0.2, "confidence": 0.8}])
    out = str(tmp_path / "log.csv")
    assert sync.main(["--events", events, "--track", t1, "--offset", "500", "--out", out]) == 0
    assert sync.main(["--events", events, "--track", t2, "--manual-video-time", "1.0",
                      "--manual-event", "sync_chime", "--manual-event-index", "1", "--out", out,
                      "--append"]) == 0
    rows = iof.read_csv(out, typed=True)
    assert [r["t_ros"] for r in rows] == [501.0, 1000.0]
    side = iof.read_json(str(tmp_path / "log.sync.json"))
    assert [s["method"] for s in side["sources"]] == ["manual_offset", "manual_pair"]
    with pytest.raises(SystemExit):  # the same video twice overlaps in log time
        sync.main(["--events", events, "--track", t1, "--offset", "500", "--out", out,
                   "--append"])


def test_sync_fails_cleanly_without_audible_chime(tmp_path):
    offset = 1000.0
    d, events = _write_session(tmp_path, [offset + 3.0, offset + 14.0])
    chime_wav = str(tmp_path / "chime.wav")
    sync.write_wav_pcm16(chime_wav, chime(), SR)
    audio = str(tmp_path / "silent.wav")
    sync.write_wav_pcm16(audio, np.random.RandomState(1).normal(0, 0.01, SR * 20), SR)
    track = str(tmp_path / "t_person_track.csv")
    tv.write_track_csv(track, [{"t_video": 1.0, "x": 1.0, "y": 0.0, "confidence": 0.9}])
    with pytest.raises(SystemExit) as e:
        sync.main(["--events", events, "--track", track, "--audio-wav", audio,
                   "--chime-wav", chime_wav, "--sync-wav", chime_wav])
    assert "sync failed" in str(e.value)


def test_manifest_templates_yaml_fallback(tmp_path, monkeypatch):
    import sys
    monkeypatch.setitem(sys.modules, "hearing_pass.stimuli", None)  # as if T3 were missing
    m = tmp_path / "manifest.yaml"
    m.write_text("chime_file: c0.wav\nsync_chime_file: sync.wav\n"
                 "stimuli:\n  - {id: I_R, chime_file: chime.wav}\n")
    s, chimes = sync.manifest_templates(str(m))
    assert os.path.basename(s) == "sync.wav" and sorted(chimes) == ["c0.wav", "chime.wav"]


def test_manifest_templates_from_repo_manifest(repo_root):
    pytest.importorskip("hearing_pass.stimuli")
    path = os.path.join(repo_root, "stimuli", "manifest.yaml")
    if not os.path.exists(path):
        pytest.skip("no stimuli/manifest.yaml")
    s, chimes = sync.manifest_templates(path)
    assert s is not None and os.path.exists(s)
    assert chimes and all(os.path.exists(p) for p in chimes.values())


# --------------------------------------------------------------------------- code hygiene

@pytest.mark.parametrize("name", ["__init__.py", "homography.py", "calibrate.py",
                                  "track_video.py", "sync.py"])
def test_tracking_sources_are_py38_and_lf(name):
    path = os.path.join(TRACKING_DIR, name)
    with open(path, "rb") as f:
        raw = f.read()
    assert b"\r\n" not in raw
    src = raw.decode("utf-8")
    ast.parse(src, filename=name, feature_version=(3, 8))
    for pat in (r"\.removeprefix\(", r"\.removesuffix\(", r"default_rng", r"import rospy",
                r"^import mediapipe", r"^import pandas"):
        assert not re.search(pat, src, flags=re.M), "%s uses %s" % (name, pat)
    if name != "__init__.py":
        assert "from __future__ import annotations" in src
    if name in ("calibrate.py", "track_video.py", "sync.py"):
        assert src.startswith("#!/usr/bin/env python3\n")


def test_calibration_json_is_plain_json(tmp_path, cfg):
    xy = np.array(hg.tape_grid(cfg))
    uv = project_floor(xy)
    H, _ = hg.fit_homography(uv, xy)
    p = str(tmp_path / "c.json")
    hg.save_calibration(p, H, uv, xy, (W, H_IMG), hg.reprojection_errors(H, uv, xy))
    with open(p) as f:
        obj = json.load(f)
    assert obj["format"] == hg.CALIBRATION_FORMAT and len(obj["H_image_to_corridor"]) == 3
