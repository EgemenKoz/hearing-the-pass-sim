"""Tests of hearing_pass.lidar (ROS-free LiDAR person tracker / wall fit) and of the ROS-free
parts of scripts/measure_robot_speed.py. No ROS needed.

Synthetic scenes come from ``lidar.synthetic_scene`` (ray-cast walls, floor, person cylinder):
test fixtures only, not data.
"""
import ast
import importlib.util
import math
import os

import numpy as np
import pytest

from hearing_pass import lidar
from hearing_pass.lidar import (LidarMount, PersonTracker, TrackerParams, cloud_to_xyz,
                                cluster_features, cluster_xy, field_layout, fit_walls,
                                pack_cloud, scan_to_xyz, select_person, sensor_to_base,
                                synthetic_scene)

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
W = 1.75


def _person_radius():
    from hearing_pass.config import load_config
    return float(load_config(os.path.join(REPO, "config", "experiment.yaml"))
                 .get_path("person.radius"))


R_PERSON = _person_radius()


def _params(cfg, **kw):
    return TrackerParams.from_config(cfg, **kw)


# --------------------------------------------------------------------------- parsing

def test_cloud_parse_xyzi_with_padding():
    rng = np.random.RandomState(1)
    xyz = rng.uniform(-5, 5, size=(257, 3))
    buf, step, offs = pack_cloud(xyz, extra_fields=1, pad=12)   # x y z intensity + 12 B pad
    assert step == 28
    out = cloud_to_xyz(buf, step, width=xyz.shape[0], offsets=offs)
    assert out.shape == (257, 3)
    assert np.allclose(out, xyz.astype(np.float32), atol=1e-6)


def test_cloud_parse_organised_with_row_padding_and_nan():
    rng = np.random.RandomState(2)
    width, height, step = 10, 3, 32
    xyz = rng.uniform(-3, 3, size=(width * height, 3))
    xyz[4] = np.nan                                        # invalid point (non-dense cloud)
    row_pad = 8
    dt = np.dtype({"names": ["x", "y", "z", "i"], "formats": ["<f4"] * 4,
                   "offsets": [0, 4, 8, 16], "itemsize": step})
    data = b""
    for r in range(height):
        rec = np.zeros(width, dtype=dt)
        rec["x"], rec["y"], rec["z"] = xyz[r * width:(r + 1) * width].T
        rec["i"] = 7.0
        data += rec.tobytes() + b"\x00" * row_pad
    out = cloud_to_xyz(data, step, width=width, height=height, row_step=width * step + row_pad,
                       offsets=(0, 4, 8))
    good = np.isfinite(xyz).all(axis=1)
    assert out.shape == (good.sum(), 3)
    assert np.allclose(out, xyz[good].astype(np.float32), atol=1e-6)
    allp = cloud_to_xyz(data, step, width=width, height=height,
                        row_step=width * step + row_pad, keep_invalid=True)
    assert allp.shape == (width * height, 3)


def test_cloud_parse_field_layout_and_bigendian():
    class F(object):
        def __init__(self, name, offset, datatype):
            self.name, self.offset, self.datatype = name, offset, datatype
    lay = field_layout([F("x", 0, 7), F("y", 4, 7), F("z", 8, 7), ("intensity", 12, 7, 1)])
    assert lay["z"] == (8, 7) and lay["intensity"] == (12, 7)
    xyz = np.array([[1.5, -2.0, 0.25], [3.0, 0.5, 1.0]])
    rec = np.zeros(2, dtype=np.dtype({"names": ["x", "y", "z"], "formats": [">f8"] * 3,
                                      "offsets": [0, 8, 16], "itemsize": 32}))
    rec["x"], rec["y"], rec["z"] = xyz.T
    out = cloud_to_xyz(rec.tobytes(), 32, width=2, offsets=(0, 8, 16), datatypes=8,
                       is_bigendian=True)
    assert np.allclose(out, xyz)
    with pytest.raises(ValueError):
        cloud_to_xyz(b"\x00" * 10, 16, width=2)


def test_scan_to_xyz():
    pts = scan_to_xyz([1.0, float("inf"), 2.0, 0.01], -math.pi / 2, math.pi / 2,
                      range_min=0.1, range_max=10.0)
    assert pts.shape == (2, 3)
    assert np.allclose(pts[0], [0.0, -1.0, 0.0], atol=1e-12)
    assert np.allclose(pts[1], [0.0, 2.0, 0.0], atol=1e-12)


def test_sensor_to_base_mount():
    m = LidarMount(x=0.1, y=-0.05, z=0.57, yaw=math.pi / 2)
    p = sensor_to_base(np.array([[1.0, 0.0, 0.0]]), m)
    assert np.allclose(p, [[0.1, 0.95, 0.57]])


def test_mount_from_config(cfg):
    m = LidarMount.from_config(cfg)
    assert m.z == pytest.approx(cfg.get_path("tracking.lidar_z"))
    assert m.pitch == 0.0


# --------------------------------------------------------------------------- clustering

def test_cluster_xy_separates_objects():
    rng = np.random.RandomState(3)
    a = rng.normal([2.0, 0.0], 0.05, size=(60, 2))
    b = rng.normal([2.0, 0.6], 0.05, size=(40, 2))      # 0.6 m apart
    c = rng.normal([5.0, -0.3], 0.03, size=(20, 2))
    xy = np.vstack([a, b, c])
    labels, n = cluster_xy(xy, 0.15)
    assert n == 3
    assert len(set(labels[:60])) == 1 and len(set(labels[60:100])) == 1
    assert len(set(labels[100:])) == 1
    assert len({labels[0], labels[60], labels[100]}) == 3
    # deterministic
    labels2, n2 = cluster_xy(xy, 0.15)
    assert n2 == n and (labels2 == labels).all()


def test_cluster_xy_chain_and_gap():
    xs = np.arange(0.0, 1.0, 0.1)                         # 10 cm spacing: one chain
    xy = np.stack([xs, np.zeros_like(xs)], axis=1)
    _, n = cluster_xy(xy, 0.15)
    assert n == 1
    xy2 = np.array([[0.0, 0.0], [0.4, 0.0]])              # 40 cm gap: two clusters
    _, n2 = cluster_xy(xy2, 0.15)
    assert n2 == 2
    lab, n0 = cluster_xy(np.zeros((0, 2)), 0.15)
    assert n0 == 0 and lab.shape == (0,)


def test_cluster_features():
    xy = np.array([[1.0, -0.2], [1.0, 0.2], [1.1, 0.0], [0.9, 0.0]])
    xyz = np.hstack([xy, np.array([[0.3], [1.2], [0.8], [0.5]])])
    f = cluster_features(xyz, np.zeros(4, dtype=np.int64), 1)[0]
    assert f["n"] == 4
    assert f["x"] == pytest.approx(1.0) and f["y"] == pytest.approx(0.0)
    assert f["size"] == pytest.approx(0.4)
    assert f["z_min"] == pytest.approx(0.3) and f["z_max"] == pytest.approx(1.2)


# --------------------------------------------------------------------------- wall fit

@pytest.mark.parametrize("y_true,yaw_deg", [(0.0, 0.0), (0.12, 3.0), (-0.2, -5.0), (0.5, 8.0),
                                            (-0.5, -2.0)])
def test_wall_fit_recovers_pose(y_true, yaw_deg):
    yaw = math.radians(yaw_deg)
    pts = synthetic_scene(W, robot_y=y_true, robot_yaw=yaw, person_xy=(2.5, 0.0),
                          person_radius=0.25, noise_sd=0.01, seed=4)
    base = sensor_to_base(pts, LidarMount(z=0.57))
    band = (base[:, 2] >= 0.25) & (base[:, 2] <= 1.6)
    fit = fit_walls(base[band, :2], W)
    assert fit.ok, fit
    assert abs(fit.y - y_true) < 0.02
    assert abs(math.degrees(fit.yaw) - yaw_deg) < 1.0
    assert fit.width == pytest.approx(W, abs=0.03)
    assert fit.quality > 0.5


def test_wall_fit_one_wall_and_none():
    pts = synthetic_scene(W, robot_y=0.1, robot_yaw=math.radians(2.0), seed=5)
    base = sensor_to_base(pts, LidarMount(z=0.57))
    band = (base[:, 2] >= 0.25) & (base[:, 2] <= 1.6)
    xy = base[band, :2]
    left_only = xy[xy[:, 1] > 0]
    fit = fit_walls(left_only, W)
    assert fit.ok and fit.n_right == 0
    assert abs(fit.y - 0.1) < 0.02
    assert abs(math.degrees(fit.yaw) - 2.0) < 1.0
    assert fit.quality <= 0.5
    right_only = xy[xy[:, 1] < 0]
    fit_r = fit_walls(right_only, W, hint_y=0.0)
    assert fit_r.ok and fit_r.n_left == 0 and abs(fit_r.y - 0.1) < 0.02
    # with a prior start pose instead of the global search
    fit_p = fit_walls(xy, W, prior=(0.0, 0.0))
    assert fit_p.ok and abs(fit_p.y - 0.1) < 0.02
    assert not fit_walls(np.zeros((0, 2)), W).ok
    far = np.array([[1.0, 0.0], [2.0, 0.1]])               # nothing near a wall
    assert not fit_walls(far, W).ok


def test_wall_fit_wrong_width_lowers_quality():
    pts = synthetic_scene(2.05, seed=6)                    # real corridor 30 cm wider
    base = sensor_to_base(pts, LidarMount(z=0.57))
    band = (base[:, 2] >= 0.25) & (base[:, 2] <= 1.6)
    good = fit_walls(base[band, :2], 2.05)
    bad = fit_walls(base[band, :2], W)
    assert good.quality > 0.8
    assert bad.quality < good.quality


def _stepped_walls(robot_y, robot_yaw, rng):
    """Corridor frame walls with recesses (door 12 cm deep on the left, 1.5 m long) and a 6 cm
    deep stretch on the right, like the real corridor scan of 2026-12-09; returned in base_link."""
    xs = np.linspace(-4.0, 4.0, 800)
    half = W / 2
    left_y = np.where((xs > 1.5) & (xs < 3.0), half + 0.12, half)
    right_y = np.where(xs < -0.7, -half - 0.06, -half)
    pts = np.vstack([np.c_[xs, left_y], np.c_[xs, right_y]])
    pts = pts + rng.normal(0.0, 0.01, pts.shape)
    d = pts - np.array([0.0, robot_y])
    c, s = math.cos(-robot_yaw), math.sin(-robot_yaw)
    return np.c_[c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1]]


@pytest.mark.parametrize("y_true,yaw_deg", [(0.0, 0.0), (-0.15, -2.5), (0.4, 4.0)])
def test_wall_fit_on_walls_with_recesses(y_true, yaw_deg):
    """Real corridor walls are not flat (bench test 2026-12-09: rms 5 cm, quality 0.00 with a
    line through all points). The dominant flat surface of each wall gives a sharp fit."""
    rng = np.random.RandomState(7)
    xy = _stepped_walls(y_true, math.radians(yaw_deg), rng)
    old = fit_walls(xy, W, surface_band=0.0)
    new = fit_walls(xy, W)
    assert new.ok and new.rms < 0.02 and new.quality > 0.5, new
    assert old.quality < new.quality
    assert abs(new.y - y_true) < 0.02
    assert abs(math.degrees(new.yaw) - yaw_deg) < 0.5
    assert new.width == pytest.approx(W, abs=0.03)


def test_dominant_surface():
    from hearing_pass.lidar import dominant_surface
    d = np.r_[np.full(60, 0.10), np.full(40, -0.02), [0.5]]
    c, m = dominant_surface(d, 0.04)
    assert c == pytest.approx(0.10) and m.sum() == 60
    c, m = dominant_surface(np.zeros(0), 0.04)
    assert m.shape == (0,)


# --------------------------------------------------------------------------- tracker

def _scene_points(person_xy, robot_y=0.0, robot_yaw=0.0, extra=None, seed=0, noise=0.01):
    # the person cylinder has the config radius (the controller's person model)
    return synthetic_scene(W, robot_y=robot_y, robot_yaw=robot_yaw, person_xy=person_xy,
                           person_radius=R_PERSON, noise_sd=noise, seed=seed, extra=extra)


def test_tracker_finds_person_between_walls(cfg):
    p = _params(cfg, mount=LidarMount(z=0.57))
    tr = PersonTracker(p)
    # robot at corridor (-2, 0.1, 4 deg); person at corridor (0.0, -0.05)
    yaw = math.radians(4.0)
    person_c = (2.0, -0.05)                 # relative to the robot's x (robot at x = 0 in scene)
    pts = _scene_points(person_c, robot_y=0.1, robot_yaw=yaw, seed=7)
    res = tr.process(pts, 100.0)
    assert res["wall"].ok and res["bounds"] == "wall"
    assert res["person"] is not None
    # expected base_link position of the cylinder centre
    exp = lidar.corridor_to_base(np.array([person_c]), (0.0, 0.1, yaw))[0]
    x, y = res["person"]
    # the published point is the body centre, not the near-surface centroid
    assert math.hypot(x - exp[0], y - exp[1]) < 0.05
    info = res["person_info"]
    assert info["x"] < exp[0] - 0.1                 # raw centroid: biased towards the sensor
    assert info["centre_method"] == "surface"
    assert info["how"] == "acquire"
    assert res["n_candidates"] == 1


def test_tracker_centre_offset_moves_estimate_back(cfg):
    pts = _scene_points((2.5, 0.0), seed=8, noise=0.0)
    a = PersonTracker(_params(cfg, mount=LidarMount(z=0.57), centre_method="centroid")).process(
        pts, 1.0)["person"]
    # a calibrated offset alone (e.g. ``_centre_offset:=0.1``) selects the offset method
    pb = _params(cfg, mount=LidarMount(z=0.57), centre_offset=0.1)
    assert pb.centre_method == "offset"
    b = PersonTracker(pb).process(pts, 1.0)["person"]
    assert b[0] - a[0] == pytest.approx(0.1, abs=0.01)


def test_tracker_centre_method_from_config(cfg):
    assert _params(cfg).centre_method == "surface"
    assert _params(cfg).person_radius == pytest.approx(R_PERSON)
    cfg["tracking"]["person_centre_offset"] = 0.18
    p = _params(cfg)
    assert (p.centre_method, p.centre_offset) == ("offset", pytest.approx(0.18))
    cfg["tracking"]["person_centre_method"] = "surface"
    assert _params(cfg).centre_method == "surface"
    with pytest.raises(ValueError):
        _params(cfg, centre_method="middle")


# Robot in its pass lane (side R: y = -offset) beside / behind a participant who has moved over
# to the left by 0.15 / 0.25 / 0.35 m (finding FIX-ROBOT #1). Corridor x of the robot = 3.0.
_PASS_CASES = [(dx, py) for py in (0.15, 0.25, 0.35)
               for dx in (2.5, 1.5, 0.9, 0.5, 0.0, -0.3, -0.6)]


@pytest.mark.parametrize("dx,py", _PASS_CASES)
def test_tracker_centre_within_5cm_and_no_false_side_stop(cfg, dx, py):
    """The published person centre lies within 5 cm of the true centre of a person cylinder of
    ``person.radius``, so the controller's protected-zone test on the estimate agrees with the
    test on the true position (the raw centroid put a participant who moved over by 0.15-0.25 m
    into the side zone)."""
    from hearing_pass.geometry import in_protected_zone
    offset = float(cfg.get_path("robot.offset"))
    ry = -offset
    p = _params(cfg, mount=LidarMount(z=0.57))
    tr = PersonTracker(p)
    tr.track = {"x": dx, "y": py - ry, "vx": 0.0, "vy": 0.0, "t": 0.9, "t_match": 0.9}
    pts = _scene_points((dx, py), robot_y=ry, seed=int(100 * (dx + 1) + 10 * py))
    res = tr.process(pts, 1.0, robot_pose=(3.0, ry, 0.0))
    assert res["person"] is not None
    exp = lidar.corridor_to_base(np.array([[dx, py]]), (0.0, ry, 0.0))[0]
    err = math.hypot(res["person"][0] - exp[0], res["person"][1] - exp[1])
    assert err < 0.05, (dx, py, res["person"], exp)
    robot = (3.0, ry, 0.0)
    meas = lidar.base_to_corridor(np.array([res["person"]]), robot)[0]
    truth = (3.0 + dx, py)
    assert in_protected_zone(robot, tuple(meas), cfg)[0] == in_protected_zone(robot, truth, cfg)[0]
    # the raw centroid is what caused the false stops: it is biased towards the sensor
    raw = (res["person_info"]["x"], res["person_info"]["y"])
    assert math.hypot(raw[0] - exp[0], raw[1] - exp[1]) > 0.15


def test_tracker_centre_far_and_noisy(cfg):
    """Centre error < 5 cm also near the 4 m acquisition range (few points) and with 2 cm range noise."""
    p = _params(cfg, mount=LidarMount(z=0.57))
    for (px, py), noise in (((3.8, 0.3), 0.01), ((3.0, -0.2), 0.02), ((1.2, 0.0), 0.02)):
        res = PersonTracker(p).process(_scene_points((px, py), seed=3, noise=noise), 1.0)
        assert res["person"] is not None
        assert math.hypot(res["person"][0] - px, res["person"][1] - py) < 0.05, (px, py, noise)


def test_tracker_ignores_wall_points_and_far_people(cfg):
    p = _params(cfg, mount=LidarMount(z=0.57))
    tr = PersonTracker(p)
    # only a person 7 m ahead (E1 beyond the goal): never acquired
    pts = _scene_points((7.0, 0.0), seed=9)
    res = tr.process(pts, 1.0)
    assert res["person"] is None
    assert res["n_candidates"] >= 1
    # empty corridor: walls only, nothing selected
    res = PersonTracker(p).process(_scene_points(None, seed=10), 1.0)
    assert res["person"] is None and res["n_candidates"] == 0


def test_tracker_acquisition_window_with_pose(cfg):
    p = _params(cfg, mount=LidarMount(z=0.57))
    tr = PersonTracker(p)
    # robot at corridor x = -2; a person 3.9 m ahead is at corridor x ~ 1.7 (> 1.0 + 0.5)
    pts = _scene_points((3.9, 0.0), seed=11)
    res = tr.process(pts, 1.0, robot_pose=(-2.0, 0.0, 0.0))
    assert res["person"] is None
    res = tr.process(_scene_points((2.0, 0.0), seed=12), 1.1, robot_pose=(-2.0, 0.0, 0.0))
    assert res["person"] is not None


def test_tracker_gating_follows_person_not_bystander(cfg):
    p = _params(cfg, mount=LidarMount(z=0.57))
    tr = PersonTracker(p)
    t = 0.0
    px = 2.0
    for k in range(15):
        # person walks away from the robot at 0.2 m/s relative; a bystander stands at 4.5 m
        pts = _scene_points((px, -0.1), extra=[(4.5, 0.3, 0.2)], seed=20 + k)
        res = tr.process(pts, t)
        assert res["person"] is not None
        assert abs(res["person"][0] - px) < 0.05, (k, res["person"])
        if k > 0:
            assert res["person_info"]["how"] == "track"
        px += 0.02
        t += 0.1
    # person disappears: no measurement, the bystander is not taken over within the coast time
    res = tr.process(_scene_points(None, extra=[(4.5, 0.3, 0.2)], seed=99), t)
    assert res["person"] is None
    # after the coast time the track is dropped; the bystander (4.5 m) is still beyond
    # acquire_max_range (4.0 m) so nothing is acquired
    res = tr.process(_scene_points(None, extra=[(4.5, 0.3, 0.2)], seed=98), t + 2.0)
    assert res["person"] is None and tr.track is None


def test_tracker_rejects_wide_clusters(cfg):
    p = _params(cfg, mount=LidarMount(z=0.57))
    # a 1.2 m wide object (cart) across the corridor
    extra = [(2.0, y, 0.12) for y in np.arange(-0.5, 0.55, 0.1)]
    res = PersonTracker(p).process(_scene_points(None, extra=extra, seed=13), 1.0)
    assert res["person"] is None


def test_tracker_self_hits_removed(cfg):
    p = _params(cfg, mount=LidarMount(z=0.57))
    body = np.array([[0.3, 0.1, -0.1], [0.0, -0.2, 0.0], [-0.3, 0.2, 0.1]] * 10)  # sensor frame
    pts, _ = PersonTracker(p).preprocess(body)
    assert pts.shape[0] == 0


def test_select_person_prefers_nearest_ahead(cfg):
    p = _params(cfg)
    cands = [{"x": -1.0, "y": 0.0}, {"x": 3.0, "y": 0.0}, {"x": 2.0, "y": 0.2}]
    f, how = select_person(cands, None, 0.0, p)
    assert (f["x"], how) == (2.0, "acquire")
    assert select_person([], None, 0.0, p) is None


def test_tracker_params_reject_unknown(cfg):
    with pytest.raises(ValueError):
        _params(cfg, no_such_setting=1)


# --------------------------------------------------------------------------- py3.8 source

@pytest.mark.parametrize("rel", ["src/hearing_pass/lidar.py", "scripts/lidar_person_tracker.py",
                                 "scripts/measure_robot_speed.py"])
def test_py38_syntax(rel):
    path = os.path.join(REPO, rel)
    with open(path, encoding="utf-8") as fh:
        src = fh.read()
    ast.parse(src, filename=rel, feature_version=(3, 8))
    for bad in (".removeprefix(", ".removesuffix(", "np.random.default_rng"):
        assert bad not in src, (rel, bad)
    with open(path, "rb") as fh:
        assert b"\r\n" not in fh.read(), rel + " must have LF line endings"


# --------------------------------------------------------------------------- speed test logic

def _speed_module():
    path = os.path.join(REPO, "scripts", "measure_robot_speed.py")
    spec = importlib.util.spec_from_file_location("measure_robot_speed", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)          # rospy is only imported inside main()
    return mod


def test_speed_limits():
    m = _speed_module()
    assert m.check_limits(0.6, 2.0, 0.5, 0.8, v_limit=0.8) == []
    errs = m.check_limits(1.0, 4.0, 0.5, 0.8, v_limit=0.8)
    assert len(errs) == 2
    assert m.check_limits(1.0, 4.0, 0.5, 0.8, v_limit=0.8, i_understand=True) == []
    assert m.check_limits(2.0, 2.0, 0.5, 0.8, v_limit=0.8, i_understand=True)   # hard max
    assert m.check_limits(0.5, -1.0, 0.5, 0.8, v_limit=0.8)


def test_speed_ramp_plan_reaches_distance():
    m = _speed_module()
    rows = m.plan_profile(speed=0.6, distance=2.0, acc=0.5, dec=0.8, rate=20.0)
    x = rows[-1]["x"]
    assert x == pytest.approx(2.0, abs=0.02)
    assert max(r["cmd_v"] for r in rows) == pytest.approx(0.6)
    assert rows[-1]["cmd_v"] == 0.0


def test_speed_analysis_on_ideal_robot():
    m = _speed_module()
    rows = m.plan_profile(speed=0.6, distance=2.5, acc=0.5, dec=0.8, rate=20.0)
    # an ideal robot that follows the command exactly
    for r in rows:
        r["odom_v"] = r["cmd_v"]
        r["travelled"] = r["x"]
    a = m.analyse(rows, target=0.6)
    assert a["v_cruise_mean"] == pytest.approx(0.6, abs=1e-6)
    assert a["acc_measured"] == pytest.approx(0.5, abs=0.03)
    assert a["stop_distance"] == pytest.approx(0.6 ** 2 / (2 * 0.8), abs=0.03)
    assert a["reached_target"] is True


def test_tracker_during_pass_at_offset(cfg):
    """Robot at the pass offset (side R: y = -0.5, small yaw), person beside / just ahead of it
    and shifted to the left: wall fit and person still found."""
    p = _params(cfg, mount=LidarMount(z=0.57))
    tr = PersonTracker(p)
    tr.track = {"x": 0.9, "y": 0.75, "vx": 0.0, "vy": 0.0, "t": 0.9, "t_match": 0.9}
    yaw = math.radians(-3.0)
    pts = _scene_points((0.9, 0.2), robot_y=-0.5, robot_yaw=yaw, seed=31)
    res = tr.process(pts, 1.0, robot_pose=(3.0, -0.48, yaw))
    w = res["wall"]
    assert w.ok and abs(w.y + 0.5) < 0.02 and abs(math.degrees(w.yaw) + 3.0) < 1.0
    assert res["person"] is not None
    exp = lidar.corridor_to_base(np.array([[0.9, 0.2]]), (0.0, -0.5, yaw))[0]
    assert math.hypot(res["person"][0] - exp[0], res["person"][1] - exp[1]) < 0.05


def test_wall_anchor_left_window_side():
    """Robot 2026-12-09: flat left wall, window side with radiators (1.66 m) and the wall behind
    them (1.78 m). Without an anchor only one of the two shows and q falls below 0.5 when the
    deep wall dominates; with anchor="left" y comes from the left wall and q stays high."""
    rng = np.random.default_rng(3)
    xs = np.linspace(-4, 4, 800)
    left = np.c_[xs, np.full_like(xs, 0.84)]
    right = np.c_[xs, np.where(((xs + 4) / 2.5).astype(int) % 3 == 0, -0.82, -0.94)]
    pts = np.vstack([left, right]) + rng.normal(0, 0.005, (1600, 2))
    for y0, yaw in ((0.0, 0.0), (-0.3, -0.3), (0.35, 0.25)):
        p = pts.copy()
        p[:, 1] -= y0
        c, s = math.cos(yaw), math.sin(yaw)
        p = p @ np.array([[c, -s], [s, c]])
        f = fit_walls(p, 1.68, anchor="left", yaw_search=0.52)
        assert f.ok and f.quality >= 0.5, f.as_dict()
        assert abs(f.y - y0) < 0.015 and abs(f.yaw - yaw) < 0.01, (y0, yaw, f.as_dict())
    only_left = left + rng.normal(0, 0.005, left.shape)
    f = fit_walls(only_left, 1.68, anchor="left", yaw_search=0.52)
    assert f.ok and f.quality >= 0.5 and abs(f.y) < 0.015
