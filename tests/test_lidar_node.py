"""scripts/lidar_person_tracker.py with stub ROS modules (no ROS needed): private params reach
the tracker, a synthetic cloud gives a /person_pose at the body centre, and the 1 Hz line
shows the raw centroid. Synthetic scenes are test fixtures, not data."""
import importlib.util
import math
import os
import sys
import types

import numpy as np
import pytest

from hearing_pass import lidar

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def _ns(**kw):
    return types.SimpleNamespace(**kw)


class _Msg(object):
    def __init__(self, **kw):
        self.header = _ns(stamp=None, frame_id="")
        self.point = _ns(x=0.0, y=0.0, z=0.0)
        for k, v in kw.items():
            setattr(self, k, v)


def _stub_ros(params):
    published, logs = [], []

    class Publisher(object):
        def __init__(self, topic, cls, queue_size=None):
            self.topic = topic

        def publish(self, msg):
            published.append((self.topic, msg))

    rospy = types.ModuleType("rospy")
    rospy.get_param = lambda name, default=None: params.get(name.lstrip("~"), default)
    rospy.has_param = lambda name: name.lstrip("~") in params
    rospy.Publisher = Publisher
    rospy.Subscriber = lambda *a, **k: None
    rospy.Timer = lambda *a, **k: None
    rospy.Duration = lambda s: s
    rospy.loginfo = lambda fmt, *a: logs.append(fmt % a if a else fmt)
    rospy.logerr_throttle = lambda *a: None
    mods = {"rospy": rospy}
    for pkg, names in (("geometry_msgs", ("PointStamped", "Pose2D")),
                       ("sensor_msgs", ("LaserScan", "PointCloud2")),
                       ("std_msgs", ("String",))):
        top, msg = types.ModuleType(pkg), types.ModuleType(pkg + ".msg")
        for n in names:
            setattr(msg, n, type(n, (_Msg,), {}))
        top.msg = msg
        mods[pkg], mods[pkg + ".msg"] = top, msg
    return mods, published, logs


def _load_node(monkeypatch, params):
    mods, published, logs = _stub_ros(params)
    for k, v in mods.items():
        monkeypatch.setitem(sys.modules, k, v)
    path = os.path.join(REPO, "scripts", "lidar_person_tracker.py")
    spec = importlib.util.spec_from_file_location("lidar_person_tracker_t", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod, published, logs


def _cloud_msg(xyz, stamp):
    data, step, offs = lidar.pack_cloud(xyz, extra_fields=1)
    fields = [("x", offs[0], 7), ("y", offs[1], 7), ("z", offs[2], 7), ("intensity", 12, 7)]
    return _ns(header=_ns(stamp=_ns(to_sec=lambda: stamp), frame_id="rslidar"),
               fields=fields, data=data, point_step=step, width=xyz.shape[0], height=1,
               row_step=step * xyz.shape[0], is_bigendian=False)


@pytest.mark.parametrize("params,method", [({}, "surface"),
                                           ({"centre_method": "centroid"}, "centroid"),
                                           ({"centre_offset": 0.2}, "offset")])
def test_node_publishes_body_centre(monkeypatch, cfg, params, method):
    mod, published, logs = _load_node(monkeypatch, dict(params, lidar_z=0.57))
    node = mod.TrackerNode()
    assert node.params.centre_method == method
    r = float(cfg.get_path("person.radius"))
    xyz = lidar.synthetic_scene(1.75, person_xy=(2.0, 0.1), person_radius=r, noise_sd=0.0)
    node.on_cloud(_cloud_msg(xyz, 5.0))
    poses = [m for t, m in published if t == "/person_pose"]
    assert len(poses) == 1
    p = poses[0].point
    err = math.hypot(p.x - 2.0, p.y - 0.1)
    if method == "centroid":
        assert err > 0.15                               # biased towards the sensor
    else:
        assert err < 0.05
    node.print_diag(None)
    assert "raw centroid" in logs[-1] and method in logs[-1]
    assert any("centre_method" in line for line in logs)   # params logged at start-up
