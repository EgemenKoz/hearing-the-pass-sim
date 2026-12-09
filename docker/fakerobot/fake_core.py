"""SYNTHETIC "fake robot" world for rehearsing launch/experiment_robot.launch without a robot.

ROS-free core (numpy only, Python 3.8 compatible) used by fake_robot.py (rospy node) and by
selfcheck.py (host, no ROS). EVERYTHING produced here is a MODEL ESTIMATE / SYNTHETIC: it is a
stand-in for the MOBOROBO (drive chain, odometry, RS-LiDAR-16) and for a walking person. It is
never study data.

Contents
    Rs16Model    ray-caster with the RS-LiDAR-16 beam layout: 16 rings at -15..+15 deg (2 deg
                 steps), 0.2 deg azimuth steps at 10 Hz (1800 columns, 28 800 beams), Gaussian
                 range noise, minimum range, no-return = NaN (organised cloud, is_dense false),
                 and the ROLLING scan: column k is measured at t_end - T + (k + 1) / K * T with
                 the robot / person pose of that instant (motion distortion like the real sensor).
    DriveModel   /cmd_vel -> robot motion as the real chain does it (docs/INTERFACES.md par. 5):
                 kinematics_node wheel-speed scaling at max_motor_rpm (v_max), pure actuation
                 delay + first-order lag, the Roboteq serial watchdog (1 s without a command ->
                 stop), optional right-wheel stall (the fault seen on 2026-12-07).
    World        corridor + robot truth + odometry (with scale / placement errors) + person
                 (hearing_pass.person_sim.PersonSim, the same SIM-ONLY person as the Gazebo
                 rehearsal) + state history for the rolling scan.
    pack_cloud   PointCloud2 byte layouts: "xyzi16" (x y z intensity float32, point_step 16),
                 "pcl32" (pcl::PointXYZI: intensity at offset 16, point_step 32) and "xyzirt26"
                 (x y z intensity float32, ring uint16, timestamp float64, point_step 26).

Frames follow docs/INTERFACES.md par. 1: corridor x along the walk, +y = participant's left.
"""
from __future__ import annotations

import bisect
import math

import numpy as np

RS16_ELEV_DEG = tuple(float(v) for v in range(-15, 16, 2))      # 16 rings
SYNTHETIC_NOTE = "SYNTHETIC / MODEL ESTIMATE - fake robot rehearsal, not study data"


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


# --------------------------------------------------------------------------- body models

def body_parts(body, radius, px, py, phase, speed):
    """Vertical elliptic cylinders of the person at corridor (px, py) (arrays, one per ray).

    Returns a list of (cx, cy, a, b, z0, z1): centre arrays, half axes along x / y, height range.
    ``cylinder``: one cylinder of ``radius`` (the controller's person model), 0..1.7 m.
    ``human``: torso ellipse (0.24 m half shoulder width, 0.12 m half depth, 0.80..1.50 m),
    head, and two legs (r 0.07 m, +-0.10 m lateral) that swing fore-aft with the gait phase
    (amplitude 0.3 x step length). A crude shape, only to show how a non-cylindrical body moves
    the LiDAR estimate; MODEL ESTIMATE.
    """
    if body == "cylinder":
        return [(px, py, radius, radius, 0.0, 1.70)]
    step_f = 0.9 + 0.9 * np.abs(speed)                       # steps per second (crude)
    step_len = np.where(step_f > 0, np.abs(speed) / step_f, 0.0)
    amp = 0.3 * step_len
    sw = amp * np.sin(phase)
    return [
        (px, py, 0.12, 0.24, 0.80, 1.50),                    # torso
        (px, py, 0.09, 0.09, 1.50, 1.75),                    # head
        (px + sw, py + 0.10, 0.07, 0.07, 0.0, 0.85),         # left leg
        (px - sw, py - 0.10, 0.07, 0.07, 0.0, 0.85),         # right leg
    ]


# --------------------------------------------------------------------------- LiDAR

class Rs16Model(object):
    def __init__(self, az_step_deg=0.2, period_s=0.1, noise_sd=0.02, min_range=0.4,
                 max_range=100.0, dropout=0.0, clockwise=True, seed=1, seam_az_deg=0.0):
        self.az_step_deg = float(az_step_deg)
        self.period = float(period_s)
        self.noise_sd = float(noise_sd)
        self.min_range = float(min_range)
        self.max_range = float(max_range)
        self.dropout = float(dropout)
        self.rng = np.random.RandomState(seed)
        self.n_rings = len(RS16_ELEV_DEG)
        az = np.radians(np.arange(0.0, 360.0, self.az_step_deg))
        if clockwise:                       # the RS-16 turns clockwise seen from above
            az = -az
        # direction (sensor frame, deg CCW from +x) where a revolution starts and ends: the
        # points just after the seam are one period older than the cloud stamp, those just
        # before it are fresh. 0 = straight ahead (assumed: the frame is split at azimuth 0).
        self.seam_az_deg = float(seam_az_deg)
        az = az + math.radians(self.seam_az_deg)
        self.n_cols = az.shape[0]
        elev = np.radians(np.array(RS16_ELEV_DEG))
        self.az = np.tile(az, self.n_rings)                       # (rings * cols,), row = ring
        self.elev = np.repeat(elev, self.n_cols)
        self.col = np.tile(np.arange(self.n_cols), self.n_rings)
        self.ring = np.repeat(np.arange(self.n_rings), self.n_cols)
        ce = np.cos(self.elev)
        self.d_sensor = np.stack([ce * np.cos(self.az), ce * np.sin(self.az),
                                  np.sin(self.elev)], axis=1)

    def column_times(self, t_end):
        return t_end - self.period + (np.arange(self.n_cols) + 1.0) / self.n_cols * self.period

    def scan(self, t_end, world, mount):
        """One revolution ending at ``t_end``. ``world.sample(times)`` gives the robot / person
        state per column; ``mount`` = (x, y, z, yaw) of the TRUE sensor in base_link.
        Returns (xyz (N, 3) float32 in the sensor frame with NaN for no return, ring (N,),
        t_point (N,))."""
        tc = self.column_times(t_end)
        st = world.sample(tc)
        idx = self.col
        rx, ry, ryaw = st["rx"][idx], st["ry"][idx], st["ryaw"][idx]
        mx, my, mz, myaw = mount
        c, s = np.cos(ryaw), np.sin(ryaw)
        ox = rx + c * mx - s * my
        oy = ry + s * mx + c * my
        oz = np.full(ox.shape, float(mz))
        a = ryaw + myaw
        ca, sa = np.cos(a), np.sin(a)
        dsx, dsy, dz = self.d_sensor[:, 0], self.d_sensor[:, 1], self.d_sensor[:, 2]
        dx = ca * dsx - sa * dsy
        dy = sa * dsx + ca * dsy
        t_best = np.full(ox.shape, np.inf)
        half = world.width / 2.0
        with np.errstate(divide="ignore", invalid="ignore"):
            for wy in (half, -half):
                t = (wy - oy) / dy
                hx = ox + t * dx
                hz = oz + t * dz
                ok = (t > 0) & (hx >= world.x_min) & (hx <= world.x_max) & (hz >= 0) & \
                    (hz <= world.wall_h)
                t_best = np.where(ok & (t < t_best), t, t_best)
            if world.end_walls:
                for wx in (world.x_min, world.x_max):
                    t = (wx - ox) / dx
                    hy = oy + t * dy
                    hz = oz + t * dz
                    ok = (t > 0) & (np.abs(hy) <= half) & (hz >= 0) & (hz <= world.wall_h)
                    t_best = np.where(ok & (t < t_best), t, t_best)
            t = -oz / dz
            ok = (t > 0)
            hx, hy = ox + t * dx, oy + t * dy
            ok &= (hx >= world.x_min - 5.0) & (hx <= world.x_max + 5.0)
            t_best = np.where(ok & (t < t_best), t, t_best)
            parts = []
            if world.person_visible:
                parts += body_parts(world.body, world.person_radius, st["px"][idx],
                                    st["py"][idx], st["phase"][idx], st["pv"][idx])
            for (ex, ey, er, ez0, ez1) in world.extras:
                parts.append((np.full(ox.shape, ex), np.full(ox.shape, ey), er, er, ez0, ez1))
            for (cx, cy, pa, pb, z0, z1) in parts:
                u, v = (ox - cx) / pa, (oy - cy) / pb
                du, dv = dx / pa, dy / pb
                qa = du * du + dv * dv
                qb = 2.0 * (u * du + v * dv)
                qc = u * u + v * v - 1.0
                disc = qb * qb - 4.0 * qa * qc
                t = (-qb - np.sqrt(disc)) / (2.0 * qa)
                hz = oz + t * dz
                ok = (disc >= 0) & (t > 0) & (hz >= z0) & (hz <= z1)
                t_best = np.where(ok & (t < t_best), t, t_best)
        hit = np.isfinite(t_best) & (t_best >= self.min_range) & (t_best <= self.max_range)
        r = t_best + (self.rng.normal(0.0, self.noise_sd, size=t_best.shape)
                      if self.noise_sd > 0 else 0.0)
        if self.dropout > 0:
            hit &= self.rng.random_sample(t_best.shape) >= self.dropout
        r = np.where(hit, r, np.nan)
        xyz = (self.d_sensor * r[:, None]).astype(np.float32)
        return xyz, self.ring, tc[idx]


CLOUD_LAYOUTS = {
    # name: (fields [(name, offset, datatype, count)], point_step)
    "xyzi16": ([("x", 0, 7, 1), ("y", 4, 7, 1), ("z", 8, 7, 1), ("intensity", 12, 7, 1)], 16),
    "pcl32": ([("x", 0, 7, 1), ("y", 4, 7, 1), ("z", 8, 7, 1), ("intensity", 16, 7, 1)], 32),
    "xyzirt26": ([("x", 0, 7, 1), ("y", 4, 7, 1), ("z", 8, 7, 1), ("intensity", 12, 7, 1),
                  ("ring", 16, 4, 1), ("timestamp", 18, 8, 1)], 26),
}


def pack_cloud(xyz, ring, t_point, layout="xyzi16"):
    """(data bytes, fields, point_step) of one organised cloud (row = ring)."""
    fields, step = CLOUD_LAYOUTS[layout]
    names = [f[0] for f in fields]
    fmts = {"x": "<f4", "y": "<f4", "z": "<f4", "intensity": "<f4", "ring": "<u2",
            "timestamp": "<f8"}
    dt = np.dtype({"names": names, "formats": [fmts[n] for n in names],
                   "offsets": [f[1] for f in fields], "itemsize": step})
    rec = np.zeros(xyz.shape[0], dtype=dt)
    rec["x"], rec["y"], rec["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    rec["intensity"] = 40.0
    if "ring" in names:
        rec["ring"] = ring
        rec["timestamp"] = t_point
    return rec.tobytes(), fields, step


# --------------------------------------------------------------------------- drive

class DriveModel(object):
    """cmd_vel -> (v, w) of the robot. MODEL ESTIMATE of kinematics_node + Roboteq."""

    def __init__(self, lag_s=0.2, tau_s=0.05, v_max=0.80, track=0.40, watchdog_s=1.0):
        self.lag_s = float(lag_s)
        self.tau_s = float(tau_s)
        self.v_max = float(v_max)
        self.track = float(track)
        self.watchdog_s = float(watchdog_s)
        self.cmds = []                 # (t_rx, v, w)
        self.t_last_cmd = None
        self.vl = self.vr = 0.0        # wheel ground speeds (m/s)
        self.right_stall_until = None
        self.watchdog_trips = 0
        self._wd_active = False

    def command(self, t, v, w):
        self.cmds.append((float(t), float(v), float(w)))
        self.t_last_cmd = float(t)
        if len(self.cmds) > 400:
            del self.cmds[:200]

    def _target(self, t):
        if self.t_last_cmd is None:
            return 0.0, 0.0
        if t - self.t_last_cmd > self.watchdog_s:
            if not self._wd_active:
                self._wd_active = True
                self.watchdog_trips += 1
            return 0.0, 0.0
        self._wd_active = False
        tq = t - self.lag_s
        v = w = 0.0
        for (tc, cv, cw) in reversed(self.cmds):
            if tc <= tq:
                v, w = cv, cw
                break
        return v, w

    def step(self, t, dt):
        v, w = self._target(t)
        vl, vr = v - w * self.track / 2.0, v + w * self.track / 2.0
        m = max(abs(vl), abs(vr))
        if m > self.v_max > 0:                      # kinematics_node: scale, keep the curvature
            vl, vr = vl * self.v_max / m, vr * self.v_max / m
        if self.right_stall_until is not None and t < self.right_stall_until:
            vr = 0.0
        k = 1.0 if self.tau_s <= 0 else 1.0 - math.exp(-dt / self.tau_s)
        self.vl += k * (vl - self.vl)
        self.vr += k * (vr - self.vr)
        return 0.5 * (self.vl + self.vr), (self.vr - self.vl) / self.track


# --------------------------------------------------------------------------- world

class World(object):
    """Truth of the fake corridor. ``step(t)`` advances it; ``sample(times)`` interpolates the
    stored history (robot pose, person pose) for the rolling LiDAR scan and the recorder."""

    def __init__(self, cfg, drive, body="cylinder", placement=(0.0, 0.0, 0.0),
                 odom_lin_scale=1.0, odom_yaw_scale=1.0, extras=(), end_walls=False,
                 wall_h=2.5, history_s=2.0):
        from hearing_pass.config import get
        self.cfg = cfg
        self.drive = drive
        self.body = body
        self.width = float(get(cfg, "corridor.width"))
        self.x_min = -float(get(cfg, "corridor.behind"))
        self.x_max = float(get(cfg, "corridor.length")) - float(get(cfg, "corridor.behind"))
        self.wall_h = float(wall_h)
        self.end_walls = bool(end_walls)
        self.person_radius = float(get(cfg, "person.radius"))
        self.start = (float(get(cfg, "robot.start_x")), float(get(cfg, "robot.start_y")), 0.0)
        self.placement = tuple(float(v) for v in placement)       # dx, dy, dyaw of the placing
        self.odom_lin_scale = float(odom_lin_scale)
        self.odom_yaw_scale = float(odom_yaw_scale)
        self.extras = [tuple(float(v) for v in e) for e in extras]   # (x, y, r, z0, z1)
        self.person_visible = True
        self.history_s = float(history_s)
        self.t = None
        self.v = self.w = 0.0
        self.robot = [0.0, 0.0, 0.0]
        self.odom = [0.0, 0.0, 0.0]            # never reset: like the real /odom
        self.person_sim = None
        self.person = (0.0, 0.0, 0.0, 0.0)     # x, y, vx, vy
        self.phase = 0.0
        self.hist_t = []
        self.hist = []
        self.place_robot()

    def place_robot(self):
        dx, dy, dyaw = self.placement
        self.robot = [self.start[0] + dx, self.start[1] + dy, self.start[2] + dyaw]
        self.v = self.w = 0.0
        self.drive.vl = self.drive.vr = 0.0

    def set_person(self, sim):
        self.person_sim = sim

    def step(self, t):
        if self.t is None:
            self.t = t
        dt = min(max(t - self.t, 0.0), 0.1)
        self.t = t
        v, w = self.drive.step(t, dt)
        self.v, self.w = v, w
        x, y, yaw = self.robot
        ym = yaw + 0.5 * w * dt
        self.robot = [x + v * dt * math.cos(ym), y + v * dt * math.sin(ym), wrap(yaw + w * dt)]
        ox, oy, oyaw = self.odom
        vo, wo = v * self.odom_lin_scale, w * self.odom_yaw_scale
        om = oyaw + 0.5 * wo * dt
        self.odom = [ox + vo * dt * math.cos(om), oy + vo * dt * math.sin(om),
                     wrap(oyaw + wo * dt)]
        if self.person_sim is not None:
            self.person = tuple(float(q) for q in self.person_sim.state(t))
        sp = abs(self.person[2])
        self.phase += 2.0 * math.pi * 0.5 * (0.9 + 0.9 * sp) * dt if sp > 0.02 else 0.0
        self.hist_t.append(t)
        self.hist.append((self.robot[0], self.robot[1], self.robot[2], self.person[0],
                          self.person[1], self.phase, self.person[2]))
        if len(self.hist_t) > 4000:
            i = bisect.bisect_left(self.hist_t, t - self.history_s)
            del self.hist_t[:i]
            del self.hist[:i]

    def sample(self, times):
        ht = np.asarray(self.hist_t)
        h = np.asarray(self.hist)
        yaw = np.unwrap(h[:, 2])
        return {"rx": np.interp(times, ht, h[:, 0]), "ry": np.interp(times, ht, h[:, 1]),
                "ryaw": np.interp(times, ht, yaw), "px": np.interp(times, ht, h[:, 3]),
                "py": np.interp(times, ht, h[:, 4]), "phase": np.interp(times, ht, h[:, 5]),
                "pv": np.interp(times, ht, h[:, 6])}
