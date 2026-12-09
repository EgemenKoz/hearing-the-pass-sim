"""ROS-free LiDAR processing for the real robot: person position and wall pose from the RS-16.

Used by ``scripts/lidar_person_tracker.py`` (rospy wrapper) and unit-tested without ROS in
``tests/test_lidar.py``. Python 3.8 / numpy 1.17 compatible (runs on the Jetson Orin container).

Pipeline of one scan (``PersonTracker.process``):

1. ``cloud_to_xyz`` / ``scan_to_xyz``: sensor_msgs/PointCloud2 byte buffer (or LaserScan ranges)
   -> (N, 3) float array in the sensor frame; NaN / inf points are dropped.
2. ``sensor_to_base``: sensor frame -> ``base_link`` with the mounting from the config
   (``tracking.lidar_x / lidar_y / lidar_z / lidar_yaw``; optional ``lidar_pitch / lidar_roll``).
   ``base_link`` = robot footprint centre on the floor, x forward, y left, z = height above floor.
3. Height band ``tracking.z_min .. z_max``, range limit, and removal of the robot's own body
   (footprint ``robot.length x robot.width`` + ``self_margin``).
4. ``fit_walls``: both corridor walls are fitted as two parallel lines -> robot lateral position
   ``y`` and ``yaw`` in the corridor frame plus a quality score 0..1 (``WallFit``).
5. Points closer than ``tracking.wall_exclusion`` to a wall (and, when the robot x is known,
   outside the corridor's x range) are dropped; the rest is clustered (``cluster_xy``,
   grid single-linkage with ``tracking.cluster_tol``).
   Each candidate's body centre is computed by ``PersonTracker.body_centre`` (default: near
   surface along the sensor ray + ``person.radius``, so that the controller's person circle
   touches the measured surface; see ``TrackerParams.centre_method``).
6. ``select_person``: clusters with >= ``tracking.min_points`` points and at most
   ``tracking.max_cluster_width`` across are candidates; the person is the candidate nearest to
   the predicted track position (gating), or, without a track, the nearest candidate ahead of the
   robot inside the acquisition window (see ``TrackerParams``).

Frames and signs follow docs/INTERFACES.md section 1: corridor x along the walk, +y = the
participant's left, walls at y = +-corridor.width / 2. The robot pose in the corridor frame is
(x, y, yaw); a base_link point p maps to the corridor as R(yaw) p + (x, y).
"""
from __future__ import annotations

import math

import numpy as np

from .config import get

# sensor_msgs/PointField datatypes -> numpy type codes
POINTFIELD_DTYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}
FLOAT32 = 7


# --------------------------------------------------------------------------- parsing

def field_layout(fields):
    """``{name: (offset, datatype)}`` from PointCloud2 fields.

    ``fields`` is an iterable of sensor_msgs/PointField-like objects (``.name``, ``.offset``,
    ``.datatype``) or of tuples ``(name, offset, datatype[, count])``.
    """
    out = {}
    for f in fields:
        if isinstance(f, (tuple, list)):
            name, offset, datatype = f[0], f[1], f[2]
        else:
            name, offset, datatype = f.name, f.offset, f.datatype
        out[str(name)] = (int(offset), int(datatype))
    return out


def cloud_to_xyz(data, point_step, width, height=1, row_step=None, offsets=(0, 4, 8),
                 datatypes=FLOAT32, is_bigendian=False, keep_invalid=False):
    """Decode the x, y, z fields of a PointCloud2 byte buffer.

    ``data``: ``bytes`` (rospy gives ``msg.data`` as bytes) or any buffer; ``point_step``: bytes
    per point (includes padding and other fields such as intensity, ring, timestamp);
    ``width`` x ``height``: points per row x rows; ``row_step``: bytes per row (default
    ``width * point_step``); ``offsets``: byte offsets of x, y, z; ``datatypes``: one PointField
    datatype for all three or a tuple of three. Returns a float64 array (M, 3); rows with a
    non-finite coordinate are dropped unless ``keep_invalid``.
    """
    width, height, point_step = int(width), int(height), int(point_step)
    if isinstance(datatypes, int):
        datatypes = (datatypes, datatypes, datatypes)
    endian = ">" if is_bigendian else "<"
    formats = []
    for dt in datatypes:
        if int(dt) not in POINTFIELD_DTYPES:
            raise ValueError("unsupported PointField datatype %r" % (dt,))
        formats.append(endian + POINTFIELD_DTYPES[int(dt)])
    dtype = np.dtype({"names": ["x", "y", "z"], "formats": formats,
                      "offsets": [int(o) for o in offsets], "itemsize": point_step})
    n = width * height
    if n <= 0:
        return np.zeros((0, 3))
    row_step = width * point_step if row_step is None else int(row_step)
    buf = memoryview(data).cast("B") if not isinstance(data, (bytes, bytearray)) else data
    if row_step == width * point_step:
        if len(buf) < n * point_step:
            raise ValueError("PointCloud2 buffer too short: %d bytes for %d points of %d bytes"
                             % (len(buf), n, point_step))
        rec = np.frombuffer(buf, dtype=dtype, count=n)
    else:
        if row_step < width * point_step:
            raise ValueError("row_step %d < width * point_step %d" % (row_step, width * point_step))
        rows = [np.frombuffer(buf, dtype=dtype, count=width, offset=r * row_step)
                for r in range(height)]
        rec = np.concatenate(rows)
    xyz = np.empty((rec.shape[0], 3), dtype=np.float64)
    xyz[:, 0] = rec["x"]
    xyz[:, 1] = rec["y"]
    xyz[:, 2] = rec["z"]
    if not keep_invalid:
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
    return xyz


def pack_cloud(xyz, extra_fields=0, pad=0, dtype="<f4"):
    """Pack points into a PointCloud2-style buffer (for tests and tools).

    Layout per point: x, y, z, then ``extra_fields`` float32 values (e.g. intensity, filled with
    the point index), then ``pad`` zero bytes. Returns ``(bytes, point_step, offsets)``.
    """
    xyz = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
    n_float = 3 + int(extra_fields)
    names = ["f%d" % i for i in range(n_float)]
    point_step = 4 * n_float + int(pad)
    rec_dtype = np.dtype({"names": names, "formats": [dtype] * n_float,
                          "offsets": [4 * i for i in range(n_float)], "itemsize": point_step})
    rec = np.zeros(xyz.shape[0], dtype=rec_dtype)
    for i in range(3):
        rec[names[i]] = xyz[:, i]
    for i in range(3, n_float):
        rec[names[i]] = np.arange(xyz.shape[0], dtype=np.float64)
    return rec.tobytes(), point_step, (0, 4, 8)


def scan_to_xyz(ranges, angle_min, angle_increment, range_min=0.0, range_max=float("inf")):
    """sensor_msgs/LaserScan -> (M, 3) points in the scan frame (z = 0); invalid ranges dropped."""
    r = np.asarray(ranges, dtype=np.float64).ravel()
    a = float(angle_min) + float(angle_increment) * np.arange(r.shape[0])
    ok = np.isfinite(r) & (r >= float(range_min)) & (r <= float(range_max))
    r, a = r[ok], a[ok]
    return np.stack([r * np.cos(a), r * np.sin(a), np.zeros_like(r)], axis=1)


# --------------------------------------------------------------------------- transforms

class LidarMount(object):
    """Pose of the LiDAR in base_link: position (x, y, z above the floor) and yaw/pitch/roll."""

    def __init__(self, x=0.0, y=0.0, z=0.0, yaw=0.0, pitch=0.0, roll=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)
        self.yaw, self.pitch, self.roll = float(yaw), float(pitch), float(roll)

    @classmethod
    def from_config(cls, cfg):
        return cls(get(cfg, "tracking.lidar_x"), get(cfg, "tracking.lidar_y"),
                   get(cfg, "tracking.lidar_z"), get(cfg, "tracking.lidar_yaw"),
                   get(cfg, "tracking.lidar_pitch", 0.0), get(cfg, "tracking.lidar_roll", 0.0))

    def rotation(self):
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        cr, sr = math.cos(self.roll), math.sin(self.roll)
        rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
        return rz.dot(ry).dot(rx)

    def __repr__(self):
        return ("LidarMount(x=%.3f, y=%.3f, z=%.3f, yaw=%.4f, pitch=%.4f, roll=%.4f)"
                % (self.x, self.y, self.z, self.yaw, self.pitch, self.roll))


def sensor_to_base(xyz, mount):
    """Points (N, 3) in the LiDAR frame -> base_link (z = height above the floor)."""
    xyz = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
    return xyz.dot(mount.rotation().T) + np.array([mount.x, mount.y, mount.z])


def base_to_corridor(xy, robot_pose):
    """base_link (N, 2) -> corridor frame given the robot pose (x, y, yaw) in the corridor."""
    x, y, yaw = float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2])
    xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + c * xy[:, 0] - s * xy[:, 1], y + s * xy[:, 0] + c * xy[:, 1]], axis=1)


def corridor_to_base(xy, robot_pose):
    """Corridor frame (N, 2) -> base_link given the robot pose (x, y, yaw)."""
    x, y, yaw = float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2])
    xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
    dx, dy = xy[:, 0] - x, xy[:, 1] - y
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([c * dx + s * dy, -s * dx + c * dy], axis=1)


def height_band(xyz, z_min, z_max):
    """Boolean mask of points with z_min <= z <= z_max."""
    z = np.asarray(xyz)[:, 2]
    return (z >= float(z_min)) & (z <= float(z_max))


def outside_footprint(xy, length, width, margin=0.0):
    """Boolean mask of base_link points outside the robot rectangle grown by ``margin``."""
    xy = np.asarray(xy)
    return ~((np.abs(xy[:, 0]) <= length / 2.0 + margin) &
             (np.abs(xy[:, 1]) <= width / 2.0 + margin))


def lateral_in_corridor(xy, y_robot, yaw):
    """Corridor-frame y of base_link points for a robot at lateral position ``y_robot``, ``yaw``
    (the robot's x does not matter for y)."""
    xy = np.asarray(xy)
    return float(y_robot) + math.sin(yaw) * xy[:, 0] + math.cos(yaw) * xy[:, 1]


# --------------------------------------------------------------------------- clustering

def cluster_xy(xy, tol):
    """Euclidean clustering of 2-D points (grid single-linkage).

    Points are binned into square cells of side ``tol / 2``; two occupied cells are linked when
    their centroids are at most ``tol`` apart; clusters are the connected components. Returns
    ``(labels, n_clusters)`` with one int label per point (0..n_clusters-1). Deterministic:
    labels are numbered in order of the lowest cell key.
    """
    xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
    n = xy.shape[0]
    if n == 0:
        return np.zeros(0, dtype=np.int64), 0
    tol = float(tol)
    if tol <= 0:
        raise ValueError("cluster tolerance must be > 0")
    h = tol / 2.0
    cells = np.floor(xy / h).astype(np.int64)
    keys, inverse = np.unique(cells, axis=0, return_inverse=True)
    inverse = np.asarray(inverse).ravel()
    m = keys.shape[0]
    counts = np.bincount(inverse, minlength=m).astype(np.float64)
    cx = np.bincount(inverse, weights=xy[:, 0], minlength=m) / counts
    cy = np.bincount(inverse, weights=xy[:, 1], minlength=m) / counts
    key_list = [(int(a), int(b)) for a, b in keys.tolist()]
    index = dict((k, i) for i, k in enumerate(key_list))
    cxl, cyl = cx.tolist(), cy.tolist()
    tol2 = tol * tol
    cell_label = [-1] * m
    offsets = [(dx, dy) for dx in range(-2, 3) for dy in range(-2, 3) if dx or dy]
    n_clusters = 0
    for start in range(m):
        if cell_label[start] >= 0:
            continue
        cell_label[start] = n_clusters
        stack = [start]
        while stack:
            j = stack.pop()
            kx, ky = key_list[j]
            xj, yj = cxl[j], cyl[j]
            for dx, dy in offsets:
                nb = index.get((kx + dx, ky + dy))
                if nb is None or cell_label[nb] >= 0:
                    continue
                ex, ey = cxl[nb] - xj, cyl[nb] - yj
                if ex * ex + ey * ey <= tol2:
                    cell_label[nb] = n_clusters
                    stack.append(nb)
        n_clusters += 1
    labels = np.asarray(cell_label, dtype=np.int64)[inverse]
    return labels, n_clusters


def cluster_features(xyz, labels, n_clusters):
    """Per-cluster features: list of dicts with ``n, x, y`` (centroid), ``size`` (extent along
    the main axis), ``thickness`` (extent across it), ``z_min, z_max``, ``range`` (centroid
    distance from base_link origin), ``index`` (label)."""
    xyz = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
    out = []
    order = np.argsort(labels, kind="mergesort")
    sorted_labels = labels[order]
    bounds = np.searchsorted(sorted_labels, np.arange(n_clusters + 1))
    for k in range(n_clusters):
        idx = order[bounds[k]:bounds[k + 1]]
        if idx.size == 0:
            continue
        p = xyz[idx]
        c = p[:, :2].mean(axis=0)
        size, thick = _extent(p[:, :2] - c)
        out.append({"index": k, "n": int(idx.size), "x": float(c[0]), "y": float(c[1]),
                    "size": size, "thickness": thick,
                    "z_min": float(p[:, 2].min()), "z_max": float(p[:, 2].max()),
                    "range": float(math.hypot(c[0], c[1]))})
    return out


def _extent(d):
    """Extent of centred 2-D points along their main axis and across it."""
    if d.shape[0] < 2:
        return 0.0, 0.0
    cov = d.T.dot(d)
    w, v = np.linalg.eigh(cov)
    major = v[:, int(np.argmax(w))]
    minor = np.array([-major[1], major[0]])
    a, b = d.dot(major), d.dot(minor)
    return float(a.max() - a.min()), float(b.max() - b.min())


# --------------------------------------------------------------------------- wall fit

class WallFit(object):
    """Result of ``fit_walls``: robot ``y`` and ``yaw`` in the corridor frame, ``quality`` 0..1,
    measured corridor ``width`` (None with one wall), inlier counts, residual ``rms`` (m) and
    the parallelism error ``angle_diff`` (rad) between the two separately fitted walls."""

    def __init__(self, ok, y=None, yaw=None, quality=0.0, width=None, n_left=0, n_right=0,
                 rms=None, angle_diff=None, reason=""):
        self.ok = bool(ok)
        self.y, self.yaw, self.quality = y, yaw, float(quality)
        self.width, self.n_left, self.n_right = width, int(n_left), int(n_right)
        self.rms, self.angle_diff, self.reason = rms, angle_diff, reason

    def as_dict(self):
        return dict(ok=self.ok, y=self.y, yaw=self.yaw, quality=self.quality, width=self.width,
                    n_left=self.n_left, n_right=self.n_right, rms=self.rms,
                    angle_diff=self.angle_diff, reason=self.reason)

    def __repr__(self):
        if not self.ok:
            return "WallFit(ok=False, reason=%r)" % self.reason
        return ("WallFit(y=%+.3f, yaw=%+.2fdeg, q=%.2f, width=%s, nL=%d, nR=%d)"
                % (self.y, math.degrees(self.yaw), self.quality,
                   "-" if self.width is None else "%.3f" % self.width, self.n_left, self.n_right))


def _main_direction(groups):
    """Common direction angle (rad, in (-pi/2, pi/2]) of several centred point groups."""
    cov = np.zeros((2, 2))
    for g in groups:
        if g.shape[0]:
            d = g - g.mean(axis=0)
            cov += d.T.dot(d)
    w, v = np.linalg.eigh(cov)
    d = v[:, int(np.argmax(w))]
    if d[0] < 0 or (d[0] == 0 and d[1] < 0):
        d = -d
    return math.atan2(d[1], d[0])


def dominant_surface(d, half_width):
    """Densest band of width ``2 * half_width`` in the 1-D offsets ``d`` (one wall's points along
    the wall normal). Returns ``(centre, mask)``: mean offset of the points in that band and the
    inlier mask. Real corridor walls have door recesses, pillars and skirting (steps of 5-20 cm,
    measured 2026-12-09); a least-squares line through all of them has an rms of ~5 cm, while
    each flat stretch is ~1 cm. Fitting the dominant flat surface keeps the fit sharp."""
    d = np.asarray(d, dtype=np.float64)
    if d.shape[0] == 0:
        return 0.0, np.zeros(0, dtype=bool)
    s = np.sort(d)
    hi = np.searchsorted(s, s + 2.0 * half_width, side="right")
    i = int(np.argmax(hi - np.arange(s.shape[0])))
    lo_v, hi_v = s[i], s[hi[i] - 1]
    c = float(s[i:hi[i]].mean())
    # centre the band on the dense stretch, keep everything within half_width of it
    mask = np.abs(d - c) <= max(half_width, (hi_v - lo_v) / 2.0)
    return float(d[mask].mean()), mask


def surface_candidates(d, half_width, min_points, k=3):
    """Up to ``k`` flat-surface candidates of one wall: the densest bands of width
    ``2 * half_width`` in the offsets ``d``, each band removed before the next is searched.
    Returns a list of boolean inlier masks (each with >= ``min_points`` points)."""
    d = np.asarray(d, dtype=np.float64)
    free = np.ones(d.shape[0], dtype=bool)
    out = []
    for _ in range(int(k)):
        if free.sum() < min_points:
            break
        c, m_free = dominant_surface(d[free], half_width)
        mask = np.zeros(d.shape[0], dtype=bool)
        mask[np.nonzero(free)[0][m_free]] = True
        if mask.sum() < min_points:
            break
        out.append(mask)
        free &= np.abs(d - c) > 2.0 * half_width
    return out


def _wall_extent(g, phi):
    """Length of a wall point group along the wall direction ``phi`` (m)."""
    if g.shape[0] < 2:
        return 0.0
    t = g[:, 0] * math.cos(phi) + g[:, 1] * math.sin(phi)
    return float(t.max() - t.min())


def initial_wall_guess(xy, corridor_width, yaw_search=math.radians(20.0),
                       yaw_step=math.radians(1.0), bin_size=0.02):
    """Global start pose (y, yaw) for ``fit_walls`` without a prior.

    For each candidate yaw in [-yaw_search, yaw_search] the points' lateral coordinate
    ``sin(yaw) x + cos(yaw) y`` (corridor y relative to the robot) is histogrammed; the score of a
    wall pair is the count near a lateral value u plus the count near u + W. The best (yaw, u)
    gives y = -(u + W/2). Returns None when there are no points.
    """
    xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
    if xy.shape[0] == 0:
        return None
    W = float(corridor_width)
    shift = int(round(W / bin_size))
    best = None
    n_yaw = int(round(yaw_search / yaw_step))
    for k in range(-n_yaw, n_yaw + 1):
        yaw = k * yaw_step
        u = math.sin(yaw) * xy[:, 0] + math.cos(yaw) * xy[:, 1]
        lo = math.floor(u.min() / bin_size) - 2
        idx = np.floor(u / bin_size).astype(np.int64) - lo
        h = np.bincount(idx, minlength=int(idx.max()) + 3 + shift).astype(np.float64)
        hs = h.copy()                                     # 3-bin smoothing (+-2 cm)
        hs[1:] += h[:-1]
        hs[:-1] += h[1:]
        if hs.shape[0] <= shift:
            continue
        pair = hs[:-shift] + hs[shift:]
        j = int(np.argmax(pair))
        score = float(pair[j])
        if best is None or score > best[0]:
            u_right = (j + lo + 0.5) * bin_size
            best = (score, -(u_right + W / 2.0), yaw)
    if best is None:
        return None
    return best[1], best[2]


def anchor_wall_guess(xy, corridor_width, side="left", yaw_search=math.radians(20.0),
                      yaw_step=math.radians(1.0), bin_size=0.02, u_min=0.15, u_max=2.0):
    """Start pose (y, yaw) from ONE wall: for each candidate yaw the lateral coordinate
    ``u = sin(yaw) x + cos(yaw) y`` of the points on that side of the robot (|u| in
    [u_min, u_max]) is histogrammed; the densest line gives y = W/2 - u (left) or -W/2 - u
    (right). None without points on that side."""
    xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
    half = float(corridor_width) / 2.0
    sgn = 1.0 if side == "left" else -1.0
    best = None
    n_yaw = int(round(yaw_search / yaw_step))
    for k in range(-n_yaw, n_yaw + 1):
        yaw = k * yaw_step
        u = sgn * (math.sin(yaw) * xy[:, 0] + math.cos(yaw) * xy[:, 1])
        u = u[(u >= u_min) & (u <= u_max)]
        if u.shape[0] == 0:
            continue
        idx = np.floor((u - u_min) / bin_size).astype(np.int64)
        h = np.bincount(idx).astype(np.float64)
        hs = h.copy()
        hs[1:] += h[:-1]
        hs[:-1] += h[1:]
        j = int(np.argmax(hs))
        if best is None or hs[j] > best[0]:
            u_w = sgn * (u_min + (j + 0.5) * bin_size)
            best = (float(hs[j]), sgn * half - u_w, yaw)
    if best is None:
        return None
    return best[1], best[2]


def fit_walls(xy, corridor_width, prior=None, hint_y=0.0, band=0.30, min_band=0.06,
              x_range=(-4.0, 4.0), min_wall_points=30, iterations=4, rms_scale=0.05,
              width_tol=0.15, angle_tol=math.radians(5.0), yaw_search=math.radians(20.0),
              max_points=4000, surface_band=0.025, anchor=None, wide_tol=0.12):
    """Fit both corridor walls as two parallel lines in base_link.

    ``xy``: base_link points (N, 2) (height-filtered). The walls are the lines y = +-W/2 of the
    corridor frame. Start pose: ``prior = (y, yaw)`` if given, otherwise a global search
    (``initial_wall_guess``: |yaw| <= ``yaw_search``, any y). Points within ``band`` of the
    predicted walls and with base_link x in ``x_range`` are used; the band then shrinks to
    ``max(3 * rms, min_band)`` around the fit. With only one wall visible the side is ambiguous:
    the hypothesis (left or right wall) giving the y closest to ``hint_y`` is used.

    Each wall is fitted to its dominant flat surface (``dominant_surface``: the densest stretch
    of width ``2 * surface_band`` along the normal); recesses and protrusions are outliers.
    ``n_left`` / ``n_right`` count the inliers.

    Returns ``WallFit``: ``yaw = -phi`` where phi is the walls' direction in base_link
    (|yaw| < 90 deg assumed), ``y = -(o_L + o_R) / 2`` with o_L, o_R the signed offsets of the two
    lines along their left normal (independent of the nominal width); with only one wall,
    ``y = W/2 - o_L`` or ``-W/2 - o_R``. Quality = product of point-count, residual, width and
    parallelism scores (one wall: x 0.5).

    ``anchor`` "left" / "right": ONLY that wall is used (it is flat and continuous; the other
    side is a window side with a pillar, sills, radiators and a deeper wall between them that
    gave 4-5 lines at different heights on the robot, 2026-12-09). Start pose from
    ``anchor_wall_guess``, y = W/2 - o_L (left), no width / parallel terms (q_w = 1).
    ``wide_tol`` is only used by the two-wall pair choice of anchor-less fits.
    """
    if anchor not in (None, "left", "right"):
        raise ValueError("anchor must be None, 'left' or 'right', got %r" % (anchor,))
    xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
    half = float(corridor_width) / 2.0
    sel_x = (xy[:, 0] >= x_range[0]) & (xy[:, 0] <= x_range[1])
    pts = xy[sel_x]
    if pts.shape[0] == 0:
        return WallFit(False, reason="no points")
    if max_points and pts.shape[0] > max_points:          # deterministic thinning (speed)
        pts = pts[::int(math.ceil(pts.shape[0] / float(max_points)))]
    if prior is None and anchor:
        guess = anchor_wall_guess(pts, corridor_width, anchor, yaw_search=yaw_search)
        if guess is None:
            return WallFit(False, reason="no %s wall found" % anchor)
        y_est, yaw_est = guess
    elif prior is None:
        guess = initial_wall_guess(pts, corridor_width, yaw_search=yaw_search)
        if guess is None:
            return WallFit(False, reason="no wall pair found")
        y_est, yaw_est = guess
    else:
        y_est, yaw_est = float(prior[0]), float(prior[1])
    cur_band = float(band)
    res = None
    for _ in range(max(1, int(iterations))):
        Y = lateral_in_corridor(pts, y_est, yaw_est)
        left = pts[np.abs(Y - half) <= cur_band]
        right = pts[np.abs(Y + half) <= cur_band]
        if anchor == "left":
            right = right[:0]
        elif anchor == "right":
            left = left[:0]
        has_l = left.shape[0] >= min_wall_points
        has_r = right.shape[0] >= min_wall_points
        if not (has_l or has_r):
            return WallFit(False, n_left=left.shape[0], n_right=right.shape[0],
                           reason="too few wall points")
        groups = [g for g, ok in ((left, has_l), (right, has_r)) if ok]
        phi = _main_direction(groups)
        nrm = np.array([-math.sin(phi), math.cos(phi)])
        if surface_band:
            # each wall: up to 3 flat-surface candidates; with both walls the PAIR is chosen
            # whose width matches the corridor and that spans the longest stretch (a near door
            # recess or pillar is dense but short; per-wall densest picks flipped between two
            # surfaces from scan to scan on the robot, 2026-12-09)
            cl = surface_candidates(left.dot(nrm), surface_band, min_wall_points) if has_l else []
            cr = surface_candidates(right.dot(nrm), surface_band, min_wall_points) if has_r else []
            if cl and cr:
                best = None
                for ml in cl:
                    for mr in cr:
                        w_pair = float(left[ml].dot(nrm).mean() - right[mr].dot(nrm).mean())
                        f_w = _width_score(w_pair, 2.0 * half, width_tol,
                                           wide_tol if anchor else 0.0)
                        score = f_w * (_wall_extent(left[ml], phi) + _wall_extent(right[mr], phi))
                        if best is None or score > best[0]:
                            best = (score, ml, mr)
                left, right = left[best[1]], right[best[2]]
            elif cl:
                left = left[max(cl, key=lambda m: _wall_extent(left[m], phi))]
            elif cr:
                right = right[max(cr, key=lambda m: _wall_extent(right[m], phi))]
            has_l = bool(cl) and left.shape[0] >= min_wall_points
            has_r = bool(cr) and right.shape[0] >= min_wall_points
            if not (has_l or has_r):
                return WallFit(False, n_left=left.shape[0], n_right=right.shape[0],
                               reason="too few wall points on a flat surface")
            groups = [g for g, ok in ((left, has_l), (right, has_r)) if ok]
            phi = _main_direction(groups)
            nrm = np.array([-math.sin(phi), math.cos(phi)])
        o_l = float(left.dot(nrm).mean()) if has_l else None
        o_r = float(right.dot(nrm).mean()) if has_r else None
        if has_l and has_r and anchor == "left":
            y_new = half - o_l
        elif has_l and has_r and anchor == "right":
            y_new = -half - o_r
        elif has_l and has_r:
            y_new = -(o_l + o_r) / 2.0
        elif has_l:
            y_new = half - o_l
        else:
            y_new = -half - o_r
        resid = []
        if has_l:
            resid.append(left.dot(nrm) - o_l)
        if has_r:
            resid.append(right.dot(nrm) - o_r)
        r = np.concatenate(resid)
        rms = float(math.sqrt(np.mean(r * r)))
        y_est, yaw_est = y_new, -phi
        res = (has_l, has_r, left, right, o_l, o_r, rms)
        cur_band = max(3.0 * rms, float(min_band))
    has_l, has_r, left, right, o_l, o_r, rms = res
    if has_l != has_r and not anchor:
        # one line only: decide which wall it is from hint_y
        line = left if has_l else right
        o = o_l if has_l else o_r
        y_as_left, y_as_right = half - o, -half - o
        if abs(y_as_left - float(hint_y)) <= abs(y_as_right - float(hint_y)):
            has_l, has_r, left, right, y_est = True, False, line, right[:0], y_as_left
        else:
            has_l, has_r, left, right, y_est = False, True, left[:0], line, y_as_right
    q_n = min(left.shape[0] if has_l else 10 ** 9, right.shape[0] if has_r else 10 ** 9)
    q_n = min(1.0, q_n / float(2 * min_wall_points))
    q_rms = max(0.0, 1.0 - rms / float(rms_scale))
    width = None
    angle_diff = None
    if has_l and has_r:
        width = o_l - o_r
        q_w = _width_score(width, 2.0 * half, width_tol, wide_tol if anchor else 0.0)
        angle_diff = abs(_angle_wrap_half(_main_direction([left]) - _main_direction([right])))
        q_par = max(0.0, 1.0 - angle_diff / float(angle_tol))
    else:
        q_w, q_par = 0.5, 1.0
        if (anchor == "left" and has_l) or (anchor == "right" and has_r):
            q_w = 1.0
    quality = q_n * q_rms * q_w * q_par
    return WallFit(True, y=y_est, yaw=yaw_est, quality=quality, width=width,
                   n_left=left.shape[0] if has_l else 0, n_right=right.shape[0] if has_r else 0,
                   rms=rms, angle_diff=angle_diff)


def _width_score(width, nominal, tol, wide_extra=0.0):
    """1 at the nominal width, falling to 0 at ``tol`` off; up to ``wide_extra`` WIDER than
    nominal counts as nominal (anchor mode)."""
    d = width - nominal
    if d > 0.0:
        d = max(0.0, d - wide_extra)
    return max(0.0, 1.0 - abs(d) / float(tol))


def _angle_wrap_half(a):
    """Wrap a line-direction difference to (-pi/2, pi/2]."""
    while a > math.pi / 2:
        a -= math.pi
    while a <= -math.pi / 2:
        a += math.pi
    return a


# --------------------------------------------------------------------------- tracker

def path_yaw_search(cfg, extra=math.radians(10.0), minimum=math.radians(20.0)):
    """Yaw range (rad) for the global wall search: the largest heading of the pre-defined pass
    path (min-jerk shift / return: slope 1.875 * offset / (v_robot * duration)) + ``extra``
    (follower overshoot), at least ``minimum``."""
    v = float(get(cfg, "robot.v_robot"))
    T = min(float(get(cfg, "robot.shift_duration")), float(get(cfg, "robot.return_duration")))
    off = abs(float(get(cfg, "robot.offset")))
    if v <= 0 or T <= 0:
        return max(minimum, math.radians(60.0))
    head = math.atan(1.875 * off / (v * T))
    return min(max(minimum, head + extra), math.radians(80.0))


class TrackerParams(object):
    """All tracker settings. ``from_config`` reads ``tracking.*``, ``corridor.*``, ``robot.*``,
    ``person.radius`` and ``trigger.start_trigger_x``; keyword arguments override anything
    (the ROS node passes its private params here).

    Settings that are not in config/experiment.yaml (defaults in brackets):

    - ``max_range`` [12.0 m]: ignore points farther than this from the robot.
    - ``self_margin`` [0.05 m]: grow the robot footprint by this when removing self hits.
    - ``min_cluster_size`` [0.05 m]: smaller clusters are noise.
    - ``min_height_span`` [0.0 m]: minimum z extent of a person cluster (0 = off).
    - ``centre_method`` [``surface``]: how the published person *centre* is obtained from the
      cluster. The LiDAR only sees the side of the body that faces it, so the raw cluster
      centroid lies ~0.2 m in front of the body centre (towards the sensor). The pass controller
      treats ``/person_pose`` as the centre of a circle of ``person.radius``, so publishing the
      raw centroid counts the body twice (surface bias + radius) and puts a participant who has
      moved over by 0.15-0.25 m into the side protected zone (false safety stop that depends on
      B1). Methods (``body_centre``):

      * ``surface``: centre = near surface of the cluster along the sensor ray + ``person.radius``
        (the near surface is the ``near_percentile`` of the points' depth along the ray). The
        controller's circle then touches the measured near surface exactly, whatever the body
        shape; for a cylinder of ``person.radius`` the centre is exact.
      * ``offset``: centroid moved ``centre_offset`` away from the sensor along the ray
        (calibrated value; default when ``tracking.person_centre_offset`` is in the config or
        ``centre_offset`` is passed without ``centre_method``).
      * ``centroid``: raw centroid (diagnostics only; biased towards the sensor).

      Also read from ``tracking.person_centre_method`` if that key exists.
    - ``centre_offset`` [0.0 m]: offset for ``centre_method = offset`` (also read from
      ``tracking.person_centre_offset`` if that key exists).
    - ``near_percentile`` [10.0]: percentile (0-100) of the depth along the ray used as the near
      surface by ``surface`` (robust against single noisy points; lower = more conservative).
    - ``gate_radius`` [0.6 m]: a new cluster continues the track if it is within this of the
      predicted position (+ ``gate_growth`` * time since the last match).
    - ``ambiguity_margin`` [0.2 m]: when a second candidate inside the gate is within this of
      the best one's distance to the prediction, the scan is not used for the track (no
      estimate is published; it coasts and is dropped after ``max_coast_s``), instead of
      possibly switching to a bin, a door frame or a second person.
    - ``max_jump_away`` [0.35 m]: a track update whose range from the robot is more than this
      beyond the predicted range is rejected (coast). A jump AWAY from the robot is the
      dangerous identity switch (the robot would believe the participant further ahead than
      they are); a jump towards the robot only makes the safety layer stop earlier.
    - ``wall_yaw_search`` [20 deg; ``from_config``: the pass path's largest heading + 10 deg,
      at least 20 deg] (rad): yaw range of the global wall search; must exceed every heading
      the robot reaches on the shift / return.
    - ``gate_growth`` [1.0 m/s], ``max_coast_s`` [1.0 s]: drop the track after this long unmatched.
    - ``acquire_max_range`` [4.0 m]: a new track only starts on a cluster ahead of the robot
      (base_link x > 0) and nearer than this.
    - ``acquire_x_margin`` [0.5 m]: when the robot pose is known, a new track only starts on a
      cluster with corridor x <= ``trigger.start_trigger_x`` + this (the participant starts at the
      start line; people beyond the goal are never acquired).
    - ``wall_q_min`` [0.5]: a wall fit below this quality is not used / not published.
    - ``wall_x_range`` [4.0 m]: wall points used within |base_link x| <= this.
    - ``wall_band`` [0.30 m]: initial search band around the predicted walls.
    - ``min_wall_points`` [30]: per wall.
    - ``pose_max_age_s`` [0.5 s]: an external robot pose older than this is ignored.
    """

    CENTRE_METHODS = ("surface", "offset", "centroid")

    DEFAULTS = dict(max_range=12.0, self_margin=0.05, min_cluster_size=0.05,
                    min_height_span=0.0, centre_method="surface", centre_offset=0.0,
                    near_percentile=10.0, gate_radius=0.6, gate_growth=1.0,
                    max_coast_s=1.0, acquire_max_range=4.0, acquire_x_margin=0.5,
                    wall_q_min=0.5, wall_x_range=4.0, wall_band=0.30, min_wall_points=30,
                    pose_max_age_s=0.5, ambiguity_margin=0.2, max_jump_away=0.35,
                    wall_yaw_search=math.radians(20.0))

    def __init__(self, **kw):
        self.corridor_width = float(kw.pop("corridor_width"))
        self.corridor_x_min = kw.pop("corridor_x_min", None)
        self.corridor_x_max = kw.pop("corridor_x_max", None)
        self.robot_length = float(kw.pop("robot_length"))
        self.robot_width = float(kw.pop("robot_width"))
        self.person_radius = float(kw.pop("person_radius"))
        self.start_trigger_x = float(kw.pop("start_trigger_x"))
        self.mount = kw.pop("mount", None) or LidarMount()
        self.z_min = float(kw.pop("z_min"))
        self.z_max = float(kw.pop("z_max"))
        self.cluster_tol = float(kw.pop("cluster_tol"))
        self.min_points = int(kw.pop("min_points"))
        self.max_cluster_width = float(kw.pop("max_cluster_width"))
        self.wall_exclusion = float(kw.pop("wall_exclusion"))
        self.wall_fit = bool(kw.pop("wall_fit", True))
        self.wall_anchor = kw.pop("wall_anchor", None) or None
        for k, v in self.DEFAULTS.items():
            setattr(self, k, type(v)(kw.pop(k, v)))
        if kw:
            raise ValueError("unknown tracker parameter(s): %s" % ", ".join(sorted(kw)))
        if self.centre_method not in self.CENTRE_METHODS:
            raise ValueError("centre_method must be one of %s, not %r"
                             % ("/".join(self.CENTRE_METHODS), self.centre_method))
        if not 0.0 <= self.near_percentile <= 100.0:
            raise ValueError("near_percentile must be in 0..100")
        if self.person_radius < 0.0:
            raise ValueError("person_radius must be >= 0")

    @classmethod
    def from_config(cls, cfg, **overrides):
        behind = float(get(cfg, "corridor.behind"))
        length = float(get(cfg, "corridor.length"))
        kw = dict(corridor_width=get(cfg, "corridor.width"),
                  corridor_x_min=-behind, corridor_x_max=length - behind,
                  robot_length=get(cfg, "robot.length"), robot_width=get(cfg, "robot.width"),
                  start_trigger_x=get(cfg, "trigger.start_trigger_x"),
                  mount=LidarMount.from_config(cfg),
                  z_min=get(cfg, "tracking.z_min"), z_max=get(cfg, "tracking.z_max"),
                  cluster_tol=get(cfg, "tracking.cluster_tol"),
                  min_points=get(cfg, "tracking.min_points"),
                  max_cluster_width=get(cfg, "tracking.max_cluster_width"),
                  wall_exclusion=get(cfg, "tracking.wall_exclusion"),
                  wall_fit=get(cfg, "tracking.wall_fit"),
                  person_radius=get(cfg, "person.radius"))
        offset = get(cfg, "tracking.person_centre_offset", None)
        if offset is not None:
            kw["centre_offset"] = offset
            kw["centre_method"] = "offset"            # a calibrated offset is meant to be used
        method = get(cfg, "tracking.person_centre_method", None)
        if method is not None:
            kw["centre_method"] = method
        if "centre_offset" in overrides and "centre_method" not in overrides:
            kw["centre_method"] = "offset"            # e.g. _centre_offset:=0.15 in the dry run
        kw["wall_yaw_search"] = path_yaw_search(cfg)
        anchor = get(cfg, "tracking.wall_anchor", None)
        kw["wall_anchor"] = None if anchor in (None, "", "none", "both") else str(anchor)
        kw.update(overrides)
        return cls(**kw)

    def as_dict(self):
        d = dict(self.__dict__)
        d["mount"] = repr(self.mount)
        return d


class PersonTracker(object):
    """Person position (base_link) and wall pose from one LiDAR scan at a time.

    ``process(xyz_sensor, stamp, robot_pose=None, robot_pose_age=0.0)`` returns a dict:

    - ``person``: ``(x, y)`` of the person centre in base_link (``centre_method``; not the raw
      cluster centroid, which is in ``person_info["x"], ["y"]``), or None (no measurement:
      nothing is published; the controller's age check then handles it);
    - ``person_info``: the selected cluster's features + ``how`` (``track`` / ``acquire``);
    - ``wall``: ``WallFit`` (``wall.ok and wall.quality >= wall_q_min`` -> publish);
    - ``bounds``: which lateral pose was used for the wall exclusion
      (``wall`` / ``pose`` / ``last_wall`` / ``nominal``);
    - counts ``n_in``, ``n_band``, ``n_kept``, ``n_clusters``, ``n_candidates``.

    ``robot_pose``: (x, y, yaw) in the corridor frame (e.g. from /hri/state) or None.
    """

    def __init__(self, params):
        self.p = params
        self.track = None          # dict(x, y, vx, vy, t)
        self.last_wall = None      # (WallFit, stamp)

    def reset_track(self):
        self.track = None

    # ------------------------------------------------------------------ steps
    def _usable_pose(self, robot_pose, robot_pose_age):
        if robot_pose is None:
            return None
        if robot_pose_age is not None and robot_pose_age > self.p.pose_max_age_s:
            return None
        if any(v is None for v in robot_pose[:3]):
            return None
        return (float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2]))

    def preprocess(self, xyz_sensor):
        """Sensor points -> base_link points (M, 3) inside the height band, range and outside
        the robot footprint. Returns (points, n_in)."""
        p = self.p
        xyz = sensor_to_base(xyz_sensor, p.mount)
        n_in = xyz.shape[0]
        keep = height_band(xyz, p.z_min, p.z_max)
        keep &= (xyz[:, 0] ** 2 + xyz[:, 1] ** 2) <= p.max_range ** 2
        keep &= outside_footprint(xyz[:, :2], p.robot_length, p.robot_width, p.self_margin)
        return xyz[keep], n_in

    def process(self, xyz_sensor, stamp, robot_pose=None, robot_pose_age=0.0, reacquire=False):
        """One scan (see the class docstring). ``reacquire=True`` drops the track first, so the
        person is acquired afresh (the node does this between trials: the start-placement check
        must see the participant on the start line, not whatever the track was last locked on)."""
        p = self.p
        stamp = float(stamp)
        if reacquire:
            self.track = None
        pose = self._usable_pose(robot_pose, robot_pose_age)
        pts, n_in = self.preprocess(xyz_sensor)
        out = {"stamp": stamp, "person": None, "person_info": None, "wall": None,
               "bounds": "nominal", "n_in": n_in, "n_band": int(pts.shape[0]), "n_kept": 0,
               "n_clusters": 0, "n_candidates": 0, "track_reject": None}

        # wall fit -----------------------------------------------------------
        wall = None
        if p.wall_fit and pts.shape[0]:
            # global start (no prior): robust when the robot is at the pass offset or the
            # odometry pose is off; the prior-free fit is what makes it a correction
            if pose is not None:
                hint_y = pose[1]
            elif self.last_wall is not None and stamp - self.last_wall[1] <= p.max_coast_s:
                hint_y = self.last_wall[0].y
            else:
                hint_y = 0.0
            wall = fit_walls(pts[:, :2], p.corridor_width, prior=None, hint_y=hint_y,
                             anchor=p.wall_anchor,
                             band=p.wall_band, x_range=(-p.wall_x_range, p.wall_x_range),
                             min_wall_points=p.min_wall_points, yaw_search=p.wall_yaw_search)
            out["wall"] = wall
        wall_good = wall is not None and wall.ok and wall.quality >= p.wall_q_min
        if wall_good:
            self.last_wall = (wall, stamp)

        # lateral bounds for wall exclusion ------------------------------------
        if wall_good:
            lat = (wall.y, wall.yaw)
            out["bounds"] = "wall"
        elif pose is not None:
            lat = (pose[1], pose[2])
            out["bounds"] = "pose"
        elif self.last_wall is not None and stamp - self.last_wall[1] <= p.max_coast_s:
            lat = (self.last_wall[0].y, self.last_wall[0].yaw)
            out["bounds"] = "last_wall"
        else:
            lat = (0.0, 0.0)
            out["bounds"] = "nominal"
        if pts.shape[0] == 0:
            self._coast(stamp)
            return out
        Y = lateral_in_corridor(pts[:, :2], lat[0], lat[1])
        keep = np.abs(Y) <= p.corridor_width / 2.0 - p.wall_exclusion
        if pose is not None and p.corridor_x_min is not None and p.corridor_x_max is not None:
            X = base_to_corridor(pts[:, :2], (pose[0], lat[0], lat[1]))[:, 0]
            keep &= (X >= float(p.corridor_x_min)) & (X <= float(p.corridor_x_max))
        kept = pts[keep]
        out["n_kept"] = int(kept.shape[0])
        if kept.shape[0] == 0:
            self._coast(stamp)
            return out

        # clusters -> candidates -> person ----------------------------------
        labels, n_cl = cluster_xy(kept[:, :2], p.cluster_tol)
        out["n_clusters"] = n_cl
        feats = cluster_features(kept, labels, n_cl)
        cands = [f for f in feats if self.is_candidate(f)]
        out["n_candidates"] = len(cands)
        for f in cands:
            f["cx"], f["cy"] = self.body_centre(f["x"], f["y"], kept[labels == f["index"], :2])
        reject = []
        sel = select_person(cands, self.track, stamp, p, pose, lat, reject=reject)
        if sel is None:
            out["track_reject"] = reject[0] if reject else None
            self._coast(stamp)
            return out
        f, how = sel
        self._update(f["cx"], f["cy"], stamp)
        info = dict(f)
        info["how"] = how
        info["centre_method"] = p.centre_method
        out["person"] = (f["cx"], f["cy"])
        out["person_info"] = info
        return out

    def is_candidate(self, f):
        p = self.p
        if f["n"] < p.min_points:
            return False
        if f["size"] > p.max_cluster_width or f["size"] < p.min_cluster_size:
            return False
        if p.min_height_span > 0 and (f["z_max"] - f["z_min"]) < p.min_height_span:
            return False
        return True

    def body_centre(self, x, y, pts_xy=None):
        """Cluster centroid ``(x, y)`` (+ the cluster's base_link points ``pts_xy`` (N, 2)) ->
        person centre in base_link, by ``centre_method`` (see ``TrackerParams``).

        The correction is along the ray from the sensor (``mount.x, mount.y``) through the
        centroid; the lateral position across that ray stays the centroid's.
        """
        p = self.p
        if p.centre_method == "centroid":
            return x, y
        sx, sy = p.mount.x, p.mount.y
        dx, dy = x - sx, y - sy
        r = math.hypot(dx, dy)
        if r < 1e-6:
            return x, y
        ux, uy = dx / r, dy / r
        if p.centre_method == "offset" or pts_xy is None or len(pts_xy) == 0:
            off = p.centre_offset if p.centre_method == "offset" else self._fallback_offset()
            return x + off * ux, y + off * uy
        pts_xy = np.asarray(pts_xy, dtype=np.float64).reshape(-1, 2)
        depth = (pts_xy[:, 0] - sx) * ux + (pts_xy[:, 1] - sy) * uy
        near = float(np.percentile(depth, p.near_percentile))
        dist = near + p.person_radius
        return sx + dist * ux, sy + dist * uy

    def _fallback_offset(self):
        """Centroid -> centre offset for ``surface`` when no points are given: the centroid of
        the visible half of a cylinder sampled evenly in azimuth lies ~pi/4 * radius in front of
        its centre."""
        return math.pi / 4.0 * self.p.person_radius

    def select(self, cands, stamp, pose=None, lat=(0.0, 0.0)):
        """Pick the person among candidate clusters (see ``select_person``)."""
        return select_person(cands, self.track, stamp, self.p, pose, lat)

    def _update(self, x, y, stamp):
        t = self.track
        if t is None or stamp <= t["t"]:
            self.track = {"x": x, "y": y, "vx": 0.0, "vy": 0.0, "t": stamp, "t_match": stamp}
            return
        dt = stamp - t["t"]
        # alpha-beta filter on the relative velocity (only used for gating)
        px, py = t["x"] + t["vx"] * dt, t["y"] + t["vy"] * dt
        beta = 0.3
        vx = t["vx"] + beta * (x - px) / dt
        vy = t["vy"] + beta * (y - py) / dt
        lim = 3.0
        self.track = {"x": x, "y": y, "vx": max(-lim, min(lim, vx)),
                      "vy": max(-lim, min(lim, vy)), "t": stamp, "t_match": stamp}

    def _coast(self, stamp):
        if self.track is not None and stamp - self.track["t_match"] > self.p.max_coast_s:
            self.track = None


def select_person(cands, track, stamp, params, pose=None, lat=(0.0, 0.0), reject=None):
    """Choose the person among candidate clusters.

    With a live track (matched within ``max_coast_s``): the candidate nearest to the predicted
    position, if within ``gate_radius + gate_growth * (stamp - last match)``; otherwise None.
    No update either (None; ``reject`` list gets the reason) when the match is ambiguous (a
    second candidate in the gate within ``ambiguity_margin`` of the best distance:
    ``"ambiguous"``) or jumps AWAY from the robot by more than ``max_jump_away`` beyond the
    predicted range (``"jump_away"``): the track then coasts, nothing is published, and the
    controller's stale / lost checks stop the robot rather than following a wrong object.
    Without a track: the nearest candidate ahead of the robot (base_link x > 0) within
    ``acquire_max_range`` and, when the robot pose is known, with corridor x <=
    ``start_trigger_x + acquire_x_margin``. Candidates use ``cx, cy`` (body centre) when present.
    Returns ``(candidate, "track" | "acquire")`` or None.
    """
    if not cands:
        return None
    p = params

    def cxy(f):
        return f.get("cx", f["x"]), f.get("cy", f["y"])

    if track is not None and stamp - track["t_match"] <= p.max_coast_s:
        dt = max(0.0, stamp - track["t"])
        px, py = track["x"] + track["vx"] * dt, track["y"] + track["vy"] * dt
        gate = p.gate_radius + p.gate_growth * max(0.0, stamp - track["t_match"])
        inside = []
        for f in cands:
            x, y = cxy(f)
            d = math.hypot(x - px, y - py)
            if d <= gate:
                inside.append((d, f))
        if not inside:
            return None
        inside.sort(key=lambda df: df[0])
        best_d, best = inside[0]
        if len(inside) > 1 and inside[1][0] - best_d < p.ambiguity_margin:
            if reject is not None:
                reject.append("ambiguous")
            return None
        bx, by = cxy(best)
        if math.hypot(bx, by) - math.hypot(px, py) > p.max_jump_away:
            if reject is not None:
                reject.append("jump_away")
            return None
        return best, "track"
    best, best_r = None, None
    for f in cands:
        x, y = cxy(f)
        if x <= 0.0:
            continue
        r = math.hypot(x, y)
        if r > p.acquire_max_range:
            continue
        if pose is not None:
            X = base_to_corridor(np.array([[x, y]]), (pose[0], lat[0], lat[1]))[0, 0]
            if X > p.start_trigger_x + p.acquire_x_margin:
                continue
        if best_r is None or r < best_r:
            best, best_r = f, r
    return None if best is None else (best, "acquire")


# --------------------------------------------------------------------------- synthetic scenes

def synthetic_scene(corridor_width, robot_y=0.0, robot_yaw=0.0, person_xy=None,
                    person_radius=0.2, lidar_z=0.57, wall_x=(-6.0, 10.0), n_rings=16,
                    v_fov_deg=30.0, az_step_deg=0.4, noise_sd=0.0, seed=0, extra=None):
    """Simulated RS-16-like scan in base_link coordinates of a robot at (0, robot_y, robot_yaw)
    in a corridor (for tests and offline checks; *not* data).

    Ray-casts ``n_rings`` beams over ``v_fov_deg`` and 360 deg azimuth (``az_step_deg``) from a
    sensor at height ``lidar_z`` against: the two walls (corridor y = +-W/2, x in ``wall_x``),
    the floor (z = 0), a vertical cylinder for the person (corridor ``person_xy``, radius
    ``person_radius``, height 1.7 m), and optional extra cylinders ``[(x, y, r), ...]``.
    Returns points (N, 3) in the *sensor* frame (sensor at base_link (0, 0, lidar_z), no yaw),
    with Gaussian range noise ``noise_sd``.
    """
    rng = np.random.RandomState(seed)
    half = corridor_width / 2.0
    elev = np.radians(np.linspace(-v_fov_deg / 2.0, v_fov_deg / 2.0, n_rings))
    az = np.radians(np.arange(0.0, 360.0, az_step_deg))
    E, A = np.meshgrid(elev, az, indexing="ij")
    E, A = E.ravel(), A.ravel()
    # ray direction in base_link, then in the corridor frame (robot at x = 0)
    dbx, dby, dz = np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    dcx, dcy = c * dbx - s * dby, s * dbx + c * dby
    ox, oy, oz = 0.0, float(robot_y), float(lidar_z)
    t_best = np.full(E.shape, np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        for wy in (half, -half):
            t = (wy - oy) / dcy
            hx = ox + t * dcx
            hz = oz + t * dz
            ok = (t > 0) & (hx >= wall_x[0]) & (hx <= wall_x[1]) & (hz >= 0) & (hz <= 2.5)
            t_best = np.where(ok & (t < t_best), t, t_best)
        t = -oz / dz
        ok = t > 0
        t_best = np.where(ok & (t < t_best), t, t_best)
    cyls = []
    if person_xy is not None:
        cyls.append((person_xy[0], person_xy[1], person_radius))
    for e in extra or []:
        cyls.append(tuple(e))
    for (px, py, r) in cyls:
        # 2-D ray-circle intersection in the horizontal plane
        fx, fy = ox - px, oy - py
        a = dcx * dcx + dcy * dcy
        b = 2.0 * (fx * dcx + fy * dcy)
        cc = fx * fx + fy * fy - r * r
        disc = b * b - 4 * a * cc
        with np.errstate(invalid="ignore", divide="ignore"):
            t = (-b - np.sqrt(disc)) / (2 * a)
        hz = oz + t * dz
        ok = (disc >= 0) & (t > 0) & (hz >= 0) & (hz <= 1.7)
        t_best = np.where(ok & (t < t_best), t, t_best)
    hit = np.isfinite(t_best)
    t = t_best[hit]
    if noise_sd > 0:
        t = t + rng.normal(0.0, noise_sd, size=t.shape)
    # points in the sensor frame (= base_link axes, origin at the sensor)
    return np.stack([t * dbx[hit], t * dby[hit], t * dz[hit]], axis=1)
