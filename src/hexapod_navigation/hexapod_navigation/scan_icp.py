"""Pure-numpy 2D scan matching for the hexapod's laser odometry (no ROS imports,
so it can be unit-tested anywhere).

SE(2) poses are (x, y, theta) tuples. ``icp`` aligns a current scan to a
reference scan with point-to-line ICP and a damped solve, so directions the
scan cannot observe (e.g. along a straight corridor) stay at the prior instead
of drifting. ``ScanMatchOdometry`` wraps that with keyframes: matching against
a keyframe instead of the previous scan stops error piling up scan by scan
while the robot creeps along at a few cm/s.
"""
import math
from dataclasses import dataclass

import numpy as np


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def compose(a, b):
    """a (+) b: pose b expressed in a's frame, returned in a's parent frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), s * a[0] - c * a[1], wrap(-a[2]))


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max, max_points=360):
    """LaserScan fields -> Nx2 points in the laser frame, angle-ordered."""
    r = np.asarray(ranges, dtype=float)
    ang = angle_min + angle_increment * np.arange(r.size)
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    r, ang = r[ok], ang[ok]
    pts = np.stack([r * np.cos(ang), r * np.sin(ang)], axis=1) if r.size else np.zeros((0, 2))
    if len(pts) > max_points:
        pts = pts[np.linspace(0, len(pts) - 1, max_points).astype(int)]
    return pts


def _normals(ref, max_gap=0.30, k=2):
    """Unit normals of the local line through each point's +-k angular
    neighbours; zero vector where neighbours are too far apart to be one surface."""
    n = np.zeros_like(ref)
    m = len(ref)
    if m < 2 * k + 1:
        return n
    tang = np.zeros_like(ref)
    tang[k:-k] = ref[2 * k:] - ref[:-2 * k]
    step = np.linalg.norm(ref[1:] - ref[:-1], axis=1)
    worst = np.zeros(m)
    for i in range(m):
        lo, hi = max(0, i - k), min(m - 1, i + k)
        worst[i] = step[lo:hi].max()
    length = np.linalg.norm(tang, axis=1)
    good = (length > 1e-6) & (worst < max_gap)
    n[good, 0] = -tang[good, 1] / length[good]
    n[good, 1] = tang[good, 0] / length[good]
    return n


@dataclass
class IcpResult:
    pose: tuple
    ok: bool
    rms: float = float('inf')
    inlier_ratio: float = 0.0
    iterations: int = 0


def icp(ref, cur, init=(0.0, 0.0, 0.0), max_iter=30, dist_start=0.5, dist_end=0.10,
        min_pairs=30, prior_weight=0.02, min_inlier_ratio=0.4, max_rms=0.06):
    """Find pose T (cur's frame in ref's frame) so that T*cur lies on ref."""
    ref = np.asarray(ref, dtype=float)
    cur = np.asarray(cur, dtype=float)
    if len(ref) < min_pairs or len(cur) < min_pairs:
        return IcpResult(tuple(init), False)
    normals = _normals(ref)
    x, y, th = init
    rms, ratio, used = float('inf'), 0.0, 0
    for it in range(max_iter):
        c, s = math.cos(th), math.sin(th)
        P = cur @ np.array([[c, s], [-s, c]]) + np.array([x, y])
        d2 = ((P[:, None, :] - ref[None, :, :]) ** 2).sum(-1)
        j = d2.argmin(axis=1)
        dist = np.sqrt(d2[np.arange(len(P)), j])
        thr = max(dist_end, dist_start * (0.75 ** it))
        mask = (dist < thr) & (np.abs(normals[j]).sum(axis=1) > 0)
        used = int(mask.sum())
        ratio = used / len(P)
        if used < min_pairs:
            return IcpResult((x, y, th), False, rms, ratio, it)
        p, q, n = P[mask], ref[j[mask]], normals[j[mask]]
        resid = ((p - q) * n).sum(axis=1)
        rms = float(np.sqrt(np.mean(resid ** 2)))
        # d(resid)/d(dx,dy,dth) for an incremental rotation about the origin
        J = np.stack([n[:, 0], n[:, 1], n[:, 0] * (-p[:, 1]) + n[:, 1] * p[:, 0]], axis=1)
        # pull toward the prior so directions the scan cannot see (corridors)
        # keep the dead-reckoning value instead of following matching noise
        lam = prior_weight * len(p) * np.array([1.0, 1.0, 5.0])
        H = J.T @ J + np.diag(lam)
        off = np.array([x - init[0], y - init[1], wrap(th - init[2])])
        step = -np.linalg.solve(H, J.T @ resid + lam * off)
        dx, dy, dth = step
        cd, sd = math.cos(dth), math.sin(dth)
        x, y = cd * x - sd * y + dx, sd * x + cd * y + dy
        th = wrap(th + dth)
        if abs(dx) < 1e-5 and abs(dy) < 1e-5 and abs(dth) < 1e-5 and thr <= dist_end + 1e-9:
            break
    ok = ratio >= min_inlier_ratio and rms <= max_rms
    return IcpResult((x, y, th), ok, rms, ratio, it + 1)


class ScanMatchOdometry:
    """cmd_vel dead reckoning corrected by scan matching against keyframes.

    ``laser_in_base`` is the lidar's pose in base_link. ``predict`` is called
    at a steady rate with the commanded velocity; ``update_scan`` with the
    points of each new scan. ``pose`` is base_link in odom, always available.
    """

    def __init__(self, laser_in_base=(0.0, 0.0, 0.0), kf_dist=0.08, kf_angle=0.12,
                 gate_trans=0.12, gate_rot=0.20, still_eps=1e-4, max_fail_before_reset=5):
        self.L = tuple(laser_in_base)
        self.Linv = inverse(self.L)
        self.kf_dist, self.kf_angle = kf_dist, kf_angle
        self.gate_trans, self.gate_rot = gate_trans, gate_rot
        self.still_eps = still_eps
        self.max_fail = max_fail_before_reset
        self.pose = (0.0, 0.0, 0.0)
        self._since = (0.0, 0.0, 0.0)
        self._kf_pose = None
        self._kf_points = None
        self._fails = 0
        self.last_status = 'init'
        self.last_result = None

    def predict(self, vx, vy, wz, dt):
        half = 0.5 * wz * dt
        c, s = math.cos(half), math.sin(half)
        d = ((vx * c - vy * s) * dt, (vx * s + vy * c) * dt, wz * dt)
        self.pose = compose(self.pose, d)
        self._since = compose(self._since, d)

    def _new_keyframe(self, points):
        self._kf_pose = self.pose
        self._kf_points = points

    def update_scan(self, points):
        if self._kf_points is None:
            self._new_keyframe(points)
            self._since = (0.0, 0.0, 0.0)
            self.last_status = 'init'
            return self.last_status
        if abs(self._since[0]) < self.still_eps and abs(self._since[1]) < self.still_eps \
                and abs(self._since[2]) < self.still_eps:
            self.last_status = 'still'
            return self.last_status
        prior_base = compose(inverse(self._kf_pose), self.pose)
        prior_laser = compose(compose(self.Linv, prior_base), self.L)
        res = icp(self._kf_points, points, prior_laser)
        self.last_result = res
        close = (math.hypot(res.pose[0] - prior_laser[0], res.pose[1] - prior_laser[1]) <= self.gate_trans
                 and abs(wrap(res.pose[2] - prior_laser[2])) <= self.gate_rot)
        self._since = (0.0, 0.0, 0.0)
        if res.ok and close:
            rel_base = compose(compose(self.L, res.pose), self.Linv)
            self.pose = compose(self._kf_pose, rel_base)
            self._fails = 0
            self.last_status = 'matched'
            if math.hypot(rel_base[0], rel_base[1]) > self.kf_dist or abs(rel_base[2]) > self.kf_angle:
                self._new_keyframe(points)
        else:
            self._fails += 1
            self.last_status = 'fallback'
            if self._fails >= self.max_fail:
                self._new_keyframe(points)
                self._fails = 0
        return self.last_status
