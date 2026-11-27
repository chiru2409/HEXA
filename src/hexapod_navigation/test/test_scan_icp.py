import math
import numpy as np
from hexapod_navigation.scan_icp import (ScanMatchOdometry, compose, inverse, icp,
                                         scan_to_points, wrap)

LIDAR = (0.02, 0.0, -1.5708)   # laser in base, same convention as sensors.launch.py


def _segments(poly, closed=True):
    pts = list(poly) + ([poly[0]] if closed else [])
    return [(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]


ROOM = (_segments([(0, 0), (6, 0), (6, 4), (0, 4)]) +
        _segments([(2, 1), (3, 1), (3, 1.6), (2, 1.6)]) +
        _segments([(4, 4), (4, 2.5), (5, 2.5)], closed=False))
CORRIDOR = _segments([(-50, 0), (50, 0)], False) + _segments([(-50, 1.2), (50, 1.2)], False)


def raycast(world, laser_pose, n=360, rmax=12.0, noise=0.0, rng=None):
    ang = np.linspace(-math.pi, math.pi, n, endpoint=False)
    out = np.full(n, np.inf)
    ox, oy, oth = laser_pose
    for k, a in enumerate(ang):
        dx, dy = math.cos(a + oth), math.sin(a + oth)
        best = rmax
        for (x1, y1), (x2, y2) in world:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((x1 - ox) * ey - (y1 - oy) * ex) / den
            u = ((x1 - ox) * dy - (y1 - oy) * dx) / den
            if t > 0.01 and 0 <= u <= 1 and t < best:
                best = t
        if best < rmax:
            out[k] = best + (rng.normal(0, noise) if noise else 0.0)
    return out, ang


def pts_of(world, base_pose, noise=0.0, rng=None):
    r, ang = raycast(world, compose(base_pose, LIDAR), noise=noise, rng=rng)
    return scan_to_points(r, ang[0], ang[1] - ang[0], 0.15, 12.0)


def drive(world, start, segments, v_scale=1.0, w_scale=1.0, noise=0.01, seed=1):
    """segments: list of (vx, wz, seconds). Commanded velocity is scaled to model slip."""
    rng = np.random.default_rng(seed)
    odo = ScanMatchOdometry(LIDAR)
    odo.pose = start
    truth = start
    odo.update_scan(pts_of(world, truth, noise, rng))
    dt, t_scan, scan_dt = 1 / 30.0, 0.0, 0.18
    for vx, wz, secs in segments:
        for _ in range(int(secs / dt)):
            truth = compose(truth, (vx * dt, 0.0, wz * dt))
            odo.predict(vx * v_scale, 0.0, wz * w_scale, dt)
            t_scan += dt
            if t_scan >= scan_dt:
                t_scan = 0.0
                odo.update_scan(pts_of(world, truth, noise, rng))
    return odo, truth


def test_pose_algebra():
    a, b = (1.0, 2.0, 0.7), (0.3, -0.2, -1.1)
    r = compose(compose(a, b), inverse(b))
    assert np.allclose(r, a, atol=1e-9)


def test_icp_recovers_known_offset():
    ref = pts_of(ROOM, (1.0, 1.0, 0.2))
    cur = pts_of(ROOM, (1.05, 1.02, 0.25))
    true = compose(inverse(compose((1.0, 1.0, 0.2), LIDAR)), compose((1.05, 1.02, 0.25), LIDAR))
    res = icp(ref, cur, (0.0, 0.0, 0.0))
    assert res.ok
    assert math.hypot(res.pose[0] - true[0], res.pose[1] - true[1]) < 0.01
    assert abs(wrap(res.pose[2] - true[2])) < 0.01


def test_slip_is_corrected_in_room():
    segs = [(0.05, 0.0, 14.0), (0.0, 0.3, 5.2), (0.05, 0.0, 10.0), (0.0, -0.3, 5.2), (0.05, 0.0, 6.0)]
    start = (1.0, 1.0, 0.0)
    odo, truth = drive(ROOM, start, segs, v_scale=1.3, w_scale=0.8)
    # pure dead reckoning with the same slip, for comparison
    dr = start
    for vx, wz, secs in segs:
        for _ in range(int(secs * 30)):
            dr = compose(dr, (vx * 1.3 / 30, 0, wz * 0.8 / 30))
    err_dr = math.hypot(dr[0] - truth[0], dr[1] - truth[1])
    err = math.hypot(odo.pose[0] - truth[0], odo.pose[1] - truth[1])
    assert err_dr > 0.3                       # the prior really is bad
    assert err < 0.06, (err, err_dr)
    assert abs(wrap(odo.pose[2] - truth[2])) < 0.05


def test_no_drift_when_still():
    odo, truth = drive(ROOM, (2.0, 2.0, 0.3), [(0.0, 0.0, 20.0)])
    assert math.hypot(odo.pose[0] - 2.0, odo.pose[1] - 2.0) < 1e-9
    assert odo.last_status == 'still'


def test_corridor_degenerate_stays_bounded():
    # nothing to match against along the corridor: must follow the prior, not blow up
    odo, truth = drive(CORRIDOR, (0.0, 0.6, 0.0), [(0.05, 0.0, 20.0)], v_scale=1.0)
    assert abs(odo.pose[0] - truth[0]) < 0.15
    assert abs(odo.pose[1] - truth[1]) < 0.05
