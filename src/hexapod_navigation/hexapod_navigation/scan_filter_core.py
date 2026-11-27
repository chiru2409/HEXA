"""Range clamp and angular masking for the lidar scan (pure numpy)."""
import math

import numpy as np


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def filter_ranges(ranges, angle_min, angle_increment, range_min, range_max,
                  masks_deg=(), lidar_yaw=0.0):
    """Return ranges with out-of-bounds readings and masked sectors set to inf.

    ``masks_deg`` is a flat list [start0, end0, start1, end1, ...] of sectors in
    the BASE frame (0 deg = robot forward, counter-clockwise positive), used to
    blank the robot's own legs/arm. A sector may wrap through +-180.
    """
    r = np.array(ranges, dtype=float)
    bad = ~np.isfinite(r) | (r < range_min) | (r > range_max)
    ang_base = np.array([_wrap(angle_min + angle_increment * i + lidar_yaw) for i in range(r.size)])
    deg = np.degrees(ang_base)
    for k in range(0, len(masks_deg) - 1, 2):
        a, b = float(masks_deg[k]), float(masks_deg[k + 1])
        if a <= b:
            bad |= (deg >= a) & (deg <= b)
        else:
            bad |= (deg >= a) | (deg <= b)
    r[bad] = math.inf
    return r
