#!/usr/bin/env python3
"""Regenerates media/odometry_simulation.png.

SIMULATION ONLY: a 6 x 4 m room with furniture is ray-cast into 360-point lidar scans, and a robot
whose commanded velocities are wrong (30% too fast, 20% too slow in yaw, as if its feet were
slipping) drives a route. We compare pure cmd_vel dead reckoning with the scan-matching odometry
used on the robot (hexapod_navigation/scan_icp.py). Nothing here is measured on hardware.

    python docs/figures/make_odometry_figure.py
"""
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
NAV = os.path.join(HERE, '..', '..', 'src', 'hexapod_navigation')
sys.path.insert(0, NAV)
sys.path.insert(0, os.path.join(NAV, 'test'))

import test_scan_icp as sim                                    # world model + ray casting
from hexapod_navigation.scan_icp import ScanMatchOdometry, compose, wrap

V_SCALE, W_SCALE, NOISE, SEED = 1.3, 0.8, 0.01, 1
# a ~14 m loop around the furniture at 5 cm/s, back to the start: 4.6 m, turn, 2.4 m, turn, 4.6 m, turn, 2.4 m
ROUTE = [(0.05, 0.0, 92.0), (0.0, 0.3, 5.236), (0.05, 0.0, 48.0), (0.0, 0.3, 5.236),
         (0.05, 0.0, 92.0), (0.0, 0.3, 5.236), (0.05, 0.0, 48.0)]
START = (0.7, 0.6, 0.0)


def run():
    rng = np.random.default_rng(SEED)
    odo = ScanMatchOdometry(sim.LIDAR)
    odo.pose = START
    truth, dead = START, START
    odo.update_scan(sim.pts_of(sim.ROOM, truth, NOISE, rng))
    T, D, E = [truth], [dead], [odo.pose]
    dt, t_scan = 1 / 30.0, 0.0
    for vx, wz, secs in ROUTE:
        for _ in range(int(secs / dt)):
            truth = compose(truth, (vx * dt, 0.0, wz * dt))
            dead = compose(dead, (vx * V_SCALE * dt, 0.0, wz * W_SCALE * dt))
            odo.predict(vx * V_SCALE, 0.0, wz * W_SCALE, dt)
            t_scan += dt
            if t_scan >= 0.18:
                t_scan = 0.0
                odo.update_scan(sim.pts_of(sim.ROOM, truth, NOISE, rng))
                T.append(truth); D.append(dead); E.append(odo.pose)
    return np.array(T), np.array(D), np.array(E)


def err(a, b):
    return float(np.hypot(a[-1, 0] - b[-1, 0], a[-1, 1] - b[-1, 1]))


T, D, E = run()
e_dead, e_icp = err(D, T), err(E, T)
yaw_icp = abs(wrap(E[-1, 2] - T[-1, 2]))
dist = float(np.sum(np.hypot(np.diff(T[:, 0]), np.diff(T[:, 1]))))

fig, ax = plt.subplots(figsize=(8.0, 7.0), dpi=170)
for (x1, y1), (x2, y2) in sim.ROOM:
    ax.plot([x1, x2], [y1, y2], color='#334155', lw=2.2, solid_capstyle='round')
ax.plot(T[:, 0], T[:, 1], color='#16a34a', lw=2.6, label='Ground truth')
ax.plot(D[:, 0], D[:, 1], color='#dc2626', lw=1.8, ls='--', label='cmd_vel dead reckoning (end error %.2f m)' % e_dead)
ax.plot(E[:, 0], E[:, 1], color='#2563eb', lw=1.8, label='Scan-matching odometry (end error %.3f m)' % e_icp)
ax.scatter([START[0]], [START[1]], color='k', zorder=5, s=28)
ax.annotate('start', START[:2], textcoords='offset points', xytext=(6, -12), fontsize=9)
ax.set_aspect('equal')
xs = np.r_[T[:, 0], D[:, 0], E[:, 0], 0, 6]; ys = np.r_[T[:, 1], D[:, 1], E[:, 1], 0, 4]
ax.set_xlim(xs.min() - 0.4, xs.max() + 0.4); ax.set_ylim(ys.min() - 0.4, ys.max() + 0.4)
ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
ax.set_title('SIMULATION: odometry with 30%% commanded-speed error over %.0f m of walking' % dist, fontsize=11, loc='left')
ax.grid(alpha=0.25)
h, l = ax.get_legend_handles_labels()
fig.tight_layout(rect=(0, 0.11, 1, 1))
fig.legend(h, l, loc='lower center', ncol=1, fontsize=8.5, frameon=False)
out = os.path.join(HERE, '..', '..', 'media', 'odometry_simulation.png')
fig.savefig(out); print('wrote', out)
print('dead reckoning end error %.3f m | scan matching %.3f m, %.3f rad | travelled %.1f m' % (e_dead, e_icp, yaw_icp, dist))
