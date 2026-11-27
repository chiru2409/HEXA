import math
import numpy as np
from hexapod_navigation.cmd_vel_mux_core import CmdVelMux
from hexapod_navigation.scan_filter_core import filter_ranges


def test_mux_priorities():
    m = CmdVelMux(timeout_s=0.5)
    m.on_nav(0.0, 0.05, 0, 0)
    assert m.output(0.1) == ((0.05, 0, 0), 'nav')
    m.on_teleop(0.1, 0.02, 0, 0)
    assert m.output(0.2)[1] == 'teleop'                 # moving stick beats nav
    m.on_teleop(0.3, 0, 0, 0)
    m.on_nav(0.3, 0.05, 0, 0)
    assert m.output(0.31)[1] == 'nav'                   # zero teleop, no deadman: nav drives
    m.on_buttons(override=True, estop_btn=False, release_btn=False)
    assert m.output(0.32) == ((0, 0, 0), 'teleop')      # LB held: stick centred = stop
    m.on_buttons(False, False, False)
    m.on_buttons(False, True, False)
    assert m.output(0.33)[1] == 'estop'
    m.on_buttons(False, False, False)
    assert m.output(0.34)[1] == 'estop'                 # latched
    m.on_buttons(False, False, True)
    assert m.output(0.35)[1] == 'nav'


def test_mux_stale_inputs_stop():
    m = CmdVelMux(timeout_s=0.5)
    m.on_nav(0.0, 0.05, 0, 0)
    assert m.output(1.0) == ((0, 0, 0), 'idle')


def test_filter_range_and_mask():
    n = 360
    ranges = np.full(n, 2.0)
    ranges[10] = 0.05          # too close
    ranges[20] = 30.0          # too far
    ang_min, inc = -math.pi, 2 * math.pi / n
    out = filter_ranges(ranges, ang_min, inc, 0.2, 8.0, masks_deg=[-20, 20], lidar_yaw=0.0)
    assert math.isinf(out[10]) and math.isinf(out[20])
    fwd = int(round((0.0 - ang_min) / inc))
    assert math.isinf(out[fwd])                       # masked sector straight ahead
    assert out[fwd + 40] == 2.0                       # outside the mask
    # lidar yawed -90 deg: base-forward is laser angle +90 deg
    out2 = filter_ranges(np.full(n, 2.0), ang_min, inc, 0.2, 8.0, masks_deg=[-5, 5], lidar_yaw=-math.pi / 2)
    idx = int(round((math.pi / 2 - ang_min) / inc))
    assert math.isinf(out2[idx]) and out2[0] == 2.0


def test_filter_wraparound_mask():
    n = 360
    out = filter_ranges(np.full(n, 2.0), -math.pi, 2 * math.pi / n, 0.1, 8.0, masks_deg=[170, -170])
    assert math.isinf(out[0]) and math.isinf(out[-1]) and out[n // 2] == 2.0
