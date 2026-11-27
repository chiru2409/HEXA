"""Wire format shared by tools/joy_udp_sender.py (laptop) and joy_udp_receiver (Jetson). No ROS imports.

Packet = one UDP datagram of JSON:
    {"v":1, "k":<token>, "s":<sender ms timestamp>, "a":[8 floats], "b":[11 ints]}
axes/buttons use the ROS `joy` layout of an Xbox 360 pad (same as xbox360_usb_joy):
    axes    0 LX(left +) 1 LY(up +) 2 LT(1 released..-1) 3 RX(left +) 4 RY(up +) 5 RT 6 DPAD-X(left +) 7 DPAD-Y(up +)
    buttons 0 A 1 B 2 X 3 Y 4 LB 5 RB 6 Back 7 Start 8 Guide 9 L3 10 R3
"""
import hmac
import json
import math

N_AXES = 8
N_BUTTONS = 11
NEUTRAL_AXES = [0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0]
NEUTRAL_BUTTONS = [0] * N_BUTTONS


def decode(data, token=''):
    """Return (stamp_ms, axes, buttons) or None if the packet is malformed, oversized or has a wrong token."""
    if len(data) > 2048:
        return None
    try:
        msg = json.loads(data.decode('utf-8'))
        if msg.get('v') != 1:
            return None
        if token and not hmac.compare_digest(str(msg.get('k', '')), str(token)):
            return None
        stamp = int(msg['s'])
        axes = [float(x) for x in msg['a']]
        buttons = [1 if int(x) else 0 for x in msg['b']]
    except (ValueError, KeyError, TypeError, AttributeError, UnicodeDecodeError):
        return None
    if len(axes) != N_AXES or len(buttons) != N_BUTTONS:
        return None
    if not all(math.isfinite(a) and -1.0001 <= a <= 1.0001 for a in axes):
        return None
    return stamp, axes, buttons


def current_state(latest, now, timeout_s):
    """latest = (axes, buttons, t_received) or None. Neutral (everything released) when stale or absent."""
    if latest is None or now - latest[2] > timeout_s:
        return list(NEUTRAL_AXES), list(NEUTRAL_BUTTONS), False
    return latest[0], latest[1], True
