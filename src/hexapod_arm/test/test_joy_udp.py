import importlib.util
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from hexapod_arm import joy_udp_protocol as proto

_spec = importlib.util.spec_from_file_location(
    'joy_udp_sender', os.path.join(os.path.dirname(__file__), '..', 'tools', 'joy_udp_sender.py'))
sender = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sender)


def pad(axes=None, buttons=()):
    axes = axes or {}
    return (lambda n: axes.get(n, 0)), (lambda n: n in buttons)


def test_neutral_pad_matches_ros_neutral():
    a, b = sender.sdl_to_ros(*pad())
    assert a == proto.NEUTRAL_AXES and b == [0] * 11


def test_stick_directions_follow_ros_convention():
    a, _ = sender.sdl_to_ros(*pad({'lefty': -32767, 'leftx': -32767, 'righty': -32767, 'rightx': 32767}))
    assert a[1] == 1.0          # stick up   -> LY +1
    assert a[0] == 1.0          # stick left -> LX +1
    assert a[4] == 1.0          # right stick up -> +1
    assert a[3] == -1.0         # right stick right -> RX -1


def test_triggers_and_dpad_and_buttons():
    a, b = sender.sdl_to_ros(*pad({'triggerleft': 32767, 'triggerright': 0},
                                  {'dpad_up', 'dpad_left', 'a', 'leftshoulder', 'rightshoulder', 'leftstick'}))
    assert a[2] == -1.0 and a[5] == 1.0           # LT pressed, RT released
    assert a[6] == 1.0 and a[7] == 1.0            # d-pad left and up
    assert b[0] == 1 and b[4] == 1 and b[5] == 1 and b[9] == 1 and b[1] == 0


def test_roundtrip_and_token():
    a, b = sender.sdl_to_ros(*pad({'lefty': -20000}, {'b'}))
    pkt = sender.encode('SECRET', a, b)
    s, a2, b2 = proto.decode(pkt, 'SECRET')
    assert a2 == a and b2 == b and s > 0
    assert proto.decode(pkt, 'WRONG') is None
    assert proto.decode(pkt, '') is not None      # receiver without a token accepts any


def test_rejects_garbage():
    assert proto.decode(b'not json') is None
    assert proto.decode(b'{"v":1,"k":"","s":1,"a":[0],"b":[0]}') is None            # wrong lengths
    assert proto.decode(b'{"v":2,"k":"","s":1,"a":[0,0,0,0,0,0,0,0],"b":[0,0,0,0,0,0,0,0,0,0,0]}') is None
    assert proto.decode(b'{"v":1,"k":"","s":1,"a":[9,0,0,0,0,0,0,0],"b":[0,0,0,0,0,0,0,0,0,0,0]}') is None
    assert proto.decode(b'x' * 5000) is None


def test_stale_stream_is_released():
    axes, buttons = [0.5] * 8, [1] * 11
    latest = (axes, buttons, 100.0)
    assert proto.current_state(latest, 100.1, 0.3)[2] is True
    a, b, live = proto.current_state(latest, 100.5, 0.3)
    assert live is False and a == proto.NEUTRAL_AXES and b == [0] * 11   # deadman buttons released
    assert proto.current_state(None, 1.0, 0.3)[2] is False
