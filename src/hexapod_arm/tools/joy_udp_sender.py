#!/usr/bin/env python3
"""Send a USB Xbox controller plugged into THIS computer to the Jetson over UDP.

Runs on your laptop (Windows / macOS / Linux) or inside the VM if the controller is passed through to it.
No ROS needed here:   pip install pygame

    python3 joy_udp_sender.py --host 172.20.10.12 --token MYSECRET
    python3 joy_udp_sender.py --dry          # just show the controller values, send nothing

On the Jetson run:  ros2 run hexapod_arm joy_udp_receiver --ros-args -p token:=MYSECRET
Uses SDL's standard "game controller" layout, so button/axis numbers are the same on every OS.
"""
import argparse
import json
import os
import socket
import sys
import time

NEUTRAL_AXES = [0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0]


def sdl_to_ros(axis, button):
    """axis(name)->raw int (-32768..32767, triggers 0..32767); button(name)->bool. Returns (axes[8], buttons[11])
    in the ROS `joy` layout of an Xbox 360 pad (see hexapod_arm/joy_udp_protocol.py)."""
    def f(name):
        return max(-1.0, min(1.0, axis(name) / 32767.0))
    axes = [
        -f('leftx'), -f('lefty'),
        1.0 - 2.0 * max(0.0, f('triggerleft')),
        -f('rightx'), -f('righty'),
        1.0 - 2.0 * max(0.0, f('triggerright')),
        (1.0 if button('dpad_left') else 0.0) - (1.0 if button('dpad_right') else 0.0),
        (1.0 if button('dpad_up') else 0.0) - (1.0 if button('dpad_down') else 0.0),
    ]
    buttons = [int(bool(button(n))) for n in
               ('a', 'b', 'x', 'y', 'leftshoulder', 'rightshoulder', 'back', 'start', 'guide',
                'leftstick', 'rightstick')]
    return [round(a, 4) for a in axes], buttons


def encode(token, axes, buttons):
    return json.dumps({'v': 1, 'k': token, 's': int(time.time() * 1000), 'a': axes, 'b': buttons},
                      separators=(',', ':')).encode('utf-8')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host', help='Jetson IP address (not needed with --dry)')
    ap.add_argument('--port', type=int, default=5005)
    ap.add_argument('--token', default='', help='shared secret, must match the receiver')
    ap.add_argument('--rate', type=float, default=50.0, help='packets per second')
    ap.add_argument('--index', type=int, default=0, help='controller number if several are plugged in')
    ap.add_argument('--dry', action='store_true', help='print values locally, send nothing')
    args = ap.parse_args()
    if not args.dry and not args.host:
        ap.error('--host is required (or use --dry)')

    os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
    os.environ.setdefault('SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS', '1')   # keep reading when the window is not focused
    import pygame
    from pygame._sdl2 import controller
    pygame.init()
    controller.init()
    A = {'leftx': pygame.CONTROLLER_AXIS_LEFTX, 'lefty': pygame.CONTROLLER_AXIS_LEFTY,
         'rightx': pygame.CONTROLLER_AXIS_RIGHTX, 'righty': pygame.CONTROLLER_AXIS_RIGHTY,
         'triggerleft': pygame.CONTROLLER_AXIS_TRIGGERLEFT, 'triggerright': pygame.CONTROLLER_AXIS_TRIGGERRIGHT}
    B = {'a': pygame.CONTROLLER_BUTTON_A, 'b': pygame.CONTROLLER_BUTTON_B, 'x': pygame.CONTROLLER_BUTTON_X,
         'y': pygame.CONTROLLER_BUTTON_Y, 'back': pygame.CONTROLLER_BUTTON_BACK,
         'guide': pygame.CONTROLLER_BUTTON_GUIDE, 'start': pygame.CONTROLLER_BUTTON_START,
         'leftstick': pygame.CONTROLLER_BUTTON_LEFTSTICK, 'rightstick': pygame.CONTROLLER_BUTTON_RIGHTSTICK,
         'leftshoulder': pygame.CONTROLLER_BUTTON_LEFTSHOULDER,
         'rightshoulder': pygame.CONTROLLER_BUTTON_RIGHTSHOULDER,
         'dpad_up': pygame.CONTROLLER_BUTTON_DPAD_UP, 'dpad_down': pygame.CONTROLLER_BUTTON_DPAD_DOWN,
         'dpad_left': pygame.CONTROLLER_BUTTON_DPAD_LEFT, 'dpad_right': pygame.CONTROLLER_BUTTON_DPAD_RIGHT}

    sock = None if args.dry else socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    pad = None
    period = 1.0 / max(5.0, args.rate)
    last_msg = ''
    print('Waiting for a controller ... (Ctrl+C to stop)')
    try:
        while True:
            t0 = time.monotonic()
            pygame.event.pump()
            if pad is None or not pad.attached():
                pad = None
                if controller.get_count() > args.index and controller.is_controller(args.index):
                    pad = controller.Controller(args.index)
                    print(f'Controller connected: {pad.name}')
            if pad is not None:
                axes, buttons = sdl_to_ros(lambda n: pad.get_axis(A[n]), lambda n: pad.get_button(B[n]))
            else:
                axes, buttons = list(NEUTRAL_AXES), [0] * 11     # unplugged: keep sending "released"
            if args.dry:
                msg = f'axes={axes} buttons={buttons}'
                if msg != last_msg:
                    print(msg)
                    last_msg = msg
            else:
                sock.sendto(encode(args.token, axes, buttons), (args.host, args.port))
            time.sleep(max(0.0, period - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        print('\nstopped')
    finally:
        if sock:
            for _ in range(3):      # tell the robot everything is released
                sock.sendto(encode(args.token, list(NEUTRAL_AXES), [0] * 11), (args.host, args.port))
        pygame.quit()


if __name__ == '__main__':
    sys.exit(main())
