#!/usr/bin/env python3
"""Save the map being built by slam_toolbox.

    ros2 run hexapod_navigation save_map my_room

Writes ~/maps/my_room.yaml + .pgm (for Nav2/AMCL) and ~/maps/my_room.posegraph
+ .data (so slam_toolbox can continue or relocalize in the same map later).
"""
import os
import subprocess
import sys


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else 'map'
    folder = os.path.expanduser('~/maps')
    os.makedirs(folder, exist_ok=True)
    base = os.path.join(folder, name)
    rc = subprocess.call(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base,
                          '--ros-args', '-p', 'save_map_timeout:=10.0'])
    if rc != 0:
        print('map_saver_cli failed -- is slam running and has it published /map?')
        sys.exit(rc)
    subprocess.call(['ros2', 'service', 'call', '/slam_toolbox/serialize_map',
                     'slam_toolbox/srv/SerializePoseGraph', "{filename: '%s'}" % base])
    print('\nSaved: %s.yaml\nNavigate with: ros2 launch hexapod_bringup robot.launch.py mode:=nav map:=%s.yaml'
          % (base, base))


if __name__ == '__main__':
    main()
