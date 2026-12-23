#!/usr/bin/env python3
"""Switch the visible lamps of the Gazebo track. No ROS commands are sent."""

import argparse
import math
import subprocess


def main():
    """Move the active light discs onto the lenses in autorace_2026.sdf."""
    heights = {'red': .164, 'yellow': .146, 'green': .128}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('color', choices=heights)
    args = parser.parse_args()
    yaw = -1.256637
    # Extinguish all other lamps before switching on the requested one.
    for color in sorted(heights, key=lambda name: name == args.color):
        z = heights[color] if color == args.color else -1.
        pose = (f'name: "light_{color}", position: {{x: -0.605380, y: -1.321495, z: {z}}}, '
                f'orientation: {{z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}}}')
        response = subprocess.run([
            'gz', 'service', '-s', '/world/autorace_2026/set_pose',
            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '3000', '--req', pose,
        ], check=True, text=True, stdout=subprocess.PIPE)
        if 'data: true' not in response.stdout:
            raise SystemExit(f'Gazebo did not confirm light_{color}: {response.stdout}')
    print(f'Gazebo traffic light: {args.color}')


if __name__ == '__main__':
    main()
