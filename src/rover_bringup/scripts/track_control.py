#!/usr/bin/env python3
"""Set up the Gazebo track. These commands never send information to the driver."""

import argparse
import math
import subprocess


def set_pose(name, x, y, z, yaw=0.):
    """Move one Gazebo model and verify the response."""
    pose = (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
            f'orientation: {{z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}}}')
    response = subprocess.run([
        'gz', 'service', '-s', '/world/autorace_2026/set_pose',
        '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
        '--timeout', '3000', '--req', pose,
    ], check=True, text=True, stdout=subprocess.PIPE)
    if 'data: true' not in response.stdout:
        raise SystemExit(f'Gazebo did not confirm {name}: {response.stdout}')


def main():
    """Choose the first block side or switch the lamps in autorace_2026.sdf."""
    heights = {'red': .164, 'yellow': .146, 'green': .128}
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('light').add_argument('color', choices=heights)
    commands.add_parser('blocks').add_argument('first', choices=['left', 'right'])
    args = parser.parse_args()
    if args.command == 'blocks':
        left, right = 1.532, 1.908
        a, b = (left, right) if args.first == 'left' else (right, left)
        for i, (x, y) in enumerate(zip((-.19, -.68, -1.17), (a, b, a)), start=1):
            set_pose(f'work_block_{i}', x, y, 0.)
        print(f'Gazebo first block: {args.first}')
        return

    # Extinguish all other lamps before switching on the requested one.
    for color in sorted(heights, key=lambda name: name == args.color):
        z = heights[color] if color == args.color else -1.
        set_pose(f'light_{color}', -.605380, -1.321495, z, -1.256637)
    print(f'Gazebo traffic light: {args.color}')


if __name__ == '__main__':
    main()
