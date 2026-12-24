#!/usr/bin/env python3
"""Set up the Gazebo track. These commands never send information to the driver."""

import argparse
import math
import os
import subprocess


def set_pose(name, x, y, z, yaw=0., roll=0.):
    """Move one Gazebo model and verify the response."""
    orientation = (f'x: {math.sin(roll/2)}, w: {math.cos(roll/2)}' if roll else
                   f'z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}')
    pose = (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
            f'orientation: {{{orientation}}}')
    service = '/world/autorace_2026/set_pose'
    # Setting an absolute pose is idempotent. Retry once during world startup.
    for timeout in ('3000', '5000'):
        response = subprocess.run([
            'gz', 'service', '-s', service,
            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
            '--timeout', timeout, '--req', pose,
        ], text=True, capture_output=True)
        if response.returncode == 0 and 'data: true' in response.stdout:
            return
        error = (response.stderr or response.stdout).strip()
        if 'data: false' in response.stdout:
            raise SystemExit(f'Gazebo отклонил перемещение модели {name}.')
        if error and 'timed out' not in error.lower():
            break
    partition = os.environ.get('GZ_PARTITION', 'default')
    raise SystemExit(
        f'Нет подтверждения от {service} для {name} (GZ_PARTITION={partition}).\n'
        f'{error or "Пустой ответ Gazebo"}\n'
        'Запустите симуляцию через ./run.bash и дождитесь появления робота. '
        'Проверьте, что ROVER_SIM_DOMAIN_ID одинаков в обоих терминалах.')


def wait_for_stop():
    """Emulate the judge in simulation only. The driver never receives this timer."""
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    with rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true']):
        node = rclpy.create_node('gate_judge')
        deadline = None

        def on_status(message):
            nonlocal deadline
            if message.data == 'gate_waiting' and deadline is None:
                deadline = node.get_clock().now().nanoseconds + 3_500_000_000
                node.get_logger().info('Stopped at gate. Lifting boom in 3.5 s')

        status = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, '/lane/status', on_status, status)
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.05)
                if deadline is not None and node.get_clock().now().nanoseconds >= deadline:
                    return True
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            return False
        finally:
            node.destroy_node()
    return False


def main():
    """Set the block layout, parking marker, traffic light or boom in Gazebo."""
    heights = {'red': .164, 'yellow': .146, 'green': .128}
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('light').add_argument('color', choices=heights)
    commands.add_parser('blocks').add_argument('first', choices=['left', 'right'])
    commands.add_parser('parking').add_argument('occupied', choices=['left', 'right'])
    commands.add_parser('gate').add_argument('position', choices=['open', 'close', 'auto'])
    args = parser.parse_args()
    if args.command == 'parking':
        try:
            set_pose('parking_marker', -1.22 if args.occupied == 'left' else -.68, .87, 0.)
        except SystemExit as exc:
            raise SystemExit(
                f'{exc}\nДля выбора клетки при запуске используйте '
                f'./run.bash parking:={args.occupied}') from None
        print(f'Gazebo occupied parking bay: {args.occupied}')
        return
    if args.command == 'gate':
        if args.position == 'auto' and not wait_for_stop():
            return
        roll = 0. if args.position == 'close' else -math.pi / 2
        set_pose('gate_boom', -1.02, -.65, .05, roll=roll)
        print('Gazebo gate raised' if roll else 'Gazebo gate lowered')
        return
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
