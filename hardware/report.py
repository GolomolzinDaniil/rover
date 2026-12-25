"""Passive graph and timestamp audit, including dry-run isolation."""
import collections
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rosidl_runtime_py.utilities import get_message

topics = ('/camera/image_raw /camera/camera_info /scan /odom /imu /tf /tf_static '
          '/ap/status /ap/time /ap/imu/experimental/data /cmd_vel /ap/cmd_vel '
          '/rover/dry_run/cmd_vel /lane/status').split()
samples = collections.defaultdict(list)
last = {}


def receive(name, msg):
    stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
    age = time.time() - stamp.sec - stamp.nanosec * 1e-9 if stamp else None
    samples[name].append((time.monotonic(), age))
    last[name] = msg


rclpy.init()
node = rclpy.create_node('rover_audit')
for _ in range(15):
    rclpy.spin_once(node, timeout_sec=.1)
graph = dict(node.get_topic_names_and_types())
for name in topics:
    for endpoint in node.get_publishers_info_by_topic(name):
        qos = endpoint.qos_profile
        print(name, endpoint.node_name, endpoint.topic_type, qos.reliability.name,
              qos.durability.name, 'depth', qos.depth)
    if name in graph and len(graph[name]) == 1:
        qos = qos_profile_sensor_data
        if name in ('/tf_static', '/lane/status'):
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(get_message(graph[name][0]), name,
                                 lambda msg, t=name: receive(t, msg), qos)
end = time.monotonic() + 12
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=.1)
for name in topics:
    rows = samples[name]
    if not rows:
        print(name, 'no samples')
        continue
    msg = last[name]
    print(name, len(rows), getattr(getattr(msg, 'header', None), 'frame_id', ''), end=' ')
    if len(rows) > 1:
        gaps = np.diff([t for t, _ in rows])
        print(f'{1/gaps.mean():.2f} Hz max_gap={gaps.max():.3f}s', end=' ')
    if rows[0][1] is not None:
        print('age_ms p50/p95', np.round(np.percentile([age*1000 for _, age in rows],
                                                       [50, 95]), 2), end=' ')
    if name == '/camera/image_raw':
        print(msg.width, msg.height, msg.encoding, end=' ')
    elif name == '/camera/camera_info':
        print('fx', msg.k[0], end=' ')
    elif name == '/tf_static':
        print([t.child_frame_id for t in msg.transforms], end=' ')
    elif name == '/scan':
        print(msg.angle_min, msg.angle_increment, len(msg.ranges), end=' ')
    elif name == '/lane/status':
        print(msg.data, end=' ')
    elif name.endswith('cmd_vel'):
        print(msg.twist.linear.x, msg.twist.angular.z, end=' ')
    print()
node.destroy_node()
rclpy.shutdown()
