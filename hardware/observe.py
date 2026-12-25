"""Read-only ROS inspection, SSH video and calibration capture."""
from collections import defaultdict
import math
import sys
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, LaserScan, Imu
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from ardupilot_msgs.msg import Status
from builtin_interfaces.msg import Time
from std_msgs.msg import String


TOPICS = {'/camera/image_raw': Image, '/camera/camera_info': CameraInfo, '/scan': LaserScan,
          '/ap/pose/filtered': PoseStamped, '/ap/twist/filtered': TwistStamped,
          '/odom': Odometry, '/imu': Imu, '/ap/imu/experimental/data': Imu,
          '/tf': TFMessage, '/tf_static': TFMessage, '/ap/time': Time, '/ap/status': Status,
          '/cmd_vel': TwistStamped, '/ap/cmd_vel': TwistStamped,
          '/rover/dry_run/cmd_vel': TwistStamped, '/lane/status': String}


def describe(msg):
    if isinstance(msg, Image):
        return f'{msg.width}x{msg.height} {msg.encoding}'
    if isinstance(msg, CameraInfo):
        return f'{msg.width}x{msg.height} K[0]={msg.k[0]:.3f} {msg.distortion_model}'
    if isinstance(msg, LaserScan):
        angles = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
        distances = np.array(msg.ranges)
        valid = np.isfinite(distances) & (distances >= msg.range_min) & (distances <= msg.range_max)
        sectors = {}
        for label, angle in [('front', math.pi), ('left', -math.pi/2), ('back', 0), ('right', math.pi/2)]:
            samples = distances[valid & (np.cos(angles - angle) > math.cos(math.radians(3)))]
            sectors[label] = round(float(np.median(samples)), 3) if samples.size else None
        return f'angle min/step={msg.angle_min:.4f}/{msg.angle_increment:.5f} rad, median ±3° m {sectors}'
    if isinstance(msg, TFMessage):
        return ' '.join(t.header.frame_id + '->' + t.child_frame_id for t in msg.transforms)
    if isinstance(msg, Odometry):
        return f'child={msg.child_frame_id} vx={msg.twist.twist.linear.x:.4f}'
    if isinstance(msg, TwistStamped):
        return f'v={msg.twist.linear.x:.4f} w={msg.twist.angular.z:.4f}'
    return str(msg)[:500]


def report(node):
    events, last, peaks = defaultdict(list), {}, defaultdict(float)

    def receive(topic, msg):
        stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
        source = stamp.sec + stamp.nanosec * 1e-9 if stamp else None
        events[topic].append((time.monotonic(), source, time.time()))
        last[topic] = msg
        if isinstance(msg, TwistStamped):
            peaks[topic] = max(peaks[topic], abs(msg.twist.linear.x), abs(msg.twist.angular.z))

    for name, kind in TOPICS.items():
        qos = qos_profile_sensor_data
        if name in ('/tf_static', '/lane/status'):
            qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(kind, name, lambda m, topic=name: receive(topic, m), qos)
    end = time.monotonic() + 12
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
    for name in TOPICS:
        pubs = node.get_publishers_info_by_topic(name)
        print(name, [(p.node_name, p.topic_type, p.qos_profile.reliability.name,
                      p.qos_profile.durability.name) for p in pubs])
        data = events[name]
        if not data:
            print('  NO DATA')
            continue
        msg = last[name]
        print(' ', getattr(getattr(msg, 'header', None), 'frame_id', ''), describe(msg))
        if name in peaks:
            print('  peak absolute component', peaks[name])
        if len(data) > 1:
            arrival, stamp, wall = np.array(data, dtype=float).T
            print(f'  n={len(data)} {(len(data)-1)/(arrival[-1]-arrival[0]):.2f} Hz, '
                  f'max gap={np.diff(arrival).max()*1000:.1f} ms')
            if np.isfinite(stamp).all():
                print('  non-increasing stamps', (np.diff(stamp) <= 0).sum())
                if not name.startswith('/ap/'):
                    print('  header age ms p50/p95/max', np.percentile((wall-stamp)*1e3, [50,95,100]).round(2))


def stream(node, save):
    bridge = CvBridge()
    last = 0

    def callback(msg):
        nonlocal last
        if save and time.monotonic() - last < 1.5:
            return
        bgr = bridge.imgmsg_to_cv2(msg, 'bgr8')
        if save:
            last = time.monotonic()
            path = f'/frames/{time.time_ns()}.png'
            if not cv2.imwrite(path, bgr):
                raise OSError(path)
            print(path, flush=True)
        else:
            ok, jpg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                sys.stdout.buffer.write(jpg.tobytes())
                sys.stdout.buffer.flush()

    node.create_subscription(Image, '/camera/image_raw', callback, qos_profile_sensor_data)
    rclpy.spin(node)


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('rover_observer')
    try:
        if sys.argv[1] == 'real-report':
            report(node)
        else:
            stream(node, sys.argv[1] == 'real-capture')
    except (KeyboardInterrupt, BrokenPipeError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
