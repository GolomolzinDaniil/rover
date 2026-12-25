"""One-way ROS sensor tunnel over SSH. No DDS exposure on the LAN."""
import struct
import sys

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Image, LaserScan


def send(data):
    sys.stdout.buffer.write(struct.pack('!I', len(data)) + data)
    sys.stdout.buffer.flush()


def stream():
    bridge = CvBridge()
    if scan:
        node.create_subscription(LaserScan, '/scan', lambda m: send(serialize_message(m)),
                                 qos_profile_sensor_data)
    else:
        def image(msg):
            if node.get_clock().now().nanoseconds - image.last < 330000000:
                return
            image.last = node.get_clock().now().nanoseconds
            bgr = bridge.imgmsg_to_cv2(msg, 'bgr8')
            send(cv2.imencode('.png', bgr)[1].tobytes())
        image.last = 0
        node.create_subscription(Image, '/camera/image_raw', image, qos_profile_sensor_data)
    rclpy.spin(node)


def view():
    if scan:
        pub = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    while prefix := sys.stdin.buffer.read(4):
        size, = struct.unpack('!I', prefix)
        if size > 4000000:
            raise ValueError('Invalid SSH stream')
        data = sys.stdin.buffer.read(size)
        if scan:
            pub.publish(deserialize_message(data, LaserScan))
        else:
            frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            cv2.imshow('Robocar | space = save, esc = exit', frame)
            key = cv2.waitKey(1)
            if key == 27:
                break
            if key == 32:
                import time
                cv2.imwrite(f'board-{time.time_ns()}.png', frame)


scan = sys.argv[2] == 'scan'
rclpy.init()
node = rclpy.create_node('rover_' + sys.argv[1])
try:
    (stream if sys.argv[1] == 'stream' else view)()
finally:
    node.destroy_node()
    rclpy.try_shutdown()
