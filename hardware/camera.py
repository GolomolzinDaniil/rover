"""UVC driver for the Robocar camera, with ROS CameraInfo YAML support."""
from pathlib import Path
import os
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
import yaml


def camera_info():
    info = CameraInfo(width=640, height=480)
    path = Path(os.environ.get('ROVER_CAMERA_INFO', '/ws/calibration/camera.yaml'))
    if path.exists():
        data = yaml.safe_load(path.read_text())
        if (data['image_width'], data['image_height']) != (640, 480):
            raise ValueError('Calibration resolution mismatch')
        info.distortion_model = data['distortion_model']
        info.k = data['camera_matrix']['data']
        info.d = data['distortion_coefficients']['data']
        info.r = data['rectification_matrix']['data']
        info.p = data['projection_matrix']['data']
    return info


def main():
    rclpy.init()
    node = rclpy.create_node('robocar_camera')
    images = node.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
    metadata = node.create_publisher(CameraInfo, '/camera/camera_info', qos_profile_sensor_data)
    info = camera_info()
    bridge = CvBridge()
    cap = cv2.VideoCapture('/dev/video0', cv2.CAP_V4L2)
    count = 0
    start = time.monotonic()
    try:
        for prop, value in [(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'YUYV')),
                            (cv2.CAP_PROP_FRAME_WIDTH, 640), (cv2.CAP_PROP_FRAME_HEIGHT, 480),
                            (cv2.CAP_PROP_BUFFERSIZE, 3), (cv2.CAP_PROP_FPS, 15)]:
            if not cap.set(prop, value):
                raise RuntimeError(f'Cannot set V4L2 property {prop} to {value}')
        if abs(cap.get(cv2.CAP_PROP_FPS) - 15) > .1:
            raise RuntimeError('Unexpected FPS')
        if not info.k[0]:
            node.get_logger().warning('Uncalibrated camera, K=0')
        while rclpy.ok():
            if not cap.grab():
                raise RuntimeError('No camera frame')
            stamp = node.get_clock().now().to_msg()
            ok, frame = cap.retrieve()
            if not ok or frame.shape != (480, 640, 3):
                raise RuntimeError('Invalid camera frame')
            image = bridge.cv2_to_imgmsg(frame, 'bgr8')
            image.header.frame_id = 'camera_optical_frame'
            image.header.stamp = stamp
            info.header = image.header
            metadata.publish(info)
            images.publish(image)
            count += 1
            if count % 90 == 0:
                node.get_logger().info(f"published {count/(time.monotonic()-start):.2f} Hz")
            rclpy.spin_once(node, timeout_sec=0)
    finally:
        cap.release()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
