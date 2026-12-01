#!/usr/bin/env python3

import cv2
import numpy as np

import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Float32


''' при 43 and 80-100
H = np.array([
    [2.57657657658, 13.9954954955, -583.918918919],
    [-2.23541534846e-15, 9.71171171171, -432.864864865],
    [-2.74141330817e-17, 0.0585585585586, 1],
], dtype=np.float64)
'''

# 43 - 80
H = np.array([
    [3.46846846847, 18.3963963964, -793.621621622],
    [-2.55476039824e-15, 15.3198198198, -679.216216216],
    [-2.07803924235e-17, 0.0585585585586, 1],
], dtype=np.float64)


class LinesDetector(Node):
    '''Находит центр дороги и публикует нормализованную ошибку.'''

    def __init__(self):
        super().__init__("lines_detector")

        self.declare_parameter("image_in", "/color/image")
        self.declare_parameter("err", "/lines/err")
        self.declare_parameter("top", 43.0)
        self.declare_parameter("bottom", 80.0)

        self.hsv_defaults = {
            "yellow_hsv_min": (15, 70, 70),
            "yellow_hsv_max": (40, 255, 255),
            "white_hsv_min": (0, 0, 160),
            "white_hsv_max": (179, 70, 255),
        }
        for name, default in self.hsv_defaults.items():
            self.declare_parameter(name, default)
            setattr(self, name, tuple(self.get_parameter(name).value))

        self.image_in = str(self.get_parameter("image_in").value)
        self.err = str(self.get_parameter("err").value)
        self.top = float(self.get_parameter("top").value)
        self.bottom = float(self.get_parameter("bottom").value)

        self.bridge = CvBridge()

        self.create_subscription(
            Image,
            self.image_in,
            self.image_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.err_pub = self.create_publisher(Float32, self.err, 1)

    def image_callback(self, ros_frame: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                ros_frame,
                desired_encoding="bgr8",
            )
        except CvBridgeError as error:
            self.get_logger().error(
                f"Не получилось преобразовать кадр с камеры: {error}"
            )
            return

        frame_h = frame.shape[0]
        crop_top = int(self.top / 100.0 * frame_h)
        crop_bottom = int(self.bottom / 100.0 * frame_h)
        frame_crop = frame[crop_top:crop_bottom, :]

        frame_crop_h = frame_crop.shape[0]
        res = cv2.warpPerspective(frame_crop, H, (640, 178))[
            :int(0.5 * frame_crop_h),
            :,
        ]

        h, w = res.shape[:2]
        target_x = w // 2
        target_y = h // 2

        hsv = cv2.cvtColor(res, cv2.COLOR_BGR2HSV)
        yellow_mask = cv2.inRange(hsv, self.yellow_hsv_min, self.yellow_hsv_max)
        white_mask = cv2.inRange(hsv, self.white_hsv_min, self.white_hsv_max)

        yellow_left, yellow_right = 10, 30
        yl = int(yellow_left / 100.0 * w)
        yr = int(yellow_right / 100.0 * w)
        yellow_x = np.flatnonzero(yellow_mask[target_y, yl:yr])

        white_left, white_right = 70, 90
        wl = int(white_left / 100.0 * w)
        wr = int(white_right / 100.0 * w)
        white_x = np.flatnonzero(white_mask[target_y, wl:wr])

        if yellow_x.size and white_x.size:
            yellow_x_max = int(yellow_x.max()) + yl
            white_x_min = int(white_x.min()) + wl
            center_x = (yellow_x_max + white_x_min) // 2
            err = (center_x - target_x) / (w / 2.0)
            self.err_pub.publish(Float32(data=float(err)))


def main(args=None):
    rclpy.init(args=args)
    node = LinesDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
