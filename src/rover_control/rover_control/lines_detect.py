#!/usr/bin/env python3

import cv2
import numpy as np

import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32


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



'''
есть кадр дороги, слева одна полоса желтого цвета, справа другая полоса белого цвета.

Предлагается сегментировать их, определить по кадру где находятся эти полосы и высчитывать расстояние между центрами этих полос (потом на основе этого центра корректировать движения ровера)
'''


class LinesDetector(Node):
    '''
    Нода сегементирующая полосы и высчитывающая центр между ними.
    '''

    '''
    ПРЕДПОЛАГАЕТСЯ, ЧТО ПЕРЕДАННЫЕ АРГУМЕНТЫ ВАЛИДНЫЕ
    '''

    def __init__(self):
        super().__init__(
            "lines_detector"
        )
        # топик принимаемых кадров
        self.declare_parameter(
            "image_in", "/color/image"
        )
        # топик обработанных кадров
        self.declare_parameter(
            "image_out", "/lines/segmented"
        )
        # координаты центра по x
        self.declare_parameter(
            "err", "/lines/err"
        )
        # размрности кропа кадра
        self.declare_parameter(
            "top", 43.0
        )
        self.declare_parameter(
            "bottom", 80.0
        )
        self.declare_parameter(
            "error_window_frames", 11
        )
        self.declare_parameter(
            "error_smoothing_alpha", 0.35
        )
        # верхние/нижние пороги желтых/белых полос (от светлого желтого до темного желтого)
        self.hsv_defaults = {
            "yellow_hsv_min": (15,  70,  70),
            "yellow_hsv_max": (40,  255, 255),
            "white_hsv_min":  (0,   0,   160),
            "white_hsv_max":  (179, 70,  255)
        }
        for name, default in self.hsv_defaults.items():
            self.declare_parameter(name, default)
            setattr(self, name, tuple(self.get_parameter(name).value))

        self.image_in = str(
            self.get_parameter("image_in").value
        )
        self.image_out = str(
            self.get_parameter("image_out").value
        )
        self.err = str(
            self.get_parameter("err").value
        )
        self.top = float(
            self.get_parameter("top").value
        )
        self.bottom = float(
            self.get_parameter("bottom").value
        )
        self.error_window_frames = int(
            self.get_parameter("error_window_frames").value
        )
        self.error_smoothing_alpha = float(
            self.get_parameter("error_smoothing_alpha").value
        )
        self.error_window_frames = max(3, self.error_window_frames)
        if self.error_window_frames % 2 == 0:
            self.error_window_frames += 1
        self.error_history = [0.0] * self.error_window_frames
        self.smoothed_error = 0.0

        self.bridge = CvBridge()

        # получение кадра с камеры
        self.create_subscription(
            Image,
            self.image_in,
            self.image_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        )
        # публикацаия обработанного изображения
        self.image_out_pub = self.create_publisher(
            Image,
            self.image_out,
            10
        )
        # публикация центра дороги относительно полос
        self.err_pub = self.create_publisher(
            Float32,
            self.err,
            1
        )

        self.last_frame    = None
        self.last_filename = None

        # таймер для сохранения кадров
        self.timer = self.create_timer(
            5.0,
            self.timer_callback
        )


    def timer_callback(self):
        '''
        Сохранение кадров поездки робота
        '''
        if self.last_frame is None:
            return

        if cv2.imwrite(self.last_filename, self.last_frame):
            self.last_frame = None
            self.last_filename = None
        else:
            self.get_logger().error(
                f"Не удалось сохранить кадр: {self.last_filename}"
            )


    def image_callback(
        self,
        ros_frame: Image
    ):
        '''
        Функционал сегментации и Вычисления центра
        '''
        try:
            frame = self.bridge.imgmsg_to_cv2(
                ros_frame,
                desired_encoding="bgr8"
            )
        except CvBridgeError as error:
            self.get_logger().error(f"Не получилось преобразовать кадр с камеры: {error}")
            return


        frame_h, frame_w = frame.shape[:2]

        crop_top    = int(self.top / 100. * frame_h)
        crop_bottom = int(self.bottom / 100. * frame_h)

        # кропаем
        frame_crop = frame[crop_top:crop_bottom, :]

        frame_crop_msg = self.bridge.cv2_to_imgmsg(frame_crop, encoding="bgr8", header=ros_frame.header)

        self.last_frame = frame_crop
        self.last_filename = f"frames/{ros_frame.header.stamp.sec}_{ros_frame.header.stamp.nanosec:09d}.png"

        frame_crop_h, frame_crop_w = frame_crop.shape[:2]

        res = cv2.warpPerspective(
            frame_crop,
            H,
            (640, 178),
        )[
            :int(.5 * frame_crop_h),
            :
        ]



        #self.image_out_pub.publish(
        #   self.bridge.cv2_to_imgmsg(res, encoding="bgr8", header=ros_frame.header)
        #)

        # ПОДПРАВИТЬ НИЖЕ

        h, w = res.shape[:2]

        # NOTE: имеет ли смысл crop?
        hsv = cv2.cvtColor(res, cv2.COLOR_BGR2HSV)

        yellow_mask = cv2.inRange(
            hsv, self.yellow_hsv_min, self.yellow_hsv_max
        )
        white_mask = cv2.inRange(
            hsv, self.white_hsv_min, self.white_hsv_max
        )
        mask = cv2.bitwise_or(yellow_mask, white_mask)

        res = cv2.bitwise_and(res, res, mask=mask)

        # The target is the rover's forward axis in the image; sample the
        # detected lane centre on this horizontal row.
        center_crop_y = h // 3
        camera_axis = np.float32(
            [
                [[frame_crop_w / 2.0, 0.0]],
                [[frame_crop_w / 2.0, frame_crop_h - 1.0]],
            ]
        )
        top_axis = cv2.perspectiveTransform(camera_axis, H).reshape(-1, 2)
        axis_height = top_axis[1, 1] - top_axis[0, 1]
        if abs(axis_height) > 1e-6:
            target_x = top_axis[0, 0] + (
                (center_crop_y - top_axis[0, 1])
                * (top_axis[1, 0] - top_axis[0, 0])
                / axis_height
            )
        else:
            target_x = w / 2.0
        target_x = float(np.clip(target_x, 0.0, w - 1.0))
        cv2.line(
            res,
            (int(round(target_x)), 0),
            (int(round(target_x)), h - 1),
            (255, 0, 255),
            1,
        )
        cv2.line(
            res, (0, center_crop_y), (w - 1, center_crop_y), (255, 255, 0), 1
        )

        left_limit = int(0.4 * w)
        right_limit = int(0.6 * w)
        yellow_x = np.flatnonzero(yellow_mask[center_crop_y, :left_limit] > 0)
        white_x = (
            np.flatnonzero(white_mask[center_crop_y, right_limit:] > 0)
            + right_limit
        )

        if yellow_x.size and white_x.size:
            left_bound = int(yellow_x.max())
            right_bound = int(white_x.min())

            if left_bound < right_bound:
                lane_center_x = (left_bound + right_bound) / 2.0
                cv2.line(
                    res,
                    (int(lane_center_x), 0),
                    (int(lane_center_x), h - 1),
                    (0, 255, 0),
                    1,
                )
                cv2.circle(res, (left_bound, center_crop_y), 3, (0, 255, 255), -1)
                cv2.circle(res, (right_bound, center_crop_y), 3, (255, 255, 255), -1)
                cv2.circle(
                    res,
                    (int(lane_center_x), center_crop_y),
                    3,
                    (0, 255, 0),
                    -1,
                )

                error = (lane_center_x - target_x) / (w / 2.0)
                self.error_history.append(error)
                self.error_history.pop(0)
                median_error = float(np.median(self.error_history))
                self.smoothed_error = (
                    (1.0 - self.error_smoothing_alpha) * self.smoothed_error
                    + self.error_smoothing_alpha * median_error
                )
                self.err_pub.publish(Float32(data=float(self.smoothed_error)))

        stamp = ros_frame.header.stamp
        self.latest_filename = f"frames/frame_{stamp.sec}_{stamp.nanosec:09d}.png"
        self.latest_frame = res.copy()
        self.image_out_pub.publish(
            self.bridge.cv2_to_imgmsg(res, encoding="bgr8", header=ros_frame.header)
        )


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
