#!/usr/bin/env python3

import cv2
import numpy as np

import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rover_interfaces.msg import LaneErrors
from sensor_msgs.msg import Image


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
            "scan_lines", 7
        )
        self.declare_parameter(
            "min_valid_percent", 30.0
        )
        self.declare_parameter(
            "error_window_frames", 11
        )
        self.declare_parameter(
            "error_smoothing_alpha", 0.35
        )
        # верхние/нижние пороги желтых/белых полос (от светлого желтого до темного желтого)
        self.hsv_defaults = {
            "yellow_hsv_min": (15, 150,  70),
            "yellow_hsv_max": (40,  255, 255),
            "white_hsv_min":  (0,   0,   210),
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
        self.scan_lines = max(
            1,
            int(self.get_parameter("scan_lines").value)
        )
        self.min_valid_percent = min(
            100.0,
            max(0.0, float(self.get_parameter("min_valid_percent").value))
        )
        # self.error_window_frames = int(
        #     self.get_parameter("error_window_frames").value
        # )
        # self.error_smoothing_alpha = float(
        #     self.get_parameter("error_smoothing_alpha").value
        # )
        # self.error_window_frames = max(3, self.error_window_frames)
        # if self.error_window_frames % 2 == 0:
        #     self.error_window_frames += 1

        # self.error_history = [0.0] * self.error_window_frames
        # self.smoothed_error = 0.0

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
            LaneErrors,
            self.err,
            1
        )


        self.pixel = 0.003125

        self.shift = 0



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

        # кропаем оригинальный кадр, чтобы брать только дорогу
        frame_crop = frame[crop_top:crop_bottom, :]

        frame_crop_msg = self.bridge.cv2_to_imgmsg(frame_crop, encoding="bgr8", header=ros_frame.header)

        frame_crop_h, frame_crop_w = frame_crop.shape[:2]

        # преобразуем и кропаем второй раз, чтобы убрать черные области снизу
        res = cv2.warpPerspective(
            frame_crop,
            H,
            (640, 178),
        )[
            :int(.5 * frame_crop_h),
            :
        ]


        h, w = res.shape[:2]

        hsv = cv2.cvtColor(res, cv2.COLOR_BGR2HSV)

        yellow_mask = cv2.inRange(
            hsv, self.yellow_hsv_min, self.yellow_hsv_max
        )
        white_mask = cv2.inRange(
            hsv, self.white_hsv_min, self.white_hsv_max
        )

        # делаем общую маску всех объектов
        mask = cv2.bitwise_or(yellow_mask, white_mask)

        # накладываем на общий кадр с объектами
        res = cv2.bitwise_and(res, res, mask=mask)


        # NOTE: центр кадра
        target_x = (w - 1) / 2.
        scan_line_start = 0
        scan_line_end = h - 1
        target_y = (scan_line_start + scan_line_end) // 2

        if self.scan_lines == 1:
            scan_ys = np.array([target_y], dtype=int)
        else:
            scan_ys = np.unique(
                np.linspace(
                    scan_line_start,
                    scan_line_end,
                    self.scan_lines
                ).astype(int)
            )

        # центр кадра по осям
        cv2.line(
            res,
            (int(target_x), 0),
            (int(target_x), h-1),
            (127, 0, 255),
            1
        )
        lane_points = []
        lane_errors = [0.0] * len(scan_ys)
        lane_valid = [False] * len(scan_ys)
        scan_y_norm = [
            float(scan_y - scan_line_start) / max(1, scan_line_end - scan_line_start)
            for scan_y in scan_ys
        ]

        for line_index, scan_y in enumerate(scan_ys):
            scan_y = int(scan_y)
            cv2.line(
                res,
                (0, scan_y),
                (w - 1, scan_y),
                (127, 0, 255),
                1
            )

            yellow_x = np.flatnonzero(yellow_mask[scan_y, :])
            white_x = np.flatnonzero(white_mask[scan_y, :])

            if yellow_x.size and white_x.size:
                yellow_x_max = int(yellow_x.max())
                white_x_min = int(white_x.min())

                if 240 <= (white_x_min - yellow_x_max) <= 400:
                    center_x = (yellow_x_max + white_x_min) / 2.0
                    lane_points.append((center_x, scan_y))
                    err = (center_x - self.shift - target_x) / (w / 2.0)
                    lane_errors[line_index] = (
                        err if abs(err) >= self.pixel * 9 else 0.0
                    )
                    lane_valid[line_index] = True

                    cv2.circle(res, (yellow_x_max, scan_y), 3, (0, 255, 255), -1)
                    cv2.circle(res, (white_x_min, scan_y), 3, (255, 255, 255), -1)
                    cv2.circle(res, (int(center_x), scan_y), 3, (255, 0, 255), -1)

        minimum_valid_lines = max(
            1,
            int(np.ceil(len(scan_ys) * self.min_valid_percent / 100.0))
        )
        frame_valid = len(lane_points) >= minimum_valid_lines
        heading_error = 0.0

        if frame_valid and len(lane_points) >= 4:
            lane_x = np.asarray(
                [point[0] for point in lane_points],
                dtype=np.float64
            )
            lane_y = np.asarray(
                [point[1] for point in lane_points],
                dtype=np.float64
            )

            if np.ptp(lane_y) >= 0.4 * max(1, h - 1):
                centered_y = lane_y - np.mean(lane_y)
                y_variance = float(np.dot(centered_y, centered_y))

                if y_variance > 1e-6:
                    centered_x = lane_x - np.mean(lane_x)
                    slope = float(np.dot(centered_y, centered_x) / y_variance)
                    heading_error = float(np.arctan(-slope))

        if frame_valid:
            center_x = float(np.median([point[0] for point in lane_points]))
            cv2.circle(res, (int(center_x), target_y), 4, (0, 255, 0), -1)
            cv2.line(
                res,
                (int(center_x), 0),
                (int(center_x), h - 1),
                (0, 255, 0),
                1
            )

        lane_errors_msg = LaneErrors()
        lane_errors_msg.header = ros_frame.header
        lane_errors_msg.errors = lane_errors
        lane_errors_msg.scan_y_norm = scan_y_norm
        lane_errors_msg.valid = lane_valid
        lane_errors_msg.frame_valid = frame_valid
        lane_errors_msg.heading_error = heading_error
        self.err_pub.publish(lane_errors_msg)



        self.image_out_pub.publish(
            self.bridge.cv2_to_imgmsg(res, encoding="bgr8", header=ros_frame.header)
        )







        return

        center_crop_y = h // 2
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
        yellow_x = np.flatnonzero(yellow_mask[center_crop_y, int(0.2*w):int(.3 * w)] > 0)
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
