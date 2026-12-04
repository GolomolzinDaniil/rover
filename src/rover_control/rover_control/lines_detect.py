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
            Float32,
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
        target_y = int(2 * h / 3)

        # центр кадра по осям
        cv2.line(
            res,
            (int(target_x), 0),
            (int(target_x), h-1),
            (127, 0, 255),
            1
        )
        cv2.line(
            res,
            (0, target_y),
            (w-1, target_y),
            (127, 0, 255),
            1
        )


        yellow_left, yellow_right = 10, 30
        yl, yr = int(yellow_left / 100. * w), int(yellow_right / 100. * w)

        # но учитываем края. нужно кропнуть по бокам преобразованного
        yellow_x = np.flatnonzero(
            yellow_mask[
                target_y,
                #yl:yr # FIXME: временное решение кропа, подобрать
            ]
        )
        # NOTE: лучше процентаж от другого края
        white_left, white_right = 70, 90
        wl, wr = int(white_left / 100. * w), int(white_right / 100. * w)

        white_x = np.flatnonzero(
            white_mask[
                target_y,
                #wl:wr # FIXME: временное решение кропа, подобрать
            ]
        )

        # линии ограничивающие кропы поиска полос
        cv2.line(
            res,
            (yl, 0),
            (yl, h-1),
            (255, 0, 255),
            1,
        )
        cv2.line(
            res,
            (yr, 0),
            (yr, h-1),
            (255, 0, 255),
            1,
        )
        cv2.line(
            res,
            (wl, 0),
            (wl, h-1),
            (255, 0, 255),
            1,
        )
        cv2.line(
            res,
            (wr, 0),
            (wr, h-1),
            (255, 0, 255),
            1,
        )

        if yellow_x.size and white_x.size:

            # рисуем круги в координатах, которые участвуют в расчетах
            #yellow_x_max = int(yellow_x.max()) + yl
            yellow_x_max = int(yellow_x.max())

            #white_x_min  = int(white_x.min()) + wl
            white_x_min  = int(white_x.min())


            if 240 <= (white_x_min - yellow_x_max) <= 400:

                cv2.circle(res, (yellow_x_max, target_y), 3, (0, 255, 255), -1)
                cv2.circle(res, (white_x_min, target_y), 3, (255, 255, 255), -1)

                # круг вычисленного текущего центра ровера
                center_x = (yellow_x_max + white_x_min) / 2

                cv2.circle(res, (int(center_x), target_y), 3, (255, 0, 255), -1)

                cv2.line(res, (int(center_x), 0), (int(center_x), h-1), (255, 0, 255), 1)

                # NOTE: другое вычисление ошибки???

                # вычисление ошибки (отклонение от центра)
                


                err = (center_x - self.shift - target_x) / (w / 2.0)

                self.err_pub.publish(
                    Float32(
                        data= err if abs(err) >= self.pixel * 9 else 0.
                    )
                )

            # else:

                
                    

                # NOTE: ограничение на максимальную ошибку???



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
