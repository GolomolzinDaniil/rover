#!/usr/bin/env python3

import cv2
import numpy as np

import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32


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
            "center", "/lines/center"
        )
        self.declare_parameter("top", 70.0)
        self.declare_parameter("bottom", 84.0)
        # верхние/нижние пороги желтых/белых полос (от светлого желтого до темного желтого)
        self.hsv_defaults = {
            "yellow_hsv_min": (15,  70,  70),
            "yellow_hsv_max": (40,  255, 255),
            "white_hsv_min":  (0,   0,   225),
            "white_hsv_max":  (179, 70,  255)
        }
        for name, default in self.hsv_defaults.items():
            self.declare_parameter(name, default)
            setattr(self, name, tuple(self.get_parameter(name).value)
            )

        self.image_in = str(
            self.get_parameter("image_in").value
        )
        self.image_out = str(
            self.get_parameter("image_out").value
        )
        self.center = str(
            self.get_parameter("center").value
        )
        self.top = float(
            self.get_parameter("top").value
        )
        self.bottom = float(
            self.get_parameter("bottom").value
        )

        self.bridge = CvBridge()

        # получение кадра с камеры
        self.create_subscription(
            Image,
            self.image_in,
            self.image_callback,
            qos_profile_sensor_data
        )
        # публикацаия обработанного изображения
        self.image_out_pub = self.create_publisher(
            Image,
            self.image_out,
            10
        )
        # публикация центра дороги относительно полос
        self.center_pub = self.create_publisher(
            Float32,
            self.center,
            10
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

        h, w = frame.shape[:2]

        top = int(self.top / 100 * h)
        bottom = int(self.bottom / 100 * h)
        crop = frame[top:bottom, :]

        # NOTE: имеет ли смысл crop?
        hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)

        yellow_mask = cv2.inRange(
            hsv, self.yellow_hsv_min, self.yellow_hsv_max
        )
        white_mask = cv2.inRange(
            hsv, self.white_hsv_min, self.white_hsv_max
        )
        yellow_mask[:, int(0.55 * w):] = 0
        white_mask[:, :int(0.45 * w)] = 0
        mask = cv2.bitwise_or(yellow_mask, white_mask)

        res = np.zeros_like(frame)
        res[top:bottom, :] = cv2.bitwise_and(crop, crop, mask=mask)
        
        self.image_out_pub.publish(
            self.bridge.cv2_to_imgmsg(res, encoding="bgr8", header=ros_frame.header)
        )

        # возьмем строку центра кропа, для вычисления центрального положения
        center_crop_y = crop.shape[0] // 2 
        yellow_x = np.flatnonzero(yellow_mask[center_crop_y, :] > 0)
        white_x  = np.flatnonzero(white_mask[center_crop_y, :] > 0)

        if not yellow_x.size or not white_x.size:
            return

        yellow_x = yellow_x.max()
        white_x  = white_x.min()
        if yellow_x >= white_x:
            return

        self.center_pub.publish(
            Float32(data=(yellow_x + white_x) / 2)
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
