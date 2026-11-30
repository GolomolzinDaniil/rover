#!/usr/bin/env python3

import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32



class DriveCourse(Node):
    '''
    Action-node
    по умолчанию определяет оптимальные параметры Twist, чтобы машинка ехала по центру дороги.

    Дополнительные сценарии ("Светофор", "Стройка", и тп) будут переопределять/дополнять параметры Twist
    '''

    def __init__(self):
        super().__init__(
            "drive_course"
        )
        # чтение координат центра между полосами доороги
        self.declare_parameter(
            "err_in", "/lines/err"
        )
        # публикация команд
        self.declare_parameter(
            "commands", "/cmd_vel"
        )
        # линейная скорость
        self.declare_parameter(
            "linear", 0.05
        )
        # угловая скорость
        self.declare_parameter(
            "angular", 0.0
        )

        self.err_in = str(
            self.get_parameter("err_in").value
        )
        self.commands = str(
            self.get_parameter("commands").value
        )
        self.linear = float(
            self.get_parameter("linear").value
        )
        self.angular = float(
            self.get_parameter("angular").value
        )

        # NOTE:
        self.kp = 0.5

        self.err_in_pub = self.create_subscription(
            Float32,
            self.err_in,
            self.err_in_callback,
            10 # FIXME: временная заглушка
        )
        self.commands_pub = self.create_publisher(
            Twist,
            self.commands,
            10 # FIXME: заглушка
        )


    def err_in_callback(
        self,
        curr_err: Float32
    ):
        twist = Twist()
        twist.linear.x = self.linear
        twist.angular.z = max(-0.8, min(0.8, -self.kp * curr_err.data))
        #twist.angular.z = -self.kp * curr_err.data

        self.commands_pub.publish(
            twist
        )


def main(args=None):
    rclpy.init(args=args)
    node = DriveCourse()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

