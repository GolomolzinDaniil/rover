#!/usr/bin/env python3

import math
import threading
import time
from statistics import median

import rclpy
from geometry_msgs.msg import Twist
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rover_interfaces.msg import LaneErrors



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
            "linear", 0.1
        )
        # угловая скорость
        self.declare_parameter(
            "angular", 0.0
        )
        self.declare_parameter(
            "deadband", 0.01
        )

        self.err_in = str(
            self.get_parameter("err_in").value
        )
        self.commands = str(
            self.get_parameter("commands").value
        )


        # self.speed = 2.
        self.linear = float(
            self.get_parameter("linear").value
        )


        self.angular = float(
            self.get_parameter("angular").value
        )
        self.deadband = float(
            self.get_parameter("deadband").value
        )


        # NOTE:
        #self.kp = 4.3
        self.kp = 5.

        self.err_in_pub = self.create_subscription(
            LaneErrors,
            self.err_in,
            self.err_in_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        )
        self.commands_pub = self.create_publisher(
            Twist,
            self.commands,
            1
        )


    def err_in_callback(
        self,
        curr_err: LaneErrors
    ):
        twist = Twist()
        if not curr_err.frame_valid or (
            len(curr_err.errors) == 0
            or len(curr_err.errors) != len(curr_err.scan_y_norm)
            or len(curr_err.errors) != len(curr_err.valid)
        ):
            return

        valid_errors = [
            error
            for error, is_valid in zip(curr_err.errors, curr_err.valid)
            if is_valid and math.isfinite(error)
        ]
        if not valid_errors:
            return

        error = median(valid_errors)
        twist.linear.x = self.linear

        if abs(error) > self.deadband:
            twist.angular.z = -self.kp * error

        # if curr_err.data:
        #     twist.linear.x = 0.
        #     twist.angular.z = 0.0

        self.commands_pub.publish(
            twist
        )
        return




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

