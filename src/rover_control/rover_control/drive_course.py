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
        self.kp = 4.3
        self.kp_weights = (0.7, 2.0)  # минимальный и максимальный множители к kp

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
        if (
            len(curr_err.errors) == 0
            or len(curr_err.errors) != len(curr_err.scan_y_norm)
            or len(curr_err.errors) != len(curr_err.valid)
        ):
            return

        weighted_error = 0.0
        weight_sum = 0.0

        for error, scan_y, is_valid in zip(
            curr_err.errors,
            curr_err.scan_y_norm,
            curr_err.valid,
        ):
            if not is_valid or not math.isfinite(error) or not math.isfinite(scan_y):
                continue

            # scan_y: 0 — верхняя линия, 1 — линия ближе к центру кадра.
            position = max(0.0, min(1.0, scan_y))
            weight = math.exp(
                math.log(self.kp_weights[0])
                + position * math.log(self.kp_weights[1] / self.kp_weights[0])
            )
            weighted_error += error * weight
            weight_sum += weight

        if weight_sum == 0.0:
            return

        error = weighted_error / weight_sum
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

