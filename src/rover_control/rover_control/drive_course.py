#!/usr/bin/env python3

import math
import threading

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
            "linear", 0.2
        )
        # угловая скорость
        self.declare_parameter(
            "angular", 0.0
        )
        self.declare_parameter(
            "deadband", 0.03
        )
        self.declare_parameter(
            "max_angular_speed", 1.25
        )
        self.declare_parameter(
            "heading_kp", 3.5
        )
        self.declare_parameter(
            "heading_deadband", 0.08
        )
        self.declare_parameter(
            "upper_edge_weight", 0.7
        )
        self.declare_parameter(
            "lower_edge_weight", 0.4
        )
        self.declare_parameter(
            "max_lost_frames", 60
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
        self.max_angular_speed = min(
            1.25,
            max(0.01, float(self.get_parameter("max_angular_speed").value))
        )
        self.heading_kp = max(
            0.0,
            float(self.get_parameter("heading_kp").value)
        )
        self.heading_deadband = max(
            0.0,
            float(self.get_parameter("heading_deadband").value)
        )
        self.upper_edge_weight = min(
            1.0,
            max(0.01, float(self.get_parameter("upper_edge_weight").value))
        )
        self.lower_edge_weight = min(
            1.0,
            max(0.01, float(self.get_parameter("lower_edge_weight").value))
        )
        self.max_lost_frames = max(
            1,
            int(self.get_parameter("max_lost_frames").value)
        )


        # NOTE:
        self.kp = 9.6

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
        self.last_command = Twist()
        self.has_valid_command = False
        self.lost_frames = 0
        self.straight_command_sent = False

    def err_in_callback(
        self,
        curr_err: LaneErrors
    ):
        twist = Twist()
        if (
            not curr_err.frame_valid
            or not math.isfinite(curr_err.heading_error)
            or len(curr_err.errors) == 0
            or len(curr_err.errors) != len(curr_err.scan_y_norm)
            or len(curr_err.errors) != len(curr_err.valid)
        ):
            self.handle_lost_frame()
            return

        valid_rows = [
            (line_index, error, scan_y)
            for line_index, (error, scan_y, is_valid) in enumerate(zip(
                curr_err.errors,
                curr_err.scan_y_norm,
                curr_err.valid,
            ))
            if is_valid and math.isfinite(error) and math.isfinite(scan_y)
        ]
        if not valid_rows:
            self.handle_lost_frame()
            return

        weighted_error = 0.0
        weight_sum = 0.0
        center_index = (len(curr_err.errors) - 1) / 2.0
        for line_index, error, scan_y in valid_rows:
            if line_index < center_index:
                distance_from_center = center_index - line_index
                max_distance = max(1.0, center_index)
                edge_weight = self.upper_edge_weight
            elif line_index > center_index:
                distance_from_center = line_index - center_index
                max_distance = max(1.0, len(curr_err.errors) - 1 - center_index)
                edge_weight = self.lower_edge_weight
            else:
                distance_from_center = 0.0
                max_distance = 1.0
                edge_weight = 1.0

            distance_ratio = distance_from_center / max_distance
            weight = 1.0 - (1.0 - edge_weight) * distance_ratio
            weighted_error += error * weight
            weight_sum += weight

        if weight_sum == 0.0:
            self.handle_lost_frame()
            return

        error = weighted_error / weight_sum
        heading_error = float(curr_err.heading_error)
        if abs(heading_error) <= self.heading_deadband:
            heading_error = 0.0
        else:
            heading_error -= math.copysign(
                self.heading_deadband,
                heading_error
            )

        twist.linear.x = self.linear

        angular = 0.0
        if abs(error) > self.deadband:
            angular -= self.kp * error

        angular -= self.heading_kp * heading_error
        twist.angular.z = max(
            -self.max_angular_speed,
            min(self.max_angular_speed, angular),
        )

        # if curr_err.data:
        #     twist.linear.x = 0.
        #     twist.angular.z = 0.0

        self.commands_pub.publish(
            twist
        )
        self.last_command = twist
        self.has_valid_command = True
        self.lost_frames = 0
        self.straight_command_sent = False
        return

    def handle_lost_frame(self):
        if not self.has_valid_command or self.straight_command_sent:
            return

        self.lost_frames += 1

        if self.lost_frames < self.max_lost_frames:
            self.commands_pub.publish(self.last_command)
        else:
            straight_twist = Twist()
            straight_twist.linear.x = self.linear
            self.commands_pub.publish(straight_twist)
            self.last_command = straight_twist
            self.straight_command_sent = True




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

