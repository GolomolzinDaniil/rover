# Adapted for Rover from Lijnx/autorace-2026 (1a0e5a1), robocar_lane/robocar_lane/node.py.
# SPDX-License-Identifier: Apache-2.0

"""ROS 2 adapter for steering and the sensor watchdog."""
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Float32, String
import yaml

from .construction import Slalom
from .control import front_range, Steering, stop_reason
from .gate import Gate, GateDetector
from .markers import Markers, traffic_light
from .race import Race
from .vision import LaneDetector


class DriveCourse(Node):
    """Track the lane while both camera and front scan are valid."""

    def __init__(self):
        super().__init__('drive_course')
        config = Path(get_package_share_directory('rover_control')) / 'config' / 'lane.yaml'
        defaults = yaml.safe_load(config.read_text())['drive_course']['ros__parameters']
        self.p = {
            key: self.declare_parameter(key, value, ParameterDescriptor(read_only=True)).value
            for key, value in defaults.items()
        }
        drive = self.declare_parameter('drive', False, ParameterDescriptor(read_only=True)).value
        if not (0 < self.p['speed'] <= .40 and 0 < self.p['max_yaw_rate'] <= 1.25
                and 0 < self.p['camera_timeout'] <= .4 and 0 < self.p['scan_timeout'] <= .5
                and .35 <= self.p['stop_range'] < self.p['clear_range']
                and 0 < self.p['front_half_angle'] <= math.pi and self.p['integral_limit'] >= 0
                and all(math.isfinite(v) for v in self.p.values() if isinstance(v, float))):
            raise ValueError('Invalid velocity or watchdog limits')
        self.steering = Steering(self.p)
        self.race = Race(self.p)
        self.slalom = Slalom(self.p)
        self.gate = Gate(self.p)
        self.pose = None
        self.tape_visible = False
        self.bridge = CvBridge()
        self.calibration = self.detector = None
        self.image_stamp = self.scan_stamp = None
        self.error = self.distance = self.state = None
        self.blocked = False
        self.yaw_rate = None

        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, '/color/camera_info', self.on_info, sensor)
        self.create_subscription(Image, '/color/image', self.on_image, sensor)
        self.create_subscription(LaserScan, '/scan', self.on_scan, sensor)
        self.create_subscription(Odometry, '/odom', self.on_odom, sensor)
        self.debug_pub = self.create_publisher(Image, '/lane/debug', sensor)
        self.error_pub = self.create_publisher(Float32, '/lane/error_m', 1)
        status = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/lane/status', status)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 1) if drive else None
        self.create_timer(.025, self.control)
        self.get_logger().info('Drive enabled' if drive else 'Preview only: no /cmd_vel publisher')

    def on_info(self, msg):
        calibration = (msg.width, msg.height, tuple(msg.k), tuple(msg.d), msg.distortion_model)
        if calibration == self.calibration:
            return
        self.calibration = calibration
        self.tape_visible = False
        self.detector = self.error = None
        if (msg.distortion_model not in ('', 'plumb_bob', 'rational_polynomial')
                or len(msg.d) not in (0, 4, 5, 8, 12, 14)
                or not all(math.isfinite(v) for v in (*msg.k, *msg.d))
                or msg.k[0] <= 0 or msg.k[4] <= 0):
            self.get_logger().error('Require calibrated pinhole camera intrinsics')
            return
        self.detector = LaneDetector(msg.k, msg.d, self.p)
        self.markers = Markers(self.detector, self.p)
        self.gate_detector = GateDetector(self.detector, msg.k, msg.d, self.p)

    def on_odom(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self.race.odom_stamp is not None and stamp <= self.race.odom_stamp:
            return
        pos, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y**2 + q.z**2))
        if not math.isfinite(yaw) or not .99 < q.x**2 + q.y**2 + q.z**2 + q.w**2 < 1.01:
            self.pose = None
            self.race.odom_stamp = None
            return
        self.race.odometry(stamp, pos.x, pos.y, msg.twist.twist.linear.x)
        self.pose = (pos.x, pos.y, yaw) if self.race.odom_stamp is not None else None

    def observe_markers(self, stamp, bgr, road):
        if self.race.phase == 'waiting':
            light = traffic_light(bgr, self.p['light_roi'])
            green, _ = self.markers.acceleration(road)
            self.race.observe(stamp, light=light, on_green=green)
        elif self.race.phase == 'sprint':
            green, distance = self.markers.acceleration(road)
            self.race.observe(stamp, on_green=green, distance=distance)
        elif self.race.phase == 'lap' and not self.slalom.active:
            late_lap = self.race.travel >= self.p['min_lap_m']
            if self.gate.phase != 'done' and (self.slalom.done or late_lap):
                if self.race.odom_stamp is None:
                    return
                dt = stamp - self.race.odom_stamp
                if abs(dt) > self.p['odom_timeout']:
                    self.gate.reset_confirmation()
                    return
                travel = self.race.travel + self.race.velocity * dt
                front = None
                if (self.scan_stamp is not None
                        and abs(stamp - self.scan_stamp) <= self.p['scan_timeout']):
                    front = self.distance
                self.gate.observe_image(self.gate_detector, stamp, travel, bgr, road, front)
            if late_lap and self.gate.phase in ('search', 'done'):
                self.race.observe(stamp, distance=self.markers.finish(road))

    def on_image(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.image_stamp is not None and stamp <= self.image_stamp <= now:
            return
        self.image_stamp = stamp
        self.error = self.yaw_rate = None
        self.tape_visible = False
        if (self.detector is None or self.calibration[:2] != (msg.width, msg.height)
                or now - stamp > self.p['camera_timeout']):
            return
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            lane = self.detector.detect(bgr)
            self.observe_markers(stamp, bgr, lane.road)
        except (CvBridgeError, cv2.error, ValueError) as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=2.0)
            return
        self.tape_visible = bool(lane.yellow.any() or lane.white.any())
        self.error = lane.error
        if self.error is not None:
            self.error_pub.publish(Float32(data=self.error))
        if self.debug_pub.get_subscription_count():
            display = self.detector.debug(bgr, lane)
            status = self.state or self.race.phase
            if status.startswith('gate_'):
                status += f' arm={self.gate.arm}'
                cv2.putText(display, f'lidar={self.gate.clearance}', (10, 55),
                            cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 255), 2)
            cv2.putText(display, status, (10, 28), cv2.FONT_HERSHEY_SIMPLEX,
                        .7, (0, 255, 255), 2)
            debug = self.bridge.cv2_to_imgmsg(display, 'bgr8')
            debug.header = msg.header
            self.debug_pub.publish(debug)

    def on_scan(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self.scan_stamp is not None and stamp <= self.scan_stamp:
            return
        self.scan_stamp = stamp
        self.distance = front_range(msg, self.p['laser_yaw'], self.p['front_half_angle'])
        if self.gate.phase not in ('search', 'done'):
            dt = stamp - self.race.odom_stamp if self.race.odom_stamp is not None else math.inf
            if abs(dt) <= self.p['odom_timeout']:
                self.gate.observe_scan(stamp, self.race.travel + self.race.velocity * dt, msg)
            else:
                self.gate.clearance = 'unknown'
                self.gate.reset_confirmation()
        if self.race.phase == 'lap' and not self.slalom.done:
            if self.pose is None or abs(stamp - self.race.odom_stamp) > self.p['odom_timeout']:
                if self.slalom.active:
                    self.distance = None
                return
            self.distance = self.slalom.update(msg, self.pose, self.distance)

    def publish(self, speed, yaw_rate):
        if self.cmd_pub is None:
            return
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        cmd.twist.linear.x = speed
        cmd.twist.angular.z = yaw_rate
        self.cmd_pub.publish(cmd)

    def control(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        # Boxes can hide the lane centre. During the slalom require visible
        # tape and a lidar-localised target, while keeping all sensor timeouts.
        error = self.error
        if self.slalom.active:
            error = None
            if self.tape_visible and self.pose is not None:
                x, y, _ = self.slalom.local(self.pose)
                error = self.slalom.path(x)[0] - y
        reason = stop_reason(now, self.image_stamp, self.scan_stamp,
                             error, self.distance, self.p, self.blocked)
        detail = ''
        if reason == 'obstacle':
            limit = self.p['clear_range' if self.blocked else 'stop_range']
            detail = self.slalom.hazard or f'front={self.distance:.3f}m limit={limit:.3f}m'
            self.blocked = True
        elif reason == 'stale_camera' and self.image_stamp is not None:
            detail = f'age={now - self.image_stamp:.3f}s'
        elif reason is None:
            self.blocked = False
        if self.cmd_pub is None:
            state = 'preview/' + (reason or self.race.light)
        else:
            speed, state = self.race.command(now, reason)
            if state == 'lap' and not self.slalom.active:
                speed, state = self.gate.command(
                    speed, self.race.travel, self.race.velocity, self.race.odom_stamp)
                if state.startswith('gate_'):
                    distance = self.gate.distance(self.race.travel)
                    detail = (f'arm={self.gate.arm} lidar={self.gate.clearance} '
                              f'distance={distance:.3f}m')
            elif not speed:
                self.gate.reset_confirmation()
            if speed and self.slalom.active:
                self.steering.reset()
                self.yaw_rate = None
                speed, yaw_rate, state = self.slalom.command(self.pose)
                self.publish(speed, yaw_rate)
            else:
                self.drive(speed)
        if state != self.state:
            self.get_logger().info(f'{state} {detail}'.rstrip())
            self.state = state
            self.status_pub.publish(String(data=state))

    def drive(self, speed):
        if not speed:
            self.steering.reset()
            self.yaw_rate = None
            self.publish(0., 0.)
        else:
            if self.yaw_rate is None:
                self.yaw_rate = self.steering.update(self.error, self.image_stamp)
            self.publish(speed, self.yaw_rate)


def main(args=None):
    # Keep the ROS context alive until the last zero has been sent on Ctrl-C.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = DriveCourse()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish(0., 0.)
        node.destroy_node()
        rclpy.try_shutdown()
