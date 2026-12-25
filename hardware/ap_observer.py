"""Read parameters or normalize experimental IMU samples from the course firmware."""
import math
import sys
import time

import rclpy
from builtin_interfaces.msg import Time
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from robocar_runtime.core import APClock
from robocar_runtime.runtime import ns, stamp
from sensor_msgs.msg import Imu


def read_parameters(node):
    client = node.create_client(GetParameters, '/ap/get_parameters')
    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError('No /ap/get_parameters')
    groups = [
        'DDS_ENABLE DDS_DOMAIN_ID SERIAL1_PROTOCOL SERIAL1_BAUD BRD_SER1_RTSCTS BRD_TYPE',
        'AHRS_EKF_TYPE EK3_ENABLE EK3_SRC1_POSXY EK3_SRC1_VELXY EK3_SRC1_POSZ EK3_SRC1_VELZ EK3_SRC1_YAW AHRS_OPTIONS',
        'WENC_TYPE WENC2_TYPE WENC_CPR WENC2_CPR WENC_RADIUS WENC2_RADIUS',
        'SERVO1_FUNCTION SERVO3_FUNCTION MOT_THR_MIN MOT_THR_MAX',
    ]
    for group in groups:
        names = group.split()
        future = client.call_async(GetParameters.Request(names=names))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        if not future.done():
            raise RuntimeError('Parameter read timeout')
        for name, value in zip(names, future.result().values, strict=True):
            print(name, {1: value.bool_value, 2: value.integer_value,
                         3: value.double_value}.get(value.type, 'unavailable'))


def normalize(node):
    clock = APClock()
    pub = node.create_publisher(Imu, '/imu', qos_profile_sensor_data)

    def on_time(msg):
        clock.observe(ns(msg), time.time_ns(), time.monotonic())

    def on_imu(msg):
        mapped = clock.map(ns(msg.header.stamp), time.time_ns(), time.monotonic())
        if mapped is None or msg.header.frame_id != 'base_link_ned':
            node.get_logger().warning('IMU clock/frame not confirmed', throttle_duration_sec=5.)
            return
        output = Imu()
        output.header.stamp = stamp(mapped)
        output.header.frame_id = 'imu_link'
        # Firmware sends FRD vectors. The optical and IMU mounts are independent.
        for raw, result in [(msg.angular_velocity, output.angular_velocity),
                            (msg.linear_acceleration, output.linear_acceleration)]:
            if not all(map(math.isfinite, (raw.x, raw.y, raw.z))):
                return
            result.x, result.y, result.z = raw.x, -raw.y, -raw.z
        # The experimental orientation field has no verified ROS convention.
        output.orientation_covariance[0] = -1.
        pub.publish(output)

    node.create_subscription(Time, '/ap/time', on_time, qos_profile_sensor_data)
    node.create_subscription(Imu, '/ap/imu/experimental/data', on_imu, qos_profile_sensor_data)
    rclpy.spin(node)


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('rover_ap_observer')
    try:
        {'real-imu': normalize, 'real-params': read_parameters}[sys.argv[1]](node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
