"""Launch only the selected hardware or a detached course preview."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    mode = os.environ.get('ROVER_MODE', 'real-dry-run')
    folder = Path(__file__).parent
    actions = []
    if mode in ('real-camera', 'real-sensors', 'real-lidar'):
        share = Path(get_package_share_directory('robocar_description'))
        config = yaml.safe_load((folder / 'real.yaml').read_text())['drive_course']['ros__parameters']
        x, y, z = config['camera_xyz']
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/description.launch.py')),
            launch_arguments={'use_sim_time': 'false',
                              'camera_xyz': f'{x} {y} {z - 0.0425}',
                              'camera_rpy': f"0 {config['camera_pitch']} 0"}.items()))

    def add(package, executable, params=None, **kwargs):
        actions.append(Node(package=package, executable=executable, output='screen',
                            parameters=[{'use_sim_time': False}, *(params or [])],
                            on_exit=Shutdown(), **kwargs))

    if mode in ('real-camera', 'real-sensors'):
        actions.append(ExecuteProcess(
            cmd=['python3', str(folder / 'camera.py')], output='screen',
            on_exit=Shutdown(), additional_env={
                'ROVER_CAMERA_INFO': '/ws/calibration/camera.yaml'}))
    if mode == 'real-lidar' or (mode == 'real-sensors' and Path('/dev/ttyS0').exists()):
        add('sllidar_ros2', 'sllidar_node', [{
            'channel_type': 'serial', 'serial_port': '/dev/ttyS0', 'serial_baudrate': 460800,
            'frame_id': 'laser_frame', 'scan_mode': 'Standard', 'inverted': False,
            'angle_compensate': True}])
    if mode == 'real-dry-run':
        # Exercise the full state machine. No connection to the runtime command input.
        add('rover_control', 'drive_course', [str(folder / 'real.yaml'), {'dry_run': True}],
            remappings=[('/color/image', '/camera/image_raw'),
                        ('/color/camera_info', '/camera/camera_info')])
    if mode == 'real-odom':
        # Isolate command and service endpoints even when inspecting real EKF data.
        add('robocar_runtime', 'runtime', [{'ap_estimator_verified': True}],
            remappings=[(t, '/rover/isolated' + t) for t in (
                '/cmd_vel', '/ap/cmd_vel', '/ap/mode_switch', '/robocar/enable_control')])
    if not actions:
        raise ValueError(mode)
    return LaunchDescription(actions)
