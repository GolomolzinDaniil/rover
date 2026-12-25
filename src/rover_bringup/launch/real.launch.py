"""Physical sensors and isolated diagnostics. No autopilot or bridge."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, Shutdown)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def nodes(context):
    mode = LaunchConfiguration('mode').perform(context)
    description = Path(get_package_share_directory('robocar_description'))
    config = Path('/ws/hardware/real.yaml')
    geometry = yaml.safe_load(config.read_text())['drive_course']['ros__parameters']
    x, y, z = geometry['camera_xyz']
    actions = [IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(description / 'launch/description.launch.py')),
        launch_arguments={'use_sim_time': 'false', 'camera_xyz': f'{x} {y} {z - .0425}',
                          'camera_rpy': f"0 {geometry['camera_pitch']} 0"}.items())]
    if mode != 'lidar':
        actions.append(ExecuteProcess(cmd=['python3', '/ws/hardware/camera.py'],
                                      output='screen', on_exit=Shutdown()))
    if mode != 'camera' and Path('/dev/ttyS0').exists():
        actions.append(Node(package='sllidar_ros2', executable='sllidar_node',
                            parameters=[{'serial_port': '/dev/ttyS0', 'serial_baudrate': 460800,
                                         'frame_id': 'laser_frame', 'scan_mode': 'Standard',
                                         'inverted': False, 'angle_compensate': True,
                                         'use_sim_time': False}]))
    if mode == 'dry-run':
        actions.append(Node(package='rover_control', executable='drive_course',
                            parameters=[str(config), {'use_sim_time': False, 'dry_run': True}],
                            remappings=[('/color/image', '/camera/image_raw'),
                                        ('/color/camera_info', '/camera/camera_info')]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='camera',
                              choices=['camera', 'sensors', 'lidar', 'dry-run']),
        OpaqueFunction(function=nodes),
    ])
