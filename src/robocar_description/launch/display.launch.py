"""RViz demonstration only: sliders publish synthetic wheel angles."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    package=Path(get_package_share_directory('robocar_description'))
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(package/'launch/description.launch.py'))),
        Node(package='joint_state_publisher_gui',executable='joint_state_publisher_gui',
             name='joint_state_publisher_gui',output='screen'),
        Node(package='rviz2',executable='rviz2',name='rviz2',arguments=['-d',str(package/'rviz/robocar.rviz')]),
    ])
