"""Real-robot TF description. Joint states must come from encoder/driver software."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

ARGUMENTS={
    'wheel_radius':('0.0425','Rolling radius in metres; calibrate under load'),
    'wheel_width':('0.022','Drive wheel width in metres'),
    'track':('0.1938','Drive wheel centre separation in metres'),
    'laser_xyz':('','Laser scan origin XYZ relative to base_link; empty uses photo estimate'),
    'laser_rpy':('','Laser scan frame RPY; empty uses the C1 mount in Xacro'),
    'camera_xyz':('','Camera optical centre XYZ relative to base_link; empty uses photo estimate'),
    'camera_rpy':('0 0 0','Camera body-frame RPY; optical convention applied separately'),
    'imu_xyz':('','IMU origin XYZ relative to base_link; empty uses housing-centre estimate'),
    'imu_rpy':('0 0 0','ROS IMU frame RPY relative to base_link; verify physical mounting'),
}

def publish(context):
    package=Path(get_package_share_directory('robocar_description'))
    mappings={key:LaunchConfiguration(key).perform(context) for key in ARGUMENTS}
    mappings={key:value for key,value in mappings.items() if value.strip()}
    description=xacro.process_file(str(package/'urdf/robocar.urdf.xacro'),mappings=mappings).toxml()
    return [Node(package='robot_state_publisher',executable='robot_state_publisher',
                 name='robot_state_publisher',output='screen',parameters=[{
                     'robot_description':ParameterValue(description, value_type=str),
                     'use_sim_time':LaunchConfiguration('use_sim_time').perform(context).lower()=='true'}])]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time',default_value='false',choices=['true','false']),
        *[DeclareLaunchArgument(key,default_value=default,description=description)
          for key,(default,description) in ARGUMENTS.items()],
        OpaqueFunction(function=publish),
    ])
