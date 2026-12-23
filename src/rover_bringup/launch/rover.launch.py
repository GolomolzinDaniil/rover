"""Start the AutoRace circuit, robot, bridge and camera controller."""

from pathlib import Path
from shlex import quote
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable, SetLaunchConfiguration, TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import launch_config
from launch.substitutions import (
    Command, EnvironmentVariable, IfElseSubstitution, LaunchConfiguration,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def select_world(context, world):
    """Place the marker before starting Gazebo, independently of service discovery."""
    if LaunchConfiguration('parking').perform(context) == 'right':
        tree = ET.parse(world)
        pose = tree.find("./world/model[@name='parking_marker']/pose")
        if pose is None:
            raise RuntimeError(f'Missing parking_marker pose in {world}')
        pose.text = '-0.68 0.87 0 0 0 0'
        # Keep the installed world intact and isolate concurrent launches.
        world = Path(launch_config.log_dir) / world.name
        tree.write(world, encoding='utf-8', xml_declaration=True)
    return [SetLaunchConfiguration('track_world_path', quote(str(world)))]


def generate_launch_description():
    """Launch Gazebo running, with RViz available on request."""
    bringup = Path(get_package_share_directory('rover_bringup'))
    model = Path(get_package_share_directory('robocar_description'))
    sim = Path(get_package_share_directory('ros_gz_sim'))
    world = bringup / 'worlds' / 'autorace_2026.sdf'
    gui = bringup / 'config' / 'driving.config'
    xacro = model / 'urdf' / 'robocar.urdf.xacro'
    description = ParameterValue(Command([
        'xacro ', quote(str(xacro)), ' gazebo_sensors:=true gazebo_drive:=true'
    ]), value_type=str)
    display_args = IfElseSubstitution(
        LaunchConfiguration('headless'),
        if_value='-s --headless-rendering',
        else_value=f'--gui-config {quote(str(gui))}',
    )

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', 'autorace_2026', '-name', 'robocar', '-topic', 'robot_description',
                   '-x', LaunchConfiguration('spawn_x'), '-y', LaunchConfiguration('spawn_y'),
                   '-z', LaunchConfiguration('spawn_z'), '-Y', LaunchConfiguration('spawn_yaw')],
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('parking', default_value='left', choices=['left', 'right'],
                              description='Occupied parking bay viewed from the lane'),
        DeclareLaunchArgument('auto_gate', default_value='true',
                              description='Raise the Gazebo gate 3.5 s after the rover stops'),
        DeclareLaunchArgument('auto_green', default_value='true',
                              description='Switch the simulated lamp 5 s after spawning'),
        DeclareLaunchArgument('drive', default_value='true',
                              description='Publish velocity commands in Gazebo'),
        DeclareLaunchArgument('spawn_x', default_value='-1.42'),
        DeclareLaunchArgument('spawn_y', default_value='-1.74'),
        DeclareLaunchArgument('spawn_z', default_value='0.001'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', [
            str(world.parent), ':', str(model.parent), ':',
            EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value=''),
        ]),
        OpaqueFunction(function=select_world, args=[world]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sim / 'launch' / 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': ['-r ', display_args, ' ', LaunchConfiguration('track_world_path')],
                'on_exit_shutdown': 'true',
            }.items(),
        ),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True, 'robot_description': description}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': str(bringup / 'config' / 'bridge.yaml')}]),
        RegisterEventHandler(OnProcessExit(
            target_action=spawn,
            on_exit=[TimerAction(
                period=5.0,
                actions=[ExecuteProcess(
                    cmd=[str(bringup / 'scripts' / 'track_control.py'), 'light', 'green'],
                    output='screen',
                )],
            )],
        ), condition=IfCondition(LaunchConfiguration('auto_green'))),
        spawn,
        ExecuteProcess(
            cmd=[str(bringup / 'scripts' / 'track_control.py'), 'gate', 'auto'],
            condition=IfCondition(LaunchConfiguration('auto_gate')), output='screen',
        ),
        Node(package='rover_control', executable='drive_course', output='screen',
             parameters=[{
                 'use_sim_time': True,
                 'drive': ParameterValue(LaunchConfiguration('drive'), value_type=bool),
             }]),
        Node(package='rviz2', executable='rviz2',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(bringup / 'config' / 'rover.rviz')],
             parameters=[{'use_sim_time': True}]),
    ])
