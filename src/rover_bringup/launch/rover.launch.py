"""Launch the AutoRace 2026 world and spawn the Robocar model in Gazebo Sim."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    EnvironmentVariable,
    LaunchConfiguration,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    bringup_share = Path(get_package_share_directory("rover_bringup"))
    description_share = Path(get_package_share_directory("robocar_description"))
    ros_gz_sim_share = Path(get_package_share_directory("ros_gz_sim"))

    worlds_dir = bringup_share / "worlds"
    world_file = worlds_dir / "autorace_2026.sdf"
    bridge_config = bringup_share / "config" / "bridge.yaml"
    xacro_file = description_share / "urdf" / "robocar.urdf.xacro"

    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                str(xacro_file),
                " gazebo_sensors:=true",
                " gazebo_drive:=true",
            ]
        ),
        value_type=str,
    )

    # CLI equivalent:
    # GZ_SIM_RESOURCE_PATH="$(ros2 pkg prefix --share rover_bringup)/worlds:$(dirname "$(ros2 pkg prefix --share robocar_description)"):$GZ_SIM_RESOURCE_PATH" \
    #   ros2 launch ros_gz_sim gz_sim.launch.py \
    #   gz_args:="-r $PWD/src/rover_bringup/worlds/autorace_2026.sdf"
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(ros_gz_sim_share / "launch" / "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": f"-r {world_file}"}.items(),
    )

    # CLI equivalent:
    # ros2 run robot_state_publisher robot_state_publisher \
    #   --ros-args -p use_sim_time:=true \
    #   -p robot_description:="$(xacro <robocar_description-share>/urdf/robocar.urdf.xacro gazebo_sensors:=true gazebo_drive:=true)"
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
            }
        ],
    )

    # CLI equivalent:
    # ros2 run ros_gz_bridge parameter_bridge --ros-args \
    #   -p config_file:=<rover_bringup-share>/config/bridge.yaml
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gazebo_ros_bridge",
        output="screen",
        parameters=[{"config_file": str(bridge_config)}],
    )

    # CLI equivalent:
    # ros2 run rviz2 rviz2 -d <rover_bringup-share>/config/rover.rviz
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", str(bringup_share / "config" / "rover.rviz")],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    # CLI equivalent:
    # The SDF world is named "autorace_2026", so pass it explicitly to create.
    # ros2 run ros_gz_sim create -world autorace_2026 -name robocar -topic robot_description \
    #   -x <spawn_x> -y <spawn_y> -z <spawn_z> -Y <spawn_yaw>
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_robocar",
        arguments=[
            "-world",
            "autorace_2026",
            "-name",
            "robocar",
            "-topic",
            "robot_description",
            "-x",
            LaunchConfiguration("spawn_x"),
            "-y",
            LaunchConfiguration("spawn_y"),
            "-z",
            LaunchConfiguration("spawn_z"),
            "-Y",
            LaunchConfiguration("spawn_yaw"),
        ],
        output="screen",
    )

    # CLI equivalent:
    # ros2 run rover_control lines_detector --ros-args -p use_sim_time:=true
    lines_detector = Node(
        package="rover_control",
        executable="lines_detector",
        name="lines_detector",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "scan_lines": ParameterValue(
                    LaunchConfiguration("scan_lines"),
                    value_type=int,
                ),
                "min_valid_percent": ParameterValue(
                    LaunchConfiguration("min_valid_percent"),
                    value_type=float,
                ),
            }
        ],
    )

    # CLI equivalent:
    # ros2 run rover_control drive_course --ros-args -p use_sim_time:=true \
    #   -p upper_edge_weight:=0.7 -p lower_edge_weight:=0.4 \
    #   -p max_angular_speed:=1.25 -p heading_kp:=2.5 \
    #   -p heading_deadband:=0.08 \
    #   -p max_lost_frames:=60
    drive_course = Node(
        package="rover_control",
        executable="drive_course",
        name="drive_course",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "max_angular_speed": ParameterValue(
                    LaunchConfiguration("max_angular_speed"),
                    value_type=float,
                ),
                "heading_kp": ParameterValue(
                    LaunchConfiguration("heading_kp"),
                    value_type=float,
                ),
                "heading_deadband": ParameterValue(
                    LaunchConfiguration("heading_deadband"),
                    value_type=float,
                ),
                "upper_edge_weight": ParameterValue(
                    LaunchConfiguration("upper_edge_weight"),
                    value_type=float,
                ),
                "lower_edge_weight": ParameterValue(
                    LaunchConfiguration("lower_edge_weight"),
                    value_type=float,
                ),
                "max_lost_frames": ParameterValue(
                    LaunchConfiguration("max_lost_frames"),
                    value_type=int,
                ),
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("spawn_x", default_value="-1.42"),
            DeclareLaunchArgument("spawn_y", default_value="-1.74"),
            # The AutoRace 2026 board surface is at z=0; the wheel radius
            # is already represented by the base_footprint-to-base_link joint.
            DeclareLaunchArgument("spawn_z", default_value="0.0"),
            DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
            DeclareLaunchArgument("scan_lines", default_value="7"),
            DeclareLaunchArgument("min_valid_percent", default_value="30.0"),
            DeclareLaunchArgument("max_angular_speed", default_value="1.25"),
            DeclareLaunchArgument("heading_kp", default_value="2.5"),
            DeclareLaunchArgument("heading_deadband", default_value="0.08"),
            DeclareLaunchArgument("upper_edge_weight", default_value="0.7"),
            DeclareLaunchArgument("lower_edge_weight", default_value="0.4"),
            DeclareLaunchArgument("max_lost_frames", default_value="60"),
            SetEnvironmentVariable(
                name="GZ_SIM_RESOURCE_PATH",
                value=[
                    str(worlds_dir),
                    ":",
                    # Converted URDF meshes use model://robocar_description/...
                    str(description_share.parent),
                    ":",
                    EnvironmentVariable(
                        "GZ_SIM_RESOURCE_PATH", default_value=""
                    ),
                ],
            ),
            gazebo,
            robot_state_publisher,
            bridge,
            rviz,
            lines_detector,
            drive_course,
            TimerAction(period=3.0, actions=[spawn_robot]),
        ]
    )
