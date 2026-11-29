"""Launch the course world and spawn the Robocar model in Gazebo Sim."""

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
    world_file = worlds_dir / "course.sdf"
    bridge_config = bringup_share / "config" / "bridge.yaml"
    xacro_file = description_share / "urdf" / "robocar.urdf.xacro"

    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                str(xacro_file),
                " gazebo_camera:=true",
                " gazebo_static:=true",
            ]
        ),
        value_type=str,
    )

    # CLI equivalent:
    # GZ_SIM_RESOURCE_PATH="$(ros2 pkg prefix --share rover_bringup)/worlds:$(dirname "$(ros2 pkg prefix --share robocar_description)"):$GZ_SIM_RESOURCE_PATH" \
    #   ros2 launch ros_gz_sim gz_sim.launch.py \
    #   gz_args:="-r $PWD/src/rover_bringup/worlds/course.sdf"
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(ros_gz_sim_share / "launch" / "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": f"-r {world_file}"}.items(),
    )

    # CLI equivalent:
    # ros2 run robot_state_publisher robot_state_publisher \
    #   --ros-args -p use_sim_time:=true \
    #   -p robot_description:="$(xacro <robocar_description-share>/urdf/robocar.urdf.xacro gazebo_camera:=true)"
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

    # This model has two movable joints (the wheels). Until wheel odometry is
    # connected, publish their default zero angles so RViz can render them.
    # CLI equivalent:
    # ros2 run joint_state_publisher joint_state_publisher --ros-args \
    #   -p use_sim_time:=true -p zeros.left_wheel_joint:=0.0 \
    #   -p zeros.right_wheel_joint:=0.0
    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "zeros.left_wheel_joint": 0.0,
                "zeros.right_wheel_joint": 0.0,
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
    # The SDF world is named "course", so pass it explicitly to create.
    # ros2 run ros_gz_sim create -world course -name robocar -topic robot_description \
    #   -x <spawn_x> -y <spawn_y> -z <spawn_z> -Y <spawn_yaw>
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_robocar",
        arguments=[
            "-world",
            "course",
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
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("spawn_x", default_value="0.8"),
            DeclareLaunchArgument("spawn_y", default_value="-1.747"),
            # The course collision box is 0.1 m thick and centered at z=0,
            # so its top surface and the road are at z=0.05 m.
            DeclareLaunchArgument("spawn_z", default_value="0.05"),
            DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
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
            joint_state_publisher,
            bridge,
            rviz,
            lines_detector,

            TimerAction(period=3.0, actions=[spawn_robot]),
        ]
    )
