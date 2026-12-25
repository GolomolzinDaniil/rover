set -e
cat /etc/os-release |head -2
echo "$ROS_DISTRO domain=$ROS_DOMAIN_ID rmw=$RMW_IMPLEMENTATION"
python3 -c 'import cv2, cv_bridge, rclpy, rover_control.drive_course, robocar_runtime.runtime, ardupilot_msgs.msg; print(cv2.__version__)'
for p in sllidar_ros2 tf2_ros robocar_description robocar_runtime ardupilot_msgs micro_ros_agent rover_control rover_bringup; do
    ros2 pkg prefix "$p"
done
