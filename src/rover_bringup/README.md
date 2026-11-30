# rover_bringup

Запуск симуляции AutoRace 2026 с роботом Robocar:

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
source ~/rover/install/setup.bash
ros2 launch rover_bringup rover.launch.py
```

Пакет запускает Gazebo, публикует TF, подключает сенсоры через `config/bridge.yaml`,
открывает RViz, запускает `rover_control/lines_detector` и action server
`/follow_line`.

Интерфейсы симуляции:

- `/cmd_vel` (`geometry_msgs/msg/Twist`) — команды движения;
- `/odom`, `/tf`, `/joint_states` — состояние робота;
- `/color/image`, `/color/camera_info` — камера, `/scan` — лидар, `/imu` — IMU.

Запустить удержание полосы можно отдельным goal из второго терминала:

```bash
ros2 action send_goal /follow_line rover_interfaces/action/FollowLine \
  "{target_speed_mps: 0.05, max_duration: {sec: 30, nanosec: 0}}" --feedback
```

Для первого прогона укажи конечную длительность. Нулевой `max_duration`
оставляет action активным, пока ROS action client явно не запросит отмену.

Параметры робота и сенсоров хранятся в
[`robocar_description/config/robocar_params.yaml`](../robocar_description/config/robocar_params.yaml).
Описание модели сохраняет CAD меши проекта; Gazebo использует физику, сенсоры,
ограничения скорости и привод из Xacro.
