# robocar_description — модель и TF робота

Пакет содержит Xacro, готовый URDF, 17 цветных Collada-мешей, простые collision-объёмы, запуск robot_state_publisher и конфигурацию RViz. Для физической симуляции требуются массы, инерции и параметры контакта колёс.

Для одометрии и управления используется [robocar_runtime](../robocar_runtime/README.txt). Полная эксплуатационная инструкция — [руководство проекта](../../docs/05_navigation.md).

## Установка

Платформа — Ubuntu 26.04 / ROS 2 Lyrical. Поместить пакет в `~/ardu_ws/src/robocar_description`; в окружении должны быть `xacro` и `robot_state_publisher`:

```bash
source /opt/ros/lyrical/setup.bash
cd ~/ardu_ws
colcon build --symlink-install --packages-select robocar_description
source ~/ardu_ws/install/setup.bash
export ROS_DOMAIN_ID=23
```

Bringup runtime уже включает модель. Для отдельного запуска остановите bringup.

```bash
ros2 launch robocar_description description.launch.py
```

Проверьте TF в другом терминале. В одном домене используйте один robot_state_publisher.

```bash
ros2 run tf2_ros tf2_echo base_link laser_frame
ros2 run tf2_ros tf2_echo base_link camera_optical_frame
ros2 run tf2_tools view_frames
```

Для RViz на компьютере с тем же ROS-доменом:

```bash
ros2 run rviz2 rviz2 -d "$(ros2 pkg prefix --share robocar_description)/rviz/robocar.rviz"
```

Автономный просмотр модели с GUI JointState выполняют в отдельном домене, например 24. Для него нужны RViz и joint_state_publisher_gui:

```bash
ROS_DOMAIN_ID=24 ros2 launch robocar_description display.launch.py
```

GUI задаёт углы двух колёс для просмотра модели.

## Координаты и владельцы TF

Единицы — метры и радианы; X вперёд, Y влево, Z вверх. Начало `base_link` — середина ведущей оси. `base_footprint` находится под ним на опорной плоскости; фиксированное поднятие составляет 0,0425 m.

```text
map → odom → base_footprint → base_link
                              ├─ laser_frame
                              ├─ imu_link
                              ├─ camera_link → camera_optical_frame
                              ├─ left_wheel_link
                              └─ right_wheel_link
```

- `map→odom`: один SLAM или локализатор.
- `odom→base_footprint`: robocar_runtime с оценкой ArduPilot.
- Фиксированные рёбра модели: robot_state_publisher.
- Подвижные колёсные TF: `/joint_states` с `left_wheel_joint` и `right_wheel_joint`.

Обе оси колёс направлены по +Y. Положительная скорость соответствует качению вперёд. Оси `camera_optical_frame` — Z вперёд, X вправо, Y вниз. `laser_frame` задаётся в драйвере C1. Положение `imu_link` уточняют по монтажу Pixhawk.

Единственный родитель `base_link` — `base_footprint`. Реальные углы колёс требуют отдельного источника `/joint_states`, поскольку DDS-интерфейс этой прошивки их не передаёт. GUI JointState работает в отдельном домене.

## Геометрия и настройка

Размеры по CAD — **Ø85 × 22 mm** для колёс и **193,8 mm** для колеи. От камеры до задней стенки корпуса Orange Pi около 260 mm. Верхняя крышка лидара находится в 167 мм от пола, середина окна сканирования — примерно в 156 мм. В `base_link` высота окна соответствует Z = 113,5 мм.

`config/geometry.yaml` содержит экспортированные позы и габариты; при экспорте из Blender он перезаписывается. Измеренные значения хранят в launch-конфигурации проекта и передают аргументами:

| Аргумент | Исходное значение | Назначение |
|---|---|---|
| wheel_radius | 0.0425 | Радиус, m |
| wheel_width | 0.022 | Ширина колеса, m |
| track | 0.1938 | Колея, m |
| laser_xyz / camera_xyz / imu_xyz | Из geometry.yaml | Положение относительно base_link, m |
| laser_rpy | 0 0 π | Монтажный разворот плоскости скана C1 на этом роботе, rad |
| camera_rpy / imu_rpy | 0 0 0 | Монтажные углы, rad |
| use_sim_time | false | Время реального робота |

Аргументы сенсоров задают TF. Положение корпуса сенсора в меше изменяют в исходной модели. Физический размер колеса и эффективный радиус одометрии проверяют отдельно.

Прямоугольный footprint 279 × 220,5 мм задан относительно `base_footprint` с отступом 0,01 м. Границы по X составляют −213 и +66 мм, по Y — ±110,25 мм. [Параметры costmap](config/footprint.example.yaml).

## Камера для Gazebo

Симуляционное расширение включается аргументом `gazebo_camera:=true`. Исходный профиль
в [config/camera.yaml](config/camera.yaml) задаёт горизонтальный FOV **115°**, кадр
896 × 672, 15 Гц и модель Brown–Conrady с предварительными коэффициентами
`k1=-0.08`, `k2=0.012`, `k3=p1=p2=0`. Оптический кадр — `camera_optical_frame`.
Параметры предварительные. На роботе драйвер камеры
публикует `CameraInfo`. Монтажный угол задаётся через
`camera_rpy`. В примере камера наклонена вниз на 0,20 рад.

```bash
xacro urdf/robocar.urdf.xacro gazebo_camera:=true camera_rpy:="0 0.20 0" \
  -o /tmp/robocar-camera.urdf
```

## Источники и обновление

Оригинальные STEP импортируются с переводом mm→m без деформации. Форма колёс, рамы и ряда плат взята из CAD; корпус Orange Pi, крепления, кабели и часть размещений восстановлены по фотографиям. Оценочные позиции датчиков требуют обмера. Происхождение мешей записано в `config/cad_provenance.json`; полный порядок — [CAD-справка](../../docs/10_cad_reconciliation.md).

Развёртка Xacro из каталога пакета:

```bash
xacro urdf/robocar.urdf.xacro -o urdf/robocar.urdf
```

Проверки структуры и геометрии находятся в `test/test_description.py`; они требуют Xacro, urdf-parser-py и pycollada. Программные исходники — MIT. Лицензия предоставленных CAD и производных мешей отдельно не назначена; см. [CAD_NOTICE.md](CAD_NOTICE.md).
