# RF-DETR: контролируемый опыт с камерой Gazebo

Открытые данные лекции 10, не готовое решение ПР. Мир использует трассу
AutoRace 2025 и примитивную модель robocar из соседнего fixture
`autorace_2025`. Камера здесь 640×480; её параметры не объявляются
калибровкой аппаратного робота или PID-профиля.

- `with-stop.sdf`: в мир добавлен авторский восьмиугольный STOP.
- `without-stop.sdf`: та же камера и сцена, но без STOP.
- `perception-demo/stop-sign.dae`, `stop-sign.png`: авторская геометрия и
  текстура курса; сторонние изображения/меши не копируются.
- `recorded/`: реальные кадры камеры, рамки и JSON-выход RF-DETR Nano.

STOP — обычный объект мира; рамки не нарисованы заранее. В проверенном
опыте RF-DETR 1.12.0, порог 0.5, официальный Nano COCO checkpoint:
`stop sign` найден со score ≈0.963, в сцене без знака детекций нет.
Это два контролируемых примера, не precision/recall-бенчмарк и не
аппаратная квалификация. Цвет сигнала и метрическая pose не вычисляются.

## Открыть мир

В окружении ROS 2 Lyrical / Gazebo Jetty, из своего репозитория с kit:

```bash
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=lecture10-rfdetr GZ_IP=127.0.0.1
export INPUTS="$PWD/.course-kit/v1/fixtures"
export GZ_SIM_RESOURCE_PATH="$INPUTS/perception_lab:$INPUTS/autorace_2025"
gz sim -r "$INPUTS/perception_lab/with-stop.sdf"
```

Во втором терминале повторить окружение и запустить bridge:

```bash
ros2 run ros_gz_bridge parameter_bridge --ros-args \
  -p config_file:="$INPUTS/autorace_2025/bridge.yaml"
```

Транспорт выдаёт `/camera/image_raw`, CameraInfo, scan и clock.
Сам bridge не создаёт детектор. В преподавательском показе отдельная нода
читает RGB, передаёт изображение локальному RF-DETR и публикует
`/perception/detections_2d` (`vision_msgs/Detection2DArray`) и
`/perception/rfdetr/image` (`sensor_msgs/Image`). У них сохранён header
обработанного RGB. Команда создаёт своё приложение; reference остаётся приватным.

COCO ID 13 — `stop sign`, ID 10 — `traffic light`. Дорожного конуса в этом
mapping нет. Для другой обученной модели нужен её собственный словарь.

## Происхождение и лицензии

Базовые трасса/робот — `autorace_2025/provenance.md` и лежащий там
Apache-2.0 LICENSE. Новые SDF/DAE — авторский материал курса, Apache-2.0;
текстура, кадры и пояснения — CC BY 4.0. Созданы и проверены 9 ноября 2026.
Файлы сгенерированы преподавательским `rfdetr/prepare_fixture.py` из
открытого мира с изменением разрешения камеры и добавлением STOP.
Веса модели не включаются; URL и хэши сохранены в протоколе преподавателя.

Источник модели: [RF-DETR](https://github.com/roboflow/rf-detr),
[релиз 1.12.0](https://pypi.org/project/rfdetr/1.12.0/).
