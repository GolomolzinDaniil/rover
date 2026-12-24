# Карта файлов Rover

[Запуск](../README.md) · [Алгоритмы прохождения трассы](OBSTACLES.md)

Все пути указаны от корня репозитория `rover`. На рабочем компьютере это `/home/fedosdan2/Study/ROVER/rover`. Нажмите на путь, чтобы открыть файл.

Для изменения скорости откройте [lane.yaml](../src/rover_control/config/lane.yaml). Для разбора команды движения начните с [DriveCourse.control](../src/rover_control/rover_control/drive_course.py). Для перестановки объектов в симуляции используйте [команды запуска](../README.md).

После запуска `colcon` создаёт `build/`, `install/` и `log/`. В них находятся промежуточные файлы, установленные копии пакетов и журналы. Изменения вносите в `src/`. Служебные данные Git и автоматически создаваемые файлы в таблицы не входят.

## Запуск и документация

| Путь | Назначение |
| --- | --- |
| [`README.md`](../README.md) | Команды запуска, ручная настройка трассы, проверка и ожидаемые статусы ровера. |
| [`run.bash`](../run.bash) | Загружает ROS 2 Lyrical, задаёт домен и раздел Gazebo. Собирает пакеты и запускает симуляцию либо передаёт ручную команду на трассу. |
| [`.gitignore`](../.gitignore) | Исключает из Git результаты сборки, журналы, кэши Python и локальные окружения. |
| [`docs/OBSTACLES.md`](../docs/OBSTACLES.md) | Объясняет алгоритмы каждого этапа, условия начала движения и причины остановок. |
| [`docs/FILES.md`](../docs/FILES.md) | Эта карта путей и назначения файлов. |

## Управление движением

| Путь | Назначение |
| --- | --- |
| [`src/rover_control/rover_control/drive_course.py`](../src/rover_control/rover_control/drive_course.py) | Главный узел ROS 2. Принимает кадры, сканы и одометрию, выбирает режим, публикует команды скорости и диагностику. |
| [`src/rover_control/config/lane.yaml`](../src/rover_control/config/lane.yaml) | Задаёт скорости, геометрию, пороги цветов, тайм-ауты, коэффициенты регулятора и параметры этапов. |
| [`src/rover_control/rover_control/vision.py`](../src/rover_control/rover_control/vision.py) | Строит вид сверху, фильтрует разметку, ищет точку движения между лентами и формирует отладочное изображение. |
| [`src/rover_control/rover_control/control.py`](../src/rover_control/rover_control/control.py) | Рассчитывает угловую скорость, измеряет расстояние в секторе лидара и определяет причины защитной остановки. |
| [`src/rover_control/rover_control/markers.py`](../src/rover_control/rover_control/markers.py) | Распознаёт сигнал светофора, зелёное покрытие, полосы зоны торможения и шахматный финиш. |
| [`src/rover_control/rover_control/race.py`](../src/rover_control/rover_control/race.py) | Управляет стартом, разгоном, торможением, выдержкой 5 с и финишем. Суммирует пройденный путь по одометрии. |
| [`src/rover_control/rover_control/construction.py`](../src/rover_control/rover_control/construction.py) | Находит короба в скане, строит локальную траекторию объезда, корректирует положение и проверяет зазор корпуса. |
| [`src/rover_control/rover_control/parking.py`](../src/rover_control/rover_control/parking.py) | Определяет занятую клетку, находит разделитель, выполняет заезд, выдержку, выезд задним ходом и возврат на полосу. |
| [`src/rover_control/rover_control/gate.py`](../src/rover_control/rover_control/gate.py) | Измеряет расстояние до стоп-линии, распознаёт флажок и разрешает проезд после подтверждения открытия. |
| [`src/rover_control/rover_control/__init__.py`](../src/rover_control/rover_control/__init__.py) | Обозначает каталог модулей как пакет Python, чтобы работали импорты контроллера. |
| [`src/rover_control/package.xml`](../src/rover_control/package.xml) | Объявляет пакет rover_control, его зависимости ROS 2, OpenCV, NumPy, YAML и pytest. |
| [`src/rover_control/setup.py`](../src/rover_control/setup.py) | Устанавливает пакет Python, конфигурацию и лицензию. Регистрирует исполняемую команду drive_course. |
| [`src/rover_control/setup.cfg`](../src/rover_control/setup.cfg) | Указывает каталоги установки исполняемых скриптов для поиска через ros2 run. |
| [`src/rover_control/resource/rover_control`](../src/rover_control/resource/rover_control) | Пустой файл-маркер в индексе ament. Нужен для поиска установленного пакета по имени. |
| [`src/rover_control/LICENSE.robocar_lane`](../src/rover_control/LICENSE.robocar_lane) | Текст лицензии Apache 2.0 для адаптированного кода следования по полосе. |

## Симуляция и связь с ROS 2

| Путь | Назначение |
| --- | --- |
| [`src/rover_bringup/launch/rover.launch.py`](../src/rover_bringup/launch/rover.launch.py) | Подготавливает мир с выбранной занятой клеткой, создаёт робота, запускает Gazebo, мост, контроллер, управление трассой и при необходимости RViz. |
| [`src/rover_bringup/scripts/track_control.py`](../src/rover_bringup/scripts/track_control.py) | Вызывает сервис Gazebo для переключения ламп, перестановки коробов и парковочного маркера, подъёма и опускания стрелы. В автоматическом режиме имитирует судью. |
| [`src/rover_bringup/config/bridge.yaml`](../src/rover_bringup/config/bridge.yaml) | Сопоставляет топики и типы сообщений ROS 2 и Gazebo, включая камеру, лидар, одометрию, время и команды привода. |
| [`src/rover_bringup/config/driving.config`](../src/rover_bringup/config/driving.config) | Настраивает окно и плагины графического интерфейса Gazebo для заезда. |
| [`src/rover_bringup/config/rover.rviz`](../src/rover_bringup/config/rover.rviz) | Задаёт отображение модели, системы координат, лидара и отладочного изображения в RViz. |
| [`src/rover_bringup/worlds/autorace_2026.sdf`](../src/rover_bringup/worlds/autorace_2026.sdf) | Описывает физику, освещение и объекты трассы. Задаёт их координаты, визуальные модели и геометрию столкновений. |
| [`src/rover_bringup/CMakeLists.txt`](../src/rover_bringup/CMakeLists.txt) | Устанавливает файл запуска, конфигурации, мир, модели трассы и исполняемый скрипт управления. |
| [`src/rover_bringup/package.xml`](../src/rover_bringup/package.xml) | Перечисляет зависимости запуска, включая ROS–Gazebo, Xacro, RViz, описание робота и контроллер. |

## Описание робота

| Путь | Назначение |
| --- | --- |
| [`src/robocar_description/urdf/robocar.urdf.xacro`](../src/robocar_description/urdf/robocar.urdf.xacro) | Формирует URDF для запуска. Описывает звенья, колёса, физические свойства, системы координат, датчики и привод Gazebo. |
| [`src/robocar_description/config/robocar_params.yaml`](../src/robocar_description/config/robocar_params.yaml) | Хранит радиус и колею колёс, массы, моменты инерции, монтажные параметры датчиков и характеристики камеры. |
| [`src/robocar_description/config/geometry.yaml`](../src/robocar_description/config/geometry.yaml) | Задаёт смещения компонентов и размеры прямоугольных объёмов для расчёта столкновений. |
| [`src/robocar_description/config/cad_provenance.json`](../src/robocar_description/config/cad_provenance.json) | Содержит сведения об исходных CAD-деталях, контрольных суммах и способе подготовки моделей. |
| [`src/robocar_description/CMakeLists.txt`](../src/robocar_description/CMakeLists.txt) | Устанавливает Xacro, геометрию, модели деталей и лицензионные материалы. |
| [`src/robocar_description/package.xml`](../src/robocar_description/package.xml) | Описывает пакет robocar_description и зависимости от ament_cmake и Xacro. |
| [`src/robocar_description/CAD_NOTICE.md`](../src/robocar_description/CAD_NOTICE.md) | Объясняет происхождение CAD-моделей и условия их использования. |
| [`src/robocar_description/LICENSE`](../src/robocar_description/LICENSE) | Лицензия MIT на программные исходники пакета описания робота. |

## Детали ровера в формате Collada

| Путь | Назначение |
| --- | --- |
| [`src/robocar_description/meshes/chassis.dae`](../src/robocar_description/meshes/chassis.dae) | Основная рама ровера. |
| [`src/robocar_description/meshes/wheel_left.dae`](../src/robocar_description/meshes/wheel_left.dae) | Левое ведущее колесо. |
| [`src/robocar_description/meshes/wheel_right.dae`](../src/robocar_description/meshes/wheel_right.dae) | Правое ведущее колесо. |
| [`src/robocar_description/meshes/caster.dae`](../src/robocar_description/meshes/caster.dae) | Задняя опора ровера. |
| [`src/robocar_description/meshes/motor_left.dae`](../src/robocar_description/meshes/motor_left.dae) | Двигатель левого колеса. |
| [`src/robocar_description/meshes/motor_right.dae`](../src/robocar_description/meshes/motor_right.dae) | Двигатель правого колеса. |
| [`src/robocar_description/meshes/driver_left.dae`](../src/robocar_description/meshes/driver_left.dae) | Плата управления левым двигателем. |
| [`src/robocar_description/meshes/driver_right.dae`](../src/robocar_description/meshes/driver_right.dae) | Плата управления правым двигателем. |
| [`src/robocar_description/meshes/encoder_left.dae`](../src/robocar_description/meshes/encoder_left.dae) | Энкодер левого колеса. |
| [`src/robocar_description/meshes/encoder_right.dae`](../src/robocar_description/meshes/encoder_right.dae) | Энкодер правого колеса. |
| [`src/robocar_description/meshes/front_sensors.dae`](../src/robocar_description/meshes/front_sensors.dae) | Передний блок датчиков. |
| [`src/robocar_description/meshes/lidar.dae`](../src/robocar_description/meshes/lidar.dae) | Корпус лидара. |
| [`src/robocar_description/meshes/battery.dae`](../src/robocar_description/meshes/battery.dae) | Аккумулятор. |
| [`src/robocar_description/meshes/matek.dae`](../src/robocar_description/meshes/matek.dae) | Плата Matek. |
| [`src/robocar_description/meshes/nvme.dae`](../src/robocar_description/meshes/nvme.dae) | Накопитель NVMe. |
| [`src/robocar_description/meshes/opi.dae`](../src/robocar_description/meshes/opi.dae) | Одноплатный компьютер Orange Pi. |
| [`src/robocar_description/meshes/pixhawk.dae`](../src/robocar_description/meshes/pixhawk.dae) | Контроллер Pixhawk. |

## Покрытие, разметка и препятствия Gazebo

| Путь | Назначение |
| --- | --- |
| [`src/rover_bringup/worlds/autorace_2026/meshes/surface-01.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/surface-01.stl) | Тёмное дорожное полотно. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/surface-02.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/surface-02.stl) | Белая дорожная разметка, включая границу полосы, стоп-линию и клетки финиша. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/surface-03.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/surface-03.stl) | Жёлтая разметка, включая границу полосы и поперечные полосы торможения. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/surface-07.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/surface-07.stl) | Синее покрытие двух парковочных клеток. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/surface-08.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/surface-08.stl) | Светлый фон площадки вокруг дороги. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/surface-09.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/surface-09.stl) | Зелёное покрытие зоны разгона. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/surface-10.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/surface-10.stl) | Светлая разметка парковки и разделитель клеток. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/surface-14.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/surface-14.stl) | Фоновое покрытие зоны торможения под жёлтыми полосами. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/stand-base.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/stand-base.stl) | Основание стойки светофора. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/stand-mast.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/stand-mast.stl) | Вертикальная стойка светофора. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/signal-case.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/signal-case.stl) | Корпус светофора. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/signal-face.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/signal-face.stl) | Лицевая панель светофора. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/bump_620x75x12_5.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/bump_620x75x12_5.stl) | Геометрия обоих лежачих полицейских размером 620 × 75 × 12,5 мм. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/block-shell.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/block-shell.stl) | Общая геометрия трёх оранжевых коробов стройки. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/parking-marker.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/parking-marker.stl) | Высокий маркер в занятой парковочной клетке. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/gate-extension.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/gate-extension.stl) | Удлинитель стрелы шлагбаума. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/flag.png`](../src/rover_bringup/worlds/autorace_2026/meshes/flag.png) | Полосатая текстура флажка с обеих сторон стрелы. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/sign-clip-base.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/sign-clip-base.stl) | Основание дорожных знаков парковки и неровностей. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/sign-plate.stl`](../src/rover_bringup/worlds/autorace_2026/meshes/sign-plate.stl) | Табличка для нанесения текстур дорожных знаков. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/parking.png`](../src/rover_bringup/worlds/autorace_2026/meshes/parking.png) | Текстура дорожного знака парковки. |
| [`src/rover_bringup/worlds/autorace_2026/meshes/bumps.png`](../src/rover_bringup/worlds/autorace_2026/meshes/bumps.png) | Текстура предупреждающего знака перед неровностями. |

## Проверки алгоритмов движения

| Путь | Назначение |
| --- | --- |
| [`src/rover_control/test/test_lane.py`](../src/rover_control/test/test_lane.py) | Проверяет ведение по полосе, повороты, потерю разметки, регулятор, передний сектор лидара и защитные остановки. |
| [`src/rover_control/test/test_construction.py`](../src/rover_control/test/test_construction.py) | Моделирует прохождение коробов при двух расстановках, шуме лидара и дрейфе одометрии. Проверяет зазоры и остановку перед неожиданным препятствием. |
| [`src/rover_control/test/test_parking.py`](../src/rover_control/test/test_parking.py) | Проверяет выбор клетки, въезд передом, положение корпуса, выдержку, блокировку заднего хода и возврат на полосу. |
| [`src/rover_control/test/test_gate.py`](../src/rover_control/test/test_gate.py) | Проверяет расстояние до стоп-линии, распознавание флажка, ожидание, повторное закрытие и выезд из-под стрелы. |
| [`src/rover_control/test/test_finish.py`](../src/rover_control/test/test_finish.py) | Проверяет обнаружение финиша на выходе из шпильки, пересечение ведущей осью, окончательную остановку и запрет повторного старта. |

## Кадры для воспроизводимых проверок

| Путь | Назначение |
| --- | --- |
| [`src/rover_control/test/frames/start.png`](../src/rover_control/test/frames/start.png) | Стартовая прямая. Проверка центра полосы и отказа при неверной ориентации кадра. |
| [`src/rover_control/test/frames/brake.png`](../src/rover_control/test/frames/brake.png) | Поперечные жёлтые полосы в зоне торможения. Проверка устойчивости ведения по полосе. |
| [`src/rover_control/test/frames/bumps.png`](../src/rover_control/test/frames/bumps.png) | Кадр дороги с неровностями. Проверка сохранения прямого курса. |
| [`src/rover_control/test/frames/offset.png`](../src/rover_control/test/frames/offset.png) | Ровер смещён влево на 8 см. Проверка величины и направления коррекции. |
| [`src/rover_control/test/frames/bend.png`](../src/rover_control/test/frames/bend.png) | Поворот с одной видимой границей полосы. |
| [`src/rover_control/test/frames/zig.png`](../src/rover_control/test/frames/zig.png) | Изгиб зигзага. Проверка направления поворота. |
| [`src/rover_control/test/frames/parking.png`](../src/rover_control/test/frames/parking.png) | Подъезд к парковке. Проверка определения положения и направления клеток. |
| [`src/rover_control/test/frames/gate_far.png`](../src/rover_control/test/frames/gate_far.png) | Шлагбаум вдали. Проверка отсутствия преждевременного торможения. |
| [`src/rover_control/test/frames/gate_0.png`](../src/rover_control/test/frames/gate_0.png) | Полностью опущенная стрела. Ожидается состояние closed. |
| [`src/rover_control/test/frames/gate_60.png`](../src/rover_control/test/frames/gate_60.png) | Частично поднятая стрела. Ожидается состояние unknown. |
| [`src/rover_control/test/frames/gate_90.png`](../src/rover_control/test/frames/gate_90.png) | Полностью поднятая стрела. Ожидается состояние open. |
| [`src/rover_control/test/frames/finish.png`](../src/rover_control/test/frames/finish.png) | Шахматная разметка после последней шпильки. Проверка расстояния до створа. |
