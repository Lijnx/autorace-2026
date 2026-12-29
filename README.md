# AutoRace 2026 · НГУ

Командный проект по [робототехнике](https://ros.lms.ci.nsu.ru/project/): автономное управление дифференциальным `robocar` по камере и лидару. Рабочее пространство ROS 2 Lyrical с трассой Gazebo Jetty.

**В Gazebo пройдены четыре расстановки с парковкой и самостоятельным выездом.** От начала разгона до пересечения финиша — 190,67–191,07 с. Минимальный запас от корпуса до границы свободной клетки при остановке — 136,5 мм. [Измерения и кадры](evidence/pr14/README.md) · [Порядок испытаний](docs/track.md) · [План станций](docs/roadmap.md).

[Видео проезда и остановок](evidence/pr13/pr13.mp4) · [Траектория](evidence/pr13/path.png) · [Графики](evidence/pr13/pr13.png) · [Регламент](https://ros.lms.ci.nsu.ru/project/autorace-2026)

## Быстрый старт

Клонируйте репозиторий в отдельный каталог: в его корне уже есть `src/` с решением и симулятором.

```bash
git clone https://github.com/Lijnx/autorace-2026.git
cd autorace-2026
```

### Linux с ROS 2 Lyrical

В терминале с установленными ROS 2, `colcon` и настроенным `rosdep`:

```bash
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch robocar_lane robocar_lane.launch.py
```

По умолчанию открываются Gazebo и RViz, контроллер только наблюдает. В RViz добавьте **Image** с топиком `/lane/debug` и надёжностью **Best Effort**. Завершите просмотр через Ctrl-C.

**Для проезда ПР13** из того же терминала:

```bash
ros2 launch robocar_lane robocar_lane.launch.py drive:=true
```

ПР13 стартует без светофора и останавливается перед стройкой. **Для круга с парковкой** запустите вместо него:

```bash
ros2 launch robocar_lane robocar_lane.launch.py race:=true parking:=true drive:=true headless:=true
```

Для круга без парковки уберите `parking:=true`. В другом терминале того же симулятора [задайте расстановку, запустите цикл светофора и поднимите стрелу после остановки](docs/track.md#gazebo). По умолчанию используется OpenCV. В режиме просмотра `drive:=false` команд нет.

### WSL2 с WSLg и Docker

Вместо нативной сборки можно запустить симуляцию на GPU из корня репозитория:

```bash
bash tools/docker/wsl-gpu.sh headless:=true drive:=true
```

Уберите `headless:=true` для запуска с окнами или `drive:=true` для просмотра без движения. Другие варианты запуска и управление трассой — в [инструкции к симулятору](docs/simulation.md).

### Orange Pi 5 · запуск и диагностика

**[Краткое руководство](docs/robot-quickstart.md) · [Запуск круга без парковки](docs/robot-quickstart.md#круг-без-парковки)**

По умолчанию `robot race` запускает круг без парковки. [Режим с парковкой и задним ходом](docs/robot-quickstart.md#круг-с-парковкой) включается отдельно. Обе команды гонки автоматически [записывают попытку в MCAP](docs/track.md#запись-и-разбор-попытки). Для диагностики без тяги после `robot prepare-race` оставьте Safety мигающей и выполните `robot diagnose-start`.

Для [настроенного профиля гонки](docs/track.md#orange-pi-5) достаточно одного SSH-сеанса без USB. В очереди при мигающей Safety — `robot prepare-race`. После `READY FOR RACE` перенесите машину на старт. На красном запустите `robot race` с мигающей Safety, следуйте подсказкам по разметке и оставьте машину неподвижной на 10 с. После измерения наклона камеры, с разрешения на проезд и оператором у выключателя, разблокируйте Safety и подтвердите `TRACK`. Дождитесь «Красный подтверждён» перед переключением на зелёный. Номер загрузки и профиль читаются по DDS.

Если с трассы убрали светофор или шлагбаум, добавьте к `robot race` соответственно `--no-light` или `--no-gate`. Можно указать оба флага и `--parking`. **С `--no-light` после подтверждения и проверок машина стартует без ожидания сигнала.** С `--no-gate` она проедет стоп-линию без остановки. [Порядок запуска](docs/robot-quickstart.md#круг-без-парковки).

[Что проверили на роботе](docs/robot-status.md) · [Стенд Pixhawk, запуск и останов](docs/hardware.md#стенд-pixhawk)

**На физическом роботе** в заезде №164 от 29 декабря 2026 г. (`ed276f6`, тег `without-parking`) подтверждён круг без парковки со светофором и шлагбаумом. От `ACCELERATE` до `DONE` прошло 160,46 с. В записи после `CROSS_LINE` и `DONE` подтверждены нулевые команды, Hold и Disarm. Отдельные испытания: [метр по прямой](docs/robot-status.md#метровый-тест-с-i30), [остановка с продолжением и повороты](docs/robot-status.md#пауза-и-повороты).

Образ стенда `autorace-robot:wrc-turn`. В Hold возможен остаточный сигнал на моторах. Для [подставки](docs/hardware.md#стендовый-тест-wrc) и [пола](docs/hardware.md#прямолинейные-тесты) с WRC действует одна общая попытка на загрузку Pixhawk. Каждый проезд по полу требует отдельного разрешения оператора.

После сборки и [подготовки стенда](docs/hardware.md#стенд-pixhawk) команды `start` и `status --params` позволяют сверить связь и параметры. `bash tools/robot/robot.sh measure` записывает [минутный замер курса и положения](docs/hardware.md#проверка-курса-и-одометрии) в Hold/Disarmed при заблокированной Safety.

На подставке `test-forward` проверяет габарит с запасом 5 см. `status` показывает координаты ближайшей точки внутри этой области. Свободные 60 см перед лидаром нужны для [стендовых проездов по полу](docs/hardware.md#прямолинейные-тесты). Для `test-start` и `test-track` образ `autorace-robot:lap` проверяет габарит по прогнозу на 0,65 с.

`bash tools/robot/robot.sh start --camera` запускает камеру, лидар и связь с Pixhawk вместе, с отключённым управлением. [Прямолинейные тесты на 15 см и 1 м](docs/hardware.md#прямолинейные-тесты) требуют отдельного допуска. [Проверка в Gazebo](docs/simulation.md#проверка-метрового-теста) работает без робота.

На подготовленной плате с Ubuntu 22.04 и Docker из корня проекта:

```bash
bash tools/robot/robot.sh build
bash tools/robot/robot.sh preview
```

Второй SSH-сеанс: `bash tools/robot/robot.sh check 30` (замер за 30 с). Просмотр использует камеру и лидар, работает без сети контейнера и доступа к Pixhawk. Для проверки только камеры выберите `camera`, без датчиков — `offline`. Без калибровки `check` показывает частоты и завершается с кодом 1. [Установка, загрузка архивов через `fetch`, калибровка и SSH через NetBird](docs/hardware.md).

## Как устроен проект

В ПР13:

```text
/camera/image_raw + /camera/camera_info ─┐
/scan ───────────────────────────────────┼→ lane_follower → /cmd_vel (TwistStamped)
/clock ──────────────────────────────────┘

/cmd_vel → cmd_vel_adapter → /sim/cmd_vel (Twist) → ros_gz_bridge → Gazebo
```

В гонке добавляются `/odom` и `/perception/detections`, при парковке в Gazebo также `/imu`. Команды идут через `lane_follower → /state_machine/cmd_vel_raw → motion_control_node → /cmd_vel`. На физической машине выходом владеет операторский узел стенда.

| Путь | Назначение |
|---|---|
| [src/robocar_lane](src/robocar_lane/) | Детектор, регулятор, защитная остановка, [параметры](src/robocar_lane/config/lane.yaml) и тесты |
| [lane_vision](src/lane_vision/) · [object_detection](src/object_detection/) | Проекция на пол, ленты, светофор, флажок и стрела |
| [lidar_perception](src/lidar_perception/) · [mission_handlers](src/mission_handlers/) | Короба, прогноз габарита, последовательность станций, [парковка](docs/track.md#парковка), линия и финиш |
| [motion_control](src/motion_control/) | Ограничения, контроль свежести и единственный выход `/cmd_vel` в гонке Gazebo |
| [src/robocar_hardware](src/robocar_hardware/) | Изолированный просмотр датчиков и отдельный стенд Pixhawk, собираются в [Dockerfile.robot](tools/docker/Dockerfile.robot) |
| [src/simulation](src/simulation/) | Модель робота, трасса, мост ROS ↔ Gazebo, адаптер команд и пульт |
| [docs](docs/) | [Симуляция](docs/simulation.md), [план семи станций](docs/roadmap.md), [перенос на робота](docs/hardware.md) |
| [tools](tools/) | Запуск в Docker и [оценка зазоров](tools/analysis/clearance.py) по записи поз |
| [evidence/pr13](evidence/pr13/) | Видео, кадры детектора и результаты прогонов |
| [evidence/pr14](evidence/pr14/) | Измерения полных кругов, кадры осмотра и траектории |

После сборки запустите проверки из корня workspace. Для них не нужны GPU и работающий Gazebo.

```bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
```

## Происхождение симулятора

Пакеты `robot_description`, `robot_bringup`, `referee_console` и [изображение трассы](docs/images/track.webp) взяты из [virusapex/my_robot](https://github.com/virusapex/my_robot/tree/6422b6f069e86c0125b67d6358e99c36fb731168), ветка `competition`, автор — Виталий Кудинов. Лицензия [Apache-2.0](LICENSE). Включены только файлы AutoRace 2026; обновлены описание пакета модели и список устанавливаемых инструментов пульта. Физическая модель, мир и параметры трассы соответствуют исходной версии.
