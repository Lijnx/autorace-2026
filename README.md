# AutoRace 2026 · НГУ

Командный проект по [робототехнике](https://ros.lms.ci.nsu.ru/project/): автономное управление дифференциальным `robocar` по камере и лидару. Рабочее пространство ROS 2 Lyrical с трассой Gazebo Jetty.

**Сейчас работает [ПР13](src/robocar_lane/README.md).** В симуляторе робот держит полосу, переезжает две неровности, проходит зигзаг и останавливается перед первым блоком стройки. В режиме движения стартует по готовности датчиков, без ожидания зелёного. Зачётные остановки, остальные станции и испытания на физическом роботе — [следующие этапы](docs/roadmap.md).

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

### WSL2 с WSLg и Docker

Вместо нативной сборки можно запустить симуляцию на GPU из корня репозитория:

```bash
bash tools/docker/wsl-gpu.sh headless:=true drive:=true
```

Уберите `headless:=true` для запуска с окнами или `drive:=true` для просмотра без движения. Другие варианты запуска и управление трассой — в [инструкции к симулятору](docs/simulation.md).

### Orange Pi 5 · запуск и диагностика

**[Краткое руководство: включение, тесты `robot.sh`, прямые команды ROS 2 и остановка](docs/robot-quickstart.md)**

[Что проверили на роботе](docs/robot-status.md) · [Стенд Pixhawk, запуск и останов](docs/hardware.md#стенд-pixhawk)

**24 декабря (UTC), физический робот: PreArm и Arm пройдены, в трёх испытаниях на подставке колёса не вращались.** [Удлинённый импульс](docs/robot-status.md#удлинённый-импульс-на-подставке) прерван защитой `no_progress`. Подтверждены Hold/Disarmed и блокировка Safety. Выезд на пол отложен.

После сборки и [подготовки стенда](docs/hardware.md#стенд-pixhawk) команды `start` и `status --params` позволяют сверить связь и параметры. `bash tools/robot/robot.sh measure` записывает [минутный замер курса и положения](docs/hardware.md#проверка-курса-и-одометрии) в Hold/Disarmed при заблокированной Safety.

На подставке `test-forward` проверяет габарит с запасом 5 см. `status` показывает координаты ближайшей точки внутри этой области. Свободные 60 см перед лидаром нужны только для [проездов по полу](docs/hardware.md#прямолинейные-тесты).

`bash tools/robot/robot.sh start --camera` запускает камеру, лидар и связь с Pixhawk вместе, с отключённым управлением. [Прямолинейные тесты на 15 см и 1 м](docs/hardware.md#прямолинейные-тесты) требуют отдельного допуска. [Проверка в Gazebo](docs/simulation.md#проверка-метрового-теста) работает без робота.

На подготовленной плате с Ubuntu 22.04 и Docker из корня проекта:

```bash
bash tools/robot/robot.sh build
bash tools/robot/robot.sh preview
```

Второй SSH-сеанс: `bash tools/robot/robot.sh check 30` (замер за 30 с). Просмотр использует камеру и лидар, работает без сети контейнера и доступа к Pixhawk. Для проверки только камеры выберите `camera`, без датчиков — `offline`. Без калибровки `check` показывает частоты и завершается с кодом 1. [Установка, загрузка архивов через `fetch`, калибровка и SSH через NetBird](docs/hardware.md).

## Как устроен проект

```text
/camera/image_raw + /camera/camera_info ─┐
/scan ───────────────────────────────────┼→ lane_follower → /cmd_vel (TwistStamped)
/clock ──────────────────────────────────┘

/cmd_vel → cmd_vel_adapter → /sim/cmd_vel (Twist) → ros_gz_bridge → Gazebo
```

| Путь | Назначение |
|---|---|
| [src/robocar_lane](src/robocar_lane/) | Детектор, регулятор, защитная остановка, [параметры](src/robocar_lane/config/lane.yaml) и тесты |
| [src/robocar_hardware](src/robocar_hardware/) | Изолированный просмотр датчиков и отдельный стенд Pixhawk, собираются в [Dockerfile.robot](tools/docker/Dockerfile.robot) |
| [src/simulation](src/simulation/) | Модель робота, трасса, мост ROS ↔ Gazebo, адаптер команд и пульт |
| [docs](docs/) | [Симуляция](docs/simulation.md), [план семи станций](docs/roadmap.md), [перенос на робота](docs/hardware.md) |
| [tools](tools/) | Запуск в Docker и [оценка зазоров](tools/analysis/clearance.py) по записи поз |
| [evidence/pr13](evidence/pr13/) | Видео, кадры детектора и результаты прогонов |

После сборки запустите проверки из корня workspace. Для них не нужны GPU и работающий Gazebo.

```bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
```

## Происхождение симулятора

Пакеты `robot_description`, `robot_bringup`, `referee_console` и [изображение трассы](docs/images/track.webp) взяты из [virusapex/my_robot](https://github.com/virusapex/my_robot/tree/6422b6f069e86c0125b67d6358e99c36fb731168), ветка `competition`, автор — Виталий Кудинов. Лицензия [Apache-2.0](LICENSE). Включены только файлы AutoRace 2026; обновлены описание пакета модели и список устанавливаемых инструментов пульта. Физическая модель, мир и параметры трассы соответствуют исходной версии.
