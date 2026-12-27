# Симулятор AutoRace 2026

![Трасса AutoRace 2026](images/track.webp)

Трасса 5,20 × 4,70 м, старт в точке `(-1.42, -1.74)` с направлением вдоль X. [Мир](../src/simulation/robot_bringup/worlds/autorace_2026.sdf) и [модель](../src/simulation/robot_description/urdf/robocar.urdf.xacro) входят в репозиторий. Для обычного проезда достаточно [быстрого старта](../README.md).

## Запуск по частям

Для [круга без парковки](track.md#gazebo) добавьте `race:=true` к запуску `robocar_lane`, для круга с парковкой — `race:=true parking:=true`. Понадобятся светофор и управление шлагбаумом из второго терминала.

После сборки в каждом новом терминале из корня workspace:

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

Первый терминал — только мир, мост, адаптер и RViz:

```bash
ros2 launch robot_bringup autorace_2026.launch.py
```

Второй — узел управления для уже запущенного мира. Это удобно, чтобы запустить запись до начала движения.

```bash
ros2 launch robocar_lane robocar_lane.launch.py start_sim:=false drive:=true
```

Для нового заезда с начальной позиции перезапустите оба процесса. Для запуска в одном терминале без окон используйте `ros2 launch robocar_lane robocar_lane.launch.py headless:=true drive:=true`. Режим без окон всё равно требует рендеринга камеры и лидара.

## Пульт трассы

В отдельном терминале с тем же окружением выберите нужную команду:

```bash
ros2 run referee_console sim_track_control light green
ros2 run referee_console sim_track_control light cycle
ros2 run referee_console sim_track_control gate open
ros2 run referee_console sim_track_control gate close
ros2 run referee_console sim_track_control layout --first right --occupied left
ros2 run referee_console sim_track_control layout --random --seed 42
```

`--first` задаёт сторону первого блока, `--occupied` — занятую клетку; оба принимают `left` или `right`. Для сравнения прогонов сохраняйте расстановку. Пульт меняет объекты мира; контроллер распознаёт обстановку по датчикам.

## Docker

### WSL2 и WSLg

[Скрипт](../tools/docker/wsl-gpu.sh) собирает пакеты в одноразовом контейнере и передаёт аргументы в `ros2 launch`. Понадобятся запущенный Docker, `DISPLAY` от WSLg и доступ к `/dev/dxg` и `/dev/dri` даже без окон. На NVIDIA проверена связка Mesa D3D12 и RTX 4060. Для выбора другого адаптера можно задать `MESA_D3D12_DEFAULT_ADAPTER_NAME`. Имя контейнера и образ переопределяются через `SIM_NAME` и `ROS_IMAGE`.

```bash
bash tools/docker/wsl-gpu.sh headless:=true drive:=true
```

Для [круга со светофором](track.md#gazebo) по SSH в WSLg сначала проверьте `ls /tmp/.X11-unix/`. Если доступен `X0`, а `DISPLAY` пуст, задайте его только на запуск:

```bash
DISPLAY=:0 bash tools/docker/wsl-gpu.sh headless:=true race:=true drive:=true
```

Для переключения светофора и стрелы подключитесь вторым SSH-сеансом к той же машине. В контейнере выполните `source /opt/ros/lyrical/setup.bash` и `source /ws/install/setup.bash`. Сверяйте рендерер по `GL_RENDERER` из журнала Ogre.

Во втором терминале можно проверить фактический рендерер и войти в контейнер:

```bash
docker exec autorace-sim grep GL_RENDERER /root/.gz/rendering/ogre2.log
docker exec -it autorace-sim bash
```

Внутри контейнера:

```bash
source /ws/install/setup.bash
ros2 topic echo /lane/status --qos-durability transient_local
```

Каталоги `src` и `tools` подключены только для чтения. Перед остановкой контейнера скопируйте нужные записи на хост, например `docker cp autorace-sim:/ws/pr13 ./local/pr13` после `mkdir -p local`.

Кадр 640×480 RGB занимает 921 600 байт. С исходным размером сегмента Fast DDS были пропуски дольше 0,4 с. С [профилем на 16 МиБ](../tools/docker/fastdds.xml) зарегистрированы 88 последовательных кадров с шагом 65–67 мс. Профиль использует только общую память внутри одного контейнера, для связи с физическим роботом он не подходит.

### Сборка и тесты на CPU

На машине с Docker без установленного ROS 2 можно запустить проверки в том же образе, без дисплея и доступа к GPU. Выполните в Bash из корня репозитория:

```bash
docker run --rm --init --network none -v "$PWD/src:/ws/src:ro" -w /ws \
  osrf/ros@sha256:e6b1cb530b65588279681db53784e264ce5cf83f2cc33e689d27d6024d7f3ebe \
  bash -ec '
    colcon build --symlink-install
    source install/setup.bash
    colcon test --return-code-on-test-failure
    colcon test-result --verbose
  '
```

## Проверка метрового теста

Две независимые проверки из корня репозитория. Нужны Docker, локальный образ симулятора из раздела выше и архивы `bash tools/robot/robot.sh fetch` в `local/robot-sources/`. Контейнерам не передаются UART или камера робота.

```bash
# Gazebo Jetty: чистый старт на штатной трассе перед каждым сценарием.
DISPLAY= bash tools/robot/sim/check.sh meter short obstacle stale_scan stale_camera stale_odom invalid_front_range
DISPLAY= bash tools/robot/sim/check.sh resume left right corner
```

Без списка запускается один `meter`. `DISPLAY=` выбирает программный рендеринг, на настроенной WSLg с GPU можно убрать этот префикс. [Скрипт](../tools/robot/sim/check.sh) собирает сообщения ArduPilot и пакеты курса из проверенных архивов в окружении симулятора. [Адаптер](../tools/robot/sim/gazebo.py) использует `/clock`, кадры, сканы и одометрию модели, общий алгоритм `StraightRun` и проверки датчиков.

Для всех испытаний перед запуском контроллера модель ставится в `(-1,42; −1,84; 0)` (X, Y, курс), на 10 см правее гоночного старта. На гоночном старте светофор находится у края защитного сектора: в одном из повторов сработал `obstacle` на 0,486 м. Физика, трасса и настройки защиты сохранены.

В мире нет сплошных стен. Чтобы лидар видел поверхность впереди на всём пути, в эксперимент добавлена [мишень](../tools/robot/sim/target.sdf) в 2 м от стартовой оси. В `obstacle` она стоит в 57 см от стартовой оси, в `invalid_front_range` мишени нет: когда светофор выйдет из сектора, ожидается остановка из-за отсутствия конечных дальностей. В сценариях `stale_*` через 0,5 с прекращается передача выбранного потока контроллеру. После остановки [отдельный скрипт](../tools/robot/sim/distance.py) проверяет путь по позам мира. Данные мира не подаются на вход регулятору.

```bash
# Бортовой образ для архитектуры ноутбука, без подключения к плате.
export ROBOT_IMAGE=autorace-robot:local-meter
bash tools/robot/robot.sh build
docker run --rm --init --network none --pull never --shm-size 256m \
  -e ROS_DOMAIN_ID=23 -e 'FASTDDS_BUILTIN_TRANSPORTS=SHM?sockets_size=8MB' \
  -v "$PWD/tools/robot/sim:/tests:ro" "$ROBOT_IMAGE" bash -ec '
    for s in floor_check floor_short floor_meter floor_delayed floor_drive_timeout floor_blocked floor_false_rest floor_bad_profile floor_wrong_boot floor_used_boot floor_prearm floor_obstacle floor_corner floor_stale_scan floor_stale_camera floor_stale_odom floor_abnormal_velocity floor_resume floor_left floor_right floor_route floor_turn_obstacle floor_resume_disarm floor_resume_obstacle floor_resume_drift floor_resume_denied wheels wheels_steady wheels_watchdog wheels_used_boot wheels_wrong_boot wheels_prearm wheels_bad_profile wheels_arm_denied wheels_usb_disarm wheels_stale_scan wheels_stale_odom wheels_abnormal_velocity resume forward forward_side forward_clearance forward_obstacle short_side short meter obstacle stale_scan stale_odom stale_camera abnormal_velocity; do
      python3 -u /tests/runtime_check.py "$s"
    done'
```

Здесь работает настоящий `robocar_runtime` с часами Linux. [Имитатор](../tools/robot/sim/runtime_check.py) подаёт синтетические данные камеры, лидара и Pixhawk. В `wheels*` цикл `Bench.wrc_test` начинается с Hold/Disarmed. Имитируются ответы PreArm, Arm и переключение режимов, проверяется возврат в Hold/Disarmed. При использованном или неверном номере загрузки требуется отказ до Guided и Arm. В `resume` проверяются две серии с остановкой в Hold между ними: положительная команда в Hold отбрасывается, после подтверждения Guided требуется новый `enable` и свежая команда. Повторного Arm нет. Остальные сценарии `Bench.forward` начинают с разрешённой тяги в Guided. Путь берётся из интеграла команд. Проверяются последняя нулевая команда, переход в Hold и отсутствие самопроизвольного возобновления. Физика двигателя, регулятор WRC и аппаратная Safety не моделируются.

`floor_*` выполняют `Bench.wrc_test` из Hold/Disarmed. В `floor_delayed` первые 17 команд не вызывают движения, затем модель должна доехать до метра. В `floor_drive_timeout` модель неподвижна при свежих данных: короткий тест должен подать ноль по общему тайм-ауту 4 с и вернуться в Hold/Disarmed.

`floor_resume` и `floor_route` проверяют две и три серии команд за один Arm соответственно. Отдельно проверяются отмена продолжения после потери Arm, смещения, препятствия и отказа Guided. `floor_corner` — препятствие у заднего угла. В Gazebo `corner` — проезд буквой Г; `resume` проверяет паузу в середине метра. В Gazebo нет Pixhawk: во время поворота адаптер использует ориентацию и угловую скорость из `/imu`, поскольку одометрия DiffDrive оценивает курс по вращению колёс. На реальном роботе используются данные `/odom` от EKF Pixhawk. Для обзора C1 в симуляции поворотов добавлены три неподвижные панели за зоной манёвра. Итоговый угол измеряется отдельно по позам мира.

`forward_side` и `short_side` воспроизводят боковое отражение в 52,45 см под углом −40°: на подставке ожидается завершение импульса, при проезде по полу — остановка `obstacle`. Точка прямо по курсу в 40 см позволяет завершить стендовый импульс (`forward_clearance`) и прерывает проезд по полу (`obstacle`). В `forward_obstacle` точка в 23 см попадает в габарит с запасом и прерывает импульс на подставке.

### Таймер WRC

[Проверка](../tools/robot/sim/wrc_timeout.py) компилирует методы `AP_WheelRateControl` и `AC_PID` из [ArduPilot fb773567](https://github.com/ArduPilot/ardupilot/tree/fb773567896014da007bca58358704d4a0d8516f/libraries) (GPL-3.0-or-later). Понадобится локальное дерево этой версии с `libraries/AC_PID/AC_PID.cpp` и `libraries/AP_WheelEncoder/AP_WheelRateControl.{cpp,h}`. Скрипт проверяет SHA-256 исходников. Запуск с `g++` и Python 3 в бортовом образе на ноутбуке:

```bash
docker run --network none --rm --pull never -v "$PWD/tools/robot/sim:/tests:ro" \
  -v "$PWD/local/robot-sources/wrc-fb773567:/src:ro" "$ROBOT_IMAGE" \
  python3 /tests/wrc_timeout.py /src
```

[Модель входов](../tools/robot/sim/wrc_timeout.cpp): неподвижные энкодеры, 50 Гц, 10 тактов задания 20 % от 12 рад/с, затем нулевое задание. Фильтры и ограничение скорости изменения P+D отключены. Выход через секунду после возобновления вычислений:

| Пауза между вызовами | Общий таймер, слева / справа | Раздельные таймеры, слева / справа |
|---|---|---|
| 20 или 200 мс | 14,4 / 14,4 % | 14,4 / 14,4 % |
| 220 мс или 268 с | 0 / 14,4 % | 0 / 0 % |

Раздельные таймеры подставлены только в копию для сравнения. Эти проценты зависят от синтетического задания; по ним нельзя восстановить точный PWM или движение реального робота.

Для проверки Hold без паузы между вызовами тест подаёт на оба регулятора задание 20 или 30 %, имитирует неподвижные колёса 0,2 с, вращение 0,10 м/с ещё 2 с и выбег после нуля. С I=30 и заданием 20 % через 1,5 с покоя остаётся выход 9,46 % на каждой стороне даже при раздельных таймерах. С I=0 остаток в обоих вариантах нулевой; при неподвижных колёсах на 0,2 с выход 31,2 % для задания 20 % и 46,8 % для 30 %. Внешний регулятор скорости, физика и реальные помехи энкодеров здесь не моделируются.

## Диагностика

[Конфигурация моста](../src/simulation/robot_bringup/config/robocar_bridge.yaml) сопоставляет транспорт Gazebo и топики ROS 2.

| Топик ROS 2 | Тип | Данные |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` | RGB, 640×480, 15 Гц |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Калибровка |
| `/scan` | `sensor_msgs/msg/LaserScan` | Круговой скан, 10 Гц |
| `/odom` | `nav_msgs/msg/Odometry` | Одометрия, 30 Гц |
| `/imu` | `sensor_msgs/msg/Imu` | Инерциальные данные, 50 Гц |
| `/clock` | `rosgraph_msgs/msg/Clock` | Часы Gazebo, `use_sim_time:=true` |
| `/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Команды роботу |

Проверьте `ros2 topic info /cmd_vel -v`: при движении должен быть один издатель. [Инструкция ПР13](../src/robocar_lane/README.md) описывает визуализацию, тест отказа камеры, запись поз и измерение зазоров.
