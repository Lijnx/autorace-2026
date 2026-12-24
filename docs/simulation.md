
# Симулятор AutoRace 2026

![Трасса AutoRace 2026](images/track.webp)

Трасса 5,20 × 4,70 м, старт в точке `(-1.42, -1.74)` с направлением вдоль X. [Мир](../src/simulation/robot_bringup/worlds/autorace_2026.sdf) и [модель](../src/simulation/robot_description/urdf/robocar.urdf.xacro) входят в репозиторий. Для обычного проезда достаточно [быстрого старта](../README.md).

## Запуск по частям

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
