# simulation

Стенд, на котором едет всё остальное. Три пакета без алгоритмов управления:
`robot_bringup` (мир + мост + запуск), `referee_console` (адаптер команд + пульт
трассы), `robot_description` (URDF/Xacro и физические параметры робота). Логика
ПР13 и объезда живёт в `robocar_lane`, `motion_control`, `lidar_perception` —
здесь только то, что даёт им `/scan`, `/camera/*`, `/odom`, `/imu` и принимает
команды.

> **Происхождение.** Все три пакета взяты из
> [`virusapex/my_robot`](https://github.com/virusapex/my_robot), ветка
> `competition`, автор — Виталий Кудинов (Apache-2.0). Команда не меняла
> физическую модель, мир и параметры трассы — изменены только упаковка
> (`package.xml`/`setup.py`) и состав устанавливаемых файлов. Это же описано в
> корне репозитория.

## Что входит

| Пакет | Сборка | Роль |
|---|---|---|
| `robot_bringup` | `ament_cmake` | launch мира, мост ROS ↔ Gazebo, RViz, меш трассы |
| `referee_console` | `ament_python` | `cmd_vel_adapter` (TwistStamped → Twist + watchdog) и `sim_track_control` (пульт) |
| `robot_description` | `ament_cmake` | URDF/Xacro робота и `robocar_params.yaml` |

`robot_bringup` и `robot_description` — единственные два пакета на `ament_cmake`
в репозитории (остальные `ament_python`); собираются тем же `colcon build`.

## Структура

~~~text
simulation/
├── robot_bringup/
│   ├── CMakeLists.txt              # ставит launch/, config/, worlds/ + env-hooks
│   ├── package.xml
│   ├── hooks/robot_bringup.{dsv,sh}.in   # ament environment hooks
│   ├── launch/autorace_2026.launch.py
│   ├── config/
│   │   ├── autorace_2026.rviz      # профиль RViz (Image /lane/debug и др.)
│   │   └── robocar_bridge.yaml     # маппинг топиков ROS ↔ Gazebo
│   └── worlds/
│       ├── autorace_2026.sdf       # мир трассы 5,20 × 4,70 м
│       └── autorace_2026/meshes/   # поверхности (их читает tools/analysis/clearance.py)
├── referee_console/
│   ├── referee_console/
│   │   ├── __init__.py
│   │   ├── cmd_vel_adapter.py      # нода-адаптер
│   │   └── sim_track_control.py    # CLI-пульт
│   ├── resource/referee_console
│   ├── package.xml
│   ├── setup.cfg
│   └── setup.py
└── robot_description/
    ├── CMakeLists.txt              # ставит urdf/, config/
    ├── package.xml
    ├── config/robocar_params.yaml  # габариты и экстринсики сенсоров
    └── urdf/robocar.urdf.xacro
~~~

## robot_bringup — мир и мост

### Что поднимает `autorace_2026.launch.py`

~~~text
gz_sim (gz_args)  +  ros_gz_bridge (robocar_bridge.yaml)
        +  robot_state_publisher (xacro robocar.urdf.xacro)
        +  cmd_vel_adapter (referee_console)
        +  rviz2 (autorace_2026.rviz, по условию rviz:=true)
        +  TimerAction 1.0с → spawn robocar в (-1.42, -1.74, 0.043), Y=0
~~~

Робот ставится точно на стартовую точку трассы вдоль X — тот же старт, что в
`docs/simulation.md` и `roadmap`. `z=0.043` ≈ радиус колеса 0.0425 + зазор, т.е.
корпус стоит на полу колёсами.

**Аргументы launch:**

| Аргумент | Дефолт | Смысл |
|---|---|---|
| `rviz` | `true` | открывать ли RViz (в headless `robocar_lane.launch.py` гасит его) |
| `gz_args` | `-r autorace_2026.sdf` | аргументы `gz sim`; `robocar_lane.launch.py` дописывает `-s`/`--headless-rendering` |

Сам этот launch не знает про headless — флаг `-s` подставляет вызывающий
`robocar_lane.launch.py`.

### Маппинг топиков (`robocar_bridge.yaml`)

| Топик ROS 2 | Топик Gazebo | Тип | Направление | QoS |
|---|---|---|---|---|
| `/clock` | `/clock` | `rosgraph_msgs/Clock` | GZ → ROS | CLOCK |
| `/sim/cmd_vel` | `/model/robocar/cmd_vel` | `geometry_msgs/Twist` | ROS → GZ | — |
| `/odom` | `/model/robocar/odometry` | `nav_msgs/Odometry` | GZ → ROS | — |
| `/tf` | `/model/robocar/tf` | `tf2_msgs/TFMessage` | GZ → ROS | — |
| `/joint_states` | `/world/autorace_2026/model/robocar/joint_state` | `sensor_msgs/JointState` | GZ → ROS | — |
| `/scan` | `/robocar/scan` | `sensor_msgs/LaserScan` | GZ → ROS | SENSOR_DATA |
| `/camera/image_raw` | `/robocar/rgb` | `sensor_msgs/Image` | GZ → ROS | SENSOR_DATA |
| `/camera/camera_info` | `/robocar/camera_info` | `sensor_msgs/CameraInfo` | GZ → ROS | SENSOR_DATA |
| `/imu` | `/robocar/imu` | `sensor_msgs/Imu` | GZ → ROS | SENSOR_DATA |

Ключевое: `cmd_vel_adapter` публикует ROS-топик `/sim/cmd_vel`, а мост
превращает его в Gazebo `/model/robocar/cmd_vel`. Сырые датчики идут из Gazebo в
ROS под стандартными именами. `/tf_static` дополнительно получает
`durability=transient_local` (override в launch).

### Меш трассы

`worlds/autorace_2026/meshes/` содержит поверхности `surface-02.stl`,
`surface-03.stl` — их напрямую растеризует `tools/analysis/clearance.py` для
оценки зазоров. Путь к мешам в скрипте зашит как
`src/simulation/robot_bringup/worlds/autorace_2026/meshes` — при переносе мира
синхронно правь скрипт.

## referee_console — адаптер и пульт

### `cmd_vel_adapter`

Адаптер `TwistStamped (/cmd_vel)` → `Twist (/sim/cmd_vel)` с watchdog.

~~~text
/cmd_vel (TwistStamped) ─→ кламп ±max_linear / ±max_angular ─→ /sim/cmd_vel (Twist)
                                  │
                                  └→ таймер 0,05 с: команда старше timeout_s → ноль
~~~

| Параметр | Дефолт | Смысл |
|---|---|---|
| `max_linear_speed` | 0.40 | кламп v (лимит Gazebo-адаптера) |
| `max_angular_speed` | 1.25 | кламп ω |
| `timeout_s` | 0.35 | просрочка → публикация нуля |

Неконечные числа (`NaN`/`inf`) в команде → warning + ноль. При завершении ноды
(`main`/`finally`) публикуется настоящий ноль. Это второй слой клампа после
`motion_control` — на физическом роботе учебный профиль (0.10 / 0.30) задаётся
ниже, в `lane.yaml`, а здесь остаётся потолок симулятора.

### `sim_track_control`

CLI-пульт: меняет объекты мира через `gz service -s
/world/autorace_2026/set_pose` (тип `gz.msgs.Pose`). Контроллер при этом не
получает «правду» напрямую — распознаёт обстановку только по датчикам.

~~~bash
ros2 run referee_console sim_track_control light green
ros2 run referee_console sim_track_control light cycle --seed 7
ros2 run referee_console sim_track_control gate open
ros2 run referee_console sim_track_control gate close
ros2 run referee_console sim_track_control layout --first right --occupied left
ros2 run referee_console sim_track_control layout --random --seed 42
~~~

Координаты мира (для сверки с `roadmap`/`hardware`):

| Объект | Поза | Примечание |
|---|---|---|
| Светофор | `(-0.6054, -1.3215)`, yaw `-1.2566` рад | лампы по z: red 0.164 / yellow 0.146 / green 0.128; неактивная прячется на z = −1.0 |
| Шлагбаум | `(-1.02, -0.65, 0.05)` | поворот по roll: 0 = закрыт, `-π/2` = открыт |
| Блоки стройки | x = −0.19 / −0.68 / −1.17 | y чередуется: `--first left` → (1.532, 1.908, 1.532), иначе зеркально |
| Маркер парковки | x = −1.22 (left) / −0.68 (right), y = 0.87 | `--occupied` задаёт занятую клетку |

`light cycle` — случайные задержки red 1–3 с, yellow 2–4 с, затем green; `--seed`
фиксирует последовательность для воспроизводимости. `layout --random --seed N`
тоже детерминирован при заданном seed — сохраняй расстановку рядом с записью
бага.

## robot_description — модель робота

`urdf/robocar.urdf.xacro` + `config/robocar_params.yaml`. Физика (масса,
центр масс, габариты, экстринсики) — из этого YAML; `robot_state_publisher`
через `xacro` превращает его в URDF, а `ros_gz_sim` спавнит модель.

| Параметр | Значение | Смысл |
|---|---|---|
| `wheel_radius` / `wheel_width` | 0.0425 / 0.022 | радиус 42,5 мм → диаметр 85 мм (колеса) |
| `wheel_separation` | 0.1938 | колея 193,8 мм |
| `rear_caster_x` | -0.168 | задний опорный ролик (совпадает с 3-й точкой колёс в `clearance.py`) |
| `chassis_mass_kg` | 1.5 | масса шасси |
| `com_xyz` | `-0.070 0.0 0.037` | центр масс в системе шасси |
| `laser_xyz` / `laser_rpy` | `-0.130 0.0 0.1135` / `0 0 π` | лидар: сдвиг назад + разворот на 180° |
| `camera_xyz` / `camera_rpy` | `0.065 -0.00567 0.0605` / `0 0.20 0` | камера + наклон вниз 0.20 рад |
| `camera_width` × `height` | 640 × 480 | разрешение кадра |
| `camera_hfov_rad` | 2.0071 | горизонтальный FOV (для плагина камеры Gazebo) |
| `camera_fps` | 15 | частота кадров |
| `imu_xyz` | `-0.033 0.0 0.0475` | IMU в системе шасси |

**Согласование высот (важно, чтобы не путаться в двух документах).** В
`robocar_params.yaml` z-координаты даны в системе шасси, а в `lane.yaml` и
`docs/hardware.md` — в `base_footprint` (проекция оси на пол). Разница ровно
равна радиусу колеса 0.0425 м:

~~~text
камера:   0.0605 + 0.0425 = 0.103   → lane.yaml camera_xyz[2] = 0.103 ✓
лидар:    0.1135 + 0.0425 = 0.156   → hardware «высота 156 мм» ✓
~~~

То есть `0.103` и `0.0605` — это одна и та же высота, просто от разных начал
координат. X и Y в `camera_xyz` совпадают с `lane.yaml` без сдвига.

## Запуск

Обычно этот пакет не запускают руками — его включает `robocar_lane.launch.py`
через `start_sim:=true`. Изолированно (мир + мост + адаптер + RViz, без
контроллера):

~~~bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch robot_bringup autorace_2026.launch.py
~~~

Без окон:

~~~bash
ros2 launch robot_bringup autorace_2026.launch.py rviz:=false gz_args:="-r -s --headless-rendering autorace_2026.sdf"
~~~

## Диагностика

~~~bash
# ровно один издатель команды при движении
ros2 topic info /cmd_vel -v
# мост жив: сырые данные датчиков
ros2 topic hz /scan
ros2 topic hz /camera/image_raw
# часы Gazebo
ros2 topic echo /clock --once
~~~

Если `/sim/cmd_vel` молчит, а `/cmd_vel` есть — проблема в `cmd_vel_adapter`
(таймаут/кламп). Если датчики есть, а робот не едет — смотри мост
(`robocar_bridge.yaml`) и имя модели `robocar` в Gazebo.

## Заметки

- **`use_sim_time` здесь всегда `true`** — это корректно, потому что пакет и
  есть симулятор. Для физического робота launch этого пакета не используется.
- **Headless не в этом launch.** Флаг `-s`/`--headless-rendering` добавляет
  вызывающий `robocar_lane.launch.py`; напрямую через `robot_bringup` его тоже
  можно передать через `gz_args`, но тогда сам контролируешь строку.
- **Меш трассы связан с `clearance.py`** путём в файле — см. выше.
- **Кламп 0.40 / 1.25 в `cmd_vel_adapter`** — потолок Gazebo, не учебный лимит
  робота; реальные 0.10 / 0.30 задаются в `lane.yaml`.
- `package.xml`/`setup.py` всех трёх пакетов содержат корректный
  `maintainer` (V. Kudinov) и лицензию Apache-2.0 — в отличие от
  `lidar_perception`/`motion_control`, placeholder'ов нет.

## Лицензия

Apache-2.0 (наследует происхождение из `virusapex/my_robot`).
