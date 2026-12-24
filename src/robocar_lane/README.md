# robocar_lane

Ядро проекта: детектор полосы, регулятор, защитная остановка и автомат объезда
препятствий поверх ПР13. Это же пакет — точка входа: `robocar_lane.launch.py`
поднимает всю систему (симулятор + восприятие + управление).

**Статус:** ПР13 в зачёт = удержание полосы + защитный останов перед первым
блоком (`stop_range`/`clear_range`). Режим объезда (`tracking → avoiding`) уже
реализован в `node.py` и подключён в launch через `/perception/planned_path`,
но зачётное подтверждение объезда — следующий этап (см. roadmap, станция 4).

## Зависимости и связи

- **От кого зависит:** `robot_bringup` (мир/мост/адаптер, через launch),
  `cv_bridge`, `sensor_msgs`, `nav_msgs`, `geometry_msgs`, `std_msgs`, OpenCV,
  numpy, yaml.
- **Кто зависит от него:** `lidar_perception` (`fused_map` импортирует
  `LaneDetector` из `robocar_lane.vision` и читает `config/lane.yaml`) и
  `motion_control` (получает `/state_machine/cmd_vel_raw`).
- **Общий конфиг:** `config/lane.yaml` — единственный источник геометрии камеры
  и ROI; его же напрямую читает `fused_map`. Меняя `roi_m`/`camera_xyz`, помни,
  что это влияет на два пакета.

## Структура пакета

~~~text
robocar_lane/
├── config/lane.yaml              # геометрия камеры/лидара, ROI, HSV, пороги
├── launch/robocar_lane.launch.py # точка входа всей системы
├── resource/robocar_lane         # маркер ament-индекса, не удалять
├── robocar_lane/
│   ├── __init__.py
│   ├── vision.py                 # LaneDetector: remap в плоскость пола + цель
│   ├── control.py                # Steering (PID), front_range, stop_reason
│   └── node.py                   # ROS-нода: автомат tracking/avoiding
├── test/                         # автотесты (линты + pytest)
├── README.md                     # инструкция ПР13 (визуализация, отказ камеры, зазоры)
├── package.xml
├── setup.cfg
└── setup.py
~~~

## Поток данных (интегрированный прогон)

~~~text
/camera/image_raw + /camera/camera_info ─┐
/scan ───────────────────────────────────┼→ lane_follower ─→ /state_machine/cmd_vel_raw
/imu ────────────────────────────────────┤        │                  │
/odom ───────────────────────────────────┤        │                  ↓
/perception/planned_path (lidar_perception)┘       │            motion_control → /cmd_vel
                                                    │                  │
/lane/debug, /lane/error_m, /lane/status ←──────────┘                  ↓
                                                                  cmd_vel_adapter → Gazebo
~~~

`lane_follower` публикует в `/state_machine/cmd_vel_raw` **только** при
`drive:=true`; иначе пакет наблюдает без команд.

## Модули

### `vision.py` — `LaneDetector`

Строит отображение ROI камеры в плоскость пола один раз при инициализации
(`projectPoints` с дисторсией, `SCALE = 200` пикс/м; кадр целиком не варпится).
Цель ищется на дуге фиксированного `lookahead_m` (угол неизвестен, дистанция
постоянна) — это работает на тугих дугах, где горизонтальные строки ломаются.

- `_boundary`: HSV-маска по `*_low`/`*_high`; морфологией `OPEN (1,27)`
  вырезаются поперечные полосы торможения/неровности (лента ~30 мм);
  связные компоненты фильтруются по длине `min_tape_m`, достижению нижней
  части ROI и площади.
- `detect`: эквидистантное расстояние до жёлтой/белой ленты по дуге, скор
  `|min(left,half)−min(right,half)| + 0.04·|error|`; отбраковка по полосе
  правдоподобия `(0.16, half+0.06)` и порогу `score ≥ 0.065`; проверка цвета
  против перепутанных лент и одиночной ленты не с той стороны.
- `debug`: 4-панелька (сырой кадр, overlay с ROI/целью, маски, вид сверху) —
  это то, что видно в RViz на `/lane/debug`.

### `control.py` — ROS-независимая логика

- `Steering`: PD+I с анти-насыщением; **один шаг интегрирования на кадр**,
  независимо от частоты таймера (PID привязан к потоку камеры). Производная
  сглажена ФНЧ. Интегратор замораживается, если прирост углубляет насыщение.
- `front_range`: ближайший передний луч сектора `front_half_angle`; `−inf`
  (REP-117, слишком близко) → `0.0`; `+inf` → `inf`; нет валидных → `None`.
- `stop_reason`: цепочка `stale_camera → lost_lane → stale_scan → invalid_scan
  → obstacle`, с гистерезисом `stop_range`/`clear_range` (разблокировка по
  большему порогу).

### `node.py` — автомат `LaneFollower`

Цикл 40 Гц (`create_timer(.025)`), параметры read-only с жёсткой валидацией
диапазонов при старте (несовместимые пределы → `ValueError`).

~~~text
control():
  distance < emergency_range            → EMERGENCY (ноль)
  scan устарел                          → stale_scan (ноль)
  mode == tracking:
      _trigger_ready()                  → mode = avoiding
      иначе stop_reason(...)            → ноль / publish(speed, yaw)
  mode == avoiding:
      obstacle behind AND front clear   → выдержка clear_hold → tracking
      _pursuit(planned_path)            → команда объезда
      иначе _fallback_cmd()             → геометр. смещение opposite препятствию
      иначе                             → wait_path (ноль, таймаут 2 с → tracking)
~~~

- **Триггер объезда** (`_trigger_ready`): ≥3 согласованных кластера в окне
  `trigger_persist`, разброс позиции < 0.12 м, и `|pitch_rate| ≤ pitch_rate_gate`
  (фильтр ложных срабатываний на неровностях).
- **`_pursuit`**: цель на `planned_path` по `avoid_lookahead`, кривизна
  `k = 2y/(x²+y²)`, `v = avoid_speed/(1+1.5|k|)`, `ω = clamp(v·k, ±avoid_max_yaw)`.
- **`_fallback_cmd`**: когда планировщик молчит — удержание смещения
  `FALLBACK_OFFSET` в сторону от препятствия через тот же `Steering`.
- `destroy_node`/`main` в финале публикуют настоящий ноль.

## Параметры (`config/lane.yaml`)

### Камера и геометрия

| Параметр | Дефолт | Смысл |
|---|---|---|
| `camera_xyz` | `[0.065, -0.00567, 0.103]` | оптика в `base_footprint` |
| `camera_pitch` | 0.20 | наклон вниз, рад |
| `roi_m` | `[0.12, 0.88, 0.68]` | near/far/полубоковой охват, м |
| `lookahead_m` | 0.32 | радиус дуги цели |
| `half_lane_m` | 0.325 | половина ширины полосы |
| `min_tape_m` | 0.15 | минимальная длина ленты |
| `yellow_low/high`, `white_low/high` | HSV | пороги границ |

### Управление и watchdog

| Параметр | Дефолт | Смысл |
|---|---|---|
| `speed` / `max_yaw_rate` | 0.10 / 0.30 | учебный профиль (для робота) |
| `kp` / `ki` / `kd` / `trim` | 2.0 / 0 / 0 / 0 | регулятор |
| `integral_limit` | 0.05 | анти-насыщение интегратора |
| `camera_timeout` / `scan_timeout` | 0.30 / 0.35 | свежести данных |

### Лидар и останов

| Параметр | Дефолт | Смысл |
|---|---|---|
| `laser_yaw` / `laser_x` | π / -0.130 | разворот и сдвиг лидара |
| `front_half_angle` | 0.52 | сектор «вперёд» |
| `stop_range` / `clear_range` | 0.35 / 0.40 | гистерезис защитного останова |

### Объезд

| Параметр | Дефолт | Смысл |
|---|---|---|
| `avoid_trigger` / `avoid_clear` | 0.75 / 0.85 | вход/выход из объезда |
| `avoid_speed` / `avoid_max_yaw` | 0.08 / 0.45 | лимиты манёвра |
| `avoid_lookahead` / `path_timeout` | 0.32 / 0.40 | цель на planned_path |
| `emergency_range` | 0.18 | безусловный ноль |
| `obstacle_behind_x` / `clear_hold` | -0.35 / 0.60 | критерий возврата в tracking |
| `trigger_persist` / `pitch_rate_gate` | 0.35 / 0.35 | подтверждение препятствия |

## Запуск

~~~bash
# полный прогон (мир + восприятие + управление)
ros2 launch robocar_lane robocar_lane.launch.py drive:=true
# без окон
ros2 launch robocar_lane robocar_lane.launch.py headless:=true drive:=true
# только просмотр, без команд
ros2 launch robocar_lane robocar_lane.launch.py drive:=false
~~~

Launch-аргументы: `start_sim`, `headless`, `use_sim_time`, `drive`,
`params_file`. При `start_sim:=true` включается `robot_bringup`
(`autorace_2026.launch.py`), RViz гасится в headless, и стартуют `fused_map`,
`trajectory_planner` (`lookahead` переопределён на 0.50) и `motion_control_node`.
`use_sim_time:=false` при `start_sim:=true` → `ValueError`.

## Что смотреть

- RViz → Image `/lane/debug`, надёжность **Best Effort** (4-панелька детектора).
- `ros2 topic echo /lane/status --qos-durability transient_local` — состояние
  автомата (`tracking`/`avoiding`/`emergency`/`stale_*`/`lost_lane`).
- `ros2 topic echo /lane/error_m` — поперечная ошибка, м.
- `ros2 topic info /state_machine/cmd_vel_raw -v` — ровно один издатель при
  движении.

## Ограничения и план

- **Объезд подключён, но не зачтён.** Автомат `avoiding` работает в связке с
  `lidar_perception`; подтверждение объезда на зачёте — следующий этап.
- **`params_file` не доходит до `fused_map`.** `lane_follower` получает конфиг
  аргументом launch, а `fused_map` читает `lane.yaml` жёстко по share-директории
  `robocar_lane`. Второй конфиг через launch не переопределить.
- **`use_sim_time` захардкожен в `True`** для `fused_map`, `trajectory_planner`,
  `motion_control_node` (только `lane_follower` берёт из аргумента). Для
  физического робота launch надо править — иначе тайминги/watchdog сломаются.
  См. `docs/hardware.md`.
- **Проверь glob в `setup.py`:** установка launch-директории должна быть
  `glob('launch/*.launch.py')`; если в файле на диске шаблон не совпадает с
  именем `robocar_lane.launch.py`, launch не попадёт в `install/`.
- `setup.py`/`package.xml`: версия 0.1.0, лицензия Apache-2.0, maintainer
  `team@example.org` (placeholder-домен — при желании заменить).
- Тесты: `colcon test` покрывает пакет (линты + pytest из `test/`).

## Лицензия

Apache-2.0.
