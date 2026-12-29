# lidar_perception

Пакет восприятия и локального планирования поверх ПР13: сливает камеру и лидар в
`local_costmap`, строит коридор по границам полосы и планирует траекторию объезда
препятствий. В [гонке](../../docs/track.md) автомат вызывает функции `roadworks.py` для распознавания пары блоков, коррекции локальной системы координат и расчёта слалома. `planned_path` остаётся диагностическим топиком.

## Зависимости

`fused_map` импортирует `LaneDetector` из `lane_vision.vision` и читает `lane_vision/config/lane.yaml`. `roadworks.py` использует `motion_control.kinematics`. Сборка с зависимостями: `colcon build --symlink-install --packages-up-to lidar_perception`.

В [физическом профиле гонки](../robocar_lane/config/race_robot.yaml) `scan_quality` и `scan_points` учитывают положительные показания C1 Standard ниже 50 мм как пропуски. Соседние точки в рабочем диапазоне сохраняются. Ограничения на слепой сектор и долю пригодных лучей действуют и при включённом `filter_c1_outliers`. По умолчанию для других профилей показание ниже `range_min` отклоняет весь скан.

~~~text
lidar_perception/
├── lidar_perception/
│   ├── __init__.py
│   ├── visualizer.py          # лидар → /perception/lidar_view (отладка)
│   ├── fused_map.py           # камера + лидар → local_costmap (ядро)
│   ├── trajectory_planner.py  # local_costmap → planned_path (планировщик)
│   └── dashboard.py           # склейка картинок (отладка)
├── resource/lidar_perception  # пустой маркер ament-индекса, не удалять
├── package.xml
├── setup.cfg
└── setup.py
~~~

## Схема потоков

~~~text
/scan ──────────────→ visualizer ─→ /perception/lidar_view ─┐
                                                            ├→ dashboard ─→ /perception/dashboard
/lane/debug (robocar_lane) ─────────────────────────────────┘

/scan ──────────────┐
/camera/image_raw ──┼→ fused_map ─→ /perception/fused_map      (debug-картинка)
/camera/camera_info ┘         └───→ /perception/local_costmap (OccupancyGrid)
                                          │
                                          ↓
                                   trajectory_planner ─→ /perception/planned_path  (nav_msgs/Path)
                                                       └→ /perception/planner_view (Image)
~~~

Критический путь: `fused_map → local_costmap → trajectory_planner → planned_path`.
`visualizer` и `dashboard` — только мониторинг, на управление не влияют.

## Ноды

### `fused_map` — ядро слияния

Собирает `LaneDetector` при первом `/camera/camera_info`, прогоняет каждый кадр
камеры и растеризует маски жёлтой/белой границ в локальную карту (пересчёт
пиксель → метры через `detector.SCALE` и `roi_m` из `lane.yaml`). Лидар
трассируется в пределах `lidar_display_range`.

| Параметр | Дефолт | Смысл |
|---|---|---|
| `lidar_display_range` | 1.0 | радиус, в котором лидар пишет препятствия в карту |
| `forward_range` | 2.0 | сколько метров вперёд берётся с камеры |
| `side_range` | 1.5 | боковой охват |
| `pixels_per_meter` | 200 | разрешение карты (5 мм/клетка) |
| `map_size` | 600 | сторона карты в клетках (3×3 м) |
| `image_timeout` | 1.0 | возраст данных, после которого поток считается мёртвым |

Выходы: `/perception/fused_map` (цветная картинка) и `/perception/local_costmap`.

### `trajectory_planner` — планировщик

| Параметр | Дефолт | Смысл |
|---|---|---|
| `lookahead` | 0.76 | длина горизонта плана, м |
| `robot_radius` | 0.13 | описанный радиус корпуса, м |
| `safety_margin` | 0.04 | инфляция препятствий сверх радиуса, м |
| `boundary_margin` | 0.035 | запас от границы полосы при выборе смещения, м |
| `min_lane_width` / `max_lane_width` | 0.42 / 0.95 | допустимая ширина коридора, м |
| `max_offset` / `offset_step` | 0.24 / 0.02 | диапазон и шаг боковых смещений, м |

Алгоритм:

1. **Коридор** по клеткам `70`: на срезах X от 0.28 м до `lookahead` кластеризует
   левую/правую границу, связывает их между срезами. Если видна одна граница —
   вторую достраивает по текущей ширине полосы; короткий пропуск (≤2 среза)
   экстраполирует по направлению.
2. **Кандидаты** — боковые смещения центра коридора, плавно вводимые
   smoothstep по длине; отбрасываются те, что выносят корпус за границу.
3. **Оценка** — препятствия (клетки `100`) инфлейтятся диском
   `robot_radius + safety_margin`, distance transform считается один раз на карту.
   Скор кандидата: `|offset|·2 + |Δoffset|·2.5 + unknown·0.015 + Σ1/clearance·0.003`
   — ближе к центру, плавнее, меньше неизвестности и больше зазор.
4. Лучший кандидат → `/perception/planned_path`; в логе раз в секунду
   `PATH_OK offset=... candidates=...` либо `NO_RELIABLE_LANE_BOUNDARIES` /
   `NO_SAFE_TRAJECTORY`.

### `visualizer` — трассировка лидара (отладка)

Рисует каждый луч `/scan` от origin лидара в `base_footprint` (x = −0.130, y = 0;
`laser_frame` развёрнут на 180°, поэтому направление луча = −cos/−sin). Помечает
пройденные клетки свободными, валидный возврат — занятым; `+inf` трактуется как
«луч свободен до предела», `NaN`/`−inf`/выход за `[range_min, range_max]` — как
unknown. Выход: `/perception/lidar_view` с кольцами дистанций, осями, крестом
робота и маркером направления. Параметры: `image_size` 600, `max_range` 12.0,
`ray_step` 0.04.

### `dashboard` — панель (отладка)

Склеивает бок-о-бок `LIDAR TOP VIEW` (из `visualizer`) и `CAMERA DEBUG`
(топик `/lane/debug` из `robocar_lane`) с индикаторами LIVE/WAIT по
`max_image_age` (1.0 с) и заглушками, если поток молчит. Параметры:
`panel_height` 600, `max_image_age` 1.0. Выход: `/perception/dashboard`.

## Контракт `local_costmap`

`OccupancyGrid` в `base_footprint`, 600×600, разрешение 0.005 м (карта 3×3 м,
покрывает X от −0.095 до 2.905, Y от −1.5 до 1.5). Семантика клеток:

| Значение | Что значит | Источник |
|---|---|---|
| `-1` | unknown | не освещено ни одним сенсором |
| `0` | free | луч лидара прошёл без возврата |
| `70` | граница полосы | маски камеры |
| `100` | препятствие | возврат лидара |

Приоритет при наложении: `100` перекрывает `70`, `70` перекрывает `0`.
Планировщик читает коридор из `70`, коллизии — из инфлейтеных `100`.

## Запуск

Launch-файла пока нет — ноды поднимаются вручную. Порядок важен: `fused_map`
нужен `camera_info` до кадров, планировщику — карта.

~~~bash
# 1. Симуляция ПР13 (или физический робот)
ros2 launch robocar_lane robocar_lane.launch.py drive:=true

# 2. Слияние
ros2 run lidar_perception fused_map

# 3. Планирование
ros2 run lidar_perception trajectory_planner

# 4. Отладочная панель (опционально)
ros2 run lidar_perception lidar_visualizer
ros2 run lidar_perception perception_dashboard
~~~

## Что смотреть

- RViz → Image: `/perception/planner_view` — карта, коридор (жёлтый), кандидаты
  (оранжевый), выбранный путь (зелёный), инфлейт препятствий (фиолетовый).
- RViz → Image: `/perception/fused_map` — цветная debug-карта с лучами и границами.
- RViz → Image: `/perception/dashboard` — лидар + камера в одном окне.
- Логи `trajectory_planner`: `PATH_OK` / `NO_SAFE_TRAJECTORY` /
  `NO_RELIABLE_LANE_BOUNDARIES`.

~~~bash
ros2 topic echo /perception/planned_path --once
~~~

## Ограничения и план

- `planned_path` не замкнут на `/cmd_vel` — объезд в движении не активен.
- Препятствия пишутся в карту только в радиусе `lidar_display_range` (1 м) от
  лидара; камера даёт границы до 2 м вперёд.
- [Тесты гонки](test/test_roadworks.py) проверяют слепые дуги, короткие возвраты C1 и габарит на повороте. На неподвижном роботе отдельно доступен [режим `lidar-check`](../../docs/track.md#отдельные-режимы-просмотра).
- Нет launch-файла — конвейер собирается вручную четырьмя `ros2 run`.
- `package.xml`/`setup.py` содержат placeholder-почту `tony@example.com` и
  описание без упоминания планировщика — поправить при первой возможности.
- Профиль `tools/docker/fastdds.xml` (только SHM) не подходит для связи с
  физическим роботом — при переносе на железо использовать UDP.

## Лицензия

Apache-2.0, как и весь репозиторий.
