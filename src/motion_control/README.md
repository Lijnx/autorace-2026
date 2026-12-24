# motion_control

Продольная обвязка между `lane_follower` и приводом: принимает сырую команду,
накладывает watchdog безопасности, ограничивает ускорение (ramp) и перебивает
скорость по одометрии в зоне разгона/торможения ПР13. **Руление не трогает** —
ω проходит от `lane_follower` без изменений, кроме полной остановки.

`kinematics.py` — чистые функции без ROS (тестируются без rclpy),
`motion_control_node.py` — ROS-нода поверх них. Пакет типизирован (`py.typed`,
PEP 561), в `test/` подключены ament-линты и pytest.

## Схема потоков

~~~text
/state_machine/cmd_vel_raw (TwistStamped, Best Effort) ─┐  ← lane_follower
/perception/target_pose (PoseStamped) ──────────────────┤
/odom (Odometry, Best Effort) ──────────────────────────┼→ motion_control_node ─→ /cmd_vel (TwistStamped, base_link)
/safety/emergency_stop (Bool) ──────────────────────────┤                       └→ /motion_control/status, /control/debug_markers
/state_machine/mode (String) ───────────────────────────┘
~~~

## Структура пакета

~~~text
motion_control/
├── motion_control/
│   ├── __init__.py
│   ├── kinematics.py          # чистые функции: ramp, pure pursuit, watchdog
│   ├── motion_control_node.py # ROS-нода: подписки, фазы зоны, публикация /cmd_vel
│   └── py.typed               # маркер PEP 561
├── resource/motion_control    # маркер ament-индекса, не удалять
├── test/                      # ament_flake8 / mypy / pep257 / xmllint / pytest
├── package.xml
├── setup.cfg
└── setup.py
~~~

## Модули

### `kinematics.py`

| Функция | Что делает |
|---|---|
| `ramp_value(current, target, max_delta)` | Плавное изменение величины без блокирующих пауз |
| `compute_pure_pursuit(...)` | (v, ω) для дифференциального привода: v = max_speed·max(0, cos α), ω = 2v·sin α / max(L, 0,15); ноль при dist < `stop_radius` или > `max_target_distance` |
| `evaluate_watchdog_and_mode(...)` | Единая точка принятия решения: `emergency_stop` → ноль; `RAW_CMD` → кламповая прокидка команды с таймаутом свежести; `BRAKE_ZONE`/`PARK`/`BARRIER` → подход к цели зоны с линейным торможением; иначе pure pursuit по `target_pose` |

Возвращает `ControlDecision(v, omega, reason)` — `reason` попадает в статус и логи
(`raw_cmd`, `stale_cmd_raw`, `emergency_stop`, `pure_pursuit`, `no_target`, …).

### `motion_control_node.py`

Цикл 20 Гц (`control_rate_hz`):

1. **База** — `evaluate_watchdog_and_mode(mode='RAW_CMD')`: прокидка команды
   `lane_follower` с клампом до `±max_speed` / `±max_angular_speed`.
2. **Супервизор зоны** (см. ниже) перебивает только v.
3. **Ramp** — `accel_limit · dt` = 0,025 м/с за тик (разгон до 0,40 ≈ 0,8 с).
4. Публикация `TwistStamped` с `frame_id=base_link`, статус, debug-маркер
   `mode/phase v= w=` в RViz.

**Супервизор зоны торможения** — фазы по накопленному пути одометрии
(`path_len`, скачки > 1,0 м за < 0,25 с игнорируются):

~~~text
path_len < 0,16          → creep   : скорость от lane_follower
path_len < 2,20          → accel   : v = 0,40
2,20 ≤ path_len < 2,62   → brake   : v = 0,40 · (2,7 − path_len) / 0,5
path_len ≥ 2,62          → hold    : v = 0, ω = 0, 1,0 с
после hold               → done    : BRAKE_COMPLETE в /motion_control/status,
                                      управление возвращается lane_follower
~~~

Числа соответствуют трассе: 0,16 + 2,38 + 0,18 = 2,72 м — центр зоны торможения,
остановка на ~2,6 м попадает в зону 36 см.

## Watchdog-семантика

| Условие | Действие |
|---|---|
| `/safety/emergency_stop = true` | Ноль немедленно |
| `cmd_vel_raw` старше 0,15 с | Ноль (`stale_cmd_raw`) |
| `target_pose` старше 0,20 с | Ноль (`stale_target`) — в текущем режиме не срабатывает |
| Скачок одометрии > 1,0 м за < 0,25 с | Тик игнорируется, `path_len` не растёт |

## Параметры

| Параметр | Дефолт | Смысл |
|---|---|---|
| `max_speed` / `max_angular_speed` | 0,40 / 1,25 | Кламп команды. Это лимиты Gazebo-адаптера; для физического робота по учебному профилю — 0,10 / 0,30 |
| `accel_limit` | 0,5 | Ограничение производной v, м/с² |
| `control_rate_hz` | 20,0 | Частота цикла |
| `brake_hold_sec` | 1,0 | Длительность нулевой остановки перед `BRAKE_COMPLETE` |
| `odom_log_period_sec` | 1,0 | Период лога `ODOM path=… from_start=…` |
| `accel_stop_enable` | true | Выключает супервизор (чистый passthrough) |
| `accel_start_distance` | 0,16 | Конец фазы creep |
| `accel_distance` | 2,7 | Дистанция полной остановки от старта |
| `accel_max_speed` | 0,40 | Целевая скорость на разгоне |
| `accel_brake_radius` / `accel_stop_radius` | 0,5 / 0,08 | Линейное торможение / порог удержания |
| `lookahead_distance` | 0,5 | Для pure pursuit — пока не задействован |
| `park_hold_sec` | 2,0 | Зарезервирован под парковку, не используется |
| `default_mode` | RAW_CMD | Отображается в статусе; переключение режимов ещё не подключено |

## Запуск

Launch-файла в пакете нет. В зачётном прогоне ноду поднимает
`robocar_lane.launch.py` — именно поэтому `lane_follower` публикует в
`/state_machine/cmd_vel_raw`, а не в `/cmd_vel`. Изолированно:

~~~bash
ros2 run motion_control motion_control_node
~~~

## Что смотреть

- `/motion_control/status` — `BRAKE_COMPLETE` после цикла зоны.
- `/control/debug_markers` — текст `RAW_CMD/accel v=0.40 w=0.12` над роботом в RViz.
- Логи: `ACCEL_STOP phase=…`, `ODOM path=… from_start=…`, `Ignored odom jump`.

## Ограничения и план

- **Режимы автомата станций не подключены.** Нода вызывает watchdog с жёстко
  зашитым `RAW_CMD`; подписка на `/state_machine/mode` и ветки
  `BRAKE_ZONE`/`PARK`/`BARRIER` в `kinematics.py` готовы, но на выход пока не
  влияют. Так же `/perception/target_pose` и `lookahead_distance` — интерфейс
  под подачу траектории, в текущем контуре не задействованы.
- **`planned_path` из `lidar_perception` ещё не читается** — контур объезда
  замыкается следующим этапом.
- `package.xml` и `setup.py` содержат `TODO` в description/license и
  placeholder-почту `roma@todo.todo`; версия `0.0.0`. Лицензию привести к
  Apache-2.0 репозитория.
- Тесты: `colcon test` покрывает пакет (линты + pytest из `test/`).

## Лицензия

Пока `TODO` в манифесте; репозиторий — Apache-2.0, поправить при первой возможности.
