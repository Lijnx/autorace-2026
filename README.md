# AutoRace 2026

Командный проект НГУ по робототехнике: автономное управление дифференциальным
robocar по камере и лидару. Стек: **ROS 2 Lyrical**, симулятор на **Gazebo Jetty**,
трасса AutoRace 2026.

**Текущий статус — работает ПР13:** в симуляторе робот держит полосу, переезжает
две неровности, проходит зигзаг и останавливается перед первым блоком стройки.
В режиме движения стартует по готовности датчиков, без ожидания зелёного.
Зачётные остановки, остальные станции и испытания на физическом роботе —
следующие этапы (см. [docs/roadmap.md](docs/roadmap.md)).

| Материалы | Где |
|---|---|
| Регламент и план семи станций | [`docs/roadmap.md`](docs/roadmap.md) |
| Инструкция к симулятору | [`docs/simulation.md`](docs/simulation.md) |
| Перенос на физический робота | [`docs/hardware.md`](docs/hardware.md) |

## Быстрый старт

Клонируйте репозиторий: в корне уже есть `src/` с решением и симулятором.

~~~bash
git clone https://github.com/Lijnx/autorace-2026.git
cd autorace-2026
~~~

### Linux с ROS 2 Lyrical

В терминале с установленными ROS 2, colcon и настроенным rosdep:

~~~bash
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch robocar_lane robocar_lane.launch.py
~~~

По умолчанию открываются Gazebo и RViz, контроллер только наблюдает.
В RViz добавьте Image с топиком `/lane/debug` и надёжностью **Best Effort**.
Завершите просмотр через `Ctrl-C`.

Для проезда ПР13 из того же терминала:

~~~bash
ros2 launch robocar_lane robocar_lane.launch.py drive:=true
~~~

### WSL2 с WSLg и Docker

Вместо нативной сборки можно запустить симуляцию на GPU из корня репозитория:

~~~bash
bash tools/docker/wsl-gpu.sh headless:=true drive:=true
~~~

Уберите `headless:=true` для запуска с окнами или `drive:=true` для просмотра
без движения. Скрипт собирает `robocar_lane`, `motion_control` и
`lidar_perception` вместе и пробрасывает в контейнер профиль Fast DDS с
увеличенным SHM-сегментом под RGB-кадр 640×480. Другие варианты запуска и
управление трассой — в [docs/simulation.md](docs/simulation.md).

## Как устроен проект

### Поток данных

~~~text
/camera/image_raw + /camera/camera_info ─┐
/scan ───────────────────────────────────┼→ lane_follower ─→ /state_machine/cmd_vel_raw
/imu ────────────────────────────────────┤                          │
/odom ───────────────────────────────────┤                          ↓
/perception/planned_path ────────────────┘                    motion_control
                                                                (только v, ω не трогает)
                                                                    │
                                                                    ↓
                                                               /cmd_vel → cmd_vel_adapter
                                                                    → /sim/cmd_vel → Gazebo

Параллельно (восприятие и планирование):
/scan + /camera/* → fused_map → /perception/local_costmap
                              → trajectory_planner → /perception/planned_path
~~~

`visualizer` (`/perception/lidar_view`) и `dashboard` (`/perception/dashboard`) —
только отладка, в контуре управления не участвуют.

### Пакеты в `src/`

| Пакет | Что делает | Статус |
|---|---|---|
| `robocar_lane` | Детектор полосы, регулятор, защитная остановка, объезд препятствий, launch-файл (единая точка входа) | Рабочий, зачёт ПР13 |
| `motion_control` | Watchdog безопасности, ramp ускорения, супервизор зоны разгона/торможения по одометрии | Интегрирован, трогает только `v` |
| `lidar_perception` | Камера + лидар → `local_costmap` → локальный планировщик → `planned_path` | Восприятие и планирование готовы; контур с `/cmd_vel` замыкается через `lane_follower` |
| `simulation` | Мир Gazebo, мост ROS ↔ Gazebo, модель робота, адаптер команд, пульт трассы | Стабильный |

Подробно о каждом пакете — в его собственном README:
[`src/robocar_lane/README.md`](src/robocar_lane/README.md),
[`src/motion_control/README.md`](src/motion_control/README.md),
[`src/lidar_perception/README.md`](src/lidar_perception/README.md),
[`src/simulation/README.md`](src/simulation/README.md).

### Структура репозитория

~~~text
autorace-2026/
├── docs/                    документация
│   ├── simulation.md        запуск симулятора, управление трассой
│   ├── roadmap.md           семь станций и порядок зачёта
│   ├── hardware.md          перенос на физический робота
│   └── images/track.webp    изображение трассы
├── evidence/                архив зачёта ПР13 — в неё нет смысла заходить
├── src/                     ROS-пакеты (см. таблицу выше)
├── tools/
│   ├── docker/              запуск симуляции в Docker (wsl-gpu.sh + fastdds.xml)
│   └── analysis/            оценка зазоров по записям поз (clearance.py, офлайн)
├── Dockerfile               образ для сценария WSL2 + GPU
├── LICENSE                  Apache-2.0
├── AGENTS.md                служебные инструкции для AI-ассистентов
├── .editorconfig            единые правила форматирования в редакторах
├── .gitignore
└── README.md                этот файл
~~~

## Тесты

После сборки запустите проверки из корня workspace. Для них не нужны GPU
и работающий Gazebo.

~~~bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
~~~

`colcon test` покрывает `robocar_lane` и `motion_control`; `lidar_perception`
автотестов пока не имеет.

## Происхождение симулятора

Пакеты `robot_bringup`, `referee_console`, `robot_description` и изображение
трассы взяты из [`virusapex/my_robot`](https://github.com/virusapex/my_robot),
ветка `competition`, автор — Виталий Кудинов. Лицензия Apache-2.0. Включены
только файлы AutoRace 2026; обновлены упаковка и состав устанавливаемых файлов.
Физическая модель, мир и параметры трассы соответствуют исходной версии.

## Лицензия

[Apache-2.0](LICENSE).
