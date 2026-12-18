# Перенос на физический robocar

Проверки на неподвижной плате и проезд на трассе учитываем отдельно. Результаты [ПР13](../src/robocar_lane/README.md) получены в Gazebo.

## Подготовка Orange Pi 5

На борту используем Ubuntu 22.04 ARM64. ROS 2 Lyrical работает внутри контейнера Ubuntu 26.04. Нужны Docker Engine с BuildKit (`docker.io`, `docker-buildx`), доступ к Docker, `rsync`, доступ в интернет для первой сборки и свободное место под образ и кэш. В контейнере нет Gazebo. На ноутбуке по-прежнему используем [симулятор](simulation.md).

1. Доступ по Wi-Fi и SSH настроить по [руководству стенда](https://ros.lms.ci.nsu.ru/robocar/index.html#manual-03-os-and-ros2). Проверить ключ сервера, задать имя `robocar-XX` по шильдику.
2. При заблокированной тяге проверить UART. Для образа Orange Pi Jammy с `overlay_prefix=rk3588` и `/boot/orangepiEnv.txt` нужны `uart0-m2` и `uart3-m0` в списке `overlays`. Перед изменением сохранить исходный файл и проверить наличие соответствующих `.dtbo` в `/boot/dtb/rockchip/overlay/`. Сохранить уже включённые оверлеи. После перезагрузки проверить `ls -l /dev/ttyS0 /dev/ttyS3 /dev/video0`. Лидар подключён к UART0, Pixhawk — к UART3. Присутствие файла устройства само по себе не подтверждает связь.
3. Перенести исходники с ноутбука из корня проекта. В `ROBOT` указать пользователя и адрес, например `ROBOT=orangepi@<адрес-в-Wi-Fi>`. Каталог `local/` с калибровкой остаётся на плате.

```bash
rsync -aR --exclude='*.local.yaml' --exclude=__pycache__ --exclude=.pytest_cache \
  src/robocar_lane src/robocar_hardware tools/robot \
  tools/docker/Dockerfile.robot tools/docker/Dockerfile.robot.dockerignore \
  tools/docker/robot-deps.sh tools/docker/robot-entrypoint.sh \
  "${ROBOT:?Укажите пользователя и адрес SSH}:autorace-2026/"
```

### SSH через NetBird

Установить [NetBird](https://docs.netbird.io/get-started/install) на обоих устройствах. В Linux или WSL с работающей службой NetBird однократно выполнить из корня проекта:

```bash
# На Orange Pi по SSH — ключ для роботов из Classroom
bash tools/robot/netbird-login.sh robot
# На каждом ноутбуке — свой ключ для ноутбуков
bash tools/robot/netbird-login.sh laptop
```

Скрипт регистрирует устройство на `https://netbird.ci.nsu.ru`. Ввод ключа скрыт. Не передавать его в чат, Docker или Git. На ноутбуке выполнить `netbird status --detail`, найти свой `robocar-XX` и подключиться: `ssh orangepi@robocar-XX.netbird.selfhosted`. Если DNS недоступен, подставить IP из записи робота. Сверить отпечаток ключа SSH с полученным ранее по локальной сети.

## Проверка без движения

После входа по SSH из `~/autorace-2026`:

```bash
bash tools/robot/robot.sh build
bash tools/robot/robot.sh preview
```

Сборка запускает тесты `colcon`. Повторить `build` после изменения исходников. Базовый образ закреплён по digest для ARM64 и AMD64. [Скрипт сборки](../tools/docker/robot-deps.sh) получает сообщения ArduPilot и micro-ROS Agent из указанных в руководстве коммитов, проверяет SHA-256 архивов драйвера C1 и пакетов преподавателя. Файл `src/robocar_hardware/COLCON_IGNORE` исключает бортовой пакет из обычной сборки симулятора. В контекст сборки бортового образа этот маркер не попадает.

Если основной архив Ubuntu недоступен, для ARM64 можно использовать `UBUNTU_MIRROR=https://mirror.yandex.ru/ubuntu-ports bash tools/robot/robot.sh build`. Чтобы использовать то же зеркало и кэш Docker при следующих сборках, сохранить URL одной строкой в `local/ubuntu-mirror`. Переменная окружения имеет приоритет. Источники APT на самой плате не меняются.

`preview` запускает [один launch](../src/robocar_hardware/launch/preview.launch.py) с `v4l2_camera`, `sllidar_node` и `lane_follower` в режиме `drive=false`, `use_sim_time=false`. У лидара при сканировании вращается головка. `camera` работает без лидара, `offline` — без обоих устройств. В каждом режиме сеть контейнера изолирована и порт Pixhawk недоступен. Agent и `robocar_runtime` не запускаются. Контейнер удаляется при выходе, автоматического старта нет.

Во втором сеансе из того же каталога:

```bash
bash tools/robot/robot.sh check
docker exec autorace-preview robot-entrypoint ros2 topic list -t
docker exec autorace-preview robot-entrypoint ros2 node info /lane_follower
```

`check` за 5 с проверяет издателей `/cmd_vel` и `/ap/cmd_vel`, выводит состояние полосы, частоты и возраст сообщений. Нет кадров — `stale_camera`; без лидара при распознанной полосе — `stale_scan`. Без калибровки возможны `Require calibrated pinhole camera intrinsics` и `lost_lane`. Нулевые фокусные расстояния считаются ошибкой проверки. Остановить просмотр через Ctrl-C в первом терминале.

Камера: `VIDEO_DEVICE` по умолчанию `/dev/video0`, на входе YUYV 640×480 при 15 Гц. Для привязки по USB можно указать путь из `/dev/v4l/by-id/` с `index0`. Реальную калибровку в формате ROS CameraInfo YAML для этого разрешения положить на плате в `local/camera.local.yaml`, настройки полосы с ключом `lane_follower.ros__parameters` — в `local/lane.local.yaml`. При следующем запуске они монтируются только для чтения. Не использовать матрицу из симулятора вместо измеренной.

Диагностика видит только собственный граф ROS контейнера. Для проверки одометрии, домена команды, аппаратного останова и отсутствия сторонних издателей во внешнем графе требуется отдельный допуск по [руководству](https://ros.lms.ci.nsu.ru/robocar/index.html#manual-05-navigation).

### Что проверили на неподвижном роботе

18 декабря 2026 г., Orange Pi 5, Ubuntu 22.04.5 на microSD. После перезагрузки появились оба UART. Проверены разрешение имени и SSH через NetBird. В тесте V4L2 получили 75 кадров YUYV 640×480. После первых 15 кадров частота составила 15,00 Гц, максимальный интервал между чтениями — 69,8 мс. Это измерение на хосте до обработки ROS.

Настройка платы, Dockerfile, запуск датчиков и диагностика подготовлены с помощью GPT-6.3 Astra в OpenCode. В изолированном тесте на ноутбуке проверены 10 тестов `colcon`, состояние `stale_camera` без датчиков и отсутствие издателей команд, в том числе с `drive: true` в локальном профиле. Движение и связь с Pixhawk не проверялись.

## Геометрия

В `base_footprint` начало координат — проекция центра ведущей оси на пол, X вперёд, Y влево. Источники: пакет `robocar_description` версии 0.2.0 из материалов стенда (`config/footprint.example.yaml`, `geometry.yaml`, `camera.yaml`) и [параметры симулятора](../src/simulation/robot_description/config/robocar_params.yaml). Архив CAD для сборки не требуется.

| Параметр | Значение |
|---|---|
| Габарит относительно ведущей оси | X от −213 до +66 мм, Y от −110,25 до +110,25 мм |
| Колея и диаметр колёс | 193,8 и 85 мм |
| Лидар в модели | X = −130 мм, высота 156 мм, разворот на 180° |
| Камера в модели | X = +65 мм, Y = −5,67 мм, высота 103 мм, наклон вниз 0,20 рад |

В Gazebo кадр 640×480; в материалах CAD указан предварительный профиль 896×672. На роботе сверить размер кадра, матрицу и дисторсию с актуальным `/camera/camera_info`, наклон — с проекцией точек на полу. Для лидара отдельно проверить направление переднего сектора. При манёврах учитывать вынос задних углов.

## Привод и остановки

В [опубликованном runtime](https://ros.lms.ci.nsu.ru/robocar/modules/robocar-ros2-quickstart-20261029.zip) (`robocar_runtime/core.py`, `runtime.py`) учебные пределы — 0,10 м/с и 0,30 рад/с, ускорения — 0,25 м/с² и 0,75 рад/с². Нулевая команда или пауза дольше 0,30 с переводит привод в `Hold`. [Адаптер Gazebo](../src/simulation/referee_console/referee_console/cmd_vel_adapter.py) ограничивает команды до 0,40 м/с и 1,25 рад/с, его таймаут — 0,35 с; следующая команда может возобновить движение.

До испытаний уточнить у преподавателя действующий профиль и штатный порядок перехода из `Hold` в `Guided` после обязательных остановок. Для остановки всегда передавать настоящий ноль.

## Первый выезд

Следовать [руководству стенда](https://ros.lms.ci.nsu.ru/project/sim-to-real), [контракту](https://ros.lms.ci.nsu.ru/project/contracts) и [ПР14](https://ros.lms.ci.nsu.ru/practices/pr14).

1. Проверить назначенный команде `ROS_DOMAIN_ID`, видимость робота и издателей `/cmd_vel`. Для сетевого подключения не использовать изолированное окружение Docker из инструкции к симулятору.
2. На неподвижном роботе проверить камеру, `/scan`, `/odom` и диагностику полосы. В окружении с собранным пакетом запустить просмотр без публикации команд:

   ```bash
   ros2 launch robocar_lane robocar_lane.launch.py start_sim:=false use_sim_time:=false drive:=false
   ```

3. По инструкции стенда проверить `Safety`, таймаут камеры и `Hold`. После допуска выполнить короткий проезд на малой скорости с торможением. Записать данные в отдельном терминале:

   ```bash
   mkdir -p local
   ros2 bag record -o local/first-drive --topics /camera/image_raw /camera/camera_info /scan /odom /imu /cmd_vel
   ```

4. Сравнить проекцию и пороги HSV, увод на прямой, сцепление, тормозной путь и возраст кадров с симулятором. Внести в README 2–3 измеренных расхождения. Калибровку конкретного робота хранить отдельно от симуляционной; `trim` подбирать после проверки камеры.
