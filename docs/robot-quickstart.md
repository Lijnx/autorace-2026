# Orange Pi 5: от включения до первого теста

**Сейчас выполняй только разделы 1–2.** [Колёса не раскрутились](robot-status.md#удлинённый-импульс-на-подставке). Следующий пуск — с измерениями на подставке. Выезд на пол закрыт.

**При опасности сразу выключи общее питание у драйвера.** При потере Agent или runtime до остановки возможны 3 с плюс выбег.

## 1. Включение и SSH

Вывеси оба колеса, закрепи корпус и провода. Проверь заряд, оставь клавишу у лидара в `I`. Включи питание у драйвера, дождись загрузки. **Safety должна мигать.** Pixhawk подключён по UART3, Micro-USB для ROS не нужен.

Открой два SSH-сеанса: `ssh orangepi@robocar-XX.netbird.selfhosted` (`XX` — номер робота). В обоих терминалах на **Orange Pi** для стенда от 24 декабря:

```bash
cd ~/autorace-2026-bench/local/stand-20261224-1925
export ROBOT_IMAGE=autorace-robot:stand-1824
export ROS_DOMAIN_ID=23
robot() { bash tools/robot/robot.sh "$@"; }
docker ps
docker image inspect "$ROBOT_IMAGE" --format '{{.Id}}'
```

Проверь, что стенд свободен и образ начинается с `sha256:f4507a769360`. `robot` — сокращение для [robot.sh](../tools/robot/robot.sh) в текущем Bash.

Для [отдельной сборки](hardware.md#проверка-без-движения) из `~/autorace-2026` задай `export ROBOT_IMAGE=autorace-robot:lyrical`. `robot fetch` заранее скачивает архивы, `robot build` собирает образ и запускает тесты. Стендовый тег не перезаписывай.

## 2. Проверка без тяги · терминал A

```bash
robot start --camera
robot status --params
```

`start` запускает лидар, связь с Pixhawk и `robocar_runtime`; `--camera` добавляет камеру. **До Arm код 1 у `status` ожидаем.** Проверь вывод:

- `mode=4`, `armed=False`, `failsafe=[]`, оба домена `23`, профиль совпадает;
- `/cmd_vel` — 0 издателей, `/ap/cmd_vel` — 1 (`robocar_runtime`), команд нет;
- свежие `/ap/status`, `/ap/pose/filtered`, `/ap/twist/filtered`, `/scan` около 10 Гц, камера 640×480 около 15 Гц. На первом запуске `/odom` отсутствует.

При расхождении остановись: `docker logs --tail 40 autorace-bench`. Иначе выполни **`robot measure`** в покое. В [отчёте](hardware.md#проверка-курса-и-одометрии) `local/odometry/` проверь скорость около нуля и отсутствие скачков. Ориентир — 1–2 мм смещения за минуту. Код 3 — серия отклонена.

После проверки начала координат, осей, позы и скорости подтверди EKF. В Hold/Disarmed при мигающей Safety выполняй по шагам:

```bash
robot shutdown                         # дождись удаления autorace-bench из docker ps -a
robot start --camera --ekf-verified
robot status --params                  # повтори сверку, теперь нужна свежая /odom
robot measure --odom
```

**Готовность:** оба замера прошли, `/odom` согласована с TF, датчики и профиль проверены, тяга отключена. После перезагрузки Pixhawk начни без `--ekf-verified`.

### Остальные проверки без движения

| Команда на плате | Что проверяет |
|---|---|
| `robot probe` | Свободный UART3 до `start`. Код 2 — несовместимый MAVLink. Входит в `start`. |
| `robot offline` / `robot camera` / `robot preview` | Вместо `start`: без датчиков / только камера / камера и лидар. Pixhawk изолирован. Выход — `Ctrl+C`. |
| `robot check 30` | В B при работающем просмотре: частоты, пропуски, отсутствие команд. 1–120 с, по умолчанию 5. Без калибровки камеры возможен код 1. |
| `robot status` | Состояние стенда без чтения профиля. |
| `robot measure --seconds 30` | Замер на 3–180 с, по умолчанию 60. `--distance-m 1` или `--turn-deg -90` — эталон ручного перемещения при запрещённой тяге. Моторы не запускаются. |

## 3. Ручной допуск через ROS 2 · терминал B

В B войди в контейнер после `start`. Дальше **B — ROS 2**, **A — `robot` на плате**.

```bash
docker exec -it autorace-bench robot-entrypoint bash
```

```bash
echo "$ROS_DOMAIN_ID"
ros2 topic list -t
ros2 topic info /cmd_vel -v
ros2 topic echo /ap/status ardupilot_msgs/msg/Status --once --timeout 5 --qos-reliability best_effort
```

**Дальше возможна тяга.** Проверь условия теста, домен 23 и отсутствие издателей `/cmd_vel`. Держи выключатель под рукой. В Disarmed удерживай Safety до постоянного свечения. [Клавишу у лидара](hardware.md#стенд-pixhawk) оставь в `I`: она не блокирует программный Arm.

Выполняй **по одной команде**. При отказе или потере связи переходи к [остановке](#5-остановка-и-выключение).

1. Guided: `ros2 service call /ap/mode_switch ardupilot_msgs/srv/ModeSwitch '{mode: 15}'` → `status=True`, `curr_mode=15`.
2. PreArm: `ros2 service call /ap/prearm_check std_srvs/srv/Trigger '{}'` → `success=True`.
3. Arm: `ros2 service call /ap/arm_motors ardupilot_msgs/srv/ArmMotors '{arm: true}'` → `result=True`.
4. Через 2 с в A: `robot status` → `mode=15`, `armed=True`, `flying=True`, `failsafe=[]`. В B: `ros2 service call /robocar/check_ready std_srvs/srv/Trigger '{}'` → `success=True`.

## 4. Один пуск: выбери тест или ручную команду

### Готовые тесты · терминал A

Тест сам запрашивает `enable`. Введи подтверждение по приглашению. После каждой попытки, включая неудачную, выполни раздел 5.

| Запуск | Подтверждение для домена 23 | Условия и результат |
|---|---|---|
| `robot test-forward` | `FORWARD 23` | Только вывешенные колёса. Вперёд до 0,10 м/с, до 1 с. Проверь направление и остановку обоих колёс. |
| `robot test-short` | `SHORT 23` | После допуска на пол: 15 см по `/odom`, предел 4 с. Измерь рулеткой путь и выбег. |
| `robot test-meter` | `METER 23` | После успешных 15 см: 1 м по `/odom`, предел 15 с. Проверь путь и боковой уход. |

До [выезда на пол](hardware.md#прямолинейные-тесты) проверь направление, энкодеры, аппаратный останов и остановки по нулю, при потере команд, Agent и runtime. Нужны камера, лидар, одометрия, свободная площадка от 3×2 м и отключённый кабель к ноутбуку.

### Напрямую через ROS 2 · терминал B

Только на подставке после раздела 3, **вместо** `test-*`. Здесь нет проверок габарита, камеры и продвижения из тестов. Публикуй только в `/cmd_vel`, одним издателем. Выход runtime можно наблюдать из A:

```bash
docker exec -it autorace-bench robot-entrypoint ros2 topic echo /ap/cmd_vel \
  geometry_msgs/msg/TwistStamped --field twist.linear.x --qos-reliability best_effort
```

`Ctrl+C` завершает просмотр и освобождает A для `robot stop`.

В **B**: `ros2 service call /robocar/enable_control std_srvs/srv/SetBool '{data: true}'`. Только при `success=True` отправь три задания вперёд и ноль при 10 Гц. `linear.x` — м/с, `angular.z` — рад/с, влево плюс. Газ рассчитывает Pixhawk.

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/TwistStamped --rate 10 --times 4 \
  --max-wait-time-secs 2 --yaml-file /dev/stdin <<'YAML'
{header: {stamp: now, frame_id: base_link}, twist: {linear: {x: 0.05}, angular: {z: 0.0}}}
---
{header: {stamp: now, frame_id: base_link}, twist: {linear: {x: 0.05}, angular: {z: 0.0}}}
---
{header: {stamp: now, frame_id: base_link}, twist: {linear: {x: 0.05}, angular: {z: 0.0}}}
---
{header: {stamp: now, frame_id: base_link}, twist: {linear: {x: 0.0}, angular: {z: 0.0}}}
YAML
```

При нуле или паузе более 0,30 с после первой команды runtime запрашивает Hold. Перед новым пуском повтори допуск.

## 5. Остановка и выключение

1. **A:** `robot stop` отключает управление и проверяет Hold. Прямой запрос в B: `ros2 service call /robocar/enable_control std_srvs/srv/SetBool '{data: false}'`. Убедись, что оба колеса стоят. Если продолжают вращаться — немедленно сними общее питание.
2. **B:** `ros2 service call /ap/arm_motors ardupilot_msgs/srv/ArmMotors '{arm: false}'`. Если после отмены допуска остался Guided, запроси Hold: `ros2 service call /ap/mode_switch ardupilot_msgs/srv/ModeSwitch '{mode: 4}'`.
3. **A:** `robot status` → `mode=4`, `armed=False`. Заблокируй Safety до мигания. **B:** `exit`.
4. **A:** `robot shutdown` завершает контейнер после проверки Hold/Disarmed. Для выключения платы выполни `sudo poweroff`, дождись завершения ОС и выключи общее питание.
