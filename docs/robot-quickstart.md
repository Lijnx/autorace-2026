# Orange Pi 5: от включения до первого теста

**Сверь профиль:** `autorace-robot:wrc-turn` — оба I=30, `CRUISE_THROTTLE=20`. Резервный `wrc-peak` поддерживает только прямые проезды. Для [подставки](hardware.md#стендовый-тест-wrc) и [пола](hardware.md#прямолинейные-тесты) одна общая попытка на загрузку Pixhawk. Разделы 3–4 с ручным Arm относятся только к исходному профилю без WRC.

**При опасности сразу выключи общее питание у драйвера.** На нашем экземпляре это отключает и Orange Pi. При штатном выключении сначала корректно заверши работу платы. При потере Agent на подставке колёса продолжали вращаться ещё около 3,4 с. После нажатия Safety оставь её мигающей до подтверждения Disarm и нулевых выходов.

**Гонка:** [запуск круга без парковки](#круг-без-парковки) использует отдельный образ и настройку Pixhawk.

## 1. Включение и SSH

Вывеси оба колеса, закрепи корпус и провода. Проверь заряд, оставь клавишу у лидара в `I`. Включи питание у драйвера, дождись загрузки. **Safety должна мигать.** Pixhawk подключён по UART3, Micro-USB для ROS не нужен.

Открой два SSH-сеанса: `ssh orangepi@robocar-XX.netbird.selfhosted` (`XX` — номер робота). В обоих терминалах на **Orange Pi** для текущего стенда:

```bash
cd ~/autorace-fix
export ROBOT_IMAGE=autorace-robot:wrc-turn
export ROS_DOMAIN_ID=23
robot() { bash tools/robot/robot.sh "$@"; }
docker ps
docker image inspect "$ROBOT_IMAGE" --format '{{.Id}}'
```

Проверь, что стенд свободен. `robot` — сокращение для [robot.sh](../tools/robot/robot.sh) в текущем Bash.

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

При расхождении остановись: `docker logs --tail 40 autorace-bench`. Для повторных испытаний на проверенном стенде после перезапуска и переноса выполни **`robot measure --seconds 5`** в покое. В [отчёте](hardware.md#проверка-курса-и-одометрии) `local/odometry/` проверь скорость около нуля и отсутствие скачков. Код 3 — серия отклонена. Для оценки дрейфа выполняй полный `robot measure` (60 с).

После проверки начала координат, осей, позы и скорости подтверди EKF. В Hold/Disarmed при мигающей Safety выполняй по шагам:

```bash
robot shutdown                         # дождись удаления autorace-bench из docker ps -a
robot start --camera --ekf-verified
robot status --params                  # повтори сверку, теперь нужна свежая /odom
robot measure --odom --seconds 5       # при проверке TF
```

**Готовность:** EKF проверен, `/odom` свежая, датчики и профиль проверены, тяга отключена. После перезагрузки Pixhawk начни без `--ekf-verified`.

### Остальные проверки без движения

| Команда на плате | Что проверяет |
|---|---|
| `robot probe` | Свободный UART3 до `start`. Код 2 — несовместимый MAVLink. Входит в `start`. |
| `robot offline` / `robot camera` / `robot preview` | Вместо `start`: без датчиков / только камера / камера и лидар. Pixhawk изолирован. Выход — `Ctrl+C`. |
| `robot check 30` | В B при работающем просмотре: частоты, пропуски, отсутствие команд. 1–120 с, по умолчанию 5. Без калибровки камеры возможен код 1. |
| `robot status` | Состояние стенда без чтения профиля. |
| `robot measure --seconds 30` | Замер на 3–180 с, по умолчанию 60. `--distance-m 1` или `--turn-deg -90` — эталон ручного перемещения при запрещённой тяге. Моторы не запускаются. |

### Круг без парковки

1. Заранее [подготовь профиль трассы](track.md#профиль-pixhawk): `MOT_THR_MAX=65`, WRC с I=30, общий каталог попыток. Для каждого проезда нужен отдельный допуск на сценарий, домен и текущую загрузку Pixhawk. На Orange Pi в обоих терминалах:

   ```bash
   cd ~/autorace-lap
   export ROS_DOMAIN_ID=23 ROBOT_IMAGE=autorace-robot:lap
   robot() { bash tools/robot/robot.sh "$@"; }
   ```

2. При мигающей Safety до `start` можно проверить только лидар: `robot lidar-check`. Выполни [раздел 2](#2-проверка-без-тяги--терминал-a) в этом каталоге. Сверь `STAT_BOOTCNT` (`N`) по USB и DDS, домен 23, лимит 65, Hold/Disarmed и отсутствие издателей `/cmd_vel`. Отсоедини USB. Поставь ось на 23 см перед серединой стартовой линии. После переноса повтори `robot measure --seconds 5` и проверь свежую `/odom`.
3. Включи красный сигнал. Только с разрешения на этот проезд, при свободной трассе и с оператором у выключателя переведи Safety в постоянное свечение. В A замени `N` на сверенное число:

   ```bash
   robot test-track --boot N
   ```

   Подтверди `TRACK 23 N`. Дождись «Красный подтверждён» перед переключением на зелёный. Arm автоматический, старт до **0,30 м/с**. Для отдельной проверки до тормозной зоны вместо круга — `robot test-start --boot N`, подтверждение `START 23 N`. Одна попытка на загрузку.
4. В паузах робот остаётся **Armed** и может поехать сам, в том числе после восстановления датчика. Стрелу поднимай после остановки в `gate_wait`. При опасности **сразу выключи общее питание**. Штатно дождись `Hold=4, armed=False`, заблокируй Safety и выполни [раздел 5](#5-остановка-и-выключение). Перед стендовыми тестами верни лимит 40 и образ `wrc-turn`.

### WRC на полу · только с отдельным допуском

При медленном старте команды могут поступать до 4 с в коротком тесте и до 15 с в метровом. При заклинивании или вращении одного колеса сразу отключи питание.

При мигающей Safety на [свободной площадке](hardware.md#прямолинейные-тесты) сверь номер загрузки `N` по USB и DDS. На полу кабель к ноутбуку должен быть снят. Для диагностики без Arm доступен `robot check-floor --boot N`. При обычном пуске отдельный `check-floor` можно пропустить: тест сам проверяет данные и покой за 3 с.

Только после разрешения оператора и подготовки аварийного выключателя переведи Safety в постоянное свечение. В Hold/Disarmed выбери **одну** команду. Замени `N` на сверенный номер в команде и в подтверждении. Ручной Arm при WRC запрещён.

| Команда | Подтверждение | Сценарий |
|---|---|---|
| `robot test-short --boot N` | `SHORT 23 N` | 15 см, первый тест |
| `robot test-meter --boot N` | `METER 23 N` | 1 м после короткого теста |
| `robot test-resume --boot N` | `RESUME 23 N` | 50 см → Hold → 50 см |
| `robot test-left --boot N` | `LEFT 23 N` | На месте +90° влево |
| `robot test-right --boot N` | `RIGHT 23 N` | На месте −90° вправо |
| `robot test-corner --boot N` | `CORNER 23 N` | 30 см → Hold → влево на 90° → Hold → 30 см |

В промежуточной паузе робот остаётся **Armed**. После проверки покоя в течение 3 с движение продолжится автоматически. Не подходи к колёсам. При уходе с места, разгоне или отказе остановки немедленно выключи питание. В конце проверь неподвижность, Hold/Disarmed, заблокируй Safety. После отказа не повторяй Arm на этой загрузке.

После теста с WRC переходи к [остановке и выключению](#5-остановка-и-выключение). На текущем профиле пропусти ручные команды ниже.

<details>
<summary>Разделы 3–4. Только для исходного профиля с WRC_ENABLE=0</summary>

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

Только на подставке после раздела 3, **вместо** `test-*`. Здесь нет проверок габарита и камеры из тестов. Публикуй только в `/cmd_vel`, одним издателем. Выход runtime можно наблюдать из A:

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

</details>

## 5. Остановка и выключение

**Штатное завершение WRC:** дождись `Hold=4, armed=False`, проверь неподвижность и заблокируй Safety до мигания. Выполни `robot shutdown`. Это завершает только контейнер. Для выключения платы выполни `sudo poweroff`, дождись завершения ОС и выключи общее питание.

**Если нет подтверждения или использовался ручной допуск:** при движении немедленно выключи питание. На неподвижном роботе для терминала B войди через `docker exec -it autorace-bench robot-entrypoint bash`.

1. **A:** `robot stop` отключает управление и проверяет Hold. Прямой запрос в B: `ros2 service call /robocar/enable_control std_srvs/srv/SetBool '{data: false}'`. Убедись, что оба колеса стоят. Если продолжают вращаться — немедленно сними общее питание.
2. **B:** `ros2 service call /ap/arm_motors ardupilot_msgs/srv/ArmMotors '{arm: false}'`. Если после отмены допуска остался Guided, запроси Hold: `ros2 service call /ap/mode_switch ardupilot_msgs/srv/ModeSwitch '{mode: 4}'`.
3. **A:** `robot status` → `mode=4`, `armed=False`. Заблокируй Safety до мигания. **B:** `exit`.
4. **A:** `robot shutdown` завершает контейнер после проверки Hold/Disarmed. Для выключения платы выполни `sudo poweroff`, дождись завершения ОС и выключи общее питание.
