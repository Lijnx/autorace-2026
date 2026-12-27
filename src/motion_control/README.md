# motion_control

В [гонке Gazebo](../../docs/track.md#gazebo) `motion_control_node` проверяет команды `lane_follower` и единолично публикует `/cmd_vel`. За разгон, торможение и выбор манёвра отвечает [MissionManager](../mission_handlers/mission_handlers/mission/mission_manager.py). Получив ноль, узел сразу передаёт его приводу.

| Топик | Тип | Назначение |
|---|---|---|
| `/state_machine/cmd_vel_raw` | `geometry_msgs/msg/TwistStamped` | Команда с меткой времени, `base_link`, `linear.x` в м/с и `angular.z` в рад/с |
| `/safety/emergency_stop` | `std_msgs/msg/Bool` | `true` блокирует движение до перезапуска |
| `/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Выход с частотой 40 Гц при `drive:=true` и `use_sim_time:=true` |
| `/motion_control/status` | `std_msgs/msg/String` | Последняя смена режима или причина отказа, `transient_local` |

В гонке `CommandGuard` допускает скорость от 0 до 0,30 м/с и угловую скорость по модулю до 0,30 рад/с. При `race:=true parking:=true` нижняя граница −0,10 м/с. `MissionManager` разрешает отрицательную команду только на выезде `park_reverse` при проверенном заднем секторе. Параметр `timeout_s` по умолчанию 0,25 с. В Gazebo допускается опережение `/clock` на 25 мс. Пока движение не началось, запоздалый ноль при подключении к часам мира не фиксирует отказ. Перепубликация команды не продлевает срок исходной метки.

До первого сообщения статус `WAITING`, в движении — `RAW_CMD`, при штатном нуле — `HOLD`. После начала движения просрочка или разрыв потока команд фиксирует отказ. Неверная система координат, неподдерживаемые оси, недопустимая скорость и конфликт издателей также вызывают остановку. В просмотре издатель команд не создаётся.

На физической машине `robocar_hardware` использует `CommandGuard` внутри [супервизора](../robocar_hardware/robocar_hardware/track.py) с допуском опережения команды на 40 мс. Отдельный `motion_control_node` там не запускают.

В `kinematics.py` остались общие функции геометрии, ограничение приращений и расчёт pure pursuit. Проверки: `colcon test --packages-select motion_control --return-code-on-test-failure`.
