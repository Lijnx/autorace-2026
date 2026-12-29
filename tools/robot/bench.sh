#!/usr/bin/env bash
# Invoked by robot.sh. WRC trials require explicit confirmation and a boot number.
set -euo pipefail
image=$1
mode=$2
shift 2
name=autorace-bench
label=me.autorace.bench

fail() { echo "$*" >&2; exit 1; }
uart() {
  local dev=$1 expected=$2
  [[ -c $dev && $(stat -Lc '%t:%T' "$dev") == "$expected" ]] || fail "Проверьте $dev"
  if fuser -s "$dev"; then fail "Порт занят: $dev"; fi
}
stop_container() {
  docker stop --timeout 12 "$1"
  # docker stop can return before --rm releases the name.
  for _ in {1..50}; do
    if ! docker container inspect "$1" >/dev/null 2>&1; then return; fi
    sleep .1
  done
  fail 'Контейнер ещё не удалён, проверьте docker ps -a.'
}

camera=false
verified=false
case "$mode $*" in
  'prepare-race '|'diagnose-start ') ;;
  'race '*)
    for arg in "$@"; do
      case "$arg" in
        --parking|--no-light|--no-gate) ;;
        *) fail 'robot race [--parking] [--no-light] [--no-gate]' ;;
      esac
    done ;;
  'start '*)
    for arg in "$@"; do
      case "$arg" in
        --camera) camera=true ;;
        --ekf-verified) verified=true ;;
        *) fail 'start [--camera] [--ekf-verified]' ;;
      esac
    done ;;
  'test-short --boot '*|'test-meter --boot '*|'check-floor '*|'test-resume '*|'test-left '*|'test-right '*|'test-corner '*|'test-start '*|'test-track '*)
    [[ $# == 2 && $1 == --boot && $2 =~ ^[1-9][0-9]*$ ]] ||
      fail "$mode --boot <STAT_BOOTCNT по USB>" ;;
  'test-wheels '*)
    [[ ($# == 2 || ($# == 3 && ($3 == --steady || $3 == --watchdog))) &&
       $1 == --boot && $2 =~ ^[1-9][0-9]*$ ]] ||
      fail 'test-wheels --boot <STAT_BOOTCNT по USB> [--steady | --watchdog]'
    ;;
  'probe '|'status '|'status --params'|'stop '|'shutdown '|'test-forward '|'test-short '|'test-meter ') ;;
  'measure '*) ;;
  *) fail 'Допустимы: probe, start [--camera] [--ekf-verified], status [--params], measure, stop, shutdown, check-floor, test-forward, test-wheels, test-short, test-meter, test-resume, test-left, test-right, test-corner, test-start, test-track' ;;
esac
if [[ $mode == start || $mode == measure || $mode == check-floor || $mode == test-* || $mode == *race || $mode == diagnose-start ]]; then
  [[ ${ROS_DOMAIN_ID:-} =~ ^(0|[1-9][0-9]{0,2})$ && $ROS_DOMAIN_ID -le 232 ]] ||
    fail 'Укажите ROS_DOMAIN_ID (0–232), согласованный с командой и DDS_DOMAIN_ID Pixhawk.'
fi
if [[ $mode == *race || $mode == diagnose-start ]]; then
  [[ $image == autorace-robot:lap && -d local/wrc-attempts ]] ||
    fail 'Нужны образ lap и общий каталог попыток.'
  for file in local/{camera.local.yaml,lane.local.yaml,focus.local.txt}; do
    [[ -s $file ]] || fail "Проверьте $file"
  done
fi

# Exclude other launches during the two-stage restart. Never block an emergency stop.
if [[ $mode == *race || $mode == diagnose-start || $mode == test-* || $mode == shutdown ]]; then
  exec 9<.
  flock -n 9 || fail 'Идёт подготовка или заезд.'
fi
if [[ $mode == prepare-race ]]; then
  echo 'Робот должен стоять неподвижно, Safety должна мигать. Управление отключено.'
  trap 'echo "Подготовка не завершена. Проверьте robot status и Hold/Disarmed перед robot shutdown." >&2' ERR
  id=$(bash "$0" "$image" start --camera)
  [[ $id =~ ^[0-9a-f]{64}$ ]] || fail 'Нет ID контейнера EKF'
  boot=$(docker exec "$id" robot-entrypoint python3 -Bu -m robocar_hardware.race ekf "$ROS_DOMAIN_ID")
  [[ $boot =~ ^[1-9][0-9]*$ ]] || fail 'Не получен STAT_BOOTCNT'
  docker exec "$id" robot-entrypoint python3 -m robocar_hardware.bench shutdown
  stop_container "$id" >/dev/null
  id=$(bash "$0" "$image" start --camera --ekf-verified)
  [[ $id =~ ^[0-9a-f]{64}$ ]] || fail 'Нет ID контейнера /odom'
  docker exec "$id" robot-entrypoint python3 -Bu -m robocar_hardware.race odom "$ROS_DOMAIN_ID" --boot "$boot"
  exit 0
fi
if [[ $mode == probe || $mode == start ]]; then
  if docker container inspect "$name" >/dev/null 2>&1; then fail "Уже существует $name"; fi
  if [[ $mode == start ]]; then
    if docker container inspect autorace-preview >/dev/null 2>&1; then fail 'Завершите preview.'; fi
  fi
  command -v fuser >/dev/null || fail 'Для проверки UART требуется fuser.'
  uart /dev/ttyS3 4:43
  flags=(--rm --init --pull never --network none --cap-drop ALL --security-opt no-new-privileges
         --group-add "$(stat -Lc %g /dev/ttyS3)")
  docker run "${flags[@]}" -i --device /dev/ttyS3:/dev/ttyS3:r "$image" \
    python3 -B - < tools/robot/probe.py >&2
  if [[ $mode == probe ]]; then exit 0; fi

  uart /dev/ttyS0 4:40
  uart /dev/ttyS3 4:43
  if [[ $image == autorace-robot:lap && ! -d local/wrc-attempts ]]; then
    fail 'Для гонки подключите общий каталог local/wrc-attempts действующего стенда.'
  fi
  mkdir -p -m 700 local/wrc-attempts
  flags+=(--mount "type=bind,src=$(realpath -e local/wrc-attempts),dst=/wrc-attempts")
  if [[ $image == autorace-robot:lap && $verified == true && $camera == true ]]; then
    mkdir -p -m 700 local/runs
    flags+=(--mount "type=bind,src=$(realpath -e local/runs),dst=/runs"
            -e "ROBOCAR_IMAGE_ID=$(docker image inspect -f '{{.Id}}' "$image")")
  fi
  args=(ap_estimator_verified:="$verified" camera:="$camera")
  if [[ $camera == true ]]; then
    video=${VIDEO_DEVICE:-/dev/video0}
    [[ -c $video && $(stat -Lc %t "$video") == 51 ]] || fail "Проверьте $video"
    if fuser -s "$video"; then fail "Камера занята: $video"; fi
    flags+=(--device "$video:/dev/video0:rw" --group-add "$(stat -Lc %g "$video")"
            --shm-size 256m -e 'FASTDDS_BUILTIN_TRANSPORTS=SHM?sockets_size=8MB')
    if [[ -f local/camera.local.yaml ]]; then
      if [[ -f local/focus.local.txt ]]; then
        focus=$(bash tools/robot/focus.sh "$video")
        flags+=(-e "ROBOCAR_CAMERA_FOCUS=$focus")
      fi
      flags+=(-v "$PWD/local/camera.local.yaml:/camera.yaml:ro")
      if [[ -f local/lane.local.yaml && -f local/focus.local.txt ]]; then
        flags+=(-v "$PWD/local/lane.local.yaml:/lane.yaml:ro")
      fi
      args+=(camera_info_url:=file:///camera.yaml)
    fi
  fi
  exec docker run "${flags[@]}" -d --name "$name" --label "$label=1" \
    --stop-signal SIGINT -e ROS_DOMAIN_ID \
    --device /dev/ttyS3:/dev/ttyS3:rw --device /dev/ttyS0:/dev/ttyS0:rw \
    --group-add "$(stat -Lc %g /dev/ttyS0)" "$image" \
    ros2 launch robocar_hardware bench.launch.py "${args[@]}"
fi

# Address only the instance created by this launcher, including during shutdown.
info=$(docker inspect --type container -f \
  '{{.Id}} {{index .Config.Labels "me.autorace.bench"}} {{.HostConfig.NetworkMode}} {{.State.Running}}' \
  "$name") || fail 'Стенд не запущен.'
read -r id owned network running <<< "$info"
[[ $owned == 1 && $network == none && $running == true ]] || fail 'Неизвестный контейнер стенда.'
if [[ $mode == race || $mode == diagnose-start || $mode == test-track || $mode == test-start ]]; then
  [[ $image == autorace-robot:lap &&
     $(docker inspect -f '{{.Image}}' "$id") == "$(docker image inspect -f '{{.Id}}' "$image")" ]] ||
    fail 'Проверьте ROBOT_IMAGE и перезапустите стенд с актуальным образом autorace-robot:lap.'
fi
if [[ $mode == diagnose-start || $mode == race ]]; then
  runs=$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/runs"}}{{.Source}}{{end}}{{end}}' "$id")
  [[ -n $runs && "$runs" -ef local/runs ]] || fail 'Для записи повторите подготовку в новом контейнере.'
  if [[ $mode == diagnose-start ]]; then
    exec docker exec "$id" robot-entrypoint python3 -Bu -m robocar_hardware.race diagnose-start "$ROS_DOMAIN_ID"
  fi
  [[ -t 0 && -t 1 ]] || fail 'Для старта нужен терминал оператора.'
  attempts=$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/wrc-attempts"}}{{.Source}}{{end}}{{end}}' "$id")
  [[ -n $attempts && "$attempts" -ef local/wrc-attempts ]] || fail 'Сменился каталог попыток.'
  exec docker exec -it "$id" robot-entrypoint python3 -Bu -m robocar_hardware.race race "$ROS_DOMAIN_ID" "$@"
fi
if [[ $mode == measure ]]; then
  cmd=(docker exec "$id" robot-entrypoint python3 -m robocar_hardware.measure "$ROS_DOMAIN_ID")
  for arg in "$@"; do
    if [[ $arg == --help || $arg == -h ]]; then exec "${cmd[@]}" --help; fi
  done
  umask 077
  mkdir -p local/odometry
  report=$(mktemp "local/odometry/$(date -u +%Y%m%dT%H%M%SZ)-XXXXXX.json")
  trap 'rm -f -- "$report"' EXIT
  result=0
  "${cmd[@]}" "$@" > "$report" || result=$?
  if [[ $result == 3 && -s $report ]]; then
    echo "Отклонённая серия, сохранена для разбора: $report" >&2
  elif [[ $result == 0 ]]; then
    echo "Отчёт: $report"
  else
    exit "$result"
  fi
  trap - EXIT
  exit "$result"
fi
opts=()
if [[ $mode == check-floor ]]; then
  set -- --domain "$ROS_DOMAIN_ID" "$@"
fi
if [[ $mode == test-* ]]; then
  [[ -t 0 && -t 1 ]] || fail 'Проверка колёс требует терминала оператора.'
  opts=(-it)
  if [[ $mode == test-track && ${ROBOCAR_C1_FILTER:-} == isolated ]]; then
    opts+=(-e ROBOCAR_C1_FILTER=isolated)
  fi
  set -- --domain "$ROS_DOMAIN_ID" "$@"
fi
docker exec "${opts[@]}" "$id" robot-entrypoint python3 -m robocar_hardware.bench "$mode" "$@"
if [[ $mode == shutdown ]]; then
  stop_container "$id"
fi
