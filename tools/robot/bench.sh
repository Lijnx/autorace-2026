#!/usr/bin/env bash
# Invoked by robot.sh. No host DDS network, no automatic Arm or mode changes.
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

case "$mode $*" in
  'start '|'start --ekf-verified'|'probe '|'status '|'status --params'|'stop '|'shutdown '|'test-forward ') ;;
  *) fail 'Допустимы: probe, start [--ekf-verified], status [--params], stop, shutdown, test-forward' ;;
esac
if [[ $mode == probe || $mode == start ]]; then
  if docker container inspect "$name" >/dev/null 2>&1; then fail "Уже существует $name"; fi
  if [[ $mode == start ]]; then
    [[ ${ROS_DOMAIN_ID:-} =~ ^(0|[1-9][0-9]{0,2})$ && $ROS_DOMAIN_ID -le 232 ]] ||
      fail 'Укажите ROS_DOMAIN_ID (0–232), согласованный с командой и DDS_DOMAIN_ID Pixhawk.'
    if docker container inspect autorace-preview >/dev/null 2>&1; then fail 'Завершите preview.'; fi
  fi
  command -v fuser >/dev/null || fail 'Для проверки UART требуется fuser.'
  uart /dev/ttyS3 4:43
  flags=(--rm --init --pull never --network none --cap-drop ALL --security-opt no-new-privileges
         --group-add "$(stat -Lc %g /dev/ttyS3)")
  docker run "${flags[@]}" -i --device /dev/ttyS3:/dev/ttyS3:r "$image" \
    python3 -B - < tools/robot/probe.py
  if [[ $mode == probe ]]; then exit 0; fi

  uart /dev/ttyS0 4:40
  uart /dev/ttyS3 4:43
  verified=false
  if [[ ${1:-} == --ekf-verified ]]; then verified=true; fi
  exec docker run "${flags[@]}" -d --name "$name" --label "$label=1" \
    --stop-signal SIGINT -e ROS_DOMAIN_ID \
    --device /dev/ttyS3:/dev/ttyS3:rw --device /dev/ttyS0:/dev/ttyS0:rw \
    --group-add "$(stat -Lc %g /dev/ttyS0)" "$image" \
    ros2 launch robocar_hardware bench.launch.py ap_estimator_verified:="$verified"
fi

# Address only the instance created by this launcher, including during shutdown.
info=$(docker inspect --type container -f \
  '{{.Id}} {{index .Config.Labels "me.autorace.bench"}} {{.HostConfig.NetworkMode}} {{.State.Running}}' \
  "$name") || fail 'Стенд не запущен.'
read -r id owned network running <<< "$info"
[[ $owned == 1 && $network == none && $running == true ]] || fail 'Неизвестный контейнер стенда.'
opts=()
if [[ $mode == test-forward ]]; then
  [[ -t 0 && -t 1 ]] || fail 'Проверка колёс требует терминала оператора.'
  opts=(-it)
fi
docker exec "${opts[@]}" "$id" robot-entrypoint python3 -m robocar_hardware.bench "$mode" "$@"
if [[ $mode == shutdown ]]; then
  exec docker stop --timeout 12 "$id"
fi
