#!/usr/bin/env bash
# Only for the physical camera matching our local CameraInfo.
set -euo pipefail
video=$1
focus=$(<local/focus.local.txt)
[[ $focus =~ ^(0|[1-9][0-9]{0,3})$ && $focus -le 1023 ]] || {
  echo 'Проверьте local/focus.local.txt' >&2
  exit 1
}
command -v fuser >/dev/null
if fuser -s "$video"; then echo "Камера занята: $video" >&2; exit 1; fi
# The driver applies absolute focus before disabling autofocus.
v4l2-ctl -d "$video" -c focus_automatic_continuous=0
v4l2-ctl -d "$video" -c "focus_absolute=$focus"
actual=$(v4l2-ctl -d "$video" -C focus_automatic_continuous,focus_absolute)
if ! grep -Fxq 'focus_automatic_continuous: 0' <<<"$actual" ||
   ! grep -Fxq "focus_absolute: $focus" <<<"$actual"; then
  echo "Фокус не подтверждён: $actual" >&2
  exit 1
fi
echo "$focus"
