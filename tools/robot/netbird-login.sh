#!/usr/bin/env bash
# Run interactively in Bash. Never pass a setup key on the command line.
set -eo pipefail
case ${1:-robot} in
  robot)
    if [[ ! $(hostname -s) =~ ^robocar-[0-9]{2}$ ]]; then
      echo 'Set the robot hostname from its label (robocar-XX) before registering.' >&2
      exit 1
    fi
    ;;
  laptop) ;;
  *) echo 'Usage: bash tools/robot/netbird-login.sh [robot|laptop]' >&2; exit 2 ;;
esac
sudo -v
read -rs -p "NetBird setup key for the ${1:-robot}: " key
echo
[[ -n $key ]] || exit 1
printf '%s' "$key" | sudo -n netbird up \
  --management-url https://netbird.ci.nsu.ru --setup-key-file /dev/stdin
unset key
sudo -n netbird status
