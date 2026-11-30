#!/usr/bin/env bash
set -eo pipefail
CITY_REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export CITY_MR=1 CITY_YOLO=0 CITY_WEBOTS_MODE=realtime
export CITY_REAL_IP="${CITY_REAL_IP:-192.168.0.131}"
export CITY_SCENARIO_DIR="$CITY_REPO/disaster_city/profiles/mr20_real_room_ppo7"
export CITY_RL_PYTHON="${CITY_RL_PYTHON:-$CITY_REPO/.venv/bin/python}"
export CITY_EXTRA_PYTHONPATH="${CITY_EXTRA_PYTHONPATH:-}"
export ROS_DOMAIN_ID="${CITY_ROS_DOMAIN_ID:-185}" CITY_BT_WINDOW=1 CITY_TASK_WINDOW=0
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
unset CITY_ALLOCATOR
if [ "$#" -ge 1 ]; then
  mkdir -p "$1"
  export CITY_MEDIA_DIR="$(realpath "$1")"
fi
exec bash "$CITY_REPO/scripts/run_disaster_ppo.sh" "$CITY_REPO/models/ppo_allocation.zip"
