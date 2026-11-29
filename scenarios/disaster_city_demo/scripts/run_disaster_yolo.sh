#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export CITY_YOLO=1
export CITY_SCENARIO_DIR=${CITY_SCENARIO_DIR:-"$root/disaster_city/profiles/junyong_30m"}
export CITY_YOLO_PYTHON=${CITY_YOLO_PYTHON:-python3}
exec bash "$root/scripts/run_disaster_city.sh"
