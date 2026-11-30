#!/usr/bin/env bash
set -eo pipefail
CITY_REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export CITY_YOLO=1
export CITY_PHYSICS_THREADS="${CITY_PHYSICS_THREADS:-16}"
exec bash "$CITY_REPO/scripts/run_disaster_regions.sh"
