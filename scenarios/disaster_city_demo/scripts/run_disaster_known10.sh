#!/usr/bin/env bash
set -eo pipefail
CITY_REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export CITY_SCENARIO_DIR="$CITY_REPO/disaster_city/profiles/junyong_10_known"
exec bash "$CITY_REPO/scripts/run_disaster_city.sh"
