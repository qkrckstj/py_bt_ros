#!/usr/bin/env bash
set -eo pipefail
CITY_REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export CITY_SCENARIO_DIR="$CITY_REPO/disaster_city/profiles/junyong_10_regions"
unset CITY_PPO_MODEL CITY_ALLOCATOR
export CITY_RUNTIME_PYTHON=python3
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-169}"
exec bash "$CITY_REPO/scripts/run_disaster_city.sh"
