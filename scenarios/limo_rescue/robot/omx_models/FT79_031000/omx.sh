#!/bin/bash
set -eu
cd "$(dirname "$0")"
case "${1:-}" in
  home) exec /usr/bin/python3 -u return_ft79.py --live ;;
  home-check) exec /usr/bin/python3 -u return_ft79.py --plan-only ;;
  fixed-check) exec /usr/bin/python3 -u fixed_doll.py --plan-only ;;
  resume-check) exec /usr/bin/python3 -u fixed_doll.py --plan-only --resume-grip ;;
  fixed|resume-grip)
    extra=()
    if [[ "$1" == resume-grip ]]; then extra+=(--resume-grip); fi
    set -o pipefail
    mkdir -p fixed_logs
    log=$(mktemp "fixed_logs/$(date +%Y%m%d_%H%M%S).XXXXXX.log")
    echo "log: $PWD/$log"
    /usr/bin/python3 -u fixed_doll.py --live "${extra[@]}" 2>&1 | tee "$log"
    exit $? ;;
  run) mode=--run-only ;;
  *) echo "Usage: $0 {home|home-check|run|fixed-check|fixed|resume-check|resume-grip}" >&2; exit 2 ;;
esac
export PYTHONPATH="$PWD/numpy_compat" HF_HUB_OFFLINE=1
exec python3 -u run_once.py "$mode"
