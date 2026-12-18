#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
case "${1:-}" in
  run) mode=--run-only ;;
  preview) mode=--preview ;;
  *) echo "Usage: $0 {preview|run}" >&2; exit 2 ;;
esac
export PYTHONPATH="$PWD/numpy_compat" HF_HUB_OFFLINE=1
exec python3 -u run_replan.py "$mode"
