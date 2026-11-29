#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
method=${1:-}
case "$method" in
  milp-cpsat|cbba) ;;
  *) echo "Usage: bash run_allocation.sh {milp-cpsat|cbba} [--offline] [--unavailable robotN]" >&2; exit 2 ;;
esac
shift
if [[ " $* " == *" --offline "* ]]; then
  exec python3 controllers/disaster_demo/disaster_demo.py "$method" "$@"
fi
extra=""
if [[ $# -eq 2 && $1 == --unavailable && $2 =~ ^robot[2-6]$ ]]; then
  extra="\"--unavailable\" \"$2\""
elif [[ $# -ne 0 ]]; then
  echo "Invalid controller arguments" >&2
  exit 2
fi
demo=$(mktemp worlds/allocation_XXXXXX.wbt)
trap 'rm -f -- "$demo" "${demo%/*}/.${demo##*/}proj"' EXIT
cat worlds/urban_disaster.wbt > "$demo"
cat >> "$demo" <<EOF
Robot {
  name "allocation supervisor"
  supervisor TRUE
  controller "disaster_demo"
  controllerArgs [ "$method" $extra ]
}
EOF
flags=()
[[ ${WEBOTS_NO_RENDERING:-0} != 1 ]] || flags+=(--no-rendering)
webots "${flags[@]}" --stdout --stderr --batch --mode=fast "$demo"
