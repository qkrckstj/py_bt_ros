#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
for flag in "$@"; do
  if [[ "$flag" == --live || "$flag" == --preview ]]; then
    # Separate session: closing RViz must not signal the BT or arm.
    setsid bash rviz_fire/start_local.sh "$$" </dev/null >rviz_fire/latest.log 2>&1 &
    break
  fi
done
exec /usr/bin/python3 -s -u scenarios/limo_room_demo/door_bt/demo.py --local "$@"
