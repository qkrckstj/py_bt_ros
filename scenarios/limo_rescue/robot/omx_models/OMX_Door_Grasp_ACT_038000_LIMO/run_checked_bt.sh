#!/usr/bin/env bash
set -eu
run_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export HF_HUB_OFFLINE=1
export PYTHONPATH="$HOME/omx_models/FT79_031000/numpy_compat:$HOME/miniconda3/envs/dl_env/lib/python3.10/site-packages"
if ! docker exec cyclo_intelligence bash -ic 'timeout 5 ros2 topic info /omx_act/joint_positions' 2>/dev/null | grep -Eq '^Publisher count: [1-9]'; then
    relay_code=$(cat -- "$run_dir/joint_feedback_relay.py")
    docker exec -d cyclo_intelligence bash -ic 'exec python3 -u -c "$1" >> /tmp/omx_act_feedback_relay.log 2>&1' omx-act-relay "$relay_code"
fi
exec python3 -u "$run_dir/run_checked_bt.py" "$@"
