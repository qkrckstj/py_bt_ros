#!/usr/bin/env bash
set -e
# BT-only startup. Original preserved in legacy_nav2_backup/.
exec bash "$HOME/nav2_turn_reverse/boot_support.sh" --localizer start_map_tf.py "$@"
