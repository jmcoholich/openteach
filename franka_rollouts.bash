#!/bin/bash
set -e
script_dir=$(dirname "$(realpath "${BASH_SOURCE[0]}")")
export FRANKA_NUC=${1:-172.16.0.3}
export FRANKA_RC="$script_dir/franka_panes.bash"
exec terminator --no-dbus --maximise --config="$script_dir/franka_rollouts.config" --layout=rollouts
