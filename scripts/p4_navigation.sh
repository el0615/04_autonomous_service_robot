#!/usr/bin/env bash

P4="$(cd "$(dirname "$0")/.." && pwd -P)" || exit 1

cd "$HOME/Projects/03_isaac_warehouse_digital_twin" || exit 1
source scripts/p3_env.sh || exit 1

cd "$P4" || exit 1

PARAMS="$P4/config/nav2_mppi_p4.yaml"

test -s "$PARAMS" || exit 1

echo "[P4 NAVIGATION] $PARAMS"

exec ros2 launch nav2_bringup navigation_launch.py \
    params_file:="$PARAMS" \
    use_sim_time:=true \
    autostart:=true \
    use_composition:=False
