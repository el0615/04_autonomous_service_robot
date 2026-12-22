#!/usr/bin/env bash
# DN015. Start exactly one localization instance. Leave navigation in its own terminal.
P4="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)" || exit 1
cd "$HOME/Projects/03_isaac_warehouse_digital_twin" || exit 1
source scripts/p3_env.sh || exit 1
cd "$P4" || exit 1
MAP="$P4/results/maps/full_warehouse_navigation.yaml"
PARAMS="$P4/config/amcl_params_p4.yaml"
for f in "$PARAMS" "$MAP" "${MAP%.yaml}.pgm"; do
    if [[ ! -s "$f" ]]; then echo "Missing $f" >&2; exit 1; fi
done
echo "[P4 LOCALIZATION] $MAP"
exec ros2 launch nav2_bringup localization_launch.py \
    map:="$MAP" params_file:="$PARAMS" \
    use_sim_time:=true autostart:=true use_composition:=False
