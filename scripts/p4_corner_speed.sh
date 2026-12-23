#!/usr/bin/env bash
# P4 Isaac Sim only. Leave localization and the scan filter in their own terminals.
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)" || exit 1
cd "$HOME/Projects/03_isaac_warehouse_digital_twin" || exit 1
source scripts/p3_env.sh || exit 1
cd "$project" || exit 1
export PYTHONDONTWRITEBYTECODE=1
case "${1:-check}" in
  trace) exec python3 -u "$project/scripts/p4_bt_trace.py" ;;
  check|observe|run)
    exec python3 -u "$project/scripts/p4_corner_speed.py" "${1:-check}" ;;
  navigation)
    [[ -s scripts/p4_navigation.sh && -s config/nav2_mppi_p4.yaml ]] || {
      echo "Missing P4 navigation launcher or MPPI config" >&2; exit 1; }
    nodes="$(ros2 node list)" || exit 1
    if grep -qxE '/(controller_server|bt_navigator|p4_corner_speed)' <<< "$nodes"; then
      echo "Existing Nav2 or corner node. For running Nav2, use run in a separate terminal." >&2
      exit 1
    fi
    exec ros2 launch "$project/launch/p4_corner_navigation.launch.py" ;;
  *) echo 'Use check | observe | run | navigation | trace' >&2; exit 2 ;;
esac
