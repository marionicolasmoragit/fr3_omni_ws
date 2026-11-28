#!/usr/bin/env bash
# Compila el workspace sin quedarse sin memoria (1 trabajo, RAM limitada, prioridad baja).
#   ./compilar.sh                      todo
#   ./compilar.sh fr3_teleop_support   solo esos paquetes
# No compilar con el robot en marcha: afecta al control en tiempo real.
set -e
WS="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
if pgrep -f ros2_control_node >/dev/null; then echo "Hay un bringup en marcha: paralo antes de compilar."; exit 1; fi
if [ $# -gt 0 ]; then SEL=(--packages-select "$@")
else SEL=(--packages-up-to franka_bringup franka_gripper crisp_controllers fr3_teleop_support); fi
cd "$WS"
systemd-run --user --scope -q -p MemoryMax=5G -p MemorySwapMax=4G \
  env -i HOME="$HOME" USER="$USER" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin LANG="${LANG:-C.UTF-8}" \
  COLCON_DEFAULTS_FILE="$WS/colcon_defaults.yaml" MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 \
  nice -n 10 bash -c 'source /opt/ros/humble/setup.bash && colcon build --parallel-workers 1 "$@"' _ "${SEL[@]}"
echo "Listo. En cada terminal: source $WS/install/setup.bash"
