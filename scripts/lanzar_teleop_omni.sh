#!/usr/bin/env bash
# PC DEL ROBOT: lanza todo lo necesario para teleoperar con el Omni, MENOS el armado del gate.
#
#   ~/fr3_omni_ws/scripts/lanzar_teleop_omni.sh
#
# Armar (otra terminal, seta en la mano):
#   ros2 service call /teleop_gate/enable std_srvs/srv/SetBool "{data: true}"
# Ctrl+C: desarma y para el vigilante, los nodos de apoyo (incluida la pinza) y el bringup.
#
# Variables: ROBOT_IP, LAPTOP_IP, NET_ROS2

ROBOT_IP="${ROBOT_IP:-192.168.50.5}"
LAPTOP_IP="${LAPTOP_IP:-192.168.10.1}"
MY_IP="192.168.10.2"
NET_ROS2="${NET_ROS2:-Conexion ROS2}"      # perfil de red del cable al portatil

WS="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
CONTROLLERS_YAML="$WS/config/controllers_crisp.yaml"
LOG_DIR="$WS/log/teleop_$(date +%Y%m%d_%H%M%S)"

# Entorno limpio: que no se cuele otro workspace cargado en el .bashrc (p. ej. jenga_ws)
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
[ -f "$WS/install/setup.bash" ] || { echo "Workspace sin compilar: $WS/scripts/compilar.sh"; exit 1; }
source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp

PIDS=()
info() { echo -e "\033[1;36m[teleop]\033[0m $*"; }
warn() { echo -e "\033[1;33m[teleop] AVISO:\033[0m $*"; }
fail() { echo -e "\033[1;31m[teleop] ERROR:\033[0m $*"; exit 1; }

cleanup() {
  trap '' INT TERM
  trap - EXIT
  echo
  info "Parando..."
  timeout 5 ros2 service call /teleop_gate/enable std_srvs/srv/SetBool "{data: false}" 2>/dev/null \
    | grep -q "success=True" && info "Gate desarmado"
  # Orden inverso: nodos de apoyo, bringup
  for (( i=${#PIDS[@]}-1; i>=0; i-- )); do
    kill -INT "${PIDS[$i]}" 2>/dev/null
    for _ in $(seq 1 10); do kill -0 "${PIDS[$i]}" 2>/dev/null || break; sleep 1; done
    kill -TERM "${PIDS[$i]}" 2>/dev/null
  done
  info "Todo parado. Logs en $LOG_DIR"
}

# --- 1. Comprobaciones ---
[ -f "$CONTROLLERS_YAML" ] || fail "No existe $CONTROLLERS_YAML"
pgrep -f ros2_control_node >/dev/null \
  && fail "Ya hay un bringup corriendo. Cierralo con Ctrl+C en su terminal."
ping -c1 -W1 "$ROBOT_IP" >/dev/null || fail "El robot no responde en $ROBOT_IP"
my_iface() { ip -br addr | awk -v ip="$MY_IP/" 'index($0, ip) {print $1; exit}'; }
IFACE=$(my_iface)
if [ -z "$IFACE" ]; then
  info "    Activando el perfil de red '$NET_ROS2'"
  nmcli connection up "$NET_ROS2" >/dev/null \
    || fail "No se pudo activar '$NET_ROS2'. Revisa el cable (perfiles: nmcli connection show)"
  IFACE=$(my_iface)
  [ -n "$IFACE" ] || fail "Ninguna interfaz tiene $MY_IP tras activar '$NET_ROS2'"
fi
ping -c2 -W1 "$LAPTOP_IP" >/dev/null || fail "El portatil no responde en $LAPTOP_IP"
info "1/7 Robot y portatil responden"

# --- 2. Red ---
if ! ip route get 239.255.0.1 2>/dev/null | grep -q "src $MY_IP"; then
  info "2/7 Falta la ruta de multicast por $IFACE (pide contrasena de sudo)"
  sudo ip route replace 224.0.0.0/4 dev "$IFACE" || fail "No se pudo poner la ruta"
else
  info "2/7 Ruta de multicast correcta ($IFACE)"
fi

# --- 3. Carga ---
pgrep -x firefox >/dev/null && warn "Firefox esta abierto: cierralo (carga el PC y afecta al control)."
LOAD=$(cut -d' ' -f1 /proc/loadavg)
info "3/7 Carga del PC: $LOAD (8 nucleos)"
awk -v l="$LOAD" 'BEGIN{exit !(l>4)}' && warn "Carga alta antes de empezar."

mkdir -p "$LOG_DIR"
trap cleanup EXIT
trap 'exit 130' INT TERM
info "    Logs en $LOG_DIR"

# --- 4. Bringup ---
info "4/7 Bringup del robot con pinza"
ros2 launch franka_bringup franka.launch.py robot_type:=fr3 robot_ip:="$ROBOT_IP" \
  load_gripper:=true controllers_yaml:="$CONTROLLERS_YAML" > "$LOG_DIR/bringup.log" 2>&1 &
PIDS+=($!)
ok=0
for _ in $(seq 1 30); do
  kill -0 "${PIDS[0]}" 2>/dev/null || fail "El bringup se ha cerrado. Mira $LOG_DIR/bringup.log"
  if timeout 3 ros2 run tf2_ros tf2_echo fr3_link0 fr3_hand_tcp 2>/dev/null | grep -q Translation; then ok=1; break; fi
  sleep 1
done
[ $ok = 1 ] || fail "No llega el TF de fr3_hand_tcp. Mira $LOG_DIR/bringup.log"
for _ in $(seq 1 20); do
  timeout 3 ros2 control list_controllers 2>/dev/null | grep -q "franka_robot_state_broadcaster.*active" && break
  sleep 1
done
info "    Bringup listo"

# --- 5. CRISP ---
echo
echo -e "\033[1;33m>>> Se va a activar CRISP: el robot pasa a control por par y mantiene su pose actual.\033[0m"
read -r -p ">>> Seta en la mano y zona revisada? Pulsa Enter para continuar (Ctrl+C para abortar) " \
  || fail "Sin confirmacion"
info "5/7 Activando cartesian_impedance_controller"
ros2 run controller_manager spawner cartesian_impedance_controller > "$LOG_DIR/spawner.log" 2>&1 \
  || fail "El spawner ha fallado. Mira $LOG_DIR/spawner.log y $LOG_DIR/bringup.log"
timeout 5 ros2 control list_controllers | grep -q "cartesian_impedance_controller.*active" \
  || fail "CRISP no aparece activo"

# --- 6. Nodos de apoyo ---
info "6/7 Nodos de apoyo (teleop_gate, wrench_feedback, boton de la pinza)"
ros2 launch fr3_teleop_support teleop_support.launch.py > "$LOG_DIR/support.log" 2>&1 &
PIDS+=($!)
ok=0
for _ in $(seq 1 20); do
  if ros2 service list 2>/dev/null | grep -q /wrench_feedback/zero_bias \
     && ros2 service list 2>/dev/null | grep -q /teleop_gate/enable \
     && timeout 3 ros2 topic echo /teleop/contact_wrench --once >/dev/null 2>&1; then ok=1; break; fi
  sleep 1
done
[ $ok = 1 ] || fail "Los nodos de apoyo no arrancan. Mira $LOG_DIR/support.log"

# --- 7. Sesgo ---
info "7/7 Quitando el sesgo de la fuerza (no toques el robot ni la pinza)"
sleep 1
timeout 10 ros2 service call /wrench_feedback/zero_bias std_srvs/srv/Trigger | grep -q "success=True" \
  || fail "zero_bias no ha respondido success=True"
sleep 2

echo
echo -e "\033[1;32m=== Robot listo. Gate DESARMADO. ===\033[0m"
echo "Ahora lanza el Omni en el portatil. Para armar (otra terminal, seta en la mano):"
echo '  ros2 service call /teleop_gate/enable std_srvs/srv/SetBool "{data: true}"'
echo "Ctrl+C aqui lo para todo."
echo
python3 "$WS/scripts/vigilante_teleop.py" "$LOG_DIR/bringup.log"
