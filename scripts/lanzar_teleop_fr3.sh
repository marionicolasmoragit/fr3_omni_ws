#!/usr/bin/env bash
# Lanza todo lo necesario para la prueba de teleoperacion del FR3 con CRISP,
# MENOS el armado del gate. Al final queda mostrando /teleop/status.
#
# Para armar (en otra terminal, con la seta en la mano):
#   ros2 service call /teleop_gate/enable std_srvs/srv/SetBool "{data: true}"
#
# Ctrl+C aqui: desarma el gate y para fake_teleop, los nodos de apoyo y el bringup.
#
# Opciones (variables de entorno):
#   ROBOT_IP=192.168.50.5   IP del robot
#   FAKE_TELEOP=1           0 para no lanzar fake_teleop (p. ej. con el Omni)
#   AXIS=z AMPLITUDE=0.01 FREQ=0.2   parametros de fake_teleop

ROBOT_IP="${ROBOT_IP:-${JENGA_ROBOT_IP:-192.168.50.5}}"
FAKE_TELEOP="${FAKE_TELEOP:-1}"
AXIS="${AXIS:-z}"
AMPLITUDE="${AMPLITUDE:-0.05}"
FREQ="${FREQ:-0.1}"

WS="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
CONTROLLERS_YAML="$WS/config/controllers_crisp.yaml"
LOG_DIR="$WS/log/teleop_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"

# Entorno limpio: que no se cuele otro workspace cargado en el .bashrc (p. ej. jenga_ws)
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
[ -f "$WS/install/setup.bash" ] || { echo "Workspace sin compilar: $WS/scripts/compilar.sh"; exit 1; }
source "$WS/install/setup.bash"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"   # igual que en el portatil
export ROS_LOCALHOST_ONLY=0

PIDS=()
info() { echo -e "\033[1;36m[teleop]\033[0m $*"; }
fail() { echo -e "\033[1;31m[teleop] ERROR:\033[0m $*"; exit 1; }

cleanup() {
  trap - INT TERM EXIT
  echo
  info "Parando..."
  timeout 5 ros2 service call /teleop_gate/enable std_srvs/srv/SetBool "{data: false}" >/dev/null 2>&1 \
    && info "Gate desarmado"
  # Orden inverso: fake_teleop, nodos de apoyo, bringup
  for (( i=${#PIDS[@]}-1; i>=0; i-- )); do
    kill -INT "${PIDS[$i]}" 2>/dev/null
    for _ in $(seq 1 10); do kill -0 "${PIDS[$i]}" 2>/dev/null || break; sleep 1; done
  done
  info "Todo parado. Logs en $LOG_DIR"
}
trap cleanup INT TERM EXIT

# --- 0. Comprobaciones previas ---
[ -f "$CONTROLLERS_YAML" ] || fail "No existe $CONTROLLERS_YAML"
if pgrep -f ros2_control_node >/dev/null; then
  trap - INT TERM EXIT
  fail "Ya hay un bringup corriendo (ros2_control_node). Ciérralo con Ctrl+C en su terminal y vuelve a lanzar este script."
fi
ping -c1 -W1 "$ROBOT_IP" >/dev/null || fail "El robot no responde en $ROBOT_IP"
info "Logs en $LOG_DIR"
# Teleop desde el portatil (cable directo 192.168.10.x): el multicast de ROS debe salir por ese cable
if [ "$FAKE_TELEOP" != 1 ] && ip -br addr | grep -q "192.168.10.2/"; then
  if ! ip route get 239.255.0.1 2>/dev/null | grep -q "src 192.168.10.2"; then
    echo -e "\033[1;33m[teleop] AVISO:\033[0m el multicast no sale por el cable del portatil y no lo vera."
    echo "         Ejecuta: sudo ip route add 224.0.0.0/4 dev $(ip -br addr | awk '/192.168.10.2\//{print $1}')"
  fi
fi

# --- 1. Bringup con pinza y CRISP registrado ---
info "1/5 Bringup del robot ($ROBOT_IP, con pinza)"
ros2 launch franka_bringup franka.launch.py robot_type:=fr3 robot_ip:="$ROBOT_IP" \
  load_gripper:=true controllers_yaml:="$CONTROLLERS_YAML" > "$LOG_DIR/bringup.log" 2>&1 &
PIDS+=($!)

info "    Esperando a fr3_link0 -> fr3_hand_tcp..."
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

# --- 2. CRISP (pide confirmacion: a partir de aqui el robot esta en control por par) ---
echo
echo -e "\033[1;33m>>> Se va a activar CRISP: el robot pasa a control por par y mantiene su pose actual.\033[0m"
read -r -p ">>> Seta en la mano y zona revisada? Pulsa Enter para continuar (Ctrl+C para abortar) "
info "2/5 Activando cartesian_impedance_controller"
ros2 run controller_manager spawner cartesian_impedance_controller > "$LOG_DIR/spawner.log" 2>&1 \
  || fail "El spawner ha fallado. Mira $LOG_DIR/spawner.log y $LOG_DIR/bringup.log"
timeout 5 ros2 control list_controllers | grep -q "cartesian_impedance_controller.*active" \
  || fail "CRISP no aparece activo"
info "    CRISP activo"

# --- 3. Nodos de apoyo ---
info "3/5 Nodos de apoyo (teleop_gate, wrench_feedback)"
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
info "    Nodos de apoyo listos"

# --- 4. Quitar sesgo de fuerza ---
info "4/5 Quitando el sesgo de la fuerza (no toques el robot ni la pinza)"
timeout 10 ros2 service call /wrench_feedback/zero_bias std_srvs/srv/Trigger | grep -q "success=True" \
  || fail "zero_bias no ha respondido success=True"
sleep 2
info "    Sesgo quitado"

# --- 5. fake_teleop ---
if [ "$FAKE_TELEOP" = 1 ]; then
  info "5/5 fake_teleop: eje $AXIS, ±$AMPLITUDE m, $FREQ Hz (no mueve nada hasta armar el gate)"
  ros2 run fr3_teleop_support fake_teleop --ros-args \
    -p axis:="$AXIS" -p amplitude_m:="$AMPLITUDE" -p frequency_hz:="$FREQ" > "$LOG_DIR/fake_teleop.log" 2>&1 &
  PIDS+=($!)
  sleep 1
else
  info "5/5 fake_teleop desactivado (FAKE_TELEOP=0)"
fi

echo
echo -e "\033[1;32m=== Todo listo. Gate DESARMADO. ===\033[0m"
echo "Para armar, en otra terminal (con la seta en la mano):"
echo '  ros2 service call /teleop_gate/enable std_srvs/srv/SetBool "{data: true}"'
echo "Para desarmar:"
echo '  ros2 service call /teleop_gate/enable std_srvs/srv/SetBool "{data: false}"'
echo "Ctrl+C aqui lo para todo."
echo
info "Estado del gate (/teleop/status):"
ros2 topic echo /teleop/status std_msgs/msg/String --field data
