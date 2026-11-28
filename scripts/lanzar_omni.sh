#!/usr/bin/env bash
# PORTATIL (fuera del contenedor): red, contenedor, driver del Omni y omni_teleop.
#
#   ./lanzar_omni.sh
#
# Ctrl+C: cierra primero omni_teleop (envia fuerza cero) y despues el driver.
# No arma el gate: eso se hace a mano en el PC del robot.

# >>> RELLENAR: comando con el que se lanza el driver del Omni dentro del contenedor <<<
DRIVER_CMD="${DRIVER_CMD:-ros2 run sensable_phantom sensable_phantom}"

CONTAINER="${CONTAINER:-fr3-teleop_container}"
WS="${WS:-/alumno/Phantom/fr3_omni_ws}"                                      # ruta DENTRO del contenedor
PKG="${PKG:-$WS/src/teleop/omni_teleop}"
CFG="$PKG/config/omni_teleop.yaml"
IFACE="${IFACE:-enp3s0}"                                          # interfaz del PORTATIL
MY_IP="192.168.10.1"
ROBOT_PC="192.168.10.2"

info() { echo -e "\033[1;36m[omni]\033[0m $*"; }
fail() { echo -e "\033[1;31m[omni] ERROR:\033[0m $*"; exit 1; }

DOCKER=(docker)
docker info >/dev/null 2>&1 || DOCKER=(sudo docker)

# Entorno ROS (Jazzy) que se aplica a todo lo que corre dentro del contenedor
ENV_CMD="source /opt/ros/jazzy/setup.bash; source $WS/install/setup.bash; \
unset ROS_LOCALHOST_ONLY; export ROS_DOMAIN_ID=10 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
inside() { "${DOCKER[@]}" exec "$CONTAINER" bash -c "$ENV_CMD; $1"; }

# Lanza algo dentro del contenedor guardando su PID para poder pararlo despues
start_inside() {   # nombre comando
  "${DOCKER[@]}" exec "$CONTAINER" bash -c "$ENV_CMD; echo \$\$ > /tmp/$1.pid; exec $2" \
    > "$LOG_DIR/$1.log" 2>&1 &
}
alive() { "${DOCKER[@]}" exec "$CONTAINER" bash -c "kill -0 \$(cat /tmp/$1.pid 2>/dev/null) 2>/dev/null"; }
stop_inside() {
  alive "$1" || return 0
  info "Parando $1"
  "${DOCKER[@]}" exec "$CONTAINER" bash -c "kill -INT \$(cat /tmp/$1.pid)"
  for _ in $(seq 1 10); do alive "$1" || return 0; sleep 1; done
  "${DOCKER[@]}" exec "$CONTAINER" bash -c "kill -TERM \$(cat /tmp/$1.pid)"
}

STARTED=()
cleanup() {
  trap '' INT TERM
  trap - EXIT
  echo
  for (( i=${#STARTED[@]}-1; i>=0; i-- )); do stop_inside "${STARTED[$i]}"; done
  info "Parado. Logs en $LOG_DIR"
}

[ -n "$DRIVER_CMD" ] || fail "Falta DRIVER_CMD: edita este script y pon el comando del driver del Omni."

# --- 1. Red ---
ip -4 -br addr show "$IFACE" 2>/dev/null | grep -qF "$MY_IP/" \
  || fail "$IFACE no tiene $MY_IP (nmcli connection up ros-link)"
ping -c2 -W1 "$ROBOT_PC" >/dev/null || fail "El PC del robot no responde en $ROBOT_PC"
if ! ip route get 239.255.0.1 2>/dev/null | grep -q "src $MY_IP"; then
  info "Anadiendo la ruta de multicast (sudo)"
  sudo ip route replace 224.0.0.0/4 dev "$IFACE" || fail "No se pudo poner la ruta"
fi
info "1/4 Red correcta"

# --- 2. Contenedor ---
"${DOCKER[@]}" inspect "$CONTAINER" >/dev/null 2>&1 || fail "No existe el contenedor $CONTAINER"
if [ "$("${DOCKER[@]}" inspect -f '{{.State.Running}}' "$CONTAINER")" != true ]; then
  "${DOCKER[@]}" start "$CONTAINER" >/dev/null || fail "No arranca el contenedor"
  sleep 2
fi
inside "test -f $CFG" || fail "No existe $CFG dentro del contenedor"
inside "pgrep -f '[o]mni_teleop_node' >/dev/null" && fail "Ya hay un omni_teleop_node corriendo en el contenedor"
info "2/4 Contenedor en marcha"

LOG_DIR="$HOME/omni_logs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"
trap cleanup EXIT
trap 'exit 130' INT TERM

# --- 3. Driver (si ya esta publicando, se usa el que hay) ---
pose_ok() { inside "timeout 5 ros2 topic echo /arm/measured_cp --once >/dev/null 2>&1"; }
if pose_ok; then
  info "3/4 El driver ya estaba publicando: no lanzo otro"
else
  info "3/4 Lanzando el driver del Omni"
  start_inside omni_driver "$DRIVER_CMD"; STARTED+=(omni_driver)
  ok=0
  for _ in $(seq 1 15); do
    sleep 1
    alive omni_driver || fail "El driver se ha cerrado. Mira $LOG_DIR/omni_driver.log"
    pose_ok && { ok=1; break; }
  done
  [ $ok = 1 ] || fail "El driver no publica /arm/measured_cp. Mira $LOG_DIR/omni_driver.log"
fi

# --- 4. Teleoperacion ---
info "4/4 Lanzando omni_teleop"
inside "grep -E 'position_scale|force_output_enabled|max_force_to_omni_n|haptic_sign' $CFG"
start_inside omni_teleop "ros2 launch omni_teleop omni_teleop.launch.py config:=$CFG"
STARTED+=(omni_teleop)
sleep 3
alive omni_teleop || fail "omni_teleop se ha cerrado. Mira $LOG_DIR/omni_teleop.log"

echo -e "\033[1;32m=== Omni listo. Suelta el clutch antes de armar en el PC del robot. ===\033[0m"
tail -n +1 -f "$LOG_DIR/omni_teleop.log" &
TAIL=$!
while alive omni_teleop; do
  sleep 2
  if [[ " ${STARTED[*]} " == *" omni_driver "* ]] && ! alive omni_driver; then
    echo "[omni] El driver se ha caido"; break
  fi
done
kill "$TAIL" 2>/dev/null
