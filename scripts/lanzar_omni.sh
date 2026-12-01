#!/usr/bin/env bash
# PORTATIL (fuera del contenedor): red, contenedor, driver del Omni y omni_teleop.
#
#   ./lanzar_omni.sh                            solo teleoperacion
#   ./lanzar_omni.sh --interfaz [--fullscreen]  y ademas la interfaz del operador
#
# Si el contenedor no esta en marcha lo levanta, y al terminar lo cierra. Si ya
# estaba abierto (p. ej. con el alias fr3), lo usa y lo deja abierto.
# Ctrl+C: cierra primero omni_teleop (envia fuerza cero), despues el driver y por
# ultimo el contenedor.
# No arma el gate: eso lo hace el operador (desde la interfaz o con ros2 service call).
# Con --interfaz, Ctrl+C la cierra primero (si el control esta activo, lo pausa).

# Comando con el que se lanza el driver del Omni dentro del contenedor
DRIVER_CMD="${DRIVER_CMD:-ros2 run sensable_phantom sensable_phantom}"

CONTAINER="${CONTAINER:-fr3-teleop_container}"
SERVICE="${SERVICE:-omni}"                                        # servicio de docker compose
COMPOSE_YML="${COMPOSE_YML:-$(dirname "$(readlink -f "$0")")/../docker/docker-compose.yml}"
DRIVER_SETUP="${DRIVER_SETUP:-/teleoperacion/phantom/install/setup.bash}"   # en el contenedor
WS="${WS:-/alumno/Phantom/fr3_omni_ws}"                                      # ruta DENTRO del contenedor
PKG="${PKG:-$WS/src/teleop/omni_teleop}"
CFG="$PKG/config/omni_teleop.yaml"
IFACE="${IFACE:-enp3s0}"                                          # interfaz del PORTATIL
NET_ROS2="${NET_ROS2:-ros-link}"                                  # perfil de red del PORTATIL
MY_IP="192.168.10.1"
ROBOT_PC="192.168.10.2"

info() { echo -e "\033[1;36m[omni]\033[0m $*"; }
fail() { echo -e "\033[1;31m[omni] ERROR:\033[0m $*"; exit 1; }

UI=0; UI_ARGS=""
for arg in "$@"; do
  case "$arg" in
    --interfaz) UI=1 ;;
    --fullscreen) UI_ARGS="--fullscreen" ;;
    *) fail "Opcion desconocida: $arg (opciones: --interfaz, --fullscreen)" ;;
  esac
done

DOCKER=(docker)
docker info >/dev/null 2>&1 || DOCKER=(sudo docker)

# Entorno ROS (Jazzy) que se aplica a todo lo que corre dentro del contenedor
ENV_CMD="source /opt/ros/jazzy/setup.bash; source $DRIVER_SETUP; source $WS/install/setup.bash; \
unset ROS_LOCALHOST_ONLY; export ROS_DOMAIN_ID=10 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
inside() { "${DOCKER[@]}" exec "$CONTAINER" bash -c "$ENV_CMD; $1"; }

# Lanza algo dentro del contenedor guardando su PID para poder pararlo despues
start_inside() {   # nombre comando
  "${DOCKER[@]}" exec "$CONTAINER" rm -f "/tmp/$1.pid"
  "${DOCKER[@]}" exec "$CONTAINER" bash -c "echo \$\$ > /tmp/$1.pid; $ENV_CMD; exec $2" \
    > "$LOG_DIR/$1.log" 2>&1 &
  # Esperar a que exista el PID: si no, parece que el proceso se ha cerrado
  for _ in $(seq 1 25); do
    "${DOCKER[@]}" exec "$CONTAINER" test -s "/tmp/$1.pid" && return 0
    sleep 0.2
  done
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
  if [ "$OWN_CONTAINER" = 1 ]; then
    info "Cerrando el contenedor"
    "${DOCKER[@]}" stop -t 2 "$CONTAINER" >/dev/null || echo "[omni] No se pudo cerrar $CONTAINER"
  fi
  [ "$OWN_XHOST" = 1 ] && xhost -SI:localuser:root >/dev/null 2>&1
  info "Parado. Logs en $LOG_DIR"
}
OWN_XHOST=0            # 1 si este script da permiso de pantalla (y por tanto lo retira)
OWN_CONTAINER=0        # 1 si lo levanta este script (y por tanto lo cierra)

[ -n "$DRIVER_CMD" ] || fail "Falta DRIVER_CMD: edita este script y pon el comando del driver del Omni."

# --- 1. Red ---
has_ip() { ip -4 -br addr show "$IFACE" 2>/dev/null | grep -qF "$MY_IP/"; }
if ! has_ip; then
  info "    Activando el perfil de red '$NET_ROS2'"
  nmcli connection up "$NET_ROS2" >/dev/null \
    || fail "No se pudo activar '$NET_ROS2'. Revisa el cable (perfiles: nmcli connection show)"
  has_ip || fail "$IFACE sigue sin $MY_IP tras activar '$NET_ROS2'"
fi
ping -c2 -W1 "$ROBOT_PC" >/dev/null || fail "El PC del robot no responde en $ROBOT_PC"
if ! ip route get 239.255.0.1 2>/dev/null | grep -q "src $MY_IP"; then
  info "Anadiendo la ruta de multicast (sudo)"
  sudo ip route replace 224.0.0.0/4 dev "$IFACE" || fail "No se pudo poner la ruta"
fi
info "1/4 Red correcta"

# --- 2. Contenedor ---
LOG_DIR="$HOME/omni_logs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"
trap cleanup EXIT
trap 'exit 130' INT TERM HUP

running() { [ "$("${DOCKER[@]}" inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" = true ]; }
if ! running; then
  OWN_CONTAINER=1
  if "${DOCKER[@]}" inspect "$CONTAINER" >/dev/null 2>&1; then
    info "    Arrancando el contenedor"
    "${DOCKER[@]}" start "$CONTAINER" >/dev/null || fail "No arranca el contenedor"
  else
    [ -f "$COMPOSE_YML" ] || { OWN_CONTAINER=0; fail "No existe $COMPOSE_YML"; }
    info "    Levantando el contenedor"
    "${DOCKER[@]}" compose -f "$COMPOSE_YML" run -d --rm --name "$CONTAINER" "$SERVICE" >/dev/null \
      || { OWN_CONTAINER=0; fail "No se pudo crear el contenedor (¿esta conectado el Omni?)"; }
  fi
  sleep 2
  running || fail "El contenedor se ha cerrado nada mas arrancar"
else
  info "    El contenedor ya estaba abierto: no lo cerrare al terminar"
fi
inside "test -f $CFG" || fail "No existe $CFG dentro del contenedor"
inside "test -f $WS/install/setup.bash" \
  || fail "Workspace sin compilar en el contenedor (ver README: colcon build --packages-select omni_teleop)"
inside "pgrep -f '[o]mni_teleop_node' >/dev/null" && fail "Ya hay un omni_teleop_node corriendo en el contenedor"
if [ $UI = 1 ]; then
  inside "ros2 pkg prefix fr3_operator_ui >/dev/null 2>&1" \
    || fail "La interfaz no esta compilada (ver README: colcon build --packages-select omni_teleop fr3_operator_ui)"
fi
info "2/4 Contenedor en marcha"

# El driver y la interfaz abren ventanas: dar permiso de pantalla al root local (el del contenedor)
allow_display() {
  command -v xhost >/dev/null && [ -n "$DISPLAY" ] \
    || fail "No hay pantalla grafica: lanza el script desde una terminal del escritorio"
  if ! xhost 2>/dev/null | grep -qix "SI:localuser:root"; then
    xhost +SI:localuser:root >/dev/null || fail "No se pudo dar permiso de pantalla (xhost)"
    OWN_XHOST=1
  fi
}

# --- 3. Driver (si ya esta publicando, se usa el que hay) ---
pose_ok() { inside "timeout 5 ros2 topic echo /arm/measured_cp --once >/dev/null 2>&1"; }
if pose_ok; then
  info "3/4 El driver ya estaba publicando: no lanzo otro"
else
  info "3/4 Lanzando el driver del Omni"
  allow_display
  start_inside omni_driver "$DRIVER_CMD"; STARTED+=(omni_driver)
  ok=0
  for _ in $(seq 1 15); do
    sleep 1
    alive omni_driver || fail "El driver se ha cerrado. Mira $LOG_DIR/omni_driver.log"
    pose_ok && { ok=1; break; }
  done
  [ $ok = 1 ] || fail "El driver no publica /arm/measured_cp. Mira $LOG_DIR/omni_driver.log"
  # Aunque no pueda abrir el Omni, el driver publica topics (con ceros)
  sleep 3
  grep -q "failed to initialize device" "$LOG_DIR/omni_driver.log" && fail "El driver no puede abrir el Omni. \
Configuralo una vez (README, 'Configurar el Omni'). Log: $LOG_DIR/omni_driver.log"
fi

# --- 4. Teleoperacion ---
info "4/4 Lanzando omni_teleop"
inside "grep -E 'position_scale|force_output_enabled|haptic_sign' $CFG"
start_inside omni_teleop "ros2 launch omni_teleop omni_teleop.launch.py config:=$CFG"
STARTED+=(omni_teleop)
sleep 3
alive omni_teleop || fail "omni_teleop se ha cerrado. Mira $LOG_DIR/omni_teleop.log"

if [ $UI = 1 ]; then
  info "Abriendo la interfaz del operador"
  allow_display
  # El historial queda en la carpeta log/ del repositorio, fuera del contenedor.
  # Se ejecuta el programa directamente: con "ros2 run" el Ctrl+C no le llega.
  start_inside operator_ui "env DISPLAY=$DISPLAY FR3_UI_LOG_DIR=$WS/log/operador $WS/install/fr3_operator_ui/lib/fr3_operator_ui/operator_ui $UI_ARGS"
  STARTED+=(operator_ui)
  sleep 3
  alive operator_ui || echo "[omni] AVISO: la interfaz se ha cerrado. Mira $LOG_DIR/operator_ui.log"
fi

echo -e "\033[1;32m=== Omni listo. Suelta el clutch antes de armar. ===\033[0m"
tail -n +1 -f "$LOG_DIR/omni_teleop.log" &
TAIL=$!
while alive omni_teleop; do
  sleep 2
  if [[ " ${STARTED[*]} " == *" omni_driver "* ]] && ! alive omni_driver; then
    echo "[omni] El driver se ha caido"; break
  fi
done
kill "$TAIL" 2>/dev/null
