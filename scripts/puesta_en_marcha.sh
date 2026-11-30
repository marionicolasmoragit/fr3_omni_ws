#!/usr/bin/env bash
# PC DEL ROBOT: puesta en marcha guiada del FR3, antes de lanzar la teleoperacion.
# Solo del robot: la conexion con el portatil la comprueba lanzar_teleop_omni.sh.
#
#   ~/fr3_omni_ws/scripts/puesta_en_marcha.sh
#
# Hace lo automatico (comprobaciones, gobernador de CPU, fecha, activar perfiles de red, abrir Desk) y
# espera tu confirmacion en los pasos manuales. NO desbloquea frenos, NO activa FCI
# y no mueve el robot. Tampoco crea ni modifica perfiles de red: solo los activa.
#
# Variables: ROBOT_IP, NET_GENERIC, NET_ROBOT

ROBOT_IP="${ROBOT_IP:-192.168.50.5}"
NET_GENERIC="${NET_GENERIC:-Profile 1}"      # mientras el cable esta en X5
NET_ROBOT="${NET_ROBOT:-Franka FR3}"         # con el cable en C2

WS="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"

info() { echo -e "\033[1;36m[inicio]\033[0m $*"; }
ok()   { echo -e "\033[1;32m[inicio] OK:\033[0m $*"; }
warn() { echo -e "\033[1;33m[inicio] AVISO:\033[0m $*"; }
fail() { echo -e "\033[1;31m[inicio] ERROR:\033[0m $*"; exit 1; }
step() { echo; echo -e "\033[1m=== $* ===\033[0m"; }
manual() { echo -e "  \033[1;33m[ ]\033[0m $*"; }
pause() { read -r -p ">>> ${1:-Pulsa Enter cuando este hecho} (Ctrl+C para abortar) " || fail "Sin confirmacion"; }

open_url() {
  info "Abriendo $1"
  if command -v xdg-open >/dev/null; then xdg-open "$1" >/dev/null 2>&1 &
  else warn "No se puede abrir el navegador: entra tu en $1"; fi
}
net_up() { nmcli connection up "$1" >/dev/null; }

trap 'echo; fail "Interrumpido"' INT TERM

[ "$(id -u)" != 0 ] || fail "No lo ejecutes con sudo: pedira la contrasena cuando haga falta."
command -v nmcli >/dev/null || fail "No esta nmcli (NetworkManager)."

# --- 1. Comprobaciones del PC (antes de tocar nada) ---
step "1/6 Comprobaciones del PC"
missing=0
for n in "$NET_GENERIC" "$NET_ROBOT"; do
  nmcli -t -f NAME connection show | grep -qxF -- "$n" \
    || { warn "No existe el perfil de red '$n'"; missing=1; }
done
if [ $missing = 1 ]; then
  echo "Perfiles que hay en este PC:"; nmcli -t -f NAME,DEVICE connection show
  fail "Indica los nombres exactos con NET_GENERIC y NET_ROBOT (o editalos en este script)."
fi
ok "Estan los dos perfiles de red"
if [ "$(cat /sys/kernel/realtime 2>/dev/null)" = 1 ] || uname -v | grep -q PREEMPT_RT; then
  ok "Kernel de tiempo real ($(uname -r))"
else
  warn "El kernel $(uname -r) no es de tiempo real: reinicia y elige el kernel RT."
  pause "Pulsa Enter para seguir de todas formas"
fi
rt=$(ulimit -r)
if [ "$rt" = unlimited ] || [ "$rt" -ge 99 ] 2>/dev/null; then ok "ulimit -r = $rt"
else
  warn "ulimit -r = $rt (debe ser 99)."
  pause "Pulsa Enter para seguir de todas formas"
fi
# Con otro gobernador la frecuencia varia y el robot puede abortar (communication_constraints_violation)
slow_cpus() { cat /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor 2>/dev/null | grep -qvx performance; }
if slow_cpus; then
  info "Poniendo el procesador en modo 'performance' (pide contrasena de sudo)"
  echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor >/dev/null
fi
if slow_cpus; then
  warn "El procesador no esta en modo 'performance'."
  pause "Pulsa Enter para seguir de todas formas"
else ok "Procesador en modo performance"; fi
if [ -f "$WS/install/setup.bash" ]; then ok "Workspace compilado"
else warn "Workspace sin compilar: ejecuta $WS/scripts/compilar.sh antes de teleoperar."; fi

# --- 2. Fecha ---
step "2/6 Fecha y hora"
echo "Fecha del PC: $(date '+%Y-%m-%d %H:%M:%S')"
read -r -p ">>> Es correcta? [S/n] " answer || fail "Sin confirmacion"
if [[ "$answer" =~ ^[nN] ]]; then
  while true; do
    read -r -p ">>> Fecha y hora reales (AAAA-MM-DD HH:MM:SS): " new_date || fail "Sin fecha"
    if [[ "$new_date" =~ ^[0-9]{4}-[0-9]{2}-[0-9]{2}\ [0-9]{2}:[0-9]{2}:[0-9]{2}$ ]] \
       && date -d "$new_date" >/dev/null 2>&1; then
      sudo date --set "$new_date" && break
      warn "No se ha podido cambiar la fecha"
    else
      warn "Formato o fecha no validos"
    fi
  done
  ok "Fecha cambiada"
fi

# --- 3. Cables y encendido ---
step "3/6 Cables y encendido (manual)"
manual "Seta de emergencia en X3"
manual "Hombre muerto en X4"
manual "Controladora en X1"
manual "Cable ethernet en X5"
manual "Encender la controladora (a los ~30 s la luz parpadea en blanco)"
manual "Esperar a la luz azul (otros ~30 s)"
pause "Pulsa Enter cuando la luz este azul"

# --- 4. Desk por X5 ---
step "4/6 Desk por X5"
if net_up "$NET_GENERIC"; then ok "Perfil '$NET_GENERIC' activado"
else warn "No se pudo activar '$NET_GENERIC': revisa el cable y activalo a mano."; fi
open_url "https://robot.franka.de/desk"
manual "Entrar con la cuenta del laboratorio"
manual "En SETTINGS/NETWORK: IP = $ROBOT_IP y 'DHCP client' desactivado"
manual "Zona despejada y desbloquear los frenos"
manual "Activar FCI"
pause "Pulsa Enter cuando los frenos esten desbloqueados y FCI activo"

# --- 5. Cambio a C2 ---
step "5/6 Cable a C2"
manual "Pasar el cable ethernet de X5 a C2"
pause
while true; do
  info "Activando '$NET_ROBOT' y esperando al robot en $ROBOT_IP..."
  if net_up "$NET_ROBOT"; then
    found=0
    for _ in $(seq 1 20); do
      ping -c1 -W1 "$ROBOT_IP" >/dev/null 2>&1 && { found=1; break; }
      sleep 1
    done
    [ $found = 1 ] && break
    warn "El robot no responde en $ROBOT_IP"
  else
    warn "No se pudo activar '$NET_ROBOT'"
  fi
  pause "Revisa el cable en C2 y pulsa Enter para reintentar"
done
ok "El robot responde en $ROBOT_IP"

# --- 6. Desk por C2 ---
step "6/6 Desk por C2"
open_url "https://$ROBOT_IP/desk"
manual "Aceptar la conexion con el boton del circulo azul del robot"
manual "Volver a activar FCI (modo Execution)"
pause "Pulsa Enter cuando FCI este activo"

echo
echo -e "\033[1;32m=== Puesta en marcha terminada ===\033[0m"
echo "Cierra Firefox (carga el PC y afecta al control) y lanza:"
echo "  $WS/scripts/lanzar_teleop_omni.sh"
