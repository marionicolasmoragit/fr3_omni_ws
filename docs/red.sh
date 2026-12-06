#!/bin/bash
# Crea y activa la red por cable entre el portátil y el PC del robot (ver red.md).
#   ./red.sh portatil up|down|borrar|estado          (interfaz por defecto: enp3s0)
#   ./red.sh lab up|down|borrar|estado INTERFAZ      (PC del robot: la del cable al portátil, NUNCA la del robot)
set -euo pipefail
IP_RED_ROBOT=192.168.50.4     # la de este PC en la red del robot
rol=${1:-}; acc=${2:-}
case "$rol" in
  portatil) IFAZ=${3:-enp3s0}; MI=192.168.10.1; OTRO=192.168.10.2; PERFIL=${NET_ROS2:-ros-link} ;;
  lab)      IFAZ=${3:-};       MI=192.168.10.2; OTRO=192.168.10.1; PERFIL=${NET_ROS2:-Conexion ROS2} ;;
  *) sed -n '2,4p' "$0"; exit 1 ;;
esac
[ -n "$IFAZ" ] || { echo "Falta la INTERFAZ. Interfaces:"; ip -br addr; exit 1; }
ip link show "$IFAZ" >/dev/null 2>&1 || { echo "No existe la interfaz $IFAZ:"; ip -br addr; exit 1; }
# Protección: no tocar la conexión con el robot
if ip -4 -br addr show "$IFAZ" | grep -qF "$IP_RED_ROBOT"; then
  echo "ABORTO: $IFAZ tiene $IP_RED_ROBOT (es la conexión con el ROBOT). No se toca."; exit 1
fi
ufw_activo() { command -v ufw >/dev/null && systemctl is-active --quiet ufw; }
existe() { nmcli -t -f NAME connection show | grep -qxF -- "$PERFIL"; }

estado() {
  echo "== IP";    ip -br addr show "$IFAZ"
  echo "== Ruta multicast"; ip route get 239.255.0.1 || true
  echo "== Ping a $OTRO";   ping -c 3 -W 1 "$OTRO" || echo "SIN RESPUESTA de $OTRO"
}

case "$acc" in
  up)
    if existe; then sudo nmcli connection modify "$PERFIL" connection.interface-name "$IFAZ"
    else sudo nmcli connection add type ethernet ifname "$IFAZ" con-name "$PERFIL" \
           ipv4.method manual ipv4.addresses "$MI/24" ipv6.method disabled \
           connection.autoconnect-priority 10
    fi
    sudo nmcli connection up "$PERFIL"
    sudo ip route replace 224.0.0.0/4 dev "$IFAZ"
    if ufw_activo; then sudo ufw allow from "$OTRO"; fi
    estado ;;
  down|borrar)
    sudo ip route del 224.0.0.0/4 dev "$IFAZ" 2>/dev/null || true
    if [ "$acc" = down ]; then sudo nmcli connection down "$PERFIL" || true
    else
      sudo nmcli connection delete "$PERFIL" || true
      if ufw_activo; then sudo ufw delete allow from "$OTRO" || true; fi
    fi
    ip -br addr ;;
  estado) estado ;;
  *) sed -n '2,4p' "$0"; exit 1 ;;
esac
