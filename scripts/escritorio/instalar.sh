#!/usr/bin/env bash
# PC DEL ROBOT: pone en el escritorio los iconos de puesta en marcha y teleoperacion.
#   ~/fr3_omni_ws/scripts/escritorio/instalar.sh
set -e
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
DESK="$(xdg-user-dir DESKTOP)"
for f in "$HERE"/*.desktop; do
  out="$DESK/$(basename "$f")"
  # El icono necesita la ruta completa
  sed "s|^Icon=|Icon=$HERE/|" "$f" > "$out"
  chmod +x "$out"
  gio set "$out" metadata::trusted true 2>/dev/null || echo "Clic derecho en $(basename "$out") y 'Permitir lanzar'"
  echo "Instalado: $out"
done
