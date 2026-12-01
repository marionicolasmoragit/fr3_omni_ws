# fr3_operator_ui — Interfaz del operador

Ventana para la persona que teleopera el FR3 con el Omni desde detrás de la cristalera
(personal sanitario, sin formación en robótica). Muestra en lenguaje llano si el robot está en
pausa, activo, siguiendo la mano o detenido por seguridad. Permite activar y pausar el control.

![El robot sigue la mano del operador](docs/siguiendo.png)

| Estado | Color del recuadro |
|---|---|
| Esperando al robot / sistema no preparado | gris |
| Robot en pausa ([captura](docs/pausa.png)) | azul |
| Control activo, robot quieto | turquesa |
| El robot sigue su mano | verde |
| Parada de seguridad ([captura](docs/parada_fuerza.png)) | rojo |
| Conexión perdida | naranja |

## Arrancar

Corre en el **portátil**, dentro del contenedor del Omni; no hace falta en el PC del robot.

Compilar (una vez, dentro del contenedor, desde `/alumno/Phantom/fr3_omni_ws`):

```bash
source /opt/ros/jazzy/setup.bash && source /teleoperacion/phantom/install/setup.bash
colcon build --packages-select omni_teleop fr3_operator_ui --symlink-install
(cd src/teleop/fr3_operator_ui && python3 -m pytest -q test)      # pruebas de la lógica
```

Usar, desde una terminal normal del portátil:

```bash
scripts/lanzar_omni.sh --interfaz                # teleoperación e interfaz
scripts/lanzar_omni.sh --interfaz --fullscreen   # a pantalla completa
```

Orden de uso:
1. PC del robot: `puesta_en_marcha.sh` y `lanzar_teleop_omni.sh`. El vigilante sigue funcionando.
2. Portátil: `scripts/lanzar_omni.sh --interfaz`.
3. Cuando todo esté en verde, el operador mantiene pulsado **«Activar control»** 1 s (sustituye a
   `ros2 service call /teleop_gate/enable ...`).
4. Para terminar: **«Pausar robot»**, barra espaciadora o Esc, y Ctrl+C en la terminal.

Modo demostración, sin robot ni Omni (dentro del contenedor, con permiso de pantalla):

```bash
ros2 run fr3_operator_ui operator_ui --demo
```

Se simula todo con el teclado. **C**: botón delantero del mando. **G**: pinza. **M**: precisión.
**F** (mantener): fuerza de contacto. **K**: cortar la conexión.

## Qué hace y qué no

| Elemento | De dónde sale |
|---|---|
| Recuadro de estado | `/teleop/status` (gate) + estado de `omni_teleop` (leído de `/rosout`) |
| Activar / Pausar | servicio `/teleop_gate/enable` (lo mismo que se hacía a mano) |
| Poner a cero la fuerza | servicio `/wrench_feedback/zero_bias` (solo con el robot en pausa) |
| Fuerza de contacto | `/teleop/contact_wrench` (N, sin escalar) y límite `force_limit_n` del gate |
| Pinza | `/franka_gripper/joint_states` |
| Botón delantero | `/arm/front` |
| Precisión fina / amplia | log de `omni_teleop` en `/rosout` (`[HOLD] [FINO] ...`, `Modo GRUESO: ...`) |
| Mando conectado | frecuencia de pose que indica `omni_teleop` en `/rosout`; si no está en marcha, publicadores de `/arm/measured_cp` (no se suscribe al driver) |
| Programa del mando | publicadores de `/teleop/target_pose_raw` |
| Control del brazo | suscriptores de `/target_pose` (CRISP) |
| Zona de trabajo | `workspace_min/max` leídos de los parámetros de `teleop_gate` |

- **No publica en ningún topic de control.** Solo llama a los dos servicios de arriba.
- **No modifica** `omni_teleop` ni `fr3_teleop_support`.
- «Activar» hay que **mantenerlo pulsado 1 s** para evitar activaciones sin querer. Está bloqueado
  si falta algo crítico, si el botón delantero del mando está pulsado (el README de `omni_teleop`
  pide soltarlo antes de armar) o tras perder la posición o la fuerza (avisar al técnico).
- «Pausar» actúa al pulsar y también con la **barra espaciadora** o **Esc**, aunque haya una ventana
  abierta (la ventana se cierra). Las teclas solo funcionan si la interfaz es la aplicación activa.
  Si el servicio no responde, la interfaz pide usar la seta.
- Si la interfaz se cuelga o se mata a la fuerza, **el gate sigue armado**: el robot solo se mueve
  con el botón delantero pulsado.
- **No sustituye a la seta de emergencia.** Lo recuerda el pie de la ventana.
- Cada sesión deja un historial con hora en `log/operador/` del repositorio.

## Ajustes

Parámetros ROS del nodo `operator_ui` (con `--ros-args -p nombre:=valor`):
`fine_position_scale` (0.3) y `position_scale` (1.0), que deben coincidir con `omni_teleop.yaml`
para el texto «su mano mueve el robot al 30 %». `force_limit_n`, `workspace_min/max` y
`gripper_open_width_m` se usan solo si no se pueden leer del gate. Los nombres de los topics
también son parámetros.

## Pendiente de comprobar con el robot real

- Que `/rosout` de `omni_teleop` llegue a la interfaz: si no llega, el modo de precisión sale como
  «—» y el movimiento se deduce del botón delantero.
- Que `/franka_gripper/joint_states` y la lectura de parámetros del gate (Humble → Jazzy)
  lleguen al portátil.
- Que «botón delantero» y «botón trasero» correspondan a `/arm/front` y `/arm/back` en vuestro
  lápiz; si no, cambiar los textos.
