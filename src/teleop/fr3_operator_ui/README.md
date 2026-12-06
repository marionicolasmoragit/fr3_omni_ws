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
1. PC del robot: `puesta_en_marcha.sh` y `lanzar_teleop_omni.sh`.
2. Portátil: `scripts/lanzar_omni.sh --interfaz`.
3. Cuando todo esté en verde, el operador mantiene pulsado **«Activar control»** 1 s (sustituye a
   `ros2 service call /teleop_gate/enable ...`).
4. Para terminar: **«Pausar robot»**, barra espaciadora o Esc, y Ctrl+C en la terminal. Cerrar solo la
   ventana no detiene la teleoperación.

El manejo del robot está en [`docs/uso.md`](../../../docs/uso.md).

Modo demostración, sin robot ni Omni (dentro del contenedor, con permiso de pantalla):

```bash
ros2 run fr3_operator_ui operator_ui --demo
```

Se simula todo con el teclado. **C**: botón delantero del mando. **G**: pinza. **F** (mantener): fuerza
de contacto. **K**: cortar la conexión.

## Qué hace y qué no

| Elemento | De dónde sale |
|---|---|
| Recuadro de estado | `/teleop/status` (gate) + estado de `omni_teleop` (leído de `/rosout`) |
| Activar / Pausar | servicio `/teleop_gate/enable` (el mismo que se usa a mano) |
| Poner a cero la fuerza | servicio `/wrench_feedback/zero_bias` (solo con el robot en pausa) |
| Fuerza de contacto | `/teleop/contact_wrench` (N, sin escalar) y límite `force_limit_n` del gate |
| Pinza | `/franka_gripper/joint_states` |
| Botón delantero | `/arm/front` |
| Mando conectado | frecuencia de pose que indica `omni_teleop` en `/rosout`; si no está en marcha, publicadores de `/arm/measured_cp` (no se suscribe al driver) |
| Programa del mando | publicadores de `/teleop/target_pose_raw` |
| Control del brazo | suscriptores de `/target_pose` (CRISP) |
| Zona de trabajo | `workspace_min/max` leídos de los parámetros de `teleop_gate` |

- **No publica en ningún topic de control.** Solo llama a los dos servicios de arriba.
- «Activar» hay que **mantenerlo pulsado 1 s** para evitar activaciones sin querer. Está bloqueado
  si falta algo crítico, si el botón delantero del mando está pulsado o tras perder la posición o la fuerza (avisar al técnico).
- «Pausar» actúa al pulsar y también con la **barra espaciadora** o **Esc**, aunque haya una ventana
  abierta (la ventana se cierra). Las teclas solo funcionan si la interfaz es la aplicación activa.
  Si el servicio no responde, la interfaz pide usar la seta.
- Si la interfaz se cuelga o se mata a la fuerza, **el gate sigue armado**: el robot solo se mueve
  con el botón delantero pulsado.
- **No sustituye a la seta de emergencia.** Lo recuerda el pie de la ventana.
- Cada sesión deja un historial con hora en `log/operador/` del repositorio.

## Ajustes

La zona de trabajo y el límite de fuerza se leen del gate. Los parámetros `force_limit_n` y
`workspace_min/max` del nodo `operator_ui` solo se usan si no se pueden leer. `gripper_open_width_m` es la
apertura con la que se decide si la pinza está abierta. Los nombres de los topics también son parámetros.

El texto de `/rosout` de `omni_teleop` se interpreta en `model.py` (`parse_omni_log` y `parse_omni_health`):
si se cambian esos mensajes en el nodo, hay que cambiarlos también ahí.
