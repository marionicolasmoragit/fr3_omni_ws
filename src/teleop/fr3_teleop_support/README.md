# fr3_teleop_support

Nodos de apoyo para teleoperar un FR3 con el controlador de impedancia **CRISP**
(`crisp_controllers/CartesianController`) sin modificar su código.

```
Omni → [nodo teleop] → /teleop/target_pose_raw → [teleop_gate] → CRISP → FR3
                                                     ↑   │
                       TF (pose medida) ─────────────┘   └→ /teleop/measured_pose, /teleop/status
FR3 → external_wrench → [wrench_feedback] → /teleop/contact_wrench (física, N) ─→ teleop_gate
                                          → /teleop/haptic_wrench  (escalada)  ─→ nodo teleop / Omni
```

## Estado real de este paquete

- La lógica de seguridad (`safety.py`) tiene 26 pruebas unitarias que pasan.
- Los nodos se han comprobado con **stubs** de ROS (nombres, flujo y publicaciones), **no con ROS real**.
- **Nada se ha compilado contra CRISP ni probado con el robot.** Todos los parámetros son de arranque prudente.

## 1. Instalar CRISP (una vez)

Requiere internet. Si el PC del laboratorio no la tiene, hazlo en un contenedor Humble
en otro equipo y llévate el resultado.

```bash
cd ~/jenga_ws/src
git clone https://github.com/utiasDSL/crisp_controllers.git     # si falla: learnsyslab/crisp_controllers
cd ~/jenga_ws
source /opt/ros/humble/setup.bash
rosdep update
rosdep install -q --from-paths src/crisp_controllers --ignore-src -y   # instala Pinocchio, etc. (usa sudo)
colcon build --packages-select crisp_controllers
```

## 2. Instalar este paquete

```bash
cp -r fr3_teleop_support ~/jenga_ws/src/
cd ~/jenga_ws
colcon build --packages-select fr3_teleop_support --symlink-install
source install/setup.bash
python3 -m unittest discover -s src/fr3_teleop_support/test -v     # 26 pruebas, deben pasar
```

## 3. Registrar el controlador

Copia los dos bloques de `config/crisp_fr3_teleop.yaml` en el YAML de controladores que cargue el
`controller_manager` de vuestro bringup. Antes comprueba:

```bash
ros2 node list | grep robot_state_publisher      # CRISP pide el URDF a este nodo
ros2 run tf2_ros tf2_echo fr3_link0 fr3_hand_tcp  # ambos marcos deben existir
```

Si los nombres de marcos son otros, cámbialos en los dos YAML:
`ee_frame` (gate) **debe ser igual** a `end_effector_frame` (CRISP).

## 4. Arranque (orden)

1. Robot: FCI activo, kernel RT, `ulimit -r` = 99. Lanza el bringup **sin controlador de movimiento**
   (`franka.launch.py` o el vuestro).
2. Controlador: `ros2 run controller_manager spawner cartesian_impedance_controller`
3. Nodos de apoyo: `ros2 launch fr3_teleop_support teleop_support.launch.py` (gate, fuerza y botón de la pinza)
4. Quita el sesgo de la fuerza (robot quieto, sonda sin tocar nada):
   `ros2 service call /wrench_feedback/zero_bias std_srvs/srv/Trigger`
5. Comprueba: `ros2 topic echo /teleop/status`, `ros2 topic hz /teleop/contact_wrench`.
6. Arma el gate: `ros2 service call /teleop_gate/enable std_srvs/srv/SetBool "{data: true}"`
7. Desarmar: `... "{data: false}"` (el robot mantiene la pose actual).

## Pinza (`gripper_button`)

Cada orden en `/teleop/gripper_toggle` alterna abrir y cerrar la pinza Franka. La envía `omni_teleop`
al soltar el botón `back` del Omni (salvo cuando se usa junto al clutch para cambiar de modo).
Solo actúa con el gate armado y necesita el nodo `franka_gripper` (bringup con `load_gripper:=true`).
Parámetros en `config/support_nodes.yaml`.

## Qué hace cada protección

| Protección | Dónde | Efecto |
|---|---|---|
| Arranca desarmado | gate | no publica nada hasta `enable` |
| Marco y cuaternión válidos | gate | rechaza poses con otro `frame_id`, NaN o cuaterniones nulos |
| Caja de trabajo | gate | recorta la posición objetivo; no arma si la pose actual está fuera |
| Límite de inclinación | gate | respecto a la orientación al armar |
| Límite de velocidad | gate | el objetivo nunca salta, avanza a `max_lin_speed` / `max_ang_speed` |
| Límite de adelanto | gate | el objetivo no se aleja más de `max_lead_*` de la pose medida (acota la fuerza) |
| Vigilante de entrada | gate | sin mensajes `input_timeout_s` → mantiene la pose medida; al volver, continúa desde ahí |
| Pose medida caducada | gate | desarma |
| Límite de fuerza | gate | si `contact_wrench` supera `force_limit_n` o caduca, desarma y relaja |
| Fuerza caducada al háptico | feedback | publica ceros, nunca repite la última fuerza |

## Qué NO cubre (límites honestos)

- No sustituye a la **seta de emergencia** ni a las protecciones del propio robot.
- El gate y el feedback son nodos Python **fuera del lazo de 1 kHz**. Si el proceso se cuelga, el controlador
  sigue persiguiendo el último objetivo; lo que acota la fuerza en ese caso son la **rigidez y el recorte
  de error** de CRISP (fuerza máx. ≈ rigidez × recorte). Un vigilante dentro del propio controlador es el
  siguiente paso si hace falta más garantía.
- La fuerza es una **estimación** de los sensores de par del FR3. Configura carga (`SetLoad`), TCP y umbrales
  de colisión antes de tocar nada.
- Los valores por defecto no están validados en vuestro robot. Todo con **fantoma**, nunca con personas
  sin aprobación ética y análisis de riesgos.

## Contrato con el equipo del Omni

| Topic | Tipo | Sentido | Notas |
|---|---|---|---|
| `/teleop/target_pose_raw` | `PoseStamped` | teleop → gate | `frame_id` = `base_frame`; acepta publicador reliable o best_effort; cuaterniones normalizados |
| `/teleop/measured_pose` | `PoseStamped` | gate → teleop | pose del efector; úsala para calcular el objetivo al soltar el embrague |
| `/teleop/haptic_wrench` | `WrenchStamped` | feedback → teleop | fuerza ya filtrada, escalada y saturada para el Omni (par = 0) |
| `/teleop/contact_wrench` | `WrenchStamped` | feedback → gate | fuerza física en N, solo para el vigilante |
| `/teleop/status` | `String` | gate → todos | `DISARMED`, `WAITING_INPUT`, `TRACKING`, `HOLD_TIMEOUT`, `FAULT:<motivo>` |

Un solo publicador por topic hacia CRISP: **no publiques a mano en `<controlador>/target_pose`**.
CRISP ignora los mensajes si detecta más de un publicador.
