# fr3_teleop_support

Nodos del **PC del robot** (Humble) que conectan la teleoperación con el controlador de impedancia
[CRISP](https://github.com/utiasDSL/crisp_controllers), sin modificarlo. Los arranca
`scripts/lanzar_teleop_omni.sh` con `teleop_support.launch.py`.

| Nodo | Qué hace |
|---|---|
| `teleop_gate` | revisa y limita cada orden antes de que llegue a CRISP |
| `wrench_feedback` | prepara la fuerza del robot para el gate y para el Omni |
| `gripper_button` | abre y cierra la pinza |

La lógica del gate y de la fuerza está en `fr3_teleop_support/safety.py`, sin ROS, para poder probarla sin
robot. Los parámetros de los tres nodos están en [`config/support_nodes.yaml`](config/support_nodes.yaml) y
los del controlador, en [`config/controllers_crisp.yaml`](../../../config/controllers_crisp.yaml), en la raíz.
Las conexiones entre nodos, en [`docs/arquitectura.md`](../../../docs/arquitectura.md).

## `teleop_gate`

Todo lo que pide el portátil pasa por él. Arranca **desarmado** y no envía nada a CRISP hasta la primera vez
que se arma con `/teleop_gate/enable`. Los estados están explicados en [`docs/uso.md`](../../../docs/uso.md).

Para armar necesita una pose reciente, dentro de la caja de trabajo, y la medida de fuerza.

| Protección | Parámetro | Efecto |
|---|---|---|
| Caja de trabajo | `workspace_min/max` | la punta no sale de ella; no se puede armar desde fuera |
| Velocidad | `max_lin_speed`, `max_ang_speed` | el objetivo avanza sin saltos |
| Adelanto | `max_lead_lin_m`, `max_lead_ang_deg` | el objetivo no se aleja de la pose real: acota la fuerza |
| Inclinación | `max_tilt_deg` | respecto a la orientación al armar; a 180° está desactivada |
| Órdenes cortadas | `input_timeout_s` | mantiene la pose; continúa solo cuando vuelven |
| Pose o fuerza caducadas | `measured_timeout_s`, `wrench_timeout_s` | pasa a `FAULT` |
| Fuerza excesiva | `force_limit_n` | pasa a `FAULT` y deja de empujar |
| Datos no válidos | `check_frame` | rechaza otros marcos, valores no finitos y cuaterniones nulos |

`ee_frame` debe ser igual a `end_effector_frame` de CRISP, o el robot daría un salto al armar. Si se cambia el
TCP, hay que cambiarlo en los dos.

## `wrench_feedback`

Parte de la fuerza externa que **estima** el FR3 con sus sensores de par:

1. resta el sesgo medido con `/wrench_feedback/zero_bias` (el lanzador lo hace al arrancar);
2. filtra el ruido (`lpf_cutoff_hz`);
3. publica la fuerza física en `/teleop/contact_wrench`, para el gate y la interfaz;
4. publica en `/teleop/haptic_wrench` la del Omni: descarta lo menor que `haptic_deadband_n`, multiplica por
   `haptic_scale` y limita a `haptic_max_force_n`.

Si dejan de llegar datos, envía cero al Omni y el gate pasa a fallo. El sentido de la fuerza se ajusta en
`omni_teleop.yaml`; aquí `haptic_sign` se deja en `1.0`.

## `gripper_button`

Cada orden en `/teleop/gripper_toggle`, que envía `omni_teleop` al pulsar `back`, alterna abrir y cerrar.

- Solo actúa con el gate armado; si no, descarta la orden.
- Ignora órdenes mientras la pinza se mueve, y abandona las que no responden en unos segundos.
- Un movimiento ya iniciado termina aunque se desarme.

## Controlador

`config/controllers_crisp.yaml` define la rigidez de CRISP (`k_pos_*`, `k_rot_*`). Más rigidez sigue mejor las
órdenes y empuja más fuerte. Con el gate en marcha, la fuerza máxima es aproximadamente **rigidez × adelanto**:
1000 N/m × 0.02 m = 20 N, y 20 Nm/rad × 10° ≈ 3.5 Nm.

## Lo que no cubre

- No sustituye a la **seta** ni a las protecciones del robot.
- Son nodos Python, fuera del bucle de control de 1 kHz. Si el gate se cuelga, CRISP sigue yendo al último
  objetivo, y solo limitan la fuerza la rigidez y el recorte de error (`error_clip`).
- La caja vigila la **punta**, no el codo ni el resto del brazo.
- No hay límites articulares propios: si una articulación llega a su tope, para el robot.
- Con una herramienta distinta de la pinza hay que configurar su carga y su TCP, o la fuerza será errónea.

## Pruebas

```bash
cd ~/fr3_omni_ws/src/teleop/fr3_teleop_support && python3 -m pytest -q test
```
