# omni_teleop: Geomagic Touch/Omni → Franka FR3 (ROS 2)

Teleoperación cartesiana con clutch (indexing) y realimentación háptica de 3 DOF.
**Distros:** el PC del robot va con **Humble**. El lado del Omni puede ser **Jazzy** (el contenedor
actual del driver `sensable_phantom`) o Humble: el contrato son solo topics y mensajes estándar
(`PoseStamped`, `WrenchStamped`, `String`), idénticos en ambas. El paquete no usa nada específico de
una distro, pero **solo he comprobado que no depende de Humble; no lo he ejecutado en Jazzy**: dalo por
no verificado hasta tu primer `colcon build` y `pytest`.

El nodo corre en el **dominio 10** (contenedor del Omni). Publica la pose objetivo
hacia `teleop_gate` (dominio 20) a través de `domain_bridge`.
**No arma el gate nunca.**

```
omni_teleop/
├── omni_teleop/
│   ├── teleop_core.py       # lógica pura (sin ROS): mapeo, clutch, timeouts, rampas, rotaciones
│   ├── msg_adapters.py      # conversión de mensajes (tipos del driver configurables)
│   ├── teleop_node.py       # nodo ROS 2 `omni_teleop`
│   ├── fake_omni.py         # simulador del driver del Omni
│   └── fake_robot_side.py   # simulador del lado robot (SOLO banco, sin bridge)
├── config/omni_teleop.yaml
├── config/domain_bridge_teleop.yaml
├── launch/omni_teleop.launch.py
└── test/test_teleop_core.py
```

## 1. Dependencias y compilación (dentro del Docker del Omni)

Todo con `$ROS_DISTRO` (`jazzy` en el contenedor del driver; comprueba con `echo $ROS_DISTRO`):

```bash
sudo apt update
sudo apt install -y python3-numpy python3-pytest python3-colcon-common-extensions \
                    ros-$ROS_DISTRO-domain-bridge
# (no hace falta nada de pip)

mkdir -p ~/ros2_ws/src && cp -r omni_teleop_v2 ~/ros2_ws/src/
cd ~/ros2_ws
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --packages-select omni_teleop_v2 --symlink-install
source install/setup.bash

# tests de la lógica pura
colcon test --packages-select omni_teleop_v2 && colcon test-result --verbose
# o directamente:  cd src/omni_teleop_v2 && python3 -m pytest -q test/
```

Si `colcon build` avisa de `script_dir` o de `setup.py develop` deprecados (setuptools reciente), son
avisos; si fuese un error, pégalo y se ajusta `setup.cfg`.

Para el contenedor:
- `--network host`, para que el descubrimiento DDS llegue al PC del robot.
- `ROS_DOMAIN_ID=10`.
- `ROS_LOCALHOST_ONLY` sin definir o a 0.
- Si el driver corre en **otro contenedor** distinto del de `omni_teleop`: añade `--ipc host` a ambos
  (con Fast DDS, sin IPC compartido el descubrimiento funciona pero los datos no fluyen).

### Mezcla de distros (Jazzy en el Omni, Humble en el robot)

- Usa el **mismo `RMW_IMPLEMENTATION`** en los dos PCs (`echo $RMW_IMPLEMENTATION`; fíjalo igual
  en ambos si no está definido). Es la causa más habitual de «se ven pero no llegan datos».
- Instala el bridge de la distro donde lo ejecutes (`ros-$ROS_DISTRO-domain-bridge`); el YAML es el mismo.
- Si el bridge corre en el PC del robot, se usa el de Humble; si corre en el del Omni, el de Jazzy.
  Una sola instancia en total.

## 2. Orden de arranque

1. **PC robot (dominio 20):** franka_hardware, CRISP, `teleop_gate` (desarmado) y `wrench_feedback`.
2. **Bridge (una sola instancia, recomendado en el PC del Omni, para no cargar el PC RT):**
   ```bash
   ros2 run domain_bridge domain_bridge \
     $(ros2 pkg prefix omni_teleop_v2)/share/omni_teleop_v2/config/domain_bridge_teleop.yaml
   ```
3. **Omni:** el driver `sensable_phantom` y después
   `ros2 launch omni_teleop_v2 omni_teleop.launch.py`.
4. Revisa el log. Tiene que verse `Estado: HOLD`, con objetivo a unos 200 Hz y 0 rechazados.
5. **Operador:** con el clutch suelto, arma el gate a mano:
   `ros2 service call /teleop_gate/enable std_srvs/srv/SetBool "{data: true}"` (en el dominio 20).
6. Para enganchar: suelta el clutch y vuelve a pulsarlo. Tras arrancar o tras cualquier fallo, el nodo exige ver el clutch suelto antes de enganchar.

Para parar: suelta el clutch, desarma el gate y haz Ctrl-C en el nodo. Al cerrar, el nodo envía 10 ceros de fuerza al Omni.

## 3. Comportamiento del nodo y decisiones de seguridad

| Situación | Qué hace el nodo |
|---|---|
| Faltan datos frescos (Omni ≤ 50 ms y `measured_pose` ≤ 0.3 s) | `WAIT_DATA`: **no publica objetivo** (el gate mantiene la pose) y fuerza = 0 |
| Vuelven los datos | `HOLD` con objetivo = **pose medida** (adelanto cero). Para enganchar hay que soltar y volver a pulsar |
| Clutch pulsado (flanco) | Indexa `p_omni0`; `p_robot0` = último objetivo si está a ≤ 2 cm y 10° de `measured_pose`, si no `measured_pose`. Pasa a `ENGAGED` |
| Gate no armado (`DISARMED`, `FAULT`) | En `HOLD` el objetivo **sigue a la pose medida**. Se puede enganchar para probar |
| El gate se arma o se desarma | `HOLD` en la pose medida; hay que soltar y volver a pulsar |
| Sin `/teleop/status` en 0.5 s | `HOLD` en la pose medida; no se puede enganchar |
| Clutch suelto (gate armado) | `HOLD` manteniendo **exactamente** el último objetivo publicado |
| `measured_pose` salta > 5 cm o > 20° entre mensajes | Aviso, `HOLD` en la pose medida y re-indexado obligatorio |
| Objetivo a > 5 cm o > 20° de la pose medida (gate desarmado, robot bloqueado…) | Igual que el caso anterior. Así se evita que, al armar el gate, el robot se arrastre hacia un objetivo lejano |
| NaN/inf, cuaternión de norma ~0, posición del Omni > 0.5 m (típico de mm sin escalar) | Dato rechazado (cuenta como dato no recibido) |
| Más de un publicador en `/teleop/target_pose_raw` | Deja de publicar objetivo y fuerza hasta reiniciar (se comprueba cada 1 s) |
| Fuerza | Se envía solo en `ENGAGED` y con wrench ≤ 0.2 s. Saturada a 1.5 N. La subida está limitada a 5 N/s y la bajada es instantánea |
| Cambio de parámetros en caliente | Se rechaza. Hay que reiniciar el nodo |

Además, el objetivo publicado pasa por un limitador local de 0.10 m/s y 0.5 rad/s, igual que el del gate. Es la primera barrera; el gate es la segunda.
- Los timeouts usan la **hora de llegada** (reloj monótono) y no los stamps, porque los relojes de los dos PCs pueden no estar sincronizados.
- Cuando el nodo arranca y hay datos frescos, publica la pose medida como objetivo aunque no se haya pulsado el clutch. Es decir, mantiene la pose actual.
- Al enganchar se parte del último objetivo si está cerca de la pose medida: no se acumula deriva y se conserva la fuerza de contacto. Al armar el gate, suelta el clutch antes: si está pulsado, el nodo puede tardar hasta ~0.1 s en desengancharse.

## 4. Banco de pruebas (sin robot, sin bridge, un solo PC)

```bash
# Terminal 1. El robot simulado tiene una pared virtual en z = 0.28 m.
ros2 launch omni_teleop_v2 omni_teleop.launch.py use_fake_omni:=true use_fake_robot:=true
```
```bash
# Terminal 2: comprobaciones
ros2 topic hz   /teleop/target_pose_raw          # ~200 Hz (en HOLD y en ENGAGED)
ros2 topic info -v /teleop/target_pose_raw       # Publisher count: 1, RELIABLE, KEEP_LAST(1)
ros2 topic echo /teleop/target_pose_raw          # x,y siguen el círculo solo con el botón pulsado
ros2 topic echo /omni_teleop/force_preview       # fuerza calculada (sin la puerta del clutch)
ros2 topic hz   /arm/measured_cp                 # ~200 Hz desde fake_omni
ros2 topic echo /arm/button1                     # 6 s pulsado / 3 s suelto
```
Prueba de timeouts: el objetivo debe dejar de publicarse durante cada corte y hay que re-pulsar para volver a enganchar. Para lanzarla, para el fake del launch y arranca otro con cortes:
```bash
ros2 run omni_teleop_v2 fake_omni --ros-args \
  --params-file $(ros2 pkg prefix omni_teleop_v2)/share/omni_teleop_v2/config/omni_teleop.yaml \
  -p dropout_every_s:=5.0 -p dropout_len_s:=0.2
```
`fake_omni` comprueba dos cosas en el log:
- Que no llega fuerza ≠ 0 con el botón suelto.
- Que no hay otro publicador de pose del Omni. Si lo hay, se para solo.

Para probar fuerza en el banco, pon `force_output_enabled: true` en el YAML.

> `fake_robot_side` publica en los mismos topics que el bridge: **no lo uses nunca con el bridge en marcha**. Si detecta otro publicador, se detiene.

## 5. Verificación con el Omni real, todavía sin robot

0. `source /opt/ros/$ROS_DISTRO/setup.bash` y `source install/setup.bash` en cada terminal.
1. `ros2 topic list -t` y `ros2 topic echo --once` sobre la pose, el botón y la fuerza. Ajusta el YAML con lo que veas.
2. Lanza con `use_fake_robot:=true` (sin bridge). Comprueba:
   - Que no hay rechazos en el log de 5 s. Si se rechaza por «implausible», el driver da mm: pon `units_scale: 0.001`.
   - Que el clutch pasa a `ENGAGED` y a `HOLD`.
   - Los **ejes**: con el clutch pulsado, mueve el stylus unos 4 cm hacia donde quieres que vaya el robot, por ejemplo «hacia delante». En `echo /teleop/target_pose_raw` debe cambiar el eje correcto de `fr3_link0`, con el signo correcto y 1.2 cm (escala 0.3). Repite en los tres ejes. Si no cuadra, corrige `omni_to_base_*`. El código rechaza matrices con det = −1, porque harían que el robot se moviera en espejo.

## 6. Cómo comprobar el signo de la fuerza sin riesgo

Criterio: si el robot empuja hacia abajo sobre el fantoma, el fantoma empuja al robot hacia arriba. El operador debe notar que el stylus se va **en la dirección del Omni que mueve el robot hacia arriba**, de modo que resiste seguir bajando.

1. Pon `force_output_enabled: false` (valor por defecto). El nodo no envía nada al Omni.
2. Robot encendido con CRISP sosteniéndolo, bridge en marcha y **gate DESARMADO**. Quita el fantoma de debajo.
3. Abre dos terminales: `ros2 topic echo /teleop/haptic_wrench` y `ros2 topic echo /omni_teleop/force_preview`.
4. Empuja suavemente a mano el efector **hacia arriba (+z de fr3_link0)**, con unos 5–8 N. La zona muerta y la escala 0.1 hacen que salgan unos 0.3–0.8 N. Puede saltar el vigilante de 10 N: con el gate desarmado no pasa nada.
5. `force_preview` debe apuntar en la dirección del Omni que, según el punto 5 de la sección anterior, mueve el robot hacia +z. Si apunta al revés, pon `haptic_sign: -1.0` (siempre con decimal). Repite el empuje en ±x y ±y.
6. Siguiente paso: `force_output_enabled: true` y `max_force_to_omni_n: 0.3`. Con el gate todavía desarmado, sujeta el stylus con firmeza, pulsa el clutch y repite el empuje: debes notarlo en el sentido correcto. Después sube a 0.8 y por último a 1.5 N. El Touch da unos 0.88 N en continuo; por encima de eso, la fuerza es solo pico.

## 7. Checklist de seguridad antes de tocar el robot (y antes de una persona)

- [ ] Hay una segunda persona con la **seta de emergencia** en la mano.
- [ ] El banco de pruebas (sección 4) pasa y `pytest` pasa.
- [ ] En el dominio 20, `ros2 topic info -v /teleop/target_pose_raw` muestra **1 publicador (el bridge)**.
- [ ] Ejes, unidades y botón verificados (sección 5). La escala de partida es baja (`position_scale: 0.3`).
- [ ] Con el gate **armado** y en aire libre, al soltar el clutch el objetivo se congela. Con el gate **desarmado**, al soltarlo el objetivo vuelve a la pose medida y la sigue (es lo correcto).
- [ ] Signo de la fuerza verificado con la salida de fuerza apagada (sección 6).
- [ ] Con el gate armado y en aire libre:
  - `kill -9` del nodo: el robot se queda quieto (timeout del gate).
  - Parar el bridge: mismo resultado.
  - Desenchufar el USB del Omni: el log muestra «Datos no frescos» y el robot se queda quieto.
- [ ] Verificado qué hace el driver del Omni si dejan de llegar fuerzas, ante un `kill -9`, que no envía ceros (sección 8, riesgo 1).
- [ ] Caja de trabajo del gate revisada para la posición real del fantoma o de la camilla.
- [ ] Pruebas: primero contacto con el **fantoma**, y solo después con una persona.

## 8. SUPUESTOS y COSAS A VERIFICAR (de más a menos riesgo)

1. **Qué hace el driver si dejan de llegar mensajes de fuerza.** Si mantiene la última fuerza, un cuelgue o un `kill -9` del nodo la dejaría aplicada. Como mucho serían 1.5 N, pero sin control. El nodo envía ceros al cerrar con Ctrl-C o SIGTERM; no puede hacerlo ante SIGKILL o un fallo de segmentación. Si el driver no tiene watchdog, conviene añadirlo en el driver.
2. **Signo de la fuerza (`haptic_sign`)** y convención de `wrench_feedback`: ¿publica la fuerza del entorno sobre el robot o la del robot sobre el entorno? Se comprueba con la sección 6.
3. **Rotación Omni→`fr3_link0`.** La identidad por defecto es casi seguro incorrecta para un manejo intuitivo. En el YAML hay un ejemplo **no verificado** para la convención OpenHaptics.
4. **Unidades de `measured_cp`** (m o mm). Existe la comprobación de plausibilidad (> 0.5 m ⇒ rechazo), pero no detecta, por ejemplo, cm.
5. **Botón:** topic, tipo (`Joy` o `Bool`), índice, si 1 = pulsado, y si se publica de forma periódica o solo con eventos. Si es por eventos, depende del QoS RELIABLE para no perder el «soltar». Ante un índice inexistente o la ausencia de mensajes, el nodo lo trata como suelto.
6. **Marco de `measured_cp`:** se asume que es la pose del stylus en la base del Omni. El modo `relative` asume además que la orientación es la del stylus en ese mismo marco.
7. **Topic de fuerza:** tipo, unidades (N) y marco. Se asume el mismo marco base que `measured_cp`. Se ignora el par.
8. **QoS de los publicadores del gate.** Las suscripciones son BEST_EFFORT para ser compatibles con cualquier publicador. Compruébalo con `ros2 topic info -v`.
9. **Claves `qos.history`, `qos.depth` y `reliability: reliable` de domain_bridge:** no están verificadas en la documentación (ver la cabecera del YAML). Lo verificado es `name`, `from_domain`, `to_domain`, `topics.<t>.type`, `qos.reliability: best_effort` y `reversed`.
10. **`rclpy.init(signal_handler_options=SignalHandlerOptions.NO)`:** se asume disponible en Humble y Jazzy. Si no lo está, el código recurre al init normal y es posible que los ceros de fuerza al cerrar no salgan. Compruébalo con `ros2 topic echo /arm/servo_cf` al hacer Ctrl-C.
11. **El gate acepta recibir la pose medida como objetivo antes del primer clutch** (ver sección 3).
12. La detección de un segundo publicador tarda hasta 1 s y solo ve el dominio 10.
13. **Compatibilidad Jazzy ↔ Humble:** se asume comunicación correcta con mensajes estándar y el mismo RMW
    en ambos lados. No probado; se comprueba con `ros2 topic hz /teleop/measured_pose` en el Omni
    con el robot publicando.

**No probado en ROS real (ni en Humble ni en Jazzy):** los nodos se han ejecutado aquí con imitaciones mínimas de rclpy y de los mensajes, en una integración de 20 s simulados con `fake_omni` y `fake_robot_side`, y con la ruta de apagado. La lógica pura tiene 43 tests pytest que pasan. Ni el launch ni el bridge se han ejecutado.

## 9. Preguntas pendientes

1. Salida de `ros2 topic list -t` dentro del contenedor, y `ros2 topic echo --once` de la pose, del botón y, si existe, del topic de fuerza.
2. ¿Qué hace `sensable_phantom` si deja de recibir fuerza? ¿Tiene watchdog?
3. ¿Cómo están colocados el Omni y el operador respecto al robot? Es lo que fija `omni_to_base`.
4. ¿Con qué QoS publica el gate `measured_pose`, `haptic_wrench` y `status`? ¿Qué `RMW_IMPLEMENTATION` usan el contenedor del driver y el PC del robot?

## 10. Parámetros

Todos los valores numéricos van con decimal (`-1.0`, no `-1`). Si no, ROS 2 rechaza el tipo.

| Parámetro | Defecto | Descripción |
|---|---|---|
| `omni_pose_topic` / `omni_pose_msg_type` | `/arm/measured_cp` / `PoseStamped` | Pose del Omni [VERIFICAR] (`TransformStamped` también vale) |
| `omni_button_topic` / `button_msg_type` / `button_index` / `button_invert` | `/arm/button1` / `Joy` / 0 / false | Clutch [VERIFICAR] |
| `button_qos_reliable` | true | QoS del botón |
| `omni_force_topic` / `omni_force_msg_type` | `/arm/servo_cf` / `WrenchStamped` | Fuerza al Omni [VERIFICAR] (`Wrench` y `Vector3Stamped` también valen) |
| `force_output_enabled` | **false** | Envía fuerza al Omni (actívalo tras la sección 6) |
| `force_preview_topic` | `/omni_teleop/force_preview` | Fuerza calculada (diagnóstico) |
| `target_topic`, `measured_topic`, `wrench_topic`, `status_topic`, `robot_base_frame` | contrato | No tocar |
| `publish_rate_hz` | 200.0 | Temporizador fijo |
| `position_scale` | 0.3 | Escala de posición |
| `orientation_mode` / `rot_scale` | `fixed` / 0.5 | Orientación |
| `omni_to_base_mode` / `_rpy` / `_matrix` | `rpy` / [0,0,0] / I | v_base = R·v_omni |
| `units_scale` | 1.0 | Unidades del driver → m (mm: 0.001) |
| `omni_max_abs_position_m` | 0.5 | Plausibilidad de la pose del Omni |
| `ema_alpha` | 1.0 | Filtro EMA (1 = sin filtro) |
| `max_force_to_omni_n` | 1.5 | Saturación (tope fijo de 3.3 N en el código) |
| `force_rise_rate_nps` | 5.0 | Rampa de subida |
| `haptic_sign` | 1.0 | ±1.0 [VERIFICAR] |
| `omni_timeout_s` / `measured_timeout_s` / `wrench_timeout_s` | 0.05 / 0.3 / 0.2 | Frescura de los datos |
| `measured_jump_m` / `_rad` | 0.05 / 0.35 | Salto de la pose medida ⇒ re-indexar |
| `status_timeout_s` | 0.5 | Frescura de `/teleop/status` |
| `reindex_keep_m` / `_rad` | 0.02 / 0.175 | Al enganchar, conservar el último objetivo |
| `max_divergence_m` / `_rad` | 0.05 / 0.35 | Objetivo vs pose medida ⇒ re-indexar |
| `max_lin_speed_mps` / `max_ang_speed_radps` | 0.10 / 0.5 | Limitador local |
| `check_single_publisher` | true | Inhibe la publicación si hay más de un publicador |
| `shutdown_zero_count` | 10 | Ceros de fuerza al cerrar |
| `log_period_s` | 5.0 | Periodo del log de estadísticas (`log_level:=debug` para el detalle por ciclo) |
