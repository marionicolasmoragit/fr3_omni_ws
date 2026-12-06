# omni_teleop

Nodo del **portátil**. Convierte el movimiento del lápiz del Omni en la pose objetivo del robot y devuelve
al lápiz la fuerza de contacto. Se ejecuta en el contenedor (Jazzy), junto al driver `sensable_phantom`.

Nunca arma el gate ni habla directamente con el controlador: todo pasa por `teleop_gate`, en el PC del robot.

| Archivo | Contenido |
|---|---|
| `omni_teleop/teleop_core.py` | la lógica, sin ROS: mapeo, clutch, límites, filtros y fuerza |
| `omni_teleop/teleop_node.py` | el nodo: topics, parámetros, temporizador y apagado |
| `omni_teleop/msg_adapters.py` | conversión de los mensajes del driver |
| `config/omni_teleop.yaml` | **los parámetros que se usan** |
| `test/test_teleop_core.py` | pruebas de la lógica |

Para instalarlo y lanzarlo, mira el [README principal](../../../README.md); para manejarlo,
[`docs/uso.md`](../../../docs/uso.md).

## Mapeo

Es **relativo**: al pulsar `front` se guardan la pose del lápiz y la del robot, y a partir de ahí cuenta lo
que cambia.

**Posición.** El desplazamiento del lápiz se pasa a los ejes del robot (`omni_to_base_rpy`) y se multiplica
por `position_scale`. Los ejes se midieron en el Omni real:

| Driver del Omni | Robot (`fr3_link0`) |
|---|---|
| x, derecha | −y |
| y, arriba | +z |
| z, hacia el operador | −x |

Si cambia la colocación del Omni respecto al robot, hay que ajustar `omni_to_base_rpy`.

**Orientación** (`orientation_mode: relative`). El lápiz se coge apuntando hacia delante y la herramienta
suele apuntar hacia abajo. Copiar los giros tal cual haría que girar el lápiz sobre sí mismo inclinara la
herramienta. Por eso, al pulsar:

1. se calcula hacia dónde apuntan el lápiz (`stylus_tip_axis`) y la herramienta (su eje z);
2. se toma la rotación más corta que lleva una dirección a la otra;
3. los giros del lápiz se trasladan con ella a la herramienta, multiplicados por `rot_scale`.

Así, girar el lápiz sobre su eje siempre gira la herramienta sobre el suyo, apunten donde apunten. Si
apuntan igual, los giros se copian sin más. Con `orientation_mode: fixed`, la orientación no cambia.

**Filtro.** `ema_alpha` suaviza la pose del lápiz. Más bajo es más suave y con más retraso.

## Botones

| Botón | Topic | Efecto |
|---|---|---|
| `front` | `/arm/front` | clutch: engancha mientras está pulsado |
| `back` | `/arm/back` | cada pulsación publica una orden en `/teleop/gripper_toggle` |

El driver solo publica un botón cuando cambia. Como el nodo exige haberlo visto suelto, la primera
pulsación tras arrancar no tiene efecto.

## Estados y seguridad

| Estado | Qué hace |
|---|---|
| `WAIT_DATA` | faltan datos recientes del Omni o del robot: no publica objetivo y la fuerza es cero |
| `HOLD` | mantiene el último objetivo; con el gate desarmado, sigue a la pose real |
| `ENGAGED` | clutch pulsado: el objetivo sigue al lápiz |

Vuelve a `HOLD` en la pose real, y hay que **soltar y volver a pulsar**, cuando:

- vuelven los datos después de un corte;
- el gate se arma, se desarma o deja de publicar su estado (`status_timeout_s`);
- la pose medida da un salto (`measured_jump_*`);
- el objetivo se aleja demasiado del robot (`max_divergence_*`).

Además:

- El objetivo tiene su propio límite de velocidad (`max_lin_speed_mps`, `max_ang_speed_radps`), antes del
  del gate.
- Al enganchar se parte del último objetivo si está cerca del robot (`reindex_keep_*`), para no perder la
  presión de contacto.
- Se rechazan datos no finitos y posiciones imposibles del Omni (`omni_max_abs_position_m`).
- Si aparece otro publicador en `/teleop/target_pose_raw`, deja de publicar hasta reiniciar (`INHIBIDO`).
- Los tiempos usan la hora de llegada, no la de los mensajes: los relojes de los equipos pueden diferir.
- Los parámetros no se pueden cambiar en marcha.

## Fuerza

Se envía a `/arm/servo_cf` solo en `ENGAGED` y con datos recientes. La escala y el máximo se ajustan en el
PC del robot (`haptic_scale` y `haptic_max_force_n`, en `support_nodes.yaml`). Aquí se deciden:

- `force_output_enabled`: activa el envío;
- `haptic_sign`: el sentido;
- `force_rise_rate_nps`: la rapidez de subida; la bajada es inmediata;
- un tope fijo de 3.3 N en el código, el máximo del Touch. En continuo solo aguanta unos 0.88 N.

Al cerrar se envían varios ceros. Ante un `kill -9` no es posible, y **no se ha comprobado** qué hace el
driver si deja de recibir fuerza.

**Para comprobar el sentido** si cambia el montaje:

1. Pon `force_output_enabled: false` y lanza todo con el gate **desarmado**.
2. Mira `ros2 topic echo /omni_teleop/force_preview` mientras empujas con suavidad el efector hacia arriba.
3. Debe apuntar hacia +y del Omni (arriba). Si no, cambia `haptic_sign`.
4. Repite en los otros ejes y vuelve a activar la fuerza, empezando con un `haptic_max_force_n` bajo.

## Parámetros

Los valores están comentados en [`config/omni_teleop.yaml`](config/omni_teleop.yaml). Escribe siempre los
números reales con decimal (`1.0`, no `1`) y relanza para aplicarlos; no hace falta compilar.

Los valores por defecto del código solo se usan si se ejecuta el nodo sin YAML: escalas bajas, orientación
fija y sin fuerza.

## Pruebas

Dentro del contenedor:

```bash
cd /alumno/Phantom/fr3_omni_ws/src/teleop/omni_teleop && python3 -m pytest -q test
```
