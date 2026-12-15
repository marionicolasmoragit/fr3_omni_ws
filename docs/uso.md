# Manual de uso

> Siempre con una persona con la **seta de emergencia** en la mano y la zona despejada. Los límites del
> programa vigilan la punta de la herramienta, no el codo ni el resto del brazo.

## 1. Arrancar

**PC del robot**

1. `scripts/puesta_en_marcha.sh`, al encender el equipo. Es una guía paso a paso: comprueba el PC y pone
   el procesador en modo `performance`, ajusta la fecha, cambia de red y abre Desk. Los cables, los frenos y
   FCI son manuales y te los va pidiendo.
2. Cierra el navegador: carga el PC y puede hacer que el robot se pare.
3. `scripts/lanzar_teleop_omni.sh`. Arranca el robot, activa el control por par (pide confirmación), pone a
   cero la fuerza (no toques el robot) y se queda mostrando los avisos del **vigilante**.

Los pasos 1 y 3 también se pueden lanzar con iconos del escritorio. Para instalarlos (una vez):
`scripts/escritorio/instalar.sh`.

**Portátil**

4. `scripts/lanzar_omni.sh --interfaz`, en una terminal normal del escritorio.

**Activar**

5. Suelta los botones del lápiz y mantén pulsado **«Activar control»** un segundo.

Sin la interfaz, se activa («armar el gate») desde otra terminal del PC del robot:

```bash
source ~/fr3_omni_ws/install/setup.bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 service call /teleop_gate/enable std_srvs/srv/SetBool "{data: true}"     # false para desarmar
```

## 2. Manejar el robot

| Botón del lápiz | Efecto |
|---|---|
| `front` (delantero) | el robot sigue la mano **mientras está pulsado** |
| `back` (trasero) | cada pulsación abre o cierra la pinza, solo con el control activo |

El driver del Omni solo avisa de los botones cuando cambian, así que **la primera pulsación de cada botón
tras arrancar puede no hacer nada**: suelta y vuelve a pulsar.

### Posición
El robot recorre lo mismo que tu mano: adelante es adelante, izquierda es izquierda y arriba es arriba.

### Orientación
La pinza copia los giros del lápiz **desde que pulsas `front`**. Al pulsar no se mueve, aunque el lápiz y la
pinza apunten a sitios distintos: se hace corresponder el eje de uno con el del otro.

| Lápiz | Pinza (apuntando hacia abajo) |
|---|---|
| girarlo sobre sí mismo | gira sobre su eje |
| punta a la izquierda | su punta va a la izquierda |
| punta arriba | su punta va hacia delante |

Cuanto más parecidas sean las dos orientaciones al pulsar, más intuitivo resulta. Cuenta cómo gira el lápiz
en la sala: si desplazas la mano con la muñeca rígida y el lápiz gira, la pinza también girará.

### Recolocar la mano
Como levantar y apoyar un ratón:

1. Suelta `front`: el robot se queda quieto.
2. Lleva la mano al centro del recorrido del Omni, con la muñeca lejos de sus topes.
3. Orienta el lápiz parecido a la pinza.
4. Para la mano y vuelve a pulsar.

Haz los movimientos grandes por tramos. Si la sonda está apoyada, al soltar el robot mantiene la presión pero
**dejas de notar la fuerza** en el lápiz.

### Si el robot «se suelta»
Si la orden se aleja demasiado del robot (porque vas muy rápido, choca o llega al borde de la zona de
trabajo), el programa desengancha. Suelta `front`, vuelve a pulsar y ve más despacio.

## 3. Parar

| Situación | Qué hacer |
|---|---|
| Peligro | **seta de emergencia** |
| Pausa | «Pausar robot», barra espaciadora o Esc (con la ventana de la interfaz activa). Mantiene la pose |
| Terminar | pausar, Ctrl+C en la terminal del portátil y después en la del PC del robot |

Cerrar solo la ventana de la interfaz no detiene la teleoperación.

## 4. Estados

La interfaz los muestra en lenguaje llano. En `/teleop/status` son:

| Estado | Significado |
|---|---|
| `DISARMED` | en pausa: no sigue las órdenes |
| `WAITING_INPUT` | armado, esperando al portátil |
| `TRACKING` | armado y recibiendo órdenes (el robot solo se mueve con `front` pulsado) |
| `HOLD_TIMEOUT` | han dejado de llegar órdenes: mantiene la pose y continúa solo cuando vuelven |
| `FAULT:<motivo>` | parada de seguridad: hay que volver a armar |

## 5. Recuperarse de un error

Averigua antes la causa y suelta `front`.

### Parada del gate (`FAULT`)

| Motivo | Qué hacer |
|---|---|
| `LIMITE_DE_FUERZA` | comprueba que ya no aprieta y vuelve a activar. Si salta sin tocar nada, pon a cero la fuerza |
| `FUERZA_CADUCADA`, `POSE_MEDIDA_CADUCADA` | han dejado de llegar datos del robot: mira el vigilante y el apartado siguiente |

Para poner a cero la fuerza, con el robot quieto y sin tocar nada: botón de la interfaz (en pausa) o
`ros2 service call /wrench_feedback/zero_bias std_srvs/srv/Trigger`.

### El robot se ha parado
El vigilante avisa de `REFLEJO` o de datos `CONGELADOS`. Volver a armar no sirve:

1. Ctrl+C en `lanzar_teleop_omni.sh`.
2. Mira el motivo:
   ```bash
   cd ~/fr3_omni_ws/log
   grep -iE "reflex|abort|violation" "$(ls -td teleop_*/ | head -1)bringup.log" | tail
   ```
3. En Desk: revisa el error, la seta liberada, los frenos desbloqueados y FCI activo. Si el brazo está en un
   tope o fuera de la zona de trabajo, recolócalo a mano. Cierra el navegador.
4. Vuelve a lanzar.

Tras pulsar la seta, libérala y sigue estos mismos pasos.

## 6. Problemas frecuentes

### PC del robot

| Síntoma | Causa y solución |
|---|---|
| `communication_constraints_violation` | el PC no responde a tiempo. Cierra navegador y editores, y comprueba que el procesador está en `performance` (lo pone `puesta_en_marcha.sh` y se pierde al reiniciar) |
| «la pose actual está fuera de la caja de trabajo» | recoloca el brazo dentro de `workspace_min/max` (`support_nodes.yaml`) |
| «No existe el perfil de red» | el nombre no coincide: indícalo con `NET_ROBOT`, `NET_GENERIC` o `NET_ROS2` |
| Aviso «No se ve omni_teleop» | normal hasta lanzar el portátil; si persiste, mira [`red.md`](red.md) |
| Un cambio de configuración no hace efecto | `git log -1` para ver la versión y volver a lanzar |

### Portátil

| Síntoma | Causa y solución |
|---|---|
| «El driver no puede abrir el Omni» | revisa el USB; si es la primera vez, configura el Omni (README) |
| «No hay pantalla gráfica» | lanza el script desde una terminal del escritorio |
| «Workspace sin compilar» o «La interfaz no está compilada» | compila dentro del contenedor (README) |
| «El PC del robot no responde» | red: [`red.md`](red.md) |
| `Datos no frescos` | un hueco en los datos del Omni o del robot. Suelta y pulsa; si es frecuente, conecta el cargador y cierra programas |
| `Objetivo a … de la pose medida` | el robot va por detrás: suelta, pulsa y ve más despacio |
| `INHIBIDO` | hay otro programa enviando órdenes: ciérralo y relanza |

### Manejo

| Síntoma | Qué mirar |
|---|---|
| El lápiz vibra al tocar algo rígido | suelta `front`; baja `haptic_scale` (`support_nodes.yaml`) |
| La fuerza empuja al revés | `haptic_sign` en `omni_teleop.yaml` |
| La pinza no obedece | el control debe estar activo; mira `support.log` en la carpeta de registro |

### Registros

| Dónde | Qué |
|---|---|
| PC del robot, `~/fr3_omni_ws/log/teleop_*/` | `bringup.log` (robot), `spawner.log` (CRISP), `support.log` (gate, fuerza y pinza) |
| Portátil, `~/omni_logs/*/` | `omni_driver.log`, `omni_teleop.log`, `operator_ui.log` |
| Portátil, `log/operador/` del repositorio | historial de cada sesión de la interfaz |

Los registros de `colcon` en `log/` guardan las variables de entorno, incluidas posibles claves: no los
compartas.
