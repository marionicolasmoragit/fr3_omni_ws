# Red

| Conexión | PC del robot | Otro extremo | Perfil en el PC del robot |
|---|---|---|---|
| Robot (puerto C2 de la controladora) | `192.168.50.4` | robot, `192.168.50.5` | `Franka FR3` |
| Robot por X5, solo al encender, e internet | según la red | — | `Profile 1` |
| Cable al portátil | `192.168.10.2` | portátil, `192.168.10.1` | `Conexion ROS2` |

En el portátil, el perfil del cable se llama `ros-link` y usa la interfaz `enp3s0`.

**No cambies la interfaz que tiene `192.168.50.4`**: es la conexión con el robot.

## Quién hace qué

Los scripts de lanzamiento no crean perfiles, pero se encargan del resto:

| Script | Red |
|---|---|
| `puesta_en_marcha.sh` | activa `Profile 1` (cable en X5) y después `Franka FR3` (cable en C2) |
| `lanzar_teleop_omni.sh` | activa `Conexion ROS2` si falta, comprueba el portátil y pone la ruta de multicast |
| `lanzar_omni.sh` | activa `ros-link` si falta, comprueba el PC del robot y pone la ruta de multicast |

La **ruta de multicast** (`224.0.0.0/4` por el cable) hace que los nodos de los dos equipos se encuentren. Se
pierde al reiniciar, y por eso la ponen los scripts. Pueden pedir la contraseña de `sudo`.

Como cada lanzador comprueba el otro equipo, el cable tiene que estar conectado y los dos perfiles activos
**antes** de lanzar. Para activar el del portátil a mano: `nmcli connection up ros-link`.

Si algún equipo usa otros nombres: `NET_ROS2="..." scripts/lanzar_omni.sh` (en el portátil, también `IFACE`).

## Crear los perfiles en un equipo nuevo

`docs/red.sh` crea el perfil, lo activa, pone la ruta y, si hay cortafuegos `ufw`, permite el otro equipo:

```bash
docs/red.sh portatil up                # interfaz enp3s0; otra: docs/red.sh portatil up INTERFAZ
docs/red.sh lab up INTERFAZ            # PC del robot: la del cable al portátil, NUNCA la del robot
docs/red.sh portatil estado            # comprobar
```

[`guia_ros2_ethernet.pdf`](guia_ros2_ethernet.pdf), de Sara Mahdane Mouah, explica el procedimiento a mano
paso a paso y cómo deshacerlo. Es anterior a los scripts: usa `eno1` como interfaz del portátil (aquí es
`enp3s0`) y `ros-link` como perfil en los dos equipos.

## Entorno de ROS

Los scripts lo configuran solos. En una terminal nueva:

```bash
# PC del robot (Humble)
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# Contenedor del portátil (Jazzy)
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=10 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

- Desde Humble, los nodos de Jazzy aparecen sin nombre (`_NODE_NAME_UNKNOWN_`), y al revés. Los datos llegan
  igual: comprueba **topics** (`ros2 topic hz`), no nombres de nodos.
- No fuerces Fast DDS a usar solo UDP en el portátil: provocaba cortes entre el driver y `omni_teleop`.
