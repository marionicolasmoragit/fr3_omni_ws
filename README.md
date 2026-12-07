# fr3_omni_ws — Teleoperación de un FR3 con un Omni/Touch

Una persona mueve el lápiz de un Omni (Geomagic/3D Systems Touch) y un brazo Franka FR3 copia su
posición y orientación. Al tocar algo, el lápiz devuelve parte de la fuerza. La aplicación prevista es
una ecografía a distancia.

| Equipo | Sistema | Qué ejecuta |
|---|---|---|
| **PC del robot** | Ubuntu 22.04, ROS 2 Humble, kernel de tiempo real | control del brazo, filtro de seguridad, fuerza, pinza y vigilante |
| **Portátil** | contenedor Docker con ROS 2 Jazzy | driver del Omni, teleoperación e interfaz del operador |

Los dos se conectan con un cable de red.

## Documentación

| Documento | Para qué |
|---|---|
| este README | instalar y lanzar |
| [`docs/uso.md`](docs/uso.md) | manejar el robot, parar, recuperarse de un error y problemas frecuentes |
| [`docs/manual/`](docs/manual/manual.tex) | manual de usuario en LaTeX, para imprimir o entregar (borrador, faltan fotos) |
| [`docs/arquitectura.md`](docs/arquitectura.md) | qué nodos hay y cómo se comunican |
| [`docs/red.md`](docs/red.md) | red entre los equipos |
| [`omni_teleop`](src/teleop/omni_teleop/README.md) | nodo del portátil: mapeo, clutch y parámetros |
| [`fr3_teleop_support`](src/teleop/fr3_teleop_support/README.md) | nodos del robot: límites de seguridad, fuerza y pinza |
| [`fr3_operator_ui`](src/teleop/fr3_operator_ui/README.md) | interfaz del operador |

## Estructura

```
config/        controllers_crisp.yaml: controladores del robot, incluida la rigidez de CRISP
docker/        contenedor del portátil
docs/          documentación
scripts/       puesta_en_marcha.sh, lanzar_teleop_omni.sh, vigilante_teleop.py, compilar.sh  (PC del robot)
               lanzar_omni.sh                                                                (portátil)
src/teleop/    fr3_teleop_support (PC del robot), omni_teleop y fr3_operator_ui (portátil)
src/franka/    libfranka, franka_ros2, franka_description   ┐ no están en el repositorio:
src/control/   crisp_controllers                            ┘ se descargan con dependencies.repos
```

## Instalar el PC del robot (una vez)

```bash
git clone https://github.com/marionicolasmoragit/fr3_omni_ws.git ~/fr3_omni_ws
cd ~/fr3_omni_ws
vcs import --recursive src < dependencies.repos
source /opt/ros/humble/setup.bash
rosdep update
rosdep install -y --ignore-src --from-paths src/franka/libfranka src/franka/franka_description \
  src/franka/franka_ros2/franka_{bringup,hardware,gripper,msgs,mobile,semantic_components,robot_state_broadcaster,example_controllers} \
  src/control src/teleop/fr3_teleop_support --skip-keys "franka_gazebo_bringup franka_mobile_sensors"
scripts/compilar.sh          # unos 15 min, con el robot parado
```

- Usa `compilar.sh`, no `colcon build`: compila solo lo necesario y limita la memoria.
- `~/.bashrc` debe cargar `~/fr3_omni_ws/install/setup.bash` y no otro workspace.
- Los paquetes externos mantienen sus propias licencias.

## Instalar el portátil (una vez)

Hace falta Docker con Compose y la imagen `kinova-phantom` de las prácticas de la asignatura, que trae
ROS 2 Jazzy, OpenHaptics y el driver del Omni. No está en el repositorio; si la tienes como archivo:
`docker load -i kinova-phantom.tar`.

```bash
cd fr3_omni_ws
docker compose -f docker/docker-compose.yml build
# Compilar los paquetes del portátil dentro del contenedor (no necesita el Omni conectado)
OMNI_DEV=/dev/null docker compose -f docker/docker-compose.yml run --rm --name fr3_compilar omni bash -c \
  'source /opt/ros/jazzy/setup.bash && source /teleoperacion/phantom/install/setup.bash &&
   cd /alumno/Phantom/fr3_omni_ws && colcon build --packages-select omni_teleop fr3_operator_ui --symlink-install'
```

Compila siempre dentro del contenedor: lo compilado fuera guarda otras rutas y no funciona.

**Configurar el Omni**, con él conectado por USB y desde una terminal del escritorio:

```bash
xhost +SI:localuser:root
docker compose -f docker/docker-compose.yml run --rm --name fr3_config omni bash -c \
  'cd /teleoperacion/phantom && ./start_omni_USB.sh;
   cd /root/.3dsystems/config && cp "Default Device.config" arm.config'
xhost -SI:localuser:root
```

En la ventana de Touch_Setup, aplica la configuración y ciérrala. El driver busca un dispositivo llamado
`arm`, por eso se copia `Default Device`. Queda guardada en `docker/omni_config/`. El Omni se espera en
`/dev/ttyACM0`; si aparece con otro nombre, define `OMNI_DEV`.

Por último, prepara la red entre los dos equipos: [`docs/red.md`](docs/red.md).

## Usar

| | Equipo | Orden |
|---|---|---|
| 1 | PC del robot, al encenderlo | `scripts/puesta_en_marcha.sh` |
| 2 | PC del robot | `scripts/lanzar_teleop_omni.sh` |
| 3 | Portátil, fuera del contenedor | `scripts/lanzar_omni.sh --interfaz` |
| 4 | Portátil, con la seta en la mano | mantener pulsado **«Activar control»** |

`front` mueve el robot mientras está pulsado; `back` abre y cierra la pinza. Para terminar, pausa en la
interfaz y pulsa Ctrl+C en el portátil y después en el PC del robot. El detalle está en
[`docs/uso.md`](docs/uso.md).

## Actualizar

`git pull` en los dos equipos y volver a lanzar. Solo hay que compilar si cambian `setup.py` o
`package.xml`, o si aparecen archivos nuevos en un paquete:

- PC del robot: `scripts/compilar.sh fr3_teleop_support`
- Portátil: la orden de compilación de arriba.

## Estado del proyecto

**Funciona con el robot real:** traslación, pinza, parada por exceso de fuerza, fuerza en el lápiz e
interfaz del operador.

**Pendiente:**

- Probar en el robot el mapeo de orientación actual. Con los anteriores, el brazo se quedaba atrás en los
  giros rápidos.
- Configurar el TCP y la carga de la sonda. Sin ello, la fuerza medida puede variar al girar la herramienta.
- Comprobar qué hace el driver del Omni si deja de recibir fuerza de golpe.
- Validar la ecografía con un **fantoma**. No usar con personas sin análisis de riesgos y aprobación ética.

El sistema **no sustituye a la seta de emergencia**.
