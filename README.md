# fr3_omni_ws — Teleoperación de un FR3 con un Omni/Touch

PC del robot: Ubuntu 22.04, ROS 2 Humble, kernel RT. Portátil: driver del Omni y teleoperación
en un contenedor Jazzy.

Esquema de comunicación entre nodos: [`docs/arquitectura.md`](docs/arquitectura.md).

## Estructura
```
src/franka/    libfranka, franka_ros2, franka_description
src/control/   crisp_controllers (controlador de impedancia cartesiana)
src/teleop/    fr3_teleop_support (teleop_gate, wrench_feedback, gripper_button)
               omni_teleop (nodo del Omni; se ejecuta en el portátil)
               fr3_operator_ui (interfaz del operador; se ejecuta en el portátil)
config/        controllers_crisp.yaml (CRISP a 600 N/m)
docker/        contenedor del Omni para el portátil (Dockerfile y compose)
scripts/       compilar.sh, lanzadores del PC del robot y lanzar_omni.sh (portátil)
docs/          guías de instalación y de red (de sus respectivos autores)
```
`src/franka/` y `src/control/` no están en el repositorio: se descargan con `dependencies.repos`.
`scripts/compilar.sh` compila solo los paquetes que usa la práctica.

## Instalar desde cero
```bash
git clone https://github.com/marionicolasmoragit/fr3_omni_ws.git ~/fr3_omni_ws
cd ~/fr3_omni_ws
mkdir -p src && vcs import --recursive src < dependencies.repos
source /opt/ros/humble/setup.bash
rosdep update
rosdep install -y --ignore-src --from-paths src/franka/libfranka src/franka/franka_description \
  src/franka/franka_ros2/franka_{bringup,hardware,gripper,msgs,mobile,semantic_components,robot_state_broadcaster,example_controllers} \
  src/control src/teleop --skip-keys "franka_gazebo_bringup franka_mobile_sensors"
```
Los paquetes externos mantienen sus propias licencias.

## Compilar (una vez; unos 15-20 min o más, con el robot parado)
```bash
~/fr3_omni_ws/scripts/compilar.sh
source ~/fr3_omni_ws/install/setup.bash
```
Si `~/.bashrc` carga otro workspace (`jenga_ws`), cambia esa línea por la de `fr3_omni_ws`.

## Preparar el portátil (una vez)
Hace falta Docker con Compose y la imagen `kinova-phantom` de las prácticas de la asignatura, que no
está en el repositorio. Si la tienes como archivo: `docker load -i kinova-phantom.tar`.

```bash
cd fr3_omni_ws
docker compose -f docker/docker-compose.yml build
# Compilar los paquetes del portátil dentro del contenedor (no necesita el Omni conectado)
OMNI_DEV=/dev/null docker compose -f docker/docker-compose.yml run --rm --name fr3_compilar omni bash -c \
  'source /opt/ros/jazzy/setup.bash && source /teleoperacion/phantom/install/setup.bash &&
   cd /alumno/Phantom/fr3_omni_ws && colcon build --packages-select omni_teleop fr3_operator_ui --symlink-install'
```
El driver `sensable_phantom` viene en la imagen. El Omni se espera en `/dev/ttyACM0`; si aparece con
otro nombre, define `OMNI_DEV`.

### Configurar el Omni (una vez por portátil)
Con el Omni conectado, desde una terminal del escritorio:
```bash
xhost +SI:localuser:root
docker compose -f docker/docker-compose.yml run --rm --name fr3_config omni bash -c \
  'cd /teleoperacion/phantom && ./start_omni_USB.sh;
   cd /root/.3dsystems/config && cp "Default Device.config" arm.config'
xhost -SI:localuser:root
```
En la ventana de Touch_Setup, aplica la configuración y ciérrala. El driver busca un dispositivo
llamado `arm`, por eso se copia `Default Device`. La configuración se guarda en `docker/omni_config/`.

## Usar
0. PC del robot, al encender el equipo: `~/fr3_omni_ws/scripts/puesta_en_marcha.sh` (puesta en marcha
   guiada: fecha, red, Desk, frenos y FCI)
1. PC del robot: `~/fr3_omni_ws/scripts/lanzar_teleop_omni.sh`
2. Portátil (fuera del contenedor): `scripts/lanzar_omni.sh` (levanta el contenedor si hace falta y lo
   cierra al terminar)
   Con la interfaz del operador: `scripts/lanzar_omni.sh --interfaz`
   ([detalles](src/teleop/fr3_operator_ui/README.md)).
3. Armar, con la seta en la mano (con la interfaz, desde «Activar control»):
   `ros2 service call /teleop_gate/enable std_srvs/srv/SetBool "{data: true}"`

Botones del Omni:
- `front` = clutch.
- `back` = abrir/cerrar pinza. Actúa **al soltar**, solo con el gate armado.
- **Los dos a la vez** = cambiar entre modo **fino** (al arrancar) y **grueso**. Después suelta los dos
  y pulsa el clutch. Escalas y velocidad de cada modo en `omni_teleop.yaml`.
