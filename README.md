# fr3_omni_ws — Teleoperación de un FR3 con un Omni/Touch

PC del robot: Ubuntu 22.04, ROS 2 Humble, kernel RT. Portátil: driver del Omni y teleoperación
en un contenedor Jazzy.

## Estructura
```
src/franka/    libfranka, franka_ros2, franka_description
src/control/   crisp_controllers (controlador de impedancia cartesiana)
src/teleop/    fr3_teleop_support (teleop_gate, wrench_feedback, gripper_button)
               omni_teleop (nodo del Omni; se ejecuta en el portátil)
config/        controllers_crisp.yaml (CRISP a 600 N/m)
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

En el portátil, dentro del contenedor (Jazzy), solo hace falta el paquete del Omni
(el driver `sensable_phantom` va aparte):
```bash
cd /alumno/Phantom/fr3_omni_ws     # raíz del repositorio dentro del contenedor
source /opt/ros/jazzy/setup.bash
colcon build --packages-select omni_teleop --symlink-install
```
`lanzar_omni.sh` supone esa ruta; si es otra, define la variable `WS`.

## Usar
1. PC del robot: `~/fr3_omni_ws/scripts/lanzar_teleop_omni.sh`
2. Portátil (fuera del contenedor): `scripts/lanzar_omni.sh` (levanta el contenedor si hace falta y lo
   cierra al terminar; usa el `docker-compose.yml` de la carpeta que contiene el workspace)
3. Armar, con la seta en la mano:
   `ros2 service call /teleop_gate/enable std_srvs/srv/SetBool "{data: true}"`

Botones del Omni: `front` = clutch, `back` = abrir/cerrar pinza (solo con el gate armado).
