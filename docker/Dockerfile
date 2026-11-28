# Contenedor del Omni para el portatil.
# Parte de la imagen de las practicas de la asignatura, que ya trae ROS 2 Jazzy,
# OpenHaptics, el driver sensable_phantom y las herramientas de compilacion.
ARG BASE_IMAGE=kinova-phantom
FROM ${BASE_IMAGE}

# Cargar este workspace en las terminales interactivas (si ya esta compilado)
RUN printf '\n# fr3_omni_ws\n[ -f /alumno/Phantom/fr3_omni_ws/install/setup.bash ] && source /alumno/Phantom/fr3_omni_ws/install/setup.bash\n' >> /root/.bashrc
