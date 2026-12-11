#!/usr/bin/env bash
# Carga ROS 2 y el workspace (si está compilado) y corre el comando
source /opt/ros/jazzy/setup.bash
if [ -f /ws/install/setup.bash ]; then source /ws/install/setup.bash; fi
exec "$@"
