#!/usr/bin/env bash
# Comando con ROS dentro del contenedor: ./ros.sh ros2 topic list. Sin argumentos: shell
set -euo pipefail
cd "$(dirname "$0")"

if [ $# -eq 0 ]; then
    exec docker compose exec ros with-ros bash
fi
exec docker compose exec ros with-ros "$@"
