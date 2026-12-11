#!/usr/bin/env bash
# Detiene el contenedor (con el robot real, primero Stop en el pendant)
set -euo pipefail
cd "$(dirname "$0")"

docker compose down
