#!/usr/bin/env bash
# (Re)inicia el contenedor con .env y sigue el log. La primera vez construye la imagen (minutos).
# Ctrl+C solo deja de seguir el log; para detener: ./stop.sh
set -euo pipefail
cd "$(dirname "$0")"

docker compose down
docker compose up -d
docker compose logs -f
