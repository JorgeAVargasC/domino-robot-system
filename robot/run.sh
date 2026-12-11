#!/usr/bin/env bash
# Corre un script de robot/ dentro del contenedor: ./run.sh moves/go_home.py [args]
set -euo pipefail
cd "$(dirname "$0")"

if [ ! -f "${1:-}" ]; then
    echo "Usage: ./run.sh <script.py> [args]" >&2
    echo "Available:" >&2
    { ls controller_node.py; ls moves/*.py; } | sed 's/^/  /' >&2
    exit 1
fi
docker compose exec ros with-ros python3 "$@"
