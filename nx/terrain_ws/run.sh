#!/usr/bin/env bash
set -e
TERRAIN_WS=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec /usr/bin/python3 "$TERRAIN_WS/run.py" "$@"
