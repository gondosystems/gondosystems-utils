#!/usr/bin/env bash
# Launch ArduPilot SITL in Docker for GCS testing.
#   ./sitl-up.sh          -> copter (default)
#   ./sitl-up.sh plane    -> fixed-wing
#   ./sitl-up.sh rover
# Exposes TCP :5760 (GCS) and UDP :14550 (mavproxy-style).
set -euo pipefail

FRAME="${1:-copter}"
IMAGE="ardupilot/ardupilot-sitl"

command -v docker >/dev/null || { echo "docker not found"; exit 1; }

echo "starting SITL: frame=$FRAME"
echo "  GCS TCP : tcp:localhost:5760"
echo "  GCS UDP : udp:localhost:14550"
docker run --rm -it \
    -p 5760:5760 -p 14550:14550/udp \
    "$IMAGE" "$FRAME"
