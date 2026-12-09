#!/usr/bin/env bash
# Launch ArduPilot SITL in Docker for GCS testing.
#   ./sitl-up.sh          -> copter (default)
#   ./sitl-up.sh plane    -> fixed-wing
#   ./sitl-up.sh rover
# SITL serves a MAVLink GCS link on TCP :5760 — connect with
#   gondotech --mavlink=tcp:localhost:5760
# (or QGroundControl / MAVProxy, same endpoint).
set -euo pipefail

FRAME="${1:-copter}"
IMAGE="orthuk/ardupilot-sitl-debian"

case "$FRAME" in
    copter) VEHICLE="ArduCopter" ;;
    plane)  VEHICLE="ArduPlane" ;;
    rover)  VEHICLE="ArduRover" ;;
    *) echo "unknown frame: $FRAME (copter|plane|rover)"; exit 1 ;;
esac

command -v docker >/dev/null || { echo "docker not found"; exit 1; }

echo "starting SITL: vehicle=$VEHICLE"
echo "  GCS: tcp:localhost:5760"
docker run --rm -it \
    -p 5760:5760 \
    "$IMAGE" ./Tools/autotest/sim_vehicle.py -v "$VEHICLE" --no-mavproxy
