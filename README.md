# gondosystems-utils

Open-source utility scripts for drone ground-control work — conservation
ops, MAVLink tooling, offline mapping. MIT licensed, take what you need.

## Tools

| Script | What it does |
|--------|--------------|
| `survey-mission.py` | Generate a lawnmower/transect survey mission over an area → QGroundControl `.plan` file (game counts, patrol grids) |
| `sitl-up.sh` | One-command ArduPilot SITL simulator in Docker — test the GCS with no hardware |
| `tlog-to-geojson.py` | Convert a MAVLink `.tlog` telemetry log to GeoJSON for reporting/mapping flight tracks |
| `mavlink-heartbeat.cpp` | Single-file Qt MAVLink listener — parses v1/v2 frames, validates X.25 CRC, prints HEARTBEATs (arm state, flight mode, vehicle type) |
| `mavlink-codec.cpp` | Header-free MAVLink frame codec — `mavEncode`/`mavParse`, v1/v2 decode + v2 encode with X.25 CRC. No QObject needed |

## Usage

### survey-mission.py

```sh
python3 survey-mission.py --lat -17.799 --lon 25.143 \
    --width 2000 --height 1500 --spacing 100 --alt 120 \
    --speed 12 --out survey.plan
```

Produces a transect grid at the given line spacing/altitude centred on the
point. Import the `.plan` into QGroundControl or any MAVLink GCS.

### sitl-up.sh

```sh
./sitl-up.sh          # copter, GCS link on TCP :5760
./sitl-up.sh plane    # fixed-wing
```

Requires Docker (the `orthuk/ardupilot-sitl-debian` image, arm64 +
amd64). Point your GCS MAVLink adapter at `tcp:localhost:5760`.

### tlog-to-geojson.py

```sh
pip install pymavlink
python3 tlog-to-geojson.py flight.tlog > track.geojson
```

Reads GPS positions from a tlog and emits a GeoJSON `FeatureCollection`
(LineString track + takeoff/landing points) for post-mission reporting.

### mavlink-heartbeat.cpp

```sh
# build (macOS/Homebrew Qt — see header comment for the one-liner)
./sitl-up.sh                                # SITL in another terminal
./mavlink-heartbeat tcp:localhost:5760      # dial SITL's GCS link
./mavlink-heartbeat 14550                   # or listen on a UDP port
```

Two transports, same framing/CRC: `tcp:host:port` dials out (SITL,
companion links); `udp:port` or a bare port listens (telemetry radios,
WiFi bridges, MAVProxy `--out`).

A minimal Qt UDP listener that parses MAVLink v1/v2 framing, validates
the X.25 CRC, and decodes HEARTBEAT messages — vehicle type, autopilot,
arm state, flight mode, system status. The first real test for any GCS
MAVLink adapter.

## License

MIT — see [LICENSE](LICENSE).
