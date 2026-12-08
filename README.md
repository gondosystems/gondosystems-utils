# gondotech-utils

Open-source utility scripts for drone ground-control work — conservation
ops, MAVLink tooling, offline mapping. MIT licensed, take what you need.

## Tools

| Script | What it does |
|--------|--------------|
| `survey-mission.py` | Generate a lawnmower/transect survey mission over an area → QGroundControl `.plan` file (game counts, patrol grids) |
| `offline-tiles.py` | Download map tiles for an area into a Qt Location offline cache — the bush has no cell coverage |
| `sitl-up.sh` | One-command ArduPilot SITL simulator in Docker — test the GCS with no hardware |
| `tlog-to-geojson.py` | Convert a MAVLink `.tlog` telemetry log to GeoJSON for reporting/mapping flight tracks |

## Usage

### survey-mission.py

```sh
python3 survey-mission.py --lat -17.799 --lon 25.143 \
    --width 2000 --height 1500 --spacing 100 --alt 120 \
    --speed 12 --out survey.plan
```

Produces a transect grid at the given line spacing/altitude centred on the
point. Import the `.plan` into QGroundControl or any MAVLink GCS.

### offline-tiles.py

```sh
python3 offline-tiles.py --lat -17.799 --lon 25.143 \
    --radius-km 10 --zooms 12-16 --out tiles/
```

Writes `z/x/y.png` tree suitable for Qt's `osm.mapping.offline.directory`
plugin parameter. Be polite — OSM tile policy throttles bulk downloads.

### sitl-up.sh

```sh
./sitl-up.sh          # copter, TCP :5760 + UDP :14550
./sitl-up.sh plane    # fixed-wing
```

Requires Docker. Point your GCS MAVLink adapter at `tcp:localhost:5760`
or `udp:localhost:14550`.

### tlog-to-geojson.py

```sh
pip install pymavlink
python3 tlog-to-geojson.py flight.tlog > track.geojson
```

Reads GPS positions from a tlog and emits a GeoJSON `FeatureCollection`
(LineString track + takeoff/landing points) for post-mission reporting.

## License

MIT — see [LICENSE](LICENSE).
