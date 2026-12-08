#!/usr/bin/env python3
"""Convert a MAVLink .tlog telemetry log to GeoJSON.

Emits a FeatureCollection: one LineString for the track plus Point
features for first/last positions. Useful for post-mission reporting
and for replaying patrol coverage on a map.

Requires: pip install pymavlink
"""
import json
import sys


def extract_positions(path):
    try:
        from pymavlink import mavutil
    except ImportError:
        sys.exit("pip install pymavlink first")

    conn = mavutil.mavlink_connection(path)
    pts = []
    while True:
        msg = conn.recv_match(blocking=False)
        if msg is None:
            break
        t = msg.get_type()
        if t == "GPS_RAW_INT":
            pts.append((msg.lat / 1e7, msg.lon / 1e7, msg.alt / 1000.0))
        elif t == "GLOBAL_POSITION_INT":
            pts.append((msg.lat / 1e7, msg.lon / 1e7, msg.alt / 1000.0))
    return pts


def main():
    if len(sys.argv) != 2:
        sys.exit(f"usage: {sys.argv[0]} flight.tlog")
    pts = extract_positions(sys.argv[1])
    if not pts:
        sys.exit("no GPS positions found in log")

    features = [
        {
            "type": "Feature",
            "geometry": {
                "type": "LineString",
                "coordinates": [[lon, lat, alt] for lat, lon, alt in pts],
            },
            "properties": {"name": "flight track", "points": len(pts)},
        },
        {
            "type": "Feature",
            "geometry": {"type": "Point",
                         "coordinates": [pts[0][1], pts[0][0], pts[0][2]]},
            "properties": {"name": "first fix"},
        },
        {
            "type": "Feature",
            "geometry": {"type": "Point",
                         "coordinates": [pts[-1][1], pts[-1][0], pts[-1][2]]},
            "properties": {"name": "last fix"},
        },
    ]
    json.dump({"type": "FeatureCollection", "features": features},
              sys.stdout, indent=2)
    print()


if __name__ == "__main__":
    main()
