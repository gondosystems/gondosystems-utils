#!/usr/bin/env python3
"""Generate a lawnmower survey mission -> QGroundControl .plan file.

Used for aerial game counts and patrol transects: parallel flight lines
spaced --spacing metres apart covering a width x height box centred on
--lat/--lon, rotated by --angle.
"""
import argparse
import json
import math
import time

EARTH_R = 6378137.0


def metres_to_deg(m_north, m_east, lat0):
    d_lat = m_north / EARTH_R
    d_lon = m_east / (EARTH_R * math.cos(math.radians(lat0)))
    return math.degrees(d_lat), math.degrees(d_lon)


def waypoint_item(seq, lat, lon, alt, speed):
    # MAVLink NAV_WAYPOINT (16), QGC SimpleItem format
    return {
        "autoContinue": True,
        "command": 16,
        "doJumpId": seq,
        "frame": 3,  # MAV_FRAME_GLOBAL_RELATIVE_ALT
        "params": [0, 0, 0, None, lat, lon, alt],
        "type": "SimpleItem",
        "Altitude": alt,
        "AltitudeMode": 1,
        "AMSLAltAboveTerrain": None,
        "speed": speed,
    }


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--lat", type=float, required=True)
    p.add_argument("--lon", type=float, required=True)
    p.add_argument("--width", type=float, default=2000, help="box width m (E-W)")
    p.add_argument("--height", type=float, default=1500, help="box height m (N-S)")
    p.add_argument("--spacing", type=float, default=100, help="transect spacing m")
    p.add_argument("--alt", type=float, default=120, help="AGL altitude m")
    p.add_argument("--speed", type=float, default=12, help="survey speed m/s")
    p.add_argument("--angle", type=float, default=0, help="grid rotation deg")
    p.add_argument("--out", default="survey.plan")
    args = p.parse_args()

    hw, hh = args.width / 2, args.height / 2
    theta = math.radians(args.angle)
    rot = lambda x, y: (x * math.cos(theta) - y * math.sin(theta),
                        x * math.sin(theta) + y * math.cos(theta))

    # Snake through rows along the width, spaced along the height
    items, seq, y, direction = [], 1, -hh, 1
    while y <= hh + 1e-6:
        x_start, x_end = (-hw * direction, hw * direction)
        for x in (x_start, x_end):
            mx, my = rot(x, y)
            dlat, dlon = metres_to_deg(my, mx, args.lat)
            items.append(waypoint_item(seq, args.lat + dlat, args.lon + dlon,
                                       args.alt, args.speed))
            seq += 1
        y += args.spacing
        direction *= -1

    plan = {
        "fileType": "Plan",
        "groundStation": "gondosystems-utils survey-mission",
        "version": 1,
        "geoFence": {"circles": [], "polygons": [], "version": 2},
        "rallyPoints": {"points": [], "version": 2},
        "mission": {
            "vehicleType": 2,
            "firmwareType": 12,
            "globalPlanAltitudeMode": 1,
            "plannedHomePosition": [args.lat, args.lon, args.alt],
            "cruiseSpeed": args.speed,
            "hoverSpeed": 5,
            "items": items,
            "version": 2,
        },
        "created": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
    }

    with open(args.out, "w") as f:
        json.dump(plan, f, indent=2)
    print(f"{args.out}: {len(items)} waypoints, {args.width}x{args.height}m, "
          f"{args.spacing}m spacing @ {args.alt}m AGL")


if __name__ == "__main__":
    main()
