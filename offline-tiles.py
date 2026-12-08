#!/usr/bin/env python3
"""Download OSM tiles for an area into a Qt Location offline cache.

Point the app at the directory with:
    PluginParameter { name: "osm.mapping.offline.directory"; value: "<dir>" }

Be polite: OSM tile policy throttles bulk fetches. Use a real user agent,
keep radius small, don't re-download.
"""
import argparse
import math
import os
import sys
import time
import urllib.request

TILE_URL = "https://tile.openstreetmap.org/{z}/{x}/{y}.png"
UA = "gondotech-utils/1.0 (offline tile cache; https://github.com/Gondotech)"


def tile_range(lat, lon, radius_km, z):
    lat_r = math.radians(lat)
    n = 2 ** z
    # degrees of lat/lon covered by radius
    d_lat = math.degrees(radius_km / 111.32)
    d_lon = math.degrees(radius_km / (111.32 * math.cos(lat_r)))
    def to_tile(la, lo):
        lar = math.radians(la)
        return (int((lo + 180) / 360 * n),
                int((1 - math.log(math.tan(lar) + 1 / math.cos(lar)) / math.pi) / 2 * n))
    x0, y1 = to_tile(lat - d_lat, lon - d_lon)
    x1, y0 = to_tile(lat + d_lat, lon + d_lon)
    return x0, x1, y0, y1


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--lat", type=float, required=True)
    p.add_argument("--lon", type=float, required=True)
    p.add_argument("--radius-km", type=float, default=10)
    p.add_argument("--zooms", default="12-16", help="e.g. 12-16 or 14")
    p.add_argument("--out", required=True)
    p.add_argument("--delay", type=float, default=0.15, help="s between fetches")
    args = p.parse_args()

    zmin, zmax = (int(args.zooms.split("-")[0]),
                  int(args.zooms.split("-")[-1]))
    total = 0
    for z in range(zmin, zmax + 1):
        x0, x1, y0, y1 = tile_range(args.lat, args.lon, args.radius_km, z)
        total += (x1 - x0 + 1) * (y1 - y0 + 1)
    print(f"~{total} tiles, zooms {zmin}-{zmax}, radius {args.radius_km}km")

    done = skipped = 0
    for z in range(zmin, zmax + 1):
        x0, x1, y0, y1 = tile_range(args.lat, args.lon, args.radius_km, z)
        for x in range(x0, x1 + 1):
            for y in range(y0, y1 + 1):
                dest = os.path.join(args.out, str(z), str(x), f"{y}.png")
                if os.path.exists(dest):
                    skipped += 1
                    continue
                os.makedirs(os.path.dirname(dest), exist_ok=True)
                req = urllib.request.Request(
                    TILE_URL.format(z=z, x=x, y=y), headers={"User-Agent": UA})
                try:
                    with urllib.request.urlopen(req, timeout=15) as r:
                        open(dest, "wb").write(r.read())
                        done += 1
                except Exception as e:
                    print(f"z{z}/{x}/{y}: {e}", file=sys.stderr)
                time.sleep(args.delay)
        print(f"z{z} done ({done} fetched, {skipped} cached)")
    print("finished")


if __name__ == "__main__":
    main()
