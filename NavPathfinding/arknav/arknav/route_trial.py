"""Send a triangle route that ends back where the vessel is now, for field tests.

    python3 -m arknav.route_trial                       # 20 m sides, first leg straight ahead, turning right
    python3 -m arknav.route_trial --side 15 --left
    python3 -m arknav.route_trial --helm http://rover.tail965f1e.ts.net:8833

Reads lat, lon and heading_true from a running helm's /api/state, builds
three corners of an equilateral triangle from there, adds the start as the
last waypoint (home), and posts them to /api/route.
"""

import argparse
import json
import math
import urllib.request

from arknav.frames import local_to_latlon


def triangle(lat, lon, heading_true, side, right=True):
    """Waypoints: two corners, then home. The first leg runs along the heading."""
    turn = 120.0 if right else -120.0
    pts, x, y, h = [], 0.0, 0.0, heading_true
    for _ in range(2):
        x += side * math.sin(math.radians(h))
        y += side * math.cos(math.radians(h))
        pts.append(local_to_latlon(x, y, lat, lon))
        h += turn
    return pts + [(lat, lon)]


def call(url, body=None):
    req = urllib.request.Request(url, None if body is None else json.dumps(body).encode(),
                                 {"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=3) as r:
            return json.loads(r.read())
    except urllib.error.HTTPError as e:
        return json.loads(e.read())


def main():
    ap = argparse.ArgumentParser(description="Send a triangle route that ends back here.")
    ap.add_argument("--helm", default="http://127.0.0.1:8833")
    ap.add_argument("--side", type=float, default=20.0, help="metres per side (default 20)")
    ap.add_argument("--left", action="store_true", help="turn left at the corners")
    args = ap.parse_args()
    s = call(args.helm + "/api/state")
    if s.get("lat") is None:
        raise SystemExit("no position yet: wait for the gps row to say fix")
    wps = triangle(s["lat"], s["lon"], s["heading_true"], args.side, not args.left)
    for i, (a, b) in enumerate(wps):
        print(f"waypoint {i}  {a:.7f}, {b:.7f}" + ("  home" if i == len(wps) - 1 else ""))
    print(call(args.helm + "/api/route", {"waypoints": [{"lat": a, "lon": b} for a, b in wps]}))


if __name__ == "__main__":
    main()
