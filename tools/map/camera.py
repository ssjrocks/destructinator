#!/usr/bin/env python3
"""Prints DcScript `cam` lines for a city map (tools/scripts/city_*.txt), from places given in WGS84 degrees.

    python3 -I tools/map/camera.py midtown 40.7580 -73.9855 [--street Broadway] [--up 1.7]
        a street view: the point on the road nearest the place (one whose name has --street, if given), --up m above
        the ground there, looking along the road each way
    python3 -I tools/map/camera.py midtown 40.7560 -73.9810 --from 40.7400 -73.9900 --up 350
        a view from a place, --up m above the ground there, aimed at the first place (its ground)

`cam X Y Z PITCH YAW` takes world metres (X east, Y south, Z up from the ground at the map's origin) and degrees
(pitch up from level; yaw from +X toward +Y, so -90 looks north).
"""
import argparse
import importlib.util
import json
import math
import os
import struct

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
_spec = importlib.util.spec_from_file_location("build_map", os.path.join(ROOT, "tools", "map", "build_map.py"))
bm = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bm)


def read(path):
    b = open(path, "rb").read()
    n = struct.unpack_from("<I", b, 6)[0]
    header, o, chunks = json.loads(b[10:10 + n]), 10 + n, {}
    while o < len(b):
        ln = struct.unpack_from("<I", b, o + 4)[0]
        chunks[b[o:o + 4]] = b[o + 8:o + 8 + ln]
        o += 8 + ln
    return header, chunks


def roads(chunks):
    """(name, points) of every road that carries traffic (docs/maps.md, LINE)."""
    c = chunks[b"STRS"]
    strs = [s.decode() for s in c[4:].split(b"\0")[:struct.unpack_from("<I", c, 0)[0]]]
    c, o, out = chunks[b"LINE"], 4, []
    for _ in range(struct.unpack_from("<I", c, 0)[0]):
        kind, _lanes, _flags, _width, name = struct.unpack_from("<BBBfI", c, o)
        m = struct.unpack_from("<I", c, o + 11)[0]
        pts = struct.unpack_from("<%df" % (2 * m), c, o + 15)
        o += 15 + 8 * m
        if kind in bm.VEHICLE_ROADS:
            out.append((strs[name] if name < len(strs) else "", list(zip(pts[0::2], pts[1::2]))))
    return out


def ground(chunks):
    """The terrain height (m above NAVD88) at a map point, as the game samples it."""
    c = chunks[b"TERR"]
    nx, ny, x0, y0, sp, zb = struct.unpack_from("<IIffff", c, 0)
    h = struct.unpack_from("<%dh" % (nx * ny), c, 24)

    def at(x, y):
        fx = min(max((x - x0) / sp, 0.0), nx - 1.001)
        fy = min(max((y - y0) / sp, 0.0), ny - 1.001)
        i, j = int(fx), int(fy)
        u, v = fx - i, fy - j
        g = lambda i, j: h[j * nx + i] / 100.0 + zb
        return (g(i, j) * (1 - u) * (1 - v) + g(i + 1, j) * u * (1 - v) + g(i, j + 1) * (1 - u) * v
                + g(i + 1, j + 1) * u * v)
    return at


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("map")
    ap.add_argument("lat", type=float)
    ap.add_argument("lon", type=float)
    ap.add_argument("--street", help="only roads whose name contains this (case ignored)")
    ap.add_argument("--from", dest="src", nargs=2, type=float, metavar=("LAT", "LON"), help="view from this place")
    ap.add_argument("--up", type=float, default=1.7, help="m above the ground (default 1.7, eye height)")
    a = ap.parse_args()
    header, chunks = read(os.path.join(ROOT, "maps", a.map + ".dcmap"))
    proj = bm.TMerc(header["origin"]["lat"], header["origin"]["lon"])
    z0, at = header["origin"]["z"], ground(chunks)
    px, py = (float(v) for v in proj.forward(a.lat, a.lon))
    if a.src:
        cx, cy = (float(v) for v in proj.forward(*a.src))
        cz = at(cx, cy) + a.up
        pitch = math.degrees(math.atan2(at(px, py) - cz, math.hypot(px - cx, py - cy)))
        yaw = math.degrees(math.atan2(-(py - cy), px - cx))
        print("# from %.5f %.5f, %.0f m up, toward %.5f %.5f (%.0f m away)" % (a.src[0], a.src[1], a.up, a.lat, a.lon,
                                                                          math.hypot(px - cx, py - cy)))
        print("cam %.1f %.1f %.1f %.0f %.0f" % (cx, -cy, cz - z0, pitch, yaw))
        return
    best = None
    for name, pts in roads(chunks):
        if a.street and a.street.lower() not in name.lower():
            continue
        for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
            dx, dy = x2 - x1, y2 - y1
            l2 = dx * dx + dy * dy
            if l2 == 0:
                continue
            t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
            qx, qy = x1 + t * dx, y1 + t * dy
            d = math.hypot(px - qx, py - qy)
            if best is None or d < best[0]:
                best = (d, qx, qy, dx, dy, name)
    if best is None:
        raise SystemExit("camera: no road%s on map %s" % (" named like " + a.street if a.street else "", a.map))
    d, qx, qy, dx, dy, name = best
    z = at(qx, qy) + a.up - z0
    yaw = math.degrees(math.atan2(-dy, dx))
    print("# %s, %.0f m from %.5f %.5f" % (name or "an unnamed road", d, a.lat, a.lon))
    for y in (yaw, yaw - 180 if yaw > 0 else yaw + 180):
        print("cam %.1f %.1f %.1f 0 %.0f" % (qx, -qy, z, y))


if __name__ == "__main__":
    main()
