#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
"""Builds a Destructinator map file (maps/AREA.dcmap, format in docs/maps.md) for an area from open data:

  OpenStreetMap (Overpass API)       roads and paths, rail, parks and water, street furniture, building tags and parts
  NYC Open Data                      building footprints (roof height, ground elevation, year built), planimetric
                                     roadbed, sidewalk and curb lines, the 2015 street tree census, PLUTO (floors,
                                     building class)
  USGS 3DEP (elevation ImageServer)  bare-earth elevation, 1 m

  python3 -I tools/map/build_map.py AREA [--refresh] [--offline]

AREA is a key of tools/map/areas.json. Downloads are kept in build/mapdata/AREA/ and reused (--refresh fetches them
again, --offline never fetches). Needs numpy, scipy and Pillow.
"""
import argparse
import datetime
import json
import math
import os
import struct
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

import numpy as np
from scipy.spatial import cKDTree

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
UA = "destructinator-map-builder/1 (+https://github.com/ssjrocks/destructinator)"
FT = 0.3048
SOCRATA = "https://data.cityofnewyork.us/resource/%s.json"
OVERPASS = "https://overpass-api.de/api/interpreter"
DEM_URL = "https://elevation.nationalmap.gov/arcgis/rest/services/3DEPElevation/ImageServer/exportImage"
FORMAT_VERSION = 1

# Kinds, as docs/maps.md numbers them.
AREA_ROADBED, AREA_SIDEWALK, AREA_KERB, AREA_PLAZA, AREA_GRASS, AREA_WATER, AREA_RAIL, AREA_PARKING = range(1, 9)
PROP_TREE, PROP_LAMP, PROP_HYDRANT, PROP_BENCH, PROP_SIGNAL, PROP_CAR, PROP_BIN, PROP_BOLLARD, PROP_SIGN = range(1, 10)
LINE_KINDS = {"motorway": 1, "trunk": 2, "primary": 3, "secondary": 4, "tertiary": 5, "residential": 6,
              "unclassified": 7, "service": 8, "footway": 9, "pedestrian": 10, "cycleway": 11, "steps": 12, "path": 13,
              "living_street": 14, "motorway_link": 1, "trunk_link": 2, "primary_link": 3, "secondary_link": 4,
              "tertiary_link": 5, "rail": 20, "subway": 21, "light_rail": 22, "kerb": 40}
VEHICLE_ROADS = {1, 2, 3, 4, 5, 6, 7, 8, 14}
LINE_ONEWAY, LINE_BRIDGE, LINE_TUNNEL, LINE_CROSSING = 1, 2, 4, 8

REFRESH = OFFLINE = False


def log(msg):
    print("build_map: " + msg, flush=True)


# --- projection -----------------------------------------------------------------------------------------------
class TMerc:
    """Transverse Mercator on WGS84 centred on (lat0, lon0), scale 1 there (Krueger's series to n^3: well under a
    millimetre within a few km). x east, y north, metres."""
    a, f = 6378137.0, 1 / 298.257223563

    def __init__(self, lat0, lon0):
        n = self.f / (2 - self.f)
        self.A = self.a / (1 + n) * (1 + n * n / 4 + n ** 4 / 64)
        self.al = (n / 2 - 2 * n * n / 3 + 5 * n ** 3 / 16, 13 * n * n / 48 - 3 * n ** 3 / 5, 61 * n ** 3 / 240)
        self.be = (n / 2 - 2 * n * n / 3 + 37 * n ** 3 / 96, n * n / 48 + n ** 3 / 15, 17 * n ** 3 / 480)
        self.de = (2 * n - 2 * n * n / 3 - 2 * n ** 3, 7 * n * n / 3 - 8 * n ** 3 / 5, 56 * n ** 3 / 15)
        self.c = 2 * math.sqrt(n) / (1 + n)
        self.lon0 = math.radians(lon0)
        self.y0 = 0.0
        self.y0 = float(self.forward(lat0, lon0)[1])

    def forward(self, lat, lon):
        phi, lam = np.radians(lat), np.radians(lon) - self.lon0
        s = np.sin(phi)
        t = np.sinh(np.arctanh(s) - self.c * np.arctanh(self.c * s))
        xi, eta = np.arctan2(t, np.cos(lam)), np.arctanh(np.sin(lam) / np.sqrt(1 + t * t))
        x = eta + sum(a * np.cos(2 * j * xi) * np.sinh(2 * j * eta) for j, a in enumerate(self.al, 1))
        y = xi + sum(a * np.sin(2 * j * xi) * np.cosh(2 * j * eta) for j, a in enumerate(self.al, 1))
        return self.A * x, self.A * y - self.y0

    def inverse(self, x, y):
        xi, eta = (np.asarray(y) + self.y0) / self.A, np.asarray(x) / self.A
        xp = xi - sum(b * np.sin(2 * j * xi) * np.cosh(2 * j * eta) for j, b in enumerate(self.be, 1))
        ep = eta - sum(b * np.cos(2 * j * xi) * np.sinh(2 * j * eta) for j, b in enumerate(self.be, 1))
        chi = np.arcsin(np.sin(xp) / np.cosh(ep))
        lam = np.arctan2(np.sinh(ep), np.cos(xp))
        phi = chi + sum(d * np.sin(2 * j * chi) for j, d in enumerate(self.de, 1))
        return np.degrees(phi), np.degrees(lam + self.lon0)


# --- downloads ------------------------------------------------------------------------------------------------
def fetch(url, path, data=None, timeout=600):
    if os.path.exists(path) and not REFRESH:
        return path
    if OFFLINE:
        raise SystemExit("build_map: %s isn't downloaded and --offline was given" % path)
    t = time.time()
    req = urllib.request.Request(url, data=data, headers={"User-Agent": UA})
    for attempt in range(4):  # a busy server's 5xx (USGS answers big requests with 502 at times): wait and ask again
        try:
            with urllib.request.urlopen(req, timeout=timeout) as r:
                body = r.read()
            break
        except urllib.error.HTTPError as e:
            if e.code < 500 or attempt == 3:
                raise
            log("%s: HTTP %d, asking again in %d s" % (os.path.basename(path), e.code, 10 * 3 ** attempt))
            time.sleep(10 * 3 ** attempt)
    with open(path + ".part", "wb") as f:
        f.write(body)
    os.replace(path + ".part", path)
    log("downloaded %s (%.1f MB, %.0f s)" % (os.path.basename(path), len(body) / 1e6, time.time() - t))
    return path


def socrata(dataset, where, path, select=None):
    """All rows of a NYC Open Data dataset matching a SoQL condition, paged, cached as one JSON list."""
    if os.path.exists(path) and not REFRESH:
        with open(path) as f:
            return json.load(f)
    rows, off = [], 0
    while True:
        q = {"$where": where, "$limit": 50000, "$offset": off, "$order": ":id"}
        if select:
            q["$select"] = select
        part_path = path + ".page%d" % off
        fetch(SOCRATA % dataset + "?" + urllib.parse.urlencode(q), part_path)
        with open(part_path) as f:
            part = json.load(f)
        os.remove(part_path)
        rows += part
        if len(part) < 50000:
            break
        off += 50000
    with open(path, "w") as f:
        json.dump(rows, f)
    return rows


# --- geometry -------------------------------------------------------------------------------------------------
def signed_area(r):
    x, y = r[:, 0], r[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def centroid(r):
    x, y = r[:, 0], r[:, 1]
    c = x * np.roll(y, -1) - np.roll(x, -1) * y
    a = c.sum() / 2
    if abs(a) < 1e-9:
        return r.mean(axis=0)
    return np.array([((x + np.roll(x, -1)) * c).sum(), ((y + np.roll(y, -1)) * c).sum()]) / (6 * a)


def simplify(pts, tol):
    """Douglas-Peucker on an open polyline (N x 2)."""
    if len(pts) < 3:
        return pts
    keep = np.zeros(len(pts), bool)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        a, b = pts[i], pts[j]
        d = b - a
        L = math.hypot(d[0], d[1])
        seg = pts[i + 1:j] - a
        dist = np.abs(seg[:, 0] * d[1] - seg[:, 1] * d[0]) / L if L > 1e-9 else np.hypot(seg[:, 0], seg[:, 1])
        k = int(np.argmax(dist))
        if dist[k] > tol:
            keep[i + 1 + k] = True
            stack += [(i, i + 1 + k), (i + 1 + k, j)]
    return pts[keep]


def clean_ring(pts, tol):
    """A closed ring (first point repeated or not) without duplicates or near-collinear points, not closed."""
    pts = np.asarray(pts, float)
    if len(pts) > 1 and np.hypot(*(pts[0] - pts[-1])) < 0.01:
        pts = pts[:-1]
    if len(pts) < 3:
        return None
    step = np.hypot(*(pts - np.roll(pts, 1, axis=0)).T)
    pts = pts[step > 0.01]
    if len(pts) < 3:
        return None
    # Start at the point furthest from the first one's opposite, so the split point isn't a dropped corner.
    s = simplify(np.vstack([pts, pts[:1]]), tol)[:-1]
    return s if len(s) >= 3 else None


def orient(r, ccw):
    return r if (signed_area(r) > 0) == ccw else r[::-1]


def pip(px, py, ring):
    """Which of the points (arrays) are inside a ring (ray casting)."""
    inside = np.zeros(len(px), bool)
    x0, y0 = ring[:, 0], ring[:, 1]
    x1, y1 = np.roll(x0, -1), np.roll(y0, -1)
    for a, b, c, d in zip(x0, y0, x1, y1):
        cross = (b > py) != (d > py)
        if not cross.any():
            continue
        xint = a + (py - b) * (c - a) / ((d - b) if d != b else 1e-12)
        inside ^= cross & (px < xint)
    return inside


class PolygonSet:
    """Polygons (outer ring + holes) with bounding boxes, for point-in-polygon tests of many points."""

    def __init__(self, polys):
        self.polys = polys
        self.boxes = np.array([[p[0][:, 0].min(), p[0][:, 1].min(), p[0][:, 0].max(), p[0][:, 1].max()] for p in polys]
                              ) if polys else np.zeros((0, 4))

    def contains(self, px, py):
        px, py = np.atleast_1d(px).astype(float), np.atleast_1d(py).astype(float)
        out = np.zeros(len(px), bool)
        if not len(px):
            return out
        lo, hi = (px.min(), py.min()), (px.max(), py.max())
        for p, b in zip(self.polys, self.boxes):
            if b[0] > hi[0] or b[2] < lo[0] or b[1] > hi[1] or b[3] < lo[1]:
                continue
            sel = (~out) & (px >= b[0]) & (px <= b[2]) & (py >= b[1]) & (py <= b[3])
            if not sel.any():
                continue
            idx = np.nonzero(sel)[0]
            ins = pip(px[idx], py[idx], p[0])
            for h in p[1:]:
                ins &= ~pip(px[idx], py[idx], h)
            out[idx[ins]] = True
        return out


# --- the build ------------------------------------------------------------------------------------------------
class Builder:
    def __init__(self, area_id, spec):
        self.id, self.spec = area_id, spec
        self.S, self.W, self.N, self.E = spec["bbox"]
        self.lat0, self.lon0 = round((self.S + self.N) / 2, 5), round((self.W + self.E) / 2, 5)
        self.proj = TMerc(self.lat0, self.lon0)
        self.dir = os.path.join(ROOT, "build", "mapdata", area_id)
        os.makedirs(self.dir, exist_ok=True)
        # The map's rectangle in local metres: inside the projected bbox.
        cx, cy = self.proj.forward(np.array([self.S, self.S, self.N, self.N]), np.array([self.W, self.E, self.W, self.E]))
        self.x0, self.x1 = max(cx[0], cx[2]), min(cx[1], cx[3])
        self.y0, self.y1 = max(cy[0], cy[1]), min(cy[2], cy[3])
        self.strings, self.string_ix = [""], {"": 0}
        self.sources = []

    def P(self, coords):
        """[[lon, lat], ...] -> N x 2 local metres."""
        a = np.asarray(coords, float)
        x, y = self.proj.forward(a[:, 1], a[:, 0])
        return np.column_stack([x, y])

    def s(self, text):
        text = text or ""
        if text not in self.string_ix:
            self.string_ix[text] = len(self.strings)
            self.strings.append(text)
        return self.string_ix[text]

    def inside(self, x, y, margin=0.0):
        return self.x0 - margin <= x <= self.x1 + margin and self.y0 - margin <= y <= self.y1 + margin

    def box_where(self, col="the_geom"):
        return "within_box(%s, %f, %f, %f, %f)" % (col, self.N, self.W, self.S, self.E)

    def latlon_where(self):
        return "latitude > %f AND latitude < %f AND longitude > %f AND longitude < %f" % (self.S, self.N, self.W, self.E)

    # ------------------------------------------------------------------------------------------------ downloads
    def download(self):
        today = datetime.date.today().isoformat()
        d = self.dir
        q = """[out:json][timeout:300];
(
  way["building"]({b}); relation["building"]["type"="multipolygon"]({b}); way["building:part"]({b});
  way["highway"]({b}); way["railway"]({b});
  way["leisure"~"^(park|garden|playground|pitch)$"]({b}); relation["leisure"="park"]({b});
  way["landuse"~"^(grass|village_green|flowerbed)$"]({b}); way["natural"~"^(water|wood|scrub|grassland)$"]({b});
  way["area:highway"]({b});
  node["natural"="tree"]({b}); node["highway"~"^(street_lamp|traffic_signals|crossing|bus_stop)$"]({b});
  node["emergency"="fire_hydrant"]({b}); node["amenity"~"^(bench|waste_basket)$"]({b});
  node["barrier"="bollard"]({b});
);
out body geom;""".format(b="%f,%f,%f,%f" % (self.S, self.W, self.N, self.E))
        fetch(OVERPASS, os.path.join(d, "osm.json"), data=urllib.parse.urlencode({"data": q}).encode())
        with open(os.path.join(d, "osm.json")) as f:
            self.osm = json.load(f)["elements"]
        self.sources.append({"name": "OpenStreetMap", "url": "https://www.openstreetmap.org/copyright",
                             "licence": "ODbL 1.0", "retrieved": today})
        self.footprints = socrata("5zhs-2jue", self.box_where(), os.path.join(d, "footprints.json"),
                                  "bin,base_bbl,mappluto_bbl,construction_year,height_roof,ground_elevation,"
                                  "feature_code,the_geom")
        self.sources.append({"name": "NYC Open Data: Building Footprints (5zhs-2jue)",
                             "url": "https://data.cityofnewyork.us/d/5zhs-2jue", "licence": "NYC Open Data terms of use",
                             "retrieved": today})
        self.pluto = socrata("64uk-42ks", self.latlon_where(), os.path.join(d, "pluto.json"),
                             "bbl,numfloors,numbldgs,bldgclass,yearbuilt,landuse")
        self.sources.append({"name": "NYC Open Data: PLUTO (64uk-42ks), MapPLUTO's attributes",
                             "url": "https://data.cityofnewyork.us/d/64uk-42ks", "licence": "NYC Open Data terms of use",
                             "retrieved": today})
        self.roadbed = socrata("i36f-5ih7", self.box_where(), os.path.join(d, "roadbed.json"), "sub_code,the_geom")
        self.sidewalk = socrata("52n9-sdep", self.box_where(), os.path.join(d, "sidewalk.json"), "sub_code,the_geom")
        self.curbs = socrata("5xvt-8cbk", self.box_where(), os.path.join(d, "curbs.json"), "the_geom")
        self.sources.append({"name": "NYC Open Data: NYC Planimetric Database, Roadbed (i36f-5ih7), Sidewalk "
                                     "(52n9-sdep), Curbs (5xvt-8cbk)",
                             "url": "https://data.cityofnewyork.us/d/i36f-5ih7", "licence": "NYC Open Data terms of use",
                             "retrieved": today})
        self.trees = socrata("uvpi-gqnh", self.latlon_where(), os.path.join(d, "trees.json"),
                             "tree_id,tree_dbh,status,spc_common,latitude,longitude")
        self.sources.append({"name": "NYC Open Data: 2015 Street Tree Census (uvpi-gqnh)",
                             "url": "https://data.cityofnewyork.us/d/uvpi-gqnh", "licence": "NYC Open Data terms of use",
                             "retrieved": today})
        self.download_dem()
        self.sources.append({"name": "USGS 3D Elevation Program (3DEP), 1 m", "url": "https://www.usgs.gov/3d-elevation-program",
                             "licence": "public domain (credit USGS)", "retrieved": today})

    def download_dem(self):
        """Bare-earth elevation (m, NAVD88) over the bbox plus a margin, about 1 m a pixel, from 3DEP's ImageServer."""
        m = 0.0008
        self.dem_box = (self.S - m, self.W - m, self.N + m, self.E + m)
        S, W, N, E = self.dem_box
        self.dem_w = int(math.ceil((E - W) * 111320 * math.cos(math.radians(self.lat0))))
        self.dem_h = int(math.ceil((N - S) * 110950))
        if max(self.dem_w, self.dem_h) > 20000:
            raise SystemExit("build_map: the area is too big (%dx%d m of elevation)" % (self.dem_w, self.dem_h))
        # In pieces of at most 1024 px, cut on the whole grid's pixel edges so the pieces' pixels line up with it.
        from PIL import Image
        tile = 1024
        rows, cols = -(-self.dem_h // tile), -(-self.dem_w // tile)
        self.dem = np.zeros((self.dem_h, self.dem_w))
        for r in range(rows):
            for c in range(cols):
                r0, r1 = r * tile, min(self.dem_h, (r + 1) * tile)
                c0, c1 = c * tile, min(self.dem_w, (c + 1) * tile)
                w, e = W + (E - W) * c0 / self.dem_w, W + (E - W) * c1 / self.dem_w
                n, s = N - (N - S) * r0 / self.dem_h, N - (N - S) * r1 / self.dem_h
                q = {"bbox": "%.9f,%.9f,%.9f,%.9f" % (w, s, e, n), "bboxSR": 4326, "imageSR": 4326,
                     "size": "%d,%d" % (c1 - c0, r1 - r0), "format": "tiff", "pixelType": "F32",
                     "interpolation": "RSP_BilinearInterpolation", "f": "image"}
                name = "dem.tif" if rows == cols == 1 else "dem_%d_%d.tif" % (r, c)
                path = fetch(DEM_URL + "?" + urllib.parse.urlencode(q), os.path.join(self.dir, name))
                with Image.open(path) as im:
                    piece = np.array(im, dtype=np.float64)
                if piece.shape != (r1 - r0, c1 - c0):
                    raise SystemExit("build_map: elevation piece %s is %s, asked for %dx%d" % (name, piece.shape,
                                                                                               c1 - c0, r1 - r0))
                self.dem[r0:r1, c0:c1] = piece
        bad = (self.dem < -100) | (self.dem > 2000) | ~np.isfinite(self.dem)
        if bad.any():
            self.dem[bad] = np.median(self.dem[~bad])
            log("elevation: %d no-data pixels filled" % bad.sum())
        # The ground the streets lie on. Lidar bare earth keeps what the map draws itself, or a street doesn't have:
        # kerbed sidewalks, traffic islands and malls (raised 15-20 cm, under 9 m wide), areaways, stairs and grates
        # along the building line (pits a metre or two across), and speckle. A 5 m median takes out the pits, an
        # opening of 9 m the narrow raised strips (a ramp or a wide terrace, such as a park's, stays as it is), and a
        # Gaussian of 1.5 m the rest. The game puts sidewalks 15 cm above this, on their kerbs.
        from scipy import ndimage
        raw = self.dem
        g = ndimage.median_filter(raw, size=5, mode="nearest")
        g = ndimage.grey_opening(g, size=(9, 9), mode="nearest")
        self.dem = ndimage.gaussian_filter(g, 1.5, mode="nearest")
        d = self.dem - raw
        log("elevation: street level (5 m median, 9 m opening, 1.5 m Gaussian): %+.2f m mean change, %.2f m RMS, "
            "%.2f m at most" % (d.mean(), d.std(), abs(d).max()))

    def dem_at(self, x, y):
        lat, lon = self.proj.inverse(x, y)
        S, W, N, E = self.dem_box
        fx = (np.asarray(lon) - W) / (E - W) * self.dem_w - 0.5
        fy = (N - np.asarray(lat)) / (N - S) * self.dem_h - 0.5
        fx, fy = np.clip(fx, 0, self.dem_w - 1.001), np.clip(fy, 0, self.dem_h - 1.001)
        i, j = fx.astype(int), fy.astype(int)
        u, v = fx - i, fy - j
        d = self.dem
        return (d[j, i] * (1 - u) * (1 - v) + d[j, i + 1] * u * (1 - v) + d[j + 1, i] * (1 - u) * v
                + d[j + 1, i + 1] * u * v)

    # ---------------------------------------------------------------------------------------------- processing
    def polygons_of(self, geom, tol):
        """GeoJSON (Multi)Polygon -> [[outer, holes...], ...] in local metres, outer CCW, holes CW."""
        if not geom:
            return []
        polys = geom["coordinates"] if geom["type"] == "MultiPolygon" else [geom["coordinates"]]
        out = []
        for rings in polys:
            outer = clean_ring(self.P(rings[0]), tol)
            if outer is None or abs(signed_area(outer)) < 1.0:
                continue
            res = [orient(outer, True)]
            for h in rings[1:]:
                h = clean_ring(self.P(h), tol)
                if h is not None and abs(signed_area(h)) >= 1.0:
                    res.append(orient(h, False))
            out.append(res)
        return out

    def osm_rings(self, el):
        """An OSM way or multipolygon relation -> [outer, holes...] lists of rings ([] if not closed)."""
        if el["type"] == "way":
            g = el.get("geometry") or []
            if len(g) < 4 or (g[0]["lat"], g[0]["lon"]) != (g[-1]["lat"], g[-1]["lon"]):
                return []
            return [[[[p["lon"], p["lat"]] for p in g]]]
        segs = {"outer": [], "inner": []}
        for m in el.get("members", []):
            if m.get("type") == "way" and m.get("geometry") and m.get("role") in segs:
                segs[m["role"]].append([(round(p["lon"], 7), round(p["lat"], 7)) for p in m["geometry"] if p])
        rings = {}
        for role, parts in segs.items():
            rings[role] = []
            while parts:
                ring = list(parts.pop())
                while ring[0] != ring[-1]:
                    for k, p in enumerate(parts):
                        if p[0] == ring[-1]:
                            ring += p[1:]
                        elif p[-1] == ring[-1]:
                            ring += p[::-1][1:]
                        else:
                            continue
                        parts.pop(k)
                        break
                    else:
                        ring = None
                        break
                if ring and len(ring) >= 4:
                    rings[role].append([list(p) for p in ring])
        # Each outer ring with the inner rings inside it.
        out = []
        for o in rings["outer"]:
            oa = self.P(o)
            holes = [i for i in rings["inner"] if pip(*self.P(i[:1]).T, oa)[0]]
            out.append([o] + holes)
        return out

    def build(self):
        t = time.time()
        self.download()
        log("downloads ready (%.1f s)" % (time.time() - t))
        self.build_terrain()
        self.build_buildings()
        self.build_lines()
        self.build_areas()
        self.build_props()
        self.write()

    def build_terrain(self, spacing=2.0):
        m = 20.0  # past the map's edge, so ground drawn to the edge has heights on both sides
        nx = int(math.ceil((self.x1 - self.x0 + 2 * m) / spacing)) + 1
        ny = int(math.ceil((self.y1 - self.y0 + 2 * m) / spacing)) + 1
        gx = self.x0 - m + np.arange(nx) * spacing
        gy = self.y0 - m + np.arange(ny) * spacing
        X, Y = np.meshgrid(gx, gy)
        Z = self.dem_at(X.ravel(), Y.ravel()).reshape(ny, nx)
        self.z_base = math.floor(Z.min())
        self.terrain = (nx, ny, gx[0], gy[0], spacing, self.z_base, np.round((Z - self.z_base) * 100).astype(np.int16))
        self.origin_z = float(self.dem_at(np.array([0.0]), np.array([0.0]))[0])
        log("terrain %d x %d at %.0f m, %.1f to %.1f m above NAVD88" % (nx, ny, spacing, Z.min(), Z.max()))

    def build_buildings(self):
        pluto = {}
        for r in self.pluto:
            try:
                pluto[int(float(r["bbl"]))] = r
            except (KeyError, ValueError):
                pass
        osm_by_bin, osm_parts, osm_buildings = {}, [], []
        for el in self.osm:
            tags = el.get("tags", {})
            if el["type"] in ("way", "relation") and "building:part" in tags and "building" not in tags:
                osm_parts.append(el)
            elif el["type"] in ("way", "relation") and "building" in tags:
                osm_buildings.append(el)
                b = tags.get("nycdoitt:bin", "").split(";")[0]
                if b.isdigit():
                    osm_by_bin[int(b)] = el
        recs = []
        for fp in self.footprints:
            if str(fp.get("feature_code", "2100")) not in ("2100", "5100", "5110"):
                continue
            for poly in self.polygons_of(fp.get("the_geom"), 0.12):
                c = centroid(poly[0])
                if not self.inside(c[0], c[1]):
                    continue
                bbl = int(float(fp.get("mappluto_bbl") or fp.get("base_bbl") or 0))
                binn = int(float(fp.get("bin") or 0))
                if binn in (1000000, 2000000, 3000000, 4000000, 5000000):
                    binn = 0  # DOB's placeholder BINs
                rec = {"poly": poly, "bin": binn, "bbl": bbl, "year": int(float(fp.get("construction_year") or 0)),
                       "height": float(fp.get("height_roof") or 0) * FT, "hsrc": 1, "floors": 0, "cls": "",
                       "osm": "", "otype": 0, "oid": 0, "levels": 0}
                if rec["height"] <= 0:
                    rec["hsrc"] = 0
                el = osm_by_bin.get(binn) if binn else None
                if el:
                    self.take_osm(rec, el)
                recs.append(rec)
        # OSM buildings with no footprint in the city's data (or without a BIN to match): added if they don't overlap
        # a footprint already taken.
        have = {id(r) for r in recs}
        taken = set(id(osm_by_bin[r["bin"]]) for r in recs if r["bin"] in osm_by_bin)
        fps = PolygonSet([r["poly"] for r in recs])
        added = 0
        for el in osm_buildings:
            if id(el) in taken:
                continue
            for rings in self.osm_rings(el):
                poly = self.polygons_of({"type": "Polygon", "coordinates": rings}, 0.12)
                if not poly:
                    continue
                poly = poly[0]
                c = centroid(poly[0])
                if not self.inside(c[0], c[1]) or fps.contains([c[0]], [c[1]])[0]:
                    continue
                rec = {"poly": poly, "bin": 0, "bbl": 0, "year": 0, "height": 0.0, "hsrc": 0, "floors": 0, "cls": "",
                       "osm": "", "otype": 0, "oid": 0, "levels": 0}
                self.take_osm(rec, el)
                recs.append(rec)
                added += 1
        del have
        # PLUTO: floors go to the tallest footprint on the lot (NumFloors is the tallest building's); class to all.
        tallest = {}
        for r in recs:
            if r["bbl"] and r["height"] >= tallest.get(r["bbl"], (-1, None))[0]:
                tallest[r["bbl"]] = (r["height"], id(r))
        for r in recs:
            p = pluto.get(r["bbl"])
            if p:
                r["cls"] = p.get("bldgclass", "") or ""
                if not r["year"]:
                    r["year"] = int(float(p.get("yearbuilt") or 0))
                if tallest.get(r["bbl"], (0, None))[1] == id(r):
                    r["floors"] = int(round(float(p.get("numfloors") or 0)))
            if not r["floors"] and r["levels"]:
                r["floors"] = r["levels"]
            if r["year"] < 1600:
                r["year"] = 0
        # Ground: the lowest terrain under the outer ring.
        for r in recs:
            o = r["poly"][0]
            r["ground"] = float(np.min(self.dem_at(o[:, 0], o[:, 1])))
        self.party_walls(recs)
        self.buildings = recs
        # Parts (building:part with heights): drawn instead of the plain prism where they cover a building.
        self.parts = []
        fps = PolygonSet([r["poly"] for r in recs])
        for el in osm_parts:
            tags = el["tags"]
            h = self.osm_height(tags.get("height"))
            if h <= 0 and tags.get("building:levels"):
                continue  # parts need a real height to beat the footprint's
            if h <= 0:
                continue
            mh = self.osm_height(tags.get("min_height"))
            for rings in self.osm_rings(el):
                poly = self.polygons_of({"type": "Polygon", "coordinates": rings}, 0.12)
                if not poly:
                    continue
                c = centroid(poly[0][0])
                hit = None
                for k, r in enumerate(recs):  # few parts: a plain search is fine
                    o = r["poly"][0]
                    if o[:, 0].min() <= c[0] <= o[:, 0].max() and o[:, 1].min() <= c[1] <= o[:, 1].max() and \
                            pip(np.array([c[0]]), np.array([c[1]]), o)[0]:
                        hit = k
                        break
                if hit is not None:
                    self.parts.append((hit, mh, h, poly[0]))
        n_parts_b = len({p[0] for p in self.parts})
        known = sum(1 for r in recs if r["height"] > 0)
        log("%d buildings (%d from OSM only), %d with a roof height, %d with floors, %d with a year; %d parts on %d "
            "buildings; %d party-wall edges" % (len(recs), added, known, sum(1 for r in recs if r["floors"]),
                                                sum(1 for r in recs if r["year"]), len(self.parts), n_parts_b,
                                                sum(int(sum(r["party"])) for r in recs)))

    @staticmethod
    def osm_height(v):
        if not v:
            return 0.0
        v = v.strip().lower().replace(",", ".")
        try:
            if v.endswith("ft") or v.endswith("'"):
                return float(v.rstrip("ft'").strip()) * FT
            return float(v.split()[0].rstrip("m"))
        except ValueError:
            return 0.0

    def take_osm(self, rec, el):
        tags = el.get("tags", {})
        rec["otype"] = 1 if el["type"] == "way" else 2
        rec["oid"] = el["id"]
        rec["osm"] = tags.get("building", "")
        if rec["height"] <= 0:
            h = self.osm_height(tags.get("height"))
            if h > 0:
                rec["height"], rec["hsrc"] = h, 2
        try:
            rec["levels"] = int(float(tags.get("building:levels", 0)))
        except ValueError:
            pass

    def party_walls(self, recs, gap=0.6, cell=8.0):
        """Marks each outer-ring edge that another footprint stands against: parallel, within gap, and alongside it
        for more than half its length."""
        edges = []  # (building, a, b)
        for k, r in enumerate(recs):
            o = r["poly"][0]
            r["party"] = [0] * len(o)
            for i in range(len(o)):
                edges.append((k, i, o[i], o[(i + 1) % len(o)]))
        grid = {}
        for e, (k, i, a, b) in enumerate(edges):
            lo, hi = np.minimum(a, b) - gap, np.maximum(a, b) + gap
            for gx in range(int(lo[0] // cell), int(hi[0] // cell) + 1):
                for gy in range(int(lo[1] // cell), int(hi[1] // cell) + 1):
                    grid.setdefault((gx, gy), []).append(e)
        for e, (k, i, a, b) in enumerate(edges):
            d = b - a
            L = math.hypot(d[0], d[1])
            if L < 0.5:
                continue
            u = d / L
            cand = set()
            lo, hi = np.minimum(a, b) - gap, np.maximum(a, b) + gap
            for gx in range(int(lo[0] // cell), int(hi[0] // cell) + 1):
                for gy in range(int(lo[1] // cell), int(hi[1] // cell) + 1):
                    cand.update(grid.get((gx, gy), ()))
            cover = []
            for f in cand:
                k2, _, c, dd = edges[f]
                if k2 == k:
                    continue
                v = dd - c
                Lv = math.hypot(v[0], v[1])
                if Lv < 0.3 or abs(u[0] * v[1] - u[1] * v[0]) / Lv > 0.1:
                    continue
                pc, pd = c - a, dd - a
                if abs(u[0] * pc[1] - u[1] * pc[0]) > gap or abs(u[0] * pd[1] - u[1] * pd[0]) > gap:
                    continue
                t0, t1 = sorted((pc @ u, pd @ u))
                t0, t1 = max(t0, 0.0), min(t1, L)
                if t1 > t0:
                    cover.append((t0, t1))
            if cover:
                cover.sort()
                tot, end = 0.0, 0.0
                for t0, t1 in cover:
                    if t1 > end:
                        tot += t1 - max(t0, end)
                        end = t1
                if tot > 0.5 * L:
                    recs[k]["party"][i] = 1

    def build_lines(self):
        self.lines = []
        self.osm_nodes_count = {}  # node id -> number of vehicle-road ways using it (intersections)
        self.node_pos = {}
        for el in self.osm:
            if el["type"] != "way":
                continue
            tags = el.get("tags", {})
            kind = LINE_KINDS.get(tags.get("highway")) or LINE_KINDS.get(tags.get("railway"))
            if not kind or tags.get("area") == "yes" or tags.get("indoor") == "yes" or "level" in tags and \
                    tags.get("highway") in ("footway", "steps", "corridor"):
                continue
            g = el.get("geometry") or []
            if len(g) < 2 or any(p is None for p in g):
                continue
            pts = self.P([[p["lon"], p["lat"]] for p in g])
            flags = 0
            if tags.get("oneway") in ("yes", "1", "-1") or tags.get("junction") == "roundabout":
                flags |= LINE_ONEWAY
                if tags.get("oneway") == "-1":
                    pts = pts[::-1]
            if tags.get("bridge", "no") != "no":
                flags |= LINE_BRIDGE
            if tags.get("tunnel", "no") != "no" or tags.get("layer", "0").lstrip("-").isdigit() and \
                    int(tags.get("layer", "0")) < 0 or kind == 21:
                flags |= LINE_TUNNEL
            if tags.get("footway") == "crossing" or tags.get("highway") == "crossing":
                flags |= LINE_CROSSING
            try:
                lanes = int(float(tags.get("lanes", "0").split(";")[0]))
            except ValueError:
                lanes = 0
            width = self.osm_height(tags.get("width"))
            self.lines.append((kind, min(lanes, 255), flags, width, self.s(tags.get("name", "")), pts))
            if kind in VEHICLE_ROADS and not flags & LINE_TUNNEL:
                for nid, p in zip(el.get("nodes", []), pts):
                    self.osm_nodes_count[nid] = self.osm_nodes_count.get(nid, 0) + 1
                    self.node_pos[nid] = p
        # Kerbs (the city's planimetric curb lines).
        self.kerbs = []
        for c in self.curbs:
            g = c.get("the_geom") or {}
            parts = g.get("coordinates", []) if g.get("type") == "MultiLineString" else [g.get("coordinates", [])]
            for part in parts:
                if len(part) >= 2:
                    pts = self.P(part)
                    self.kerbs.append(pts)
                    self.lines.append((LINE_KINDS["kerb"], 0, 0, 0.0, 0, pts))
        ends = [p for nid, n in self.osm_nodes_count.items() if n >= 2 for p in [self.node_pos[nid]]]
        self.intersections = np.array(ends) if ends else np.zeros((0, 2))
        log("%d lines (%d kerb lines), %d road intersections" % (len(self.lines), len(self.kerbs), len(ends)))

    def build_areas(self):
        self.areas = []
        far = 60.0

        def add(kind, polys):
            n = 0
            for poly in polys:
                o = poly[0]
                if o[:, 0].max() < self.x0 - far or o[:, 0].min() > self.x1 + far or \
                        o[:, 1].max() < self.y0 - far or o[:, 1].min() > self.y1 + far:
                    continue
                self.areas.append((kind, 0, poly))
                n += 1
            return n

        self.roadbed_polys, self.sidewalk_polys = [], []
        for r in self.roadbed:
            self.roadbed_polys += self.polygons_of(r.get("the_geom"), 0.05)
        for r in self.sidewalk:
            self.sidewalk_polys += self.polygons_of(r.get("the_geom"), 0.05)
        nr = add(AREA_ROADBED, self.roadbed_polys)
        ns = add(AREA_SIDEWALK, self.sidewalk_polys)
        green = []
        for el in self.osm:
            tags = el.get("tags", {})
            if el["type"] not in ("way", "relation"):
                continue
            kind = None
            if tags.get("leisure") in ("park", "garden", "playground", "pitch") or tags.get("landuse") in (
                    "grass", "village_green", "flowerbed") or tags.get("natural") in ("wood", "scrub", "grassland"):
                kind = AREA_GRASS
            elif tags.get("natural") == "water":
                kind = AREA_WATER
            elif "area:highway" in tags:
                kind = AREA_PLAZA if tags["area:highway"] in ("pedestrian", "footway") else None
            if kind:
                for rings in self.osm_rings(el):
                    green += [(kind, p) for p in self.polygons_of({"type": "Polygon", "coordinates": rings}, 0.1)]
        for kind, p in green:
            add(kind, [p])
        self.roadbed_set = PolygonSet(self.roadbed_polys)
        log("%d areas: %d roadbed, %d sidewalk, %d parks, plazas and water" % (len(self.areas), nr, ns, len(green)))

    def ground(self, x, y):
        return self.dem_at(np.atleast_1d(x), np.atleast_1d(y))

    def build_props(self):
        props = []  # (kind, x, y, z, yaw, size, osm id)
        rng = np.random.default_rng(1234)
        # Trees: the 2015 census (living trees), then OSM's trees further than 3 m from any of those.
        tx, ty, th = [], [], []
        for t in self.trees:
            if t.get("status") != "Alive":
                continue
            try:
                x, y = self.proj.forward(float(t["latitude"]), float(t["longitude"]))
            except (KeyError, ValueError):
                continue
            if not self.inside(x, y):
                continue
            dbh = float(t.get("tree_dbh") or 4) * 2.54  # inches -> cm
            # Height from trunk diameter for street trees, a fit to the US Forest Service's urban tree growth tables
            # (McPherson et al. 2016, Northeast region): about 9 m at 25 cm, 16 m at 60 cm.
            h = min(28.0, 2.0 + 0.4 * dbh ** 0.88)
            tx.append(float(x)); ty.append(float(y)); th.append(h)
        census = cKDTree(np.column_stack([tx, ty])) if tx else None
        for x, y, h in zip(tx, ty, th):
            props.append((PROP_TREE, x, y, h, float(rng.uniform(0, 2 * math.pi)), 0))
        osm_kind = {"street_lamp": PROP_LAMP, "traffic_signals": None, "fire_hydrant": PROP_HYDRANT, "bench": PROP_BENCH,
                    "waste_basket": PROP_BIN, "bollard": PROP_BOLLARD}
        counts = {}
        signals = []
        for el in self.osm:
            if el["type"] != "node":
                continue
            tags = el.get("tags", {})
            x, y = self.proj.forward(el["lat"], el["lon"])
            x, y = float(x), float(y)
            if not self.inside(x, y):
                continue
            if tags.get("natural") == "tree":
                if census is None or census.query([x, y])[0] > 3.0:
                    props.append((PROP_TREE, x, y, 10.0, float(rng.uniform(0, 2 * math.pi)), el["id"]))
                continue
            if tags.get("highway") == "traffic_signals":
                signals.append((x, y))
                continue
            for key in ("highway", "emergency", "amenity", "barrier"):
                k = osm_kind.get(tags.get(key))
                if k:
                    props.append((k, x, y, {PROP_LAMP: 9.0, PROP_HYDRANT: 0.8, PROP_BENCH: 1.8, PROP_BIN: 0.9,
                                            PROP_BOLLARD: 0.9}[k], 0.0, el["id"]))
                    counts[k] = counts.get(k, 0) + 1
                    break
        props = [(k, x, y, s, yaw, oid) for k, x, y, s, yaw, oid in props]
        hydrants = [(x, y) for k, x, y, *_ in props if k == PROP_HYDRANT]
        bus = [self.P([[el["lon"], el["lat"]]])[0] for el in self.osm if el["type"] == "node" and
               el.get("tags", {}).get("highway") == "bus_stop"]
        props += self.signal_poles(signals)
        props += self.kerb_props(rng, hydrants, bus, counts)
        # Heights: on the ground, sidewalk props on the kerb's 15 cm.
        self.props = []
        sw = PolygonSet(self.sidewalk_polys)
        xs = np.array([p[1] for p in props]); ys = np.array([p[2] for p in props])
        gz = self.ground(xs, ys) if len(props) else []
        on_sw = sw.contains(xs, ys) if len(props) else []
        for p, z, s in zip(props, gz, on_sw):
            k, x, y, size, yaw, oid = p
            self.props.append((k, x, y, float(z) + (0.15 if s else 0.0), yaw, size, oid))
        tally = {}
        for p in self.props:
            tally[p[0]] = tally.get(p[0], 0) + 1
        names = {PROP_TREE: "trees", PROP_LAMP: "lamps", PROP_HYDRANT: "hydrants", PROP_BENCH: "benches",
                 PROP_SIGNAL: "signals", PROP_CAR: "parked cars", PROP_BIN: "bins", PROP_BOLLARD: "bollards"}
        log("props: " + ", ".join("%d %s" % (n, names.get(k, k)) for k, n in sorted(tally.items())))

    def signal_poles(self, signals):
        """A traffic-signal pole at each corner of a signalled intersection: the kerb point nearest the node in each
        quarter between the roads meeting there, 0.6 m back onto the sidewalk."""
        out = []
        if not self.kerbs or not signals:
            return out
        pts = np.vstack(self.kerbs)
        tree = cKDTree(pts)
        roads = [(kind, ln[5]) for ln in self.lines for kind in [ln[0]] if kind in VEHICLE_ROADS]
        for sx, sy in signals:
            # Direction of a road through the node, for the quarters.
            best, theta = 1e9, 0.0
            for _, rp in roads:
                d = np.hypot(rp[:, 0] - sx, rp[:, 1] - sy)
                i = int(np.argmin(d))
                if d[i] < best and len(rp) > 1:
                    j = i + 1 if i + 1 < len(rp) else i - 1
                    v = rp[j] - rp[i]
                    best, theta = d[i], math.atan2(v[1], v[0])
            idx = tree.query_ball_point([sx, sy], 22.0)
            corner = {}
            for i in idx:
                v = pts[i] - (sx, sy)
                dist = math.hypot(v[0], v[1])
                if dist < 3.0:
                    continue
                q = int(((math.atan2(v[1], v[0]) - theta) % (2 * math.pi)) // (math.pi / 2))
                if q not in corner or dist < corner[q][0]:
                    corner[q] = (dist, v)
            for dist, v in corner.values():
                u = v / dist
                p = np.array([sx, sy]) + v + u * 0.6
                out.append((PROP_SIGNAL, float(p[0]), float(p[1]), 6.0, math.atan2(-u[1], -u[0]), 0))
        return out

    def kerb_props(self, rng, hydrants, bus, counts):
        """Along the city's curb lines: parked cars on the roadbed side (streets more than avenues; none near
        corners, hydrants or bus stops), and street lamps and hydrants on the sidewalk side where OSM has few."""
        out = []
        inter = cKDTree(self.intersections) if len(self.intersections) else None
        hyd = cKDTree(np.array(hydrants)) if hydrants else None
        bst = cKDTree(np.array(bus)) if bus else None
        avenues = [ln[5] for ln in self.lines if ln[0] in (3, 4) or "Avenue" in self.strings[ln[4]] or
                   "Broadway" in self.strings[ln[4]]]
        av_pts = np.vstack(avenues) if avenues else np.zeros((0, 2))
        av_tree = cKDTree(av_pts) if len(av_pts) else None
        kerb_len = sum(float(np.hypot(*np.diff(k, axis=0).T).sum()) for k in self.kerbs)
        want_lamps = counts.get(PROP_LAMP, 0) < 0.3 * kerb_len / 30.0
        want_hyd = counts.get(PROP_HYDRANT, 0) < 0.3 * kerb_len / 90.0
        for k in self.kerbs:
            seg = np.diff(k, axis=0)
            L = np.hypot(seg[:, 0], seg[:, 1])
            total = float(L.sum())
            if total < 4.0:
                continue
            cum = np.concatenate([[0.0], np.cumsum(L)])

            def at(s):
                i = min(int(np.searchsorted(cum, s, side="right")) - 1, len(L) - 1)
                u = seg[i] / max(L[i], 1e-9)
                return k[i] + u * (s - cum[i]), u
            # Which side is the roadbed: test 1.5 m to the left of the middle.
            p, u = at(total / 2)
            left = np.array([-u[1], u[0]])
            road_left = self.roadbed_set.contains([p[0] + 1.5 * left[0]], [p[1] + 1.5 * left[1]])[0]
            side = 1.0 if road_left else -1.0
            # Cars.
            s = 3.0
            while s < total - 3.0:
                p, u = at(s)
                n = np.array([-u[1], u[0]]) * side
                if (inter is None or inter.query(p)[0] > 14.0) and (hyd is None or hyd.query(p)[0] > 5.0) and \
                        (bst is None or bst.query(p)[0] > 20.0):
                    on_av = av_tree is not None and av_tree.query(p)[0] < 18.0
                    if rng.random() < (0.3 if on_av else 0.8):
                        c = p + n * 1.1
                        if self.roadbed_set.contains([c[0]], [c[1]])[0]:
                            length = float(rng.uniform(4.2, 5.3))
                            yaw = math.atan2(u[1], u[0]) + (math.pi if rng.random() < 0.5 else 0.0)
                            out.append((PROP_CAR, float(c[0]), float(c[1]), length, yaw, 0))
                s += float(rng.uniform(6.2, 7.2))
            # Lamps every 30 m, hydrants every 90 m, on the sidewalk behind the kerb.
            for want, kind, step, back, size in ((want_lamps, PROP_LAMP, 30.0, 0.5, 9.0),
                                                 (want_hyd, PROP_HYDRANT, 90.0, 0.4, 0.8)):
                if not want:
                    continue
                s = step / 2
                while s < total:
                    p, u = at(s)
                    q = p - np.array([-u[1], u[0]]) * side * back
                    if inter is None or inter.query(q)[0] > 8.0:
                        out.append((kind, float(q[0]), float(q[1]), size, math.atan2(u[1], u[0]), 0))
                    s += step
        return out

    # ---------------------------------------------------------------------------------------------- writing
    def write(self):
        out = bytearray()

        def ring(r):
            out.extend(struct.pack("<I", len(r)))
            out.extend(np.asarray(r, "<f4").tobytes())

        def polygon(p):
            out.extend(struct.pack("<H", len(p)))
            for r in p:
                ring(r)

        chunks = []

        def chunk(tag, fill):
            del out[:]
            fill()
            chunks.append((tag, bytes(out)))

        def terr():
            nx, ny, gx, gy, sp, zb, h = self.terrain
            out.extend(struct.pack("<IIffff", nx, ny, gx, gy, sp, zb))
            out.extend(h.astype("<i2").tobytes())

        def bldg():
            out.extend(struct.pack("<I", len(self.buildings)))
            for i, r in enumerate(self.buildings):
                out.extend(struct.pack("<IBQIQffBHHII", i, r["otype"], r["oid"], r["bin"], r["bbl"], r["ground"],
                                       r["height"], r["hsrc"], min(r["floors"], 65535), r["year"], self.s(r["cls"]),
                                       self.s(r["osm"])))
                polygon(r["poly"])
                out.extend(bytes(r["party"]))

        def part():
            out.extend(struct.pack("<I", len(self.parts)))
            for b, mh, h, poly in self.parts:
                out.extend(struct.pack("<Iff", b, mh, h))
                polygon(poly)

        def area():
            out.extend(struct.pack("<I", len(self.areas)))
            for kind, flags, poly in self.areas:
                out.extend(struct.pack("<BB", kind, flags))
                polygon(poly)

        def line():
            out.extend(struct.pack("<I", len(self.lines)))
            for kind, lanes, flags, width, name, pts in self.lines:
                out.extend(struct.pack("<BBBfI", kind, lanes, flags, width, name))
                ring(pts)

        def prop():
            out.extend(struct.pack("<I", len(self.props)))
            for k, x, y, z, yaw, size, oid in self.props:
                out.extend(struct.pack("<BfffffQ", k, x, y, z, yaw, size, oid))
                del k

        chunk(b"TERR", terr)
        chunk(b"BLDG", bldg)
        chunk(b"PART", part)
        chunk(b"AREA", area)
        chunk(b"LINE", line)
        chunk(b"PROP", prop)

        def strs():  # last: the other chunks add strings
            out.extend(struct.pack("<I", len(self.strings)))
            for t in self.strings:
                out.extend(t.encode("utf-8") + b"\0")
        chunk(b"STRS", strs)
        chunks.insert(0, chunks.pop())

        land = (self.x1 - self.x0) * (self.y1 - self.y0) / 1e6
        spawn = self.spawn()
        header = {
            "id": self.id, "name": self.spec["name"], "area": self.spec["area"], "area_km2": round(land, 3),
            "bbox": {"south": self.S, "west": self.W, "north": self.N, "east": self.E},
            "origin": {"lat": self.lat0, "lon": self.lon0, "z": round(self.origin_z, 3)},
            "projection": "+proj=tmerc +lat_0=%s +lon_0=%s +k=1 +x_0=0 +y_0=0 +ellps=WGS84" % (self.lat0, self.lon0),
            "rect": [round(self.x0, 2), round(self.y0, 2), round(self.x1, 2), round(self.y1, 2)],
            "spawn": spawn,
            "built": datetime.date.today().isoformat(),
            "format": FORMAT_VERSION,
            "counts": {"buildings": len(self.buildings), "parts": len(self.parts), "areas": len(self.areas),
                       "lines": len(self.lines), "props": len(self.props)},
            "credits": ["Map data \u00a9 OpenStreetMap contributors, ODbL 1.0 (openstreetmap.org/copyright)",
                        "Buildings, sidewalks, roadbeds, curbs, street trees and tax lots: NYC Open Data, City of "
                        "New York",
                        "Elevation: U.S. Geological Survey, 3D Elevation Program"],
            "sources": self.sources,
        }
        hb = json.dumps(header, ensure_ascii=False, indent=1).encode("utf-8")
        path = os.path.join(ROOT, "maps", self.id + ".dcmap")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path + ".part", "wb") as f:
            f.write(b"DCMAP" + struct.pack("<B", FORMAT_VERSION) + struct.pack("<I", len(hb)) + hb)
            for tag, payload in chunks:
                f.write(tag + struct.pack("<I", len(payload)) + payload)
        os.replace(path + ".part", path)
        log("wrote %s: %.2f MB, %.2f km2, chunks %s" % (os.path.relpath(path, ROOT), os.path.getsize(path) / 1e6,
                                                         land, ", ".join("%s %.0f kB" % (t.decode(), len(p) / 1e3)
                                                                         for t, p in chunks)))

    def spawn(self):
        """Where the player starts: on a sidewalk 2.5 m in from the kerb, as near the map's middle as there is one,
        facing along the kerb. (The nearest kerb alone can edge a plaza or a traffic island, with no sidewalk by it.)"""
        walks = PolygonSet(self.sidewalk_polys)
        cand = []  # (distance from the origin, point on a kerb, unit vector along it), every 2 m
        for k in self.kerbs:
            for a, b in zip(k[:-1], k[1:]):
                seg = b - a
                n = max(1, int(np.hypot(*seg) // 2.0))
                u = seg / max(np.hypot(*seg), 1e-9)
                for t in (np.arange(n) + 0.5) / n:
                    p = a + seg * t
                    cand.append((float(np.hypot(*p)), p, u))
        cand.sort(key=lambda c: c[0])
        for _, p, u in cand[:20000]:
            for side in (1.0, -1.0):
                q = p + np.array([-u[1], u[0]]) * side * 2.5
                if walks.contains([q[0]], [q[1]])[0]:
                    return {"x": round(float(q[0]), 2), "y": round(float(q[1]), 2),
                            "yaw": round(math.atan2(u[1], u[0]), 4)}
        log("spawn: no sidewalk by any kerb near the middle; the player starts at the origin")
        return {"x": 0.0, "y": 0.0, "yaw": 0.0}

def main():
    global REFRESH, OFFLINE
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("area")
    ap.add_argument("--refresh", action="store_true", help="download everything again")
    ap.add_argument("--offline", action="store_true", help="use only what is already downloaded")
    a = ap.parse_args()
    REFRESH, OFFLINE = a.refresh, a.offline
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "areas.json")) as f:
        areas = json.load(f)
    if a.area not in areas:
        raise SystemExit("build_map: no area %s in areas.json (%s)" % (a.area, ", ".join(areas)))
    t = time.time()
    Builder(a.area, areas[a.area]).build()
    log("done in %.1f s" % (time.time() - t))


if __name__ == "__main__":
    sys.exit(main())
