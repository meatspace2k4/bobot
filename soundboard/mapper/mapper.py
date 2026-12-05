#!/usr/bin/env python3
"""Mapper sidecar: camera pictures + the robot's pose -> an occupancy map, routes and headings.

Each picture goes through Depth Anything 3 (metric model). With the camera pose the server attaches to
the picture (position and heading from odometry, head angle from the gimbal, tilt from the head IMU,
lens height), a grid of rays through the picture is cast into the map:

  a ray that ends on something between the floor and Beni's height marks that cell occupied and the
  cells it crossed free; a ray that ends on the floor marks the cells up to the floor point free.

Every cell gets at most one vote per picture (log-odds), so a cell seen wrongly once is corrected by
later pictures, standing still or driving.

  GET /map                     {rev, res, frames, cells: [[ix, iy, occupied]]}
  GET /point?x=&y=             floor point under a picture pixel (0..1)       -> {point: {x, y} | null}
  GET /heading?fx=&fy=&tx=&ty= which way to drive now to reach (tx, ty)       -> {heading, dist, path} | {heading: null}
  GET /frontiers?fx=&fy=       reachable edges of unmapped space              -> {frontiers: [{id, x, y, width, dist}]}

Offline check:  mapper.py --image frame.jpg --height 0.25 --pitch 3
"""
import argparse, heapq, io, json, math, pathlib, threading, time, urllib.request
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import numpy as np
import torch
from PIL import Image
from depth_anything_3.api import DepthAnything3

HFOV_DEG = json.loads(pathlib.Path(__file__).with_name("camera.json").read_text())["hfov_deg"]   # from calibrate.py
RES = 0.10            # metres per map cell
FLOOR_TOP = 0.06      # a point below this height is floor
BODY_TOP = 0.60       # a point between FLOOR_TOP and this is something Beni can hit
MAX_RANGE = 4.0       # metres: rays are not carried into the map beyond this
STRIDE = 4            # every STRIDE-th pixel of the depth picture is one ray
L_OCC, L_FREE, L_MAX = 0.85, -0.40, 3.5   # log-odds: one "occupied" vote (p 0.7), one "free" vote (p 0.4), clamp
CLEARANCE = 2         # cells kept between a route and anything occupied (Beni is 0.19 m across the wheels)
BODY_R = 0.15         # metres: the floor under Beni is free
BLIND = 6             # cells: how far from Beni / from a goal the route may begin / end
LOOKAHEAD = 0.40      # metres along the route that the heading points at
NB4 = [(1, 0), (-1, 0), (0, 1), (0, -1)]
NB8 = NB4 + [(1, 1), (1, -1), (-1, 1), (-1, -1)]


class Depth:
    def __init__(self):
        self.dev = "mps" if torch.backends.mps.is_available() else "cpu"
        self.model = DepthAnything3.from_pretrained("depth-anything/DA3METRIC-LARGE").to(self.dev).eval()

    def points(self, img):
        """PIL image -> (right, down, fwd) camera-frame arrays in metres, shape (h, w)."""
        with torch.no_grad():
            pred = self.model.inference([np.asarray(img.convert("RGB"))], process_res=504)
        d = np.asarray(pred.depth[0], dtype=np.float32)
        h, w = d.shape
        f = (w / 2) / math.tan(math.radians(HFOV_DEG / 2))   # focal length in pixels at this size
        z = f * d / 300.0                                    # DA3 metric: metres = focal * output / 300
        u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
        return (u - (w - 1) / 2) / f * z, (v - (h - 1) / 2) / f * z, z


def level(right, down, fwd, pose):
    """Camera frame -> gravity-levelled camera frame, using the head IMU: undo roll (about forward), then pitch."""
    cr, sr, cp, sp = math.cos(pose["roll"]), math.sin(pose["roll"]), math.cos(pose["pitch"]), math.sin(pose["pitch"])
    right, down = right * cr - down * sr, right * sr + down * cr
    return right, down * cp - fwd * sp, fwd * cp + down * sp


class Grid:
    def __init__(self):
        self.L = {}        # cell -> log-odds of being occupied
        self.rev = self.frames = 0
        self.last = None   # (floor mask, world x, world y) of the latest picture's floor points, for /point
        self.lock = threading.Lock()

    # ---- building ----
    def add(self, right, down, fwd, pose):
        """One picture. right/down/fwd: levelled camera-frame points (metres). pose: x, y, yaw, h of the camera."""
        c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
        cx, cy, h = pose["x"], pose["y"], pose["h"]
        height = h - down
        floor = (height < FLOOR_TOP) & (down > 1e-3)
        # A floor ray ends where it meets the floor plane (lens height and tilt), or sooner if the model puts the
        # surface nearer: the foot of a wall reads as floor height, and its ray must not run on through the wall.
        t = np.where(floor, np.minimum(h / np.maximum(down, 1e-3), 1.0), 1.0)
        ax, ay = fwd * t, right * t                         # along the camera heading, to its right
        wx, wy = cx + ax * c + ay * s, cy + ax * s - ay * c
        rng = np.hypot(ax, ay)
        hit = (height >= FLOOR_TOP) & (height < BODY_TOP) & (fwd > 0.15) & (rng <= MAX_RANGE)
        ray = (floor | ((height >= FLOOR_TOP) & (height < BODY_TOP) & (fwd > 0.15)))
        sl = (slice(None, None, STRIDE), slice(None, None, STRIDE))
        ex, ey, er, eray, ehit = wx[sl][ray[sl]], wy[sl][ray[sl]], rng[sl][ray[sl]], None, hit[sl][ray[sl]]
        k = np.minimum(1.0, MAX_RANGE / np.maximum(er, 1e-6))   # rays longer than MAX_RANGE are cut there
        ex, ey = cx + (ex - cx) * k, cy + (ey - cy) * k
        n = int(math.ceil(MAX_RANGE / (RES / 2)))
        frac = np.linspace(0.0, 1.0, n, dtype=np.float32)[None, :]
        px, py = cx + (ex[:, None] - cx) * frac, cy + (ey[:, None] - cy) * frac
        free = set(map(tuple, np.unique(np.stack([np.round(px / RES), np.round(py / RES)], -1).reshape(-1, 2).astype(np.int32), axis=0).tolist()))
        occ = set(map(tuple, np.unique(np.stack([np.round(ex[ehit] / RES), np.round(ey[ehit] / RES)], -1).astype(np.int32), axis=0).tolist()))
        r = int(math.ceil(BODY_R / RES))
        bx, by = round(pose.get("bx", cx) / RES), round(pose.get("by", cy) / RES)
        body = {(bx + i, by + j) for i in range(-r, r + 1) for j in range(-r, r + 1) if math.hypot(i, j) * RES <= BODY_R}
        free = (free - occ) | body
        occ -= body
        with self.lock:
            for cell in free: self.L[cell] = max(-L_MAX, self.L.get(cell, 0.0) + L_FREE)
            for cell in occ: self.L[cell] = min(L_MAX, self.L.get(cell, 0.0) + L_OCC)
            self.last = (floor, wx, wy)
            self.rev += 1; self.frames += 1
        return len(free), len(occ)

    def state(self, c):
        """True occupied, False free, None unknown."""
        l = self.L.get(c)
        return None if l is None or l == 0 else l > 0

    def cells(self):
        with self.lock:
            return [[c[0], c[1], 1 if l > 0 else 0] for c, l in self.L.items() if l != 0]

    def point(self, x, y):
        with self.lock:
            if self.last is None: return None
            floor, wx, wy = self.last
            h, w = floor.shape
            v, u = min(h - 1, int(y * h)), min(w - 1, int(x * w))
            return {"x": float(wx[v, u]), "y": float(wy[v, u])} if floor[v, u] else None

    # ---- planning (callers hold the lock) ----
    def blocked(self):
        return {(a + i, b + j) for (a, b), l in self.L.items() if l > 0
                for i in range(-CLEARANCE, CLEARANCE + 1) for j in range(-CLEARANCE, CLEARANCE + 1)}

    def nearest(self, c, blocked):
        """The passable cell nearest to c, within BLIND cells (the floor under the lens is never in view)."""
        near = [(a, b) for a in range(c[0] - BLIND, c[0] + BLIND + 1) for b in range(c[1] - BLIND, c[1] + BLIND + 1)
                if (a, b) not in blocked and self.state((a, b)) is False]
        return min(near, key=lambda n: math.hypot(n[0] - c[0], n[1] - c[1])) if near else None

    def astar(self, start, goal, blocked):
        ok = lambda n: n not in blocked and self.state(n) is False
        cost, came, pq = {start: 0.0}, {start: None}, [(0.0, start)]
        while pq:
            _, c = heapq.heappop(pq)
            if c == goal:
                path = []
                while c is not None: path.append(c); c = came[c]
                return path[::-1]
            for i, j in NB8:
                n = (c[0] + i, c[1] + j)
                if not ok(n) or (i and j and not (ok((c[0] + i, c[1])) and ok((c[0], c[1] + j)))): continue   # no corner cutting
                g = cost[c] + math.hypot(i, j)
                if g < cost.get(n, 1e18):
                    cost[n] = g; came[n] = c
                    heapq.heappush(pq, (g + math.hypot(goal[0] - n[0], goal[1] - n[1]), n))
        return None

    def heading(self, fx, fy, tx, ty):
        """Which way to drive from (fx, fy) to get to (tx, ty) through mapped free space."""
        with self.lock:
            blocked = self.blocked()
            start = self.nearest((round(fx / RES), round(fy / RES)), blocked)
            goal = self.nearest((round(tx / RES), round(ty / RES)), blocked)
            path = self.astar(start, goal, blocked) if start and goal else None
        if not path: return {"heading": None}
        pts = [(a * RES, b * RES) for a, b in path]
        dist = math.hypot(pts[0][0] - fx, pts[0][1] - fy) + sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(pts, pts[1:]))
        aim = next((p for p in pts if math.hypot(p[0] - fx, p[1] - fy) >= LOOKAHEAD), pts[-1])
        return {"heading": math.atan2(aim[1] - fy, aim[0] - fx), "dist": dist,
                "end": {"x": pts[-1][0], "y": pts[-1][1]}, "path": [{"x": x, "y": y} for x, y in pts[::3] + pts[-1:]]}

    def frontiers(self, fx, fy):
        """Edges of unmapped space that Beni can drive to: free cells next to unknown ones, grouped."""
        with self.lock:
            blocked = self.blocked()
            start = self.nearest((round(fx / RES), round(fy / RES)), blocked)
            if not start: return []
            steps, q, edge = {start: 0}, deque([start]), set()
            while q:
                c = q.popleft()
                if any(self.state((c[0] + i, c[1] + j)) is None for i, j in NB4): edge.add(c)
                for i, j in NB4:
                    n = (c[0] + i, c[1] + j)
                    if n not in steps and n not in blocked and self.state(n) is False: steps[n] = steps[c] + 1; q.append(n)
        out, seen = [], set()
        for c in edge:
            if c in seen: continue
            group, q = [], deque([c]); seen.add(c)
            while q:
                g = q.popleft(); group.append(g)
                for i, j in NB8:
                    n = (g[0] + i, g[1] + j)
                    if n in edge and n not in seen: seen.add(n); q.append(n)
            if len(group) * RES < 2 * BODY_R: continue   # narrower than Beni
            mx, my = sum(g[0] for g in group) / len(group), sum(g[1] for g in group) / len(group)
            rep = min(group, key=lambda g: math.hypot(g[0] - mx, g[1] - my))
            out.append({"x": rep[0] * RES, "y": rep[1] * RES, "width": round(len(group) * RES, 1), "dist": round(steps[rep] * RES, 1)})
        out.sort(key=lambda f: f["dist"])
        return [{"id": i + 1, **f} for i, f in enumerate(out)]


GRID = Grid()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a): pass

    def do_GET(self):
        u = urlparse(self.path)
        try:
            q = {k: float(v[0]) for k, v in parse_qs(u.query).items()}
            if u.path == "/map": out = {"rev": GRID.rev, "res": RES, "frames": GRID.frames, "cells": GRID.cells()}
            elif u.path == "/point": out = {"point": GRID.point(q["x"], q["y"])}
            elif u.path == "/heading": out = GRID.heading(q["fx"], q["fy"], q["tx"], q["ty"])
            elif u.path == "/frontiers": out = {"frontiers": GRID.frontiers(q["fx"], q["fy"])}
            else: return self.send_error(404)
        except (KeyError, ValueError): return self.send_error(400)
        b = json.dumps(out).encode()
        self.send_response(200); self.send_header("Content-Type", "application/json"); self.send_header("Content-Length", str(len(b))); self.end_headers()
        self.wfile.write(b)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--server", default="http://127.0.0.1:8811")
    ap.add_argument("--port", type=int, default=8812)
    ap.add_argument("--image", help="offline check on one picture")
    ap.add_argument("--height", type=float, default=0.25, help="lens height for --image, metres")
    ap.add_argument("--pitch", type=float, default=0.0, help="camera pitch for --image, degrees, + = looking up")
    a = ap.parse_args()
    depth = Depth()

    if a.image:
        t = time.time()
        pose = {"x": 0, "y": 0, "yaw": 0, "h": a.height, "pitch": math.radians(a.pitch), "roll": 0}
        r, d, f = level(*depth.points(Image.open(a.image)), pose)
        h, w = f.shape
        print(f"depth {w}x{h} in {time.time() - t:.2f}s on {depth.dev}; forward range {f.min():.2f}..{f.max():.2f} m, median {np.median(f):.2f} m")
        for name, rows in (("bottom 10% of picture", slice(int(h * .9), h)), ("60-70% down", slice(int(h * .6), int(h * .7))), ("centre row", slice(h // 2 - 2, h // 2 + 2))):
            mid = slice(w // 3, 2 * w // 3)
            print(f"  {name:22s}: forward {np.median(f[rows, mid]):5.2f} m, height above floor {np.median(a.height - d[rows, mid]):+.2f} m")
        nf, no = GRID.add(r, d, f, pose)
        print(f"  map cells from this picture: {nf} free, {no} occupied")
        return

    srv = ThreadingHTTPServer(("127.0.0.1", a.port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"mapper on :{a.port}, pictures from {a.server}, depth on {depth.dev}", flush=True)
    seen = None
    while True:
        try:
            with urllib.request.urlopen(a.server + "/internal/frame", timeout=3) as resp:
                if resp.status != 200 or resp.headers.get("X-Seq") == seen: time.sleep(0.1); continue
                seen = resp.headers.get("X-Seq"); pose = json.loads(resp.headers["X-Pose"]); jpeg = resp.read()
        except OSError:
            time.sleep(1); continue
        GRID.add(*level(*depth.points(Image.open(io.BytesIO(jpeg))), pose), pose)


if __name__ == "__main__":
    main()
