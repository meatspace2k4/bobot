#!/usr/bin/env python3
"""Mapper sidecar: camera pictures + the robot's odometry pose -> a floor map.

Each picture goes through Depth Anything 3 (metric model): one depth per pixel, in metres. With the
camera pose the server attaches to the picture (position and heading from the daemon's wheel + IMU
odometry, head angle from the gimbal, lens height), every pixel becomes a point in the room. Points at
floor height mark a cell free; points between the floor and Beni's own height mark it occupied.

  GET /map                     {rev, res, frames, cells: [[ix, iy, occupied]]}
  GET /point?x=&y=             floor point under a picture pixel (0..1)        -> {point: {x, y}} | {point: null}
  GET /plan?fx=&fy=&tx=&ty=    route through mapped free space                 -> {path: [{x, y}]} | {path: null}
  GET /frontier?fx=&fy=        route to the nearest edge of unmapped space     -> {path: [...]} | {path: null}

Offline check:  mapper.py --image frame.jpg --height 0.25   prints where the floor lands.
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
MAX_RANGE = 4.0       # metres: depth beyond this is not written to the map
CLEARANCE = 1         # cells kept between a route and anything occupied (Beni is 0.19 m across the wheels)
MIN_HITS = 3
BLIND = 6             # cells: how far from Beni a route may begin (the floor under the lens is out of view)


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


def to_world(right, down, fwd, pose):
    # level the camera frame with the head IMU: undo roll (about forward), then pitch (about right)
    cr, sr, cp, sp = math.cos(pose["roll"]), math.sin(pose["roll"]), math.cos(pose["pitch"]), math.sin(pose["pitch"])
    right, down = right * cr - down * sr, right * sr + down * cr
    fwd, down = fwd * cp + down * sp, down * cp - fwd * sp
    c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
    return pose["x"] + fwd * c + right * s, pose["y"] + fwd * s - right * c, pose["h"] - down


class Grid:
    def __init__(self):
        self.free, self.occ = {}, {}
        self.rev = self.frames = 0
        self.last = None   # (wx, wy, wz) of the latest picture, for /point
        self.lock = threading.Lock()

    def add(self, wx, wy, wz, fwd):
        ok = (fwd > 0.15) & (fwd < MAX_RANGE)
        ix = np.round(wx / RES).astype(np.int32); iy = np.round(wy / RES).astype(np.int32)
        fl = ok & (wz < FLOOR_TOP); ob = ok & (wz >= FLOOR_TOP) & (wz < BODY_TOP)
        with self.lock:
            for mask, d in ((fl, self.free), (ob, self.occ)):
                cells, n = np.unique(np.stack([ix[mask], iy[mask]], 1), axis=0, return_counts=True)
                for (a, b), k in zip(cells.tolist(), n.tolist()):
                    d[(a, b)] = d.get((a, b), 0) + k
            self.last = (wx, wy, wz)
            self.rev += 1; self.frames += 1

    def state(self, c):
        """True occupied, False free, None unknown."""
        o, f = self.occ.get(c, 0), self.free.get(c, 0)
        if o >= MIN_HITS and o > 0.3 * f: return True
        if f >= MIN_HITS: return False
        return None

    def cells(self):
        with self.lock:
            out = []
            for c in set(self.free) | set(self.occ):
                s = self.state(c)
                if s is not None: out.append([c[0], c[1], 1 if s else 0])
            return out

    def blocked(self):
        occ = {c for c in self.occ if self.state(c)}
        return {(a + i, b + j) for a, b in occ for i in range(-CLEARANCE, CLEARANCE + 1) for j in range(-CLEARANCE, CLEARANCE + 1)}

    def passable(self, c, blocked): return c not in blocked and self.state(c) is False

    def route(self, start, goal=None):
        """A* to `goal`, or (goal None) breadth-first to the nearest free cell that borders unmapped space."""
        with self.lock:
            blocked = self.blocked()
            nb = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
            # The camera cannot see the floor under Beni: the route begins at the mapped free cell nearest to it.
            near = [(a, b) for a in range(start[0] - BLIND, start[0] + BLIND + 1) for b in range(start[1] - BLIND, start[1] + BLIND + 1)
                    if self.passable((a, b), blocked)]
            if not near: return None
            start = min(near, key=lambda c: math.hypot(c[0] - start[0], c[1] - start[1]))
            came = {start: None}
            if goal is None:
                q = deque([start]); end = None
                while q:
                    c = q.popleft()
                    far = abs(c[0] - start[0]) + abs(c[1] - start[1]) >= 5
                    if far and any(self.state((c[0] + i, c[1] + j)) is None and (c[0] + i, c[1] + j) not in self.occ for i, j in nb[:4]):
                        end = c; break
                    for i, j in nb[:4]:
                        n = (c[0] + i, c[1] + j)
                        if n not in came and self.passable(n, blocked): came[n] = c; q.append(n)
                if end is None: return None
            else:
                if not self.passable(goal, blocked): return None
                cost = {start: 0.0}; pq = [(0.0, start)]; end = None
                while pq:
                    _, c = heapq.heappop(pq)
                    if c == goal: end = c; break
                    for i, j in nb:
                        n = (c[0] + i, c[1] + j)
                        if not self.passable(n, blocked): continue
                        g = cost[c] + math.hypot(i, j)
                        if g < cost.get(n, 1e18):
                            cost[n] = g; came[n] = c
                            heapq.heappush(pq, (g + math.hypot(goal[0] - n[0], goal[1] - n[1]), n))
                if end is None: return None
            path = []
            while end is not None: path.append(end); end = came[end]
            path.reverse()
            return [{"x": a * RES, "y": b * RES} for a, b in path[:1] + path[3::3] + path[-1:]]

    def point(self, x, y):
        with self.lock:
            if self.last is None: return None
            wx, wy, wz = self.last
            h, w = wz.shape
            v, u = min(h - 1, int(y * h)), min(w - 1, int(x * w))
            if wz[v, u] >= FLOOR_TOP: return None   # not floor: the caller falls back to geometry
            return {"x": float(wx[v, u]), "y": float(wy[v, u])}


GRID = Grid()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a): pass

    def do_GET(self):
        u = urlparse(self.path); q = {k: float(v[0]) for k, v in parse_qs(u.query).items()}
        cell = lambda a, b: (round(q[a] / RES), round(q[b] / RES))
        try:
            if u.path == "/map": out = {"rev": GRID.rev, "res": RES, "frames": GRID.frames, "cells": GRID.cells()}
            elif u.path == "/point": out = {"point": GRID.point(q["x"], q["y"])}
            elif u.path == "/plan": out = {"path": GRID.route(cell("fx", "fy"), cell("tx", "ty"))}
            elif u.path == "/frontier": out = {"path": GRID.route(cell("fx", "fy"))}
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
        r, d, f = depth.points(Image.open(a.image))
        wx, wy, wz = to_world(r, d, f, {"x": 0, "y": 0, "yaw": 0, "h": a.height, "pitch": math.radians(a.pitch), "roll": 0})
        f = wx
        h, w = f.shape
        print(f"depth {w}x{h} in {time.time() - t:.2f}s on {depth.dev}; forward range {f.min():.2f}..{f.max():.2f} m, median {np.median(f):.2f} m")
        for name, rows in (("bottom 10% of picture", slice(int(h * .9), h)), ("60-70% down", slice(int(h * .6), int(h * .7))), ("centre row", slice(h // 2 - 2, h // 2 + 2))):
            mid = slice(w // 3, 2 * w // 3)
            print(f"  {name:22s}: forward {np.median(f[rows, mid]):5.2f} m, height above floor {np.median(wz[rows, mid]):+.2f} m")
        GRID.add(wx, wy, wz, f)
        c = GRID.cells()
        print(f"  map cells: {sum(1 for x in c if not x[2])} free, {sum(1 for x in c if x[2])} occupied")
        return

    srv = ThreadingHTTPServer(("127.0.0.1", a.port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"mapper on :{a.port}, pictures from {a.server}, depth on {depth.dev}", flush=True)
    seen = None
    while True:
        try:
            with urllib.request.urlopen(a.server + "/internal/frame", timeout=3) as resp:
                if resp.status != 200 or resp.headers.get("X-Seq") == seen: time.sleep(0.2); continue
                seen = resp.headers.get("X-Seq"); pose = json.loads(resp.headers["X-Pose"]); jpeg = resp.read()
        except OSError:
            time.sleep(1); continue
        r, d, f = depth.points(Image.open(io.BytesIO(jpeg)))
        GRID.add(*to_world(r, d, f, pose), f)


if __name__ == "__main__":
    main()
