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
  GET /heading?fx=&fy=&tx=&ty= which way to drive now to reach (tx, ty)       -> {heading, dist, reached, end, path} | {heading: null}
  GET /measured?x=&y=&yaw=&r=  the robot's range sensor reads r metres ahead  -> {}
  GET /frontiers?fx=&fy=       reachable edges of what has been looked at     -> {frontiers: [{id, x, y, width, dist}]}
  GET /look                    a search begins: nothing looked at yet         -> {frames}

--map FILE keeps the map in a file across runs: the real room, as the real Beni's camera has mapped it.
sim/sim_robot.py --room FILE builds the simulated room from that file.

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
FLOOR_UP = 0.8        # a surface is floor when its normal is this close to straight up (cosine)
PATCH = 14            # pixels: the depth model's patch size
BODY_TOP = 0.60     # a thing lower than this is something Beni can hit
PERSON = 0.5          # metres: a person's width; what a search has to be able to tell apart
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
        self.lock = threading.Lock()   # one picture through the model at a time (the map's, or one asked for on /depth)

    def points(self, img):
        """PIL image -> (right, down, fwd) camera-frame arrays in metres, shape (h, w)."""
        with self.lock, torch.no_grad():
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


def reach(h, w):
    """How far a picture is carried into the map: to where one picture row of floor is one map cell deep.
    Beyond that the floor's edge cannot be placed to a cell (the lens is low, so far floor is seen edge-on)."""
    f = (w / 2) / math.tan(math.radians(HFOV_DEG / 2))
    return math.sqrt(RES * h * f)


class Grid:
    def __init__(self):
        self.L = {}        # cell -> log-odds of being occupied
        self.rev = self.frames = 0
        self.viewed = set()   # cells the camera has looked at since look(): what a search has covered
        self.stops = set()    # cells where a looked-along ray's floor ended at something (placed roughly, far away)
        self.mapped = None   # the camera pose of the last picture put into the map
        self.last = None   # (floor mask, world x, world y) of the latest picture's floor points, for /point
        self.shots = deque(maxlen=60)   # the latest mapped pictures: (lens x, y, yaw, per column: farthest floor x, y), for /end
        self.lock = threading.Lock()

    # ---- building ----
    def add(self, right, down, fwd, pose):
        """One picture. right/down/fwd: levelled camera-frame points (metres). pose: x, y, yaw, h of the camera."""
        c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
        cx, cy, h = pose["x"], pose["y"], pose["h"]
        # Distances come from the floor, not from the model's scale. The lens height and tilt are known, so
        # every floor pixel's true distance is known: its ray meets the floor plane. The model says which
        # pixels are floor (surfaces facing up, below the lens; orientation does not depend on its scale) and
        # how far a thing is relative to the floor pixel right under it in the picture.
        P = np.stack([right, down, fwd], -1)
        n = np.cross(np.gradient(P, axis=1), np.gradient(P, axis=0))
        floor = (np.abs(n[..., 1]) > FLOOR_UP * np.linalg.norm(n, axis=-1)) & (down > 1e-3)
        # the model's outermost patch bends away at the picture's border: it takes its neighbour's answer
        floor[:PATCH], floor[-PATCH:] = floor[PATCH], floor[-PATCH - 1]
        floor[:, :PATCH], floor[:, -PATCH:] = floor[:, PATCH:PATCH + 1], floor[:, -PATCH - 1:-PATCH]
        floor &= down > 1e-3
        t = np.ones_like(fwd)                              # per pixel: true distance / model distance
        t[floor] = h / down[floor]
        # Where the floor ends going up the picture, something stands (or hangs in front of farther floor):
        # it takes the scale of the floor pixel under it.
        edge = np.zeros_like(floor)
        edge[:-1] = ~floor[:-1] & floor[1:]
        t[:-1][edge[:-1]] = t[1:][edge[:-1]]
        # A column with no floor at the bottom of the picture: the thing there is nearer than the floor the
        # bottom ray would reach, so the model's distance is cut to that.
        low = ~floor[-1]
        edge[-1] = low
        t[-1, low] = np.where(down[-1, low] > h, h / np.maximum(down[-1, low], 1e-3), 1.0)
        ax, ay = fwd * t, right * t                         # along the camera heading, to its right
        wx, wy = cx + ax * c + ay * s, cy + ax * s - ay * c
        rng = np.hypot(ax, ay)
        far = reach(h, fwd.shape[1])
        hit = edge & (h - down * t < BODY_TOP) & (rng <= far)
        ray = (floor | hit) & ~(edge & low[None, :] & (np.arange(fwd.shape[0])[:, None] == fwd.shape[0] - 1))
        ex, ey, er, ehit = wx[ray], wy[ray], rng[ray], hit[ray]
        keep = ehit | (np.arange(len(ex)) % (STRIDE * STRIDE) == 0)   # every edge; one floor ray in STRIDE x STRIDE
        ex, ey, er, ehit = ex[keep], ey[keep], er[keep], ehit[keep]
        hx, hy = wx[hit], wy[hit]                           # things in the bottom row are marked, with no ray to them
        # What the camera has looked at, for a search: in every picture column, the whole way from the lens to the
        # farthest floor in that column, however far (a person standing anywhere along it would have been in the
        # picture). Whatever that floor ends at stands at its end, known to one picture row: the cells that row
        # covers there are a stop.
        cols = np.arange(fwd.shape[1])
        f = (fwd.shape[1] / 2) / math.tan(math.radians(HFOV_DEG / 2))
        fr = np.where(floor & (down * f >= fwd), rng, 0.0)   # floor at least one picture row below the horizon: it can be placed
        top = fr.argmax(0)
        has = fr[top, cols] > 0
        qx, qy, qr = wx[top, cols][has] - cx, wy[top, cols][has] - cy, fr[top, cols][has]
        ptx, pty = np.full(len(cols), np.nan), np.full(len(cols), np.nan)   # per picture column: where its farthest floor is
        ptx[has], pty[has] = wx[top, cols][has], wy[top, cols][has]
        seen, stops = set(), set()
        if len(qr):
            row = qr * qr / (h * f)                          # the depth of floor one picture row covers at the ray's end
            vf = np.linspace(0.0, 1.0, int(math.ceil(float(qr.max()) / (RES / 2))) + 1, dtype=np.float32)[None, :]
            vx, vy = cx + qx[:, None] * vf, cy + qy[:, None] * vf
            seen = set(map(tuple, np.unique(np.stack([np.round(vx / RES), np.round(vy / RES)], -1).reshape(-1, 2).astype(np.int32), axis=0).tolist()))
            sf = 1.0 + (row / qr)[:, None] * np.linspace(0.0, 1.0, int(math.ceil(float(row.max()) / (RES / 2))) + 1, dtype=np.float32)[None, :]
            sx, sy = cx + qx[:, None] * sf, cy + qy[:, None] * sf
            stops = set(map(tuple, np.unique(np.stack([np.round(sx / RES), np.round(sy / RES)], -1).reshape(-1, 2).astype(np.int32), axis=0).tolist()))
            stops -= seen
        # A ray clears the floor up to its end less the depth of floor its own picture row covers there
        # (the end is known to a row, no better); longer rays are cut at `far`.
        er = np.maximum(er, 1e-6)
        cut = np.minimum(er, far)
        k = (cut - cut * cut / far ** 2 * RES) / er
        ex, ey = cx + (ex - cx) * k, cy + (ey - cy) * k
        n = int(math.ceil(far / (RES / 2)))
        frac = np.linspace(0.0, 1.0, n, dtype=np.float32)[None, :]
        px, py = cx + (ex[:, None] - cx) * frac, cy + (ey[:, None] - cy) * frac
        free = set(map(tuple, np.unique(np.stack([np.round(px / RES), np.round(py / RES)], -1).reshape(-1, 2).astype(np.int32), axis=0).tolist()))
        occ = set(map(tuple, np.unique(np.stack([np.round(hx / RES), np.round(hy / RES)], -1).astype(np.int32), axis=0).tolist()))
        r = int(math.ceil(BODY_R / RES))
        bx, by = round(pose.get("bx", cx) / RES), round(pose.get("by", cy) / RES)
        body = {(bx + i, by + j) for i in range(-r, r + 1) for j in range(-r, r + 1) if math.hypot(i, j) * RES <= BODY_R}
        free = (free - occ) | body
        occ -= body
        with self.lock:
            for cell in free: self.L[cell] = max(-L_MAX, self.L.get(cell, 0.0) + L_FREE)
            for cell in occ: self.L[cell] = min(L_MAX, self.L.get(cell, 0.0) + L_OCC)
            self.viewed |= free | occ | seen
            self.stops = (self.stops - seen | stops) - free
            self.last = (floor, wx, wy)
            self.shots.append((cx, cy, pose["yaw"], ptx, pty))
            self.rev += 1; self.frames += 1
        return len(free), len(occ)

    def save(self, path):
        """The map so far, to a file: the room as the robot has seen it. sim_robot.py --room builds its room from it."""
        with self.lock:
            out = {"res": RES, "top": BODY_TOP, "frames": self.frames, "cells": [[c[0], c[1], l] for c, l in self.L.items() if l != 0]}
        tmp = pathlib.Path(str(path) + ".tmp")
        tmp.write_text(json.dumps(out))
        tmp.replace(path)

    def load(self, path):
        m = json.loads(pathlib.Path(path).read_text())
        if m["res"] != RES: raise SystemExit(f"{path} has {m['res']} m cells, the mapper has {RES} m")
        with self.lock:
            self.L = {(ix, iy): l for ix, iy, l in m["cells"]}
            self.frames = m["frames"]; self.rev += 1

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

    def end(self, fx, fy, left, right):
        """Where the nearest thing stands in the part of the view from (fx, fy) between the directions `left` and
        `right` (yaws): the nearest of the points where the floor ends in those picture columns, in the latest
        mapped picture taken from there (the lens within a cell and a half) looking between them. None: no such
        picture, or no floor in those columns."""
        half = math.tan(math.radians(HFOV_DEG / 2))
        with self.lock:
            for cx, cy, cyaw, px, py in reversed(self.shots):
                wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
                mid = wrap(right + wrap(left - right) / 2)
                if math.hypot(cx - fx, cy - fy) > 1.5 * RES or abs(wrap(cyaw - mid)) >= math.radians(HFOV_DEG / 2): continue
                col = lambda yaw: int(max(0.0, min(1.0, 0.5 + math.tan(max(-1.5, min(1.5, wrap(cyaw - yaw)))) / (2 * half))) * (len(px) - 1))
                u0, u1 = col(left), col(right)
                d = np.hypot(px[u0:u1 + 1] - cx, py[u0:u1 + 1] - cy)
                if np.all(np.isnan(d)): return None
                u = u0 + int(np.nanargmin(d))
                return {"x": float(px[u]), "y": float(py[u])}
            return None

    # ---- planning (callers hold the lock) ----
    def blocked(self):
        return {(a + i, b + j) for (a, b), l in self.L.items() if l > 0
                for i in range(-CLEARANCE, CLEARANCE + 1) for j in range(-CLEARANCE, CLEARANCE + 1)}

    def nearest(self, c, blocked):
        """The passable cell nearest to c, within BLIND cells (the floor under the lens is never in view)."""
        near = [(a, b) for a in range(c[0] - BLIND, c[0] + BLIND + 1) for b in range(c[1] - BLIND, c[1] + BLIND + 1)
                if (a, b) not in blocked and self.state((a, b)) is False]
        return min(near, key=lambda n: math.hypot(n[0] - c[0], n[1] - c[1])) if near else None

    def toward(self, start, goal, blocked):
        """The route through mapped free space from `start` to the reachable cell nearest `goal` (a cell, mapped or not)."""
        ok = lambda n: n not in blocked and self.state(n) is False
        cost, came, pq = {start: 0.0}, {start: None}, [(0.0, start)]
        while pq:
            g, c = heapq.heappop(pq)
            if g > cost[c]: continue
            for i, j in NB8:
                n = (c[0] + i, c[1] + j)
                if not ok(n) or (i and j and not (ok((c[0] + i, c[1])) and ok((c[0], c[1] + j)))): continue   # no corner cutting
                if g + math.hypot(i, j) < cost.get(n, 1e18):
                    cost[n] = g + math.hypot(i, j); came[n] = c
                    heapq.heappush(pq, (cost[n], n))
        c = min(cost, key=lambda n: (math.hypot(n[0] - goal[0], n[1] - goal[1]), cost[n]))
        path = []
        while c is not None: path.append(c); c = came[c]
        return path[::-1]

    def look(self):
        """A search begins: nothing has been looked at yet. -> the picture count now."""
        with self.lock:
            self.viewed, self.stops = set(), set()
            self.mapped = None  # the next picture is mapped wherever it is taken from
            return self.frames

    def repeat(self, pose):
        """Is this picture from the pose the last mapped picture was taken from? Then it is counted and not
        mapped again. The same pose: the lens within half a map cell, and the view turned or tilted by less
        than half a cell at the picture's reach."""
        with self.lock:
            m = self.mapped
            turn = RES / 2 / reach(pose["h"], 504)
            wrap = lambda a: abs(math.atan2(math.sin(a), math.cos(a)))
            if m and math.hypot(pose["x"] - m["x"], pose["y"] - m["y"]) < RES / 2 and all(wrap(pose[k] - m[k]) < turn for k in ("yaw", "pitch", "roll")):
                self.frames += 1
                return True
            self.mapped = pose
            return False

    def measured(self, x, y, yaw, r):
        """The robot's own range sensor: something is r metres ahead of (x, y) along yaw."""
        with self.lock:
            cell = (round((x + r * math.cos(yaw)) / RES), round((y + r * math.sin(yaw)) / RES))
            self.L[cell] = min(L_MAX, self.L.get(cell, 0.0) + L_OCC)
            self.rev += 1

    def heading(self, fx, fy, tx, ty):
        """Which way to drive from (fx, fy) to get to (tx, ty) through mapped free space. The route ends at the
        reachable cell nearest (tx, ty): the destination itself, or as near as the map so far lets Beni get."""
        with self.lock:
            blocked = self.blocked()
            start = self.nearest((round(fx / RES), round(fy / RES)), blocked)
            path = self.toward(start, (round(tx / RES), round(ty / RES)), blocked) if start else None
        if not path: return {"heading": None}
        pts = [(a * RES, b * RES) for a, b in path]
        dist = math.hypot(pts[0][0] - fx, pts[0][1] - fy) + sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(pts, pts[1:]))
        aim = next((p for p in pts if math.hypot(p[0] - fx, p[1] - fy) >= LOOKAHEAD), pts[-1])
        return {"heading": math.atan2(aim[1] - fy, aim[0] - fx), "dist": dist,
                "reached": math.hypot(pts[-1][0] - tx, pts[-1][1] - ty) <= BLIND * RES,
                "end": {"x": pts[-1][0], "y": pts[-1][1]}, "path": [{"x": x, "y": y} for x, y in pts[::3] + pts[-1:]]}

    def frontiers(self, fx, fy):
        """Where space the camera has not looked at since look() can be seen from: floor joined to Beni's (mapped,
        or looked at from afar) right beside such space, with nothing standing between (no occupied cell, no
        stop), grouped. Each: the spot of the group nearest Beni by the way there (x, y), a cell of the
        not-looked-at space beside it to turn the camera to (lx, ly), the group's width, the length of the way."""
        with self.lock:
            wall = {(a + i, b + j) for a, b in self.stops for i in (-1, 0, 1) for j in (-1, 0, 1)}   # stops are placed roughly
            solid = lambda c: self.state(c) is True or c in wall
            blocked = self.blocked()
            start = self.nearest((round(fx / RES), round(fy / RES)), blocked)
            steps, q = ({start: 0}, deque([start])) if start else ({}, deque())
            while q:
                c = q.popleft()
                for i, j in NB4:
                    n = (c[0] + i, c[1] + j)
                    if n not in steps and n not in blocked and n not in wall and (self.state(n) is False or n in self.viewed):
                        steps[n] = steps[c] + 1; q.append(n)
            # Only floor joined to Beni's is an edge: over mapped floor, and over floor looked at from afar up to
            # where something stands (what was looked at can lie past a wall; nothing joins it to here).
            edge = {}                                        # cell -> its neighbours not looked at
            for c in steps:
                open_ = [n for i, j in NB4 if (n := (c[0] + i, c[1] + j)) not in self.viewed and not solid(n)]
                if open_: edge[c] = open_
        sx, sy = fx / RES, fy / RES

        sight = {}

        def clear(n):
            if n not in sight:
                k = int(math.hypot(n[0] - sx, n[1] - sy) * 2) + 1
                sight[n] = not any(solid(c) for t in range(1, k) if (c := (round(sx + (n[0] - sx) * t / k), round(sy + (n[1] - sy) * t / k))) != n)
            return sight[n]

        out, seen = [], set()
        for c in edge:
            if c in seen: continue
            group, q = [], deque([c]); seen.add(c)
            while q:
                g = q.popleft(); group.append(g)
                for i, j in NB8:
                    n = (g[0] + i, g[1] + j)
                    if n in edge and n not in seen: seen.add(n); q.append(n)
            if len(group) * RES < PERSON: continue          # narrower than a person
            # In line of sight from where Beni stands (nothing known to stand on the straight line to it): it is
            # looked at by turning to it, from here. Only space hidden from here is driven to.
            opens = {n for g in group for n in edge[g]}
            # the cell to turn to: the nearest in sight that is a metre away or more (one right beside Beni gives
            # no direction to turn to), else the farthest in sight
            away = lambda n: math.hypot(n[0] - sx, n[1] - sy)
            insight = [n for n in sorted(opens, key=away) if clear(n)]
            vis = next((n for n in insight if away(n) * RES >= 1.0), insight[-1] if insight else None)
            at = min(group, key=steps.get)
            if vis:
                out.append({"x": fx, "y": fy, "lx": vis[0] * RES, "ly": vis[1] * RES, "width": round(len(group) * RES, 1), "dist": 0.0})
                # and the nearest spot beside the part of it that is hidden from here, if it has one
                at = next((g for g in sorted(group, key=steps.get) if steps[g] > 0 and not any(clear(n) for n in edge[g])), None)
                if at is None: continue
            near = {n for g in group if (steps[g] - steps[at]) * RES <= 1.0 for n in edge[g]}   # not looked at, within a metre of there
            mx, my = sum(n[0] for n in near) / len(near), sum(n[1] for n in near) / len(near)
            look = min(near, key=lambda n: math.hypot(n[0] - mx, n[1] - my))
            out.append({"x": at[0] * RES, "y": at[1] * RES, "lx": look[0] * RES, "ly": look[1] * RES,
                        "width": round(len(group) * RES, 1), "dist": round(steps[at] * RES, 1)})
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
            elif u.path == "/end": out = {"point": GRID.end(q["fx"], q["fy"], q["left"], q["right"])}
            elif u.path == "/heading": out = GRID.heading(q["fx"], q["fy"], q["tx"], q["ty"])
            elif u.path == "/look": out = {"frames": GRID.look()}
            elif u.path == "/measured": GRID.measured(q["x"], q["y"], q["yaw"], q["r"]); out = {}
            elif u.path == "/frontiers": out = {"frontiers": GRID.frontiers(q["fx"], q["fy"])}
            else: return self.send_error(404)
        except (KeyError, ValueError): return self.send_error(400)
        b = json.dumps(out).encode()
        self.send_response(200); self.send_header("Content-Type", "application/json"); self.send_header("Content-Length", str(len(b))); self.end_headers()
        self.wfile.write(b)

    def do_POST(self):
        """/depth: a JPEG in, the depth model's distance along the camera's forward axis for every pixel out
        (float16 metres, row by row; X-Shape: rows, columns). bridge/sight.py works the camera's pose out from it."""
        if urlparse(self.path).path != "/depth" or DEPTH is None: return self.send_error(404)
        jpeg = self.rfile.read(int(self.headers.get("Content-Length") or 0))
        fwd = DEPTH.points(Image.open(io.BytesIO(jpeg)))[2].astype(np.float16)
        b = fwd.tobytes()
        self.send_response(200); self.send_header("Content-Type", "application/octet-stream"); self.send_header("X-Shape", f"{fwd.shape[0]},{fwd.shape[1]}")
        self.send_header("Content-Length", str(len(b))); self.end_headers()
        self.wfile.write(b)


DEPTH = None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--server", default="http://127.0.0.1:8811")
    ap.add_argument("--port", type=int, default=8812)
    ap.add_argument("--map", help="the room's map file: read at start when it exists, written after every mapped picture")
    ap.add_argument("--image", help="offline check on one picture")
    ap.add_argument("--height", type=float, default=0.25, help="lens height for --image, metres")
    ap.add_argument("--pitch", type=float, default=0.0, help="camera pitch for --image, degrees, + = looking up")
    a = ap.parse_args()
    global DEPTH
    depth = DEPTH = Depth()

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

    if a.map and pathlib.Path(a.map).exists():
        GRID.load(a.map)
        print(f"map {a.map}: {len(GRID.L)} cells from {GRID.frames} pictures", flush=True)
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
        if GRID.repeat(pose): continue
        GRID.add(*level(*depth.points(Image.open(io.BytesIO(jpeg))), pose), pose)
        if a.map: GRID.save(a.map)


if __name__ == "__main__":
    main()
