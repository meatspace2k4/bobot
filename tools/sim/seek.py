"""Hide-and-seek in the board scene: the firmware's treasure hunt with the cardboard cutout as its coin.

The cutout stands where the scene put it when it was built (a random place of the hall, backrooms_scene.cutout) and
does not move. The game is the board's own (md_function_v2, treasure hunt), changed to take its coin's place from
outside (x5emu lab/game_patch.py): the coin is given the cutout's place. This is the scene's part, in the board
link's process, at x5emu run/seek.sock (datagrams, text):

  fw X Y YAW_DEG REPLY_PATH   the robot's place and heading as the firmware has them now (its own world frame, from
                              its [COIN_DIAG] line). Answered at REPLY_PATH with "X Y": the cutout's place in that
                              frame, from where the robot and the cutout are in the scene.
  route X Y YAW_DEG REPLY_PATH  the same robot pose; answered with "X Y X Y ...": the whole way from the robot to
                              the cutout in the firmware's frame, the last point the cutout. The game on the board
                              follows it by itself.
  way REPLY_PATH              answered with "TURN LEFT_M STRAIGHT_M": the angle (deg, + left) from the robot's heading
                              to the next point of the shortest way through the hall to the cutout, the metres of way
                              left, and the metres from the robot to the cutout in a straight line. The way goes first
                              to a place FRONT m before the cutout's picture, then to the cutout, so that the robot
                              comes at it from the side its picture is on.

The way is found on the hall's own floor plan (backrooms_scene.Floor: the scene's wall solids on a 0.1 m grid)."""
import math
import os
import socket
import threading

import mujoco

import backrooms_scene
import boardsock

AHEAD = 0.5          # m along the way: the point the robot is steered at
FRONT = 1.8          # m before the picture: where the way to the cutout first leads
ARRIVED = 0.4        # m from that place: from here the way leads to the cutout itself


class Seek:
    def __init__(self, link, x5emu, note=print, game=True):
        """game: also watch the board's game and give it the way (seek_game.Game)."""
        self.L, self.note = link, note
        self.path = os.path.join(x5emu, "run", "seek.sock")
        self.floor, self.front, self.before = None, None, False
        self.solids, self.moved = None, None     # moved: (x, y, yaw) once the cutout has hidden again (hide)
        threading.Thread(target=self.run, daemon=True).start()
        if game:
            import seek_game
            self.game = seek_game.Game(self, x5emu, note)

    def pose(self):
        """The robot's place and heading (x, y, yaw) in the scene."""
        with self.L.b.lock:
            q = self.L.b.d.qpos[:7].copy()
        w, x, y, z = q[3:7]
        return float(q[0]), float(q[1]), math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def cutout(self):
        """The cutout's place and turn (x, y, yaw) in the scene, where it hides now."""
        m, d = self.L.b.m, self.L.b.d
        b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "cutout")
        k = m.body_mocapid[b]
        pos, quat = (d.mocap_pos[k], d.mocap_quat[k]) if k >= 0 else (m.body_pos[b], m.body_quat[b])
        return float(pos[0]), float(pos[1]), 2 * math.atan2(quat[3], quat[0])

    def hide(self, away=4.0):
        """The cutout hides at another place of the hall: one with room for it, that can be walked to, `away` m or
        more from the robot and from where it stood, chosen at random, turned away from its nearest wall or corner
        as at the scene's start. `moved` then holds its place for the viewer's own scene."""
        import json
        import random
        import numpy as np
        f = self.floor
        x, y, _ = self.pose()
        cx, cy, _ = self.cutout()
        ok = np.argwhere(f.inside & (f.dist >= backrooms_scene.CLEAR))
        pts = np.stack([f.xs[ok[:, 0]], f.ys[ok[:, 1]]], 1)
        far = (np.hypot(pts[:, 0] - x, pts[:, 1] - y) >= away) & (np.hypot(pts[:, 0] - cx, pts[:, 1] - cy) >= away)
        nx, ny = (float(v) for v in random.choice(pts[far] if far.any() else pts))
        if self.solids is None:
            self.solids = json.loads((backrooms_scene.HERE / "scene.json").read_text())["solids"]
        turn = backrooms_scene.facing(self.solids, nx, ny)
        with self.L.b.lock:
            backrooms_scene.place(self.L.b.m, self.L.b.d, nx, ny, turn)
        self.front, self.before, self.moved = None, False, (nx, ny, turn)
        self.note(f"[seek] the cutout hides at ({nx:.2f}, {ny:.2f})")

    def in_firmware(self, fx, fy, fyaw):
        """The cutout's place in the firmware's frame, in which the robot is at (fx, fy) turned fyaw (rad)."""
        x, y, yaw = self.pose()
        cx, cy, _ = self.cutout()
        a = fyaw - yaw
        dx, dy = cx - x, cy - y
        return fx + math.cos(a) * dx - math.sin(a) * dy, fy + math.sin(a) * dx + math.cos(a) * dy

    def route(self, fx, fy, fyaw, most=59, step=0.25):
        """The whole way from the robot to the cutout, in the firmware's frame in which the robot is at (fx, fy) turned
        fyaw: at most `most` points (x, y), `step` m apart or more, first to the place before the picture, the last one
        the cutout itself. The robot follows it by itself (x5emu lab/game/hook.c)."""
        x, y, yaw = self.pose()
        cx, cy, _ = self.cutout()
        self.goal(x, y)
        pts = self.floor.way((x, y), self.front)
        pts += self.floor.way(self.front, (cx, cy))[1:] + [(cx, cy)]
        return self.in_frame(pts, (cx, cy), fx, fy, fyaw, most, step)

    def in_frame(self, pts, last, fx, fy, fyaw, most, step):
        """Way points of the scene, thinned to `most` at `step` m or more, ending at `last`, in the firmware's frame."""
        x, y, yaw = self.pose()
        cx, cy = last
        total = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
        step = max(step, total / (most - 1))
        out, gone = [], 0.
        for a, b in zip(pts, pts[1:]):
            gone += math.dist(a, b)
            if gone >= step:
                out.append(b)
                gone = 0.
        out = out[:most - 1] + [(cx, cy)]
        a = fyaw - yaw
        return [(fx + math.cos(a) * (px - x) - math.sin(a) * (py - y), fy + math.sin(a) * (px - x) + math.cos(a) * (py - y))
                for px, py in out]

    def goal(self, x, y):
        """Where the way leads now: the place before the picture until the robot has been there, then the cutout."""
        cx, cy, turn = self.cutout()
        if self.front is None:
            # the picture's side of the body is its -y: (sin, -cos) of its turn
            self.front = self.floor.near(cx + math.sin(turn) * FRONT, cy - math.cos(turn) * FRONT, clear=backrooms_scene.WAY)
        if not self.before and math.dist((x, y), self.front) < ARRIVED:
            self.before = True
            self.note("[seek] the robot is before the cutout's picture; the way now leads to the cutout")
        return (cx, cy) if self.before else self.front

    def way(self):
        x, y, yaw = self.pose()
        cx, cy, _ = self.cutout()
        pts = self.floor.way((x, y), self.goal(x, y))
        left = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
        if not self.before:
            left += math.dist(self.front, (cx, cy))
        aim, gone = pts[-1], 0.
        for a, b in zip(pts, pts[1:]):
            gone += math.dist(a, b)
            if gone >= AHEAD:
                aim = b
                break
        if self.before and len(pts) < 2 or math.dist(aim, (x, y)) < 0.05:
            aim = (cx, cy)                               # the last step: straight at the cutout
        turn = math.degrees(math.atan2(aim[1] - y, aim[0] - x) - yaw)
        turn = (turn + 180) % 360 - 180
        return f"{turn:.1f} {left:.2f} {math.hypot(cx - x, cy - y):.2f}"

    def run(self):
        try:
            s = boardsock.bound(self.path)
        except OSError as e:
            self.note(f"[seek] {self.path}: {e}; no hide-and-seek in this scene")
            return
        self.floor = backrooms_scene.Floor()
        cx, cy, _ = self.cutout()
        self.note(f"[seek] hide-and-seek: the cutout hides at ({cx:.2f}, {cy:.2f}); asked at {self.path}")
        while True:
            try:
                w = s.recv(256).decode().split()
                if w[:1] == ["fw"]:
                    answer = "%.3f %.3f" % self.in_firmware(float(w[1]), float(w[2]), math.radians(float(w[3])))
                elif w[:1] == ["route"]:
                    answer = " ".join("%.3f %.3f" % p for p in self.route(float(w[1]), float(w[2]), math.radians(float(w[3]))))
                elif w[:1] == ["way"]:
                    answer = self.way()
                else:
                    continue
                r = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
                r.sendto(answer.encode(), w[-1])
                r.close()
            except (ValueError, IndexError, OSError) as e:
                self.note(f"[seek] {type(e).__name__}: {e}")
