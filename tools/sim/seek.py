"""Hide-and-seek in the board scene: the firmware's treasure hunt as the robot's ride to the cardboard cutout.

The cutout is a fixed body of the scene, where backrooms_scene.cutout put it when the scene was built. Nothing moves
it. The game is the board's own (md_function_v2, treasure hunt), changed to take its coin, a place to look at and the
way to the coin from outside (x5emu lab/game_patch.py). This is the scene's part, in the board link's process:

  coin()     where the coin is: before the cutout's picture, on floor the robot can stand on and walk to, with the
             cutout in a straight clear line.
  route()    the way from the robot through the hall, round the cutout itself, to the coin, its last leg along the
             line from the cutout through the coin, in the firmware's frame.
  arrived()  how far the robot truly is from the coin, and how far its heading is off the cutout.

seek_game.Game watches the board's game with these and gives it the way. The same is answered at x5emu run/seek.sock
(datagrams, text):

  fw X Y YAW_DEG REPLY_PATH     the robot's place and heading as the firmware has them now (its own world frame, from
                                its [COIN_DIAG] line). Answered at REPLY_PATH with "X Y": the cutout's place in that
                                frame, from where the robot and the cutout are in the scene.
  route X Y YAW_DEG REPLY_PATH  the same robot pose; answered with "X Y X Y ...": route() for it.
The way is found on the hall's own floor plan (backrooms_scene.Floor: the scene's wall solids on a 0.1 m grid)."""
import math
import os
import socket
import threading

import mujoco

import backrooms_scene
import boardsock

FRONT = 1.8          # m before the picture: where the coin is
BEYOND = 2.5         # m beyond the coin, at most, where the way's last leg begins
MOVED = 1.0          # m: a coin moved further than this from its place needs the cutout in a straight clear line
STEP = 0.25          # m between two points of the way, or more
POINTS = 60          # the most way points the game's code reads (x5emu lab/game/hook.c)


def turned(a):
    """An angle (rad) within -pi .. pi."""
    return (a + math.pi) % (2 * math.pi) - math.pi


class Seek:
    def __init__(self, link, x5emu, note=print, game=True):
        """game: also watch the board's game and give it the way (seek_game.Game)."""
        self.L, self.note = link, note
        self.path = os.path.join(x5emu, "run", "seek.sock")
        self.floor, self.walk, self.spot, self.given = None, None, False, None
        threading.Thread(target=self.run, daemon=True).start()
        threading.Thread(target=self.track, daemon=True).start()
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
        """The cutout's place and turn (x, y, yaw) in the scene."""
        m = self.L.b.m
        b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "cutout")
        pos, quat = m.body_pos[b], m.body_quat[b]
        return float(pos[0]), float(pos[1]), 2 * math.atan2(quat[3], quat[0])

    def ground(self):
        """The hall's floor with the cutout standing on it: where the robot can stand and walk. (self.floor is the
        hall's walls alone: what is in the line of sight to the cutout.)"""
        if self.walk is None:
            cx, cy, _ = self.cutout()
            self.walk = self.floor.around(cx, cy, backrooms_scene.REACH)
        return self.walk

    def coin(self):
        """Where the coin is, (x, y) in the scene: on the axis the cutout's picture faces along, FRONT m before it; if
        that is not floor the robot can stand on and walk to with the cutout in a straight clear line on the floor
        grid, the nearest such floor (said when that is more than MOVED m off). None if there is none. Found once:
        the cutout does not move."""
        if self.spot is not False:
            return self.spot
        import numpy as np
        f = self.ground()
        cx, cy, turn = self.cutout()
        # the picture's side of the body is its -y: (sin, -cos) of its turn
        want = (cx + math.sin(turn) * FRONT, cy - math.cos(turn) * FRONT)
        stand = f.inside & (f.dist >= backrooms_scene.WAY)
        if (stand[f.cell(*want)] and math.dist(f.at(f.cell(*want)), want) <= backrooms_scene.CELL
                and self.floor.sees(want, (cx, cy))):
            self.spot = want
            return self.spot
        cells = np.argwhere(stand)
        order = np.argsort(np.hypot(f.xs[cells[:, 0]] - want[0], f.ys[cells[:, 1]] - want[1]))
        self.spot = next((f.at(c) for c in cells[order] if self.floor.sees(f.at(c), (cx, cy))), None)
        if self.spot is None:
            self.note("[seek] FAILED: no place to stand before the cutout")
        elif math.dist(self.spot, want) > MOVED:
            self.note(f"[seek] no floor before the cutout's picture: the coin is {math.dist(self.spot, want):.1f} m from "
                      f"its place there, at the nearest floor to stand on that the cutout is seen from")
        return self.spot

    def in_firmware(self, fx, fy, fyaw, at=None):
        """The cutout's place in the firmware's frame, in which the robot is at (fx, fy) turned fyaw (rad). at: the
        robot's true pose (x, y, yaw) that goes with that; its pose now if not given."""
        cx, cy, _ = self.cutout()
        return self.frame(fx, fy, fyaw, at or self.pose())((cx, cy))

    def frame(self, fx, fy, fyaw, at):
        """The scene's places in the firmware's frame: there the robot is at (fx, fy) turned fyaw while it truly is
        at `at` (x, y, yaw)."""
        x, y, yaw = at
        c, s = math.cos(fyaw - yaw), math.sin(fyaw - yaw)
        return lambda p: (fx + c * (p[0] - x) - s * (p[1] - y), fy + s * (p[0] - x) + c * (p[1] - y))

    def route(self, fx, fy, fyaw, at=None):
        """The way from the robot to the coin, in the firmware's frame in which the robot is at (fx, fy) turned fyaw
        (at: its true pose that goes with that; its pose now if not given): at most POINTS points (x, y), STEP m apart
        or more. Through the hall to an approach point further out on the line from the cutout through the coin (up
        to BEYOND m beyond the coin, as far as the floor is clear), then along that line to the coin, the last point.
        None if the coin has no place. The robot follows it by itself (x5emu lab/game/hook.c)."""
        coin = self.coin()
        if coin is None:
            return None
        f = self.ground()
        x, y, _ = at or self.pose()
        cx, cy, _ = self.cutout()
        n = math.dist(coin, (cx, cy))
        ux, uy = (coin[0] - cx) / n, (coin[1] - cy) / n
        stand = f.inside & (f.dist >= backrooms_scene.WAY)
        far = 0.
        for k in range(1, int(round(BEYOND / backrooms_scene.CELL)) + 1):
            d = k * backrooms_scene.CELL
            if not stand[f.cell(coin[0] + ux * d, coin[1] + uy * d)]:
                break
            far = d
        leg = [(coin[0] + ux * (far - STEP * k), coin[1] + uy * (far - STEP * k)) for k in range(int(far / STEP + 1e-6) + 1)]
        if math.dist(leg[-1], coin) < STEP / 2:
            leg.pop()
        leg.append(coin)
        hall = f.way((x, y), leg[0]) if far else f.way((x, y), coin)
        most = POINTS - len(leg)
        total = sum(math.dist(a, b) for a, b in zip(hall, hall[1:]))
        step, pts, gone = max(STEP, total / most), [], 0.
        for a, b in zip(hall, hall[1:]):
            gone += math.dist(a, b)
            if gone >= step and math.dist(b, leg[0]) >= STEP:
                pts.append(b)
                gone = 0.
        self.given = pts[:most] + leg
        return [self.frame(fx, fy, fyaw, at or self.pose())(p) for p in self.given]

    def track(self):
        """Keeps the robot's true pose of the last seconds, 20 a second: (this Mac's time, x, y, yaw)."""
        import collections
        import time
        self.past = collections.deque(maxlen=400)
        while True:
            self.past.append((time.time(),) + self.pose())
            time.sleep(0.05)

    def pose_at(self, stamp, now=None):
        """The robot's true pose at the board's time `stamp` ("HH:MM:SS.mmm", as the firmware's log lines carry it):
        from the poses kept by track() and the board's clock as the head camera link has it against this Mac's
        (board_robot.HeadCamera.offset, ns this Mac is ahead). The pose now when either is missing or the stamp is
        not of the last 15 s."""
        import time
        offset = getattr(getattr(self.L, "camera", None), "offset", None)
        past = list(getattr(self, "past", ()))
        if offset is None or not past:
            return self.pose()
        now = time.time() if now is None else now
        h, m, s = stamp.split(":")
        in_hour = int(m) * 60 + float(s)                 # the hour is the board's own zone: not used
        age = (now - offset / 1e9 - in_hour) % 3600
        if age > 15:
            return self.pose()
        return min(past, key=lambda p: abs(p[0] - (now - age)))[1:]

    def arrived(self):
        """(metres from the robot's true place to the coin, degrees from its true heading to the cutout, + left)."""
        x, y, yaw = self.pose()
        cx, cy, _ = self.cutout()
        return math.dist((x, y), self.coin()), math.degrees(turned(math.atan2(cy - y, cx - x) - yaw))

    def along(self):
        """(metres from the robot's true place to the way it was last given, metres of that way left from there to
        the coin)."""
        x, y, _ = self.pose()
        pts = [(x, y)] + self.given if len(self.given) < 2 else self.given
        best, rest = None, 0.
        for a, b in reversed(list(zip(pts, pts[1:]))):
            dx, dy = b[0] - a[0], b[1] - a[1]
            t = max(0., min(1., ((x - a[0]) * dx + (y - a[1]) * dy) / ((dx * dx + dy * dy) or 1.)))
            off = math.dist((x, y), (a[0] + t * dx, a[1] + t * dy))
            if best is None or off < best[0]:
                best = (off, rest + (1 - t) * math.hypot(dx, dy))
            rest += math.hypot(dx, dy)
        return best

    def run(self):
        try:
            s = boardsock.bound(self.path)
        except OSError as e:
            self.note(f"[seek] {self.path}: {e}; no hide-and-seek in this scene")
            return
        self.floor = backrooms_scene.Floor()
        cx, cy, _ = self.cutout()
        self.note(f"[seek] hide-and-seek: the cutout is at ({cx:.2f}, {cy:.2f}); asked at {self.path}")
        while True:
            try:
                w = s.recv(256).decode().split()
                if w[:1] == ["fw"]:
                    answer = "%.3f %.3f" % self.in_firmware(float(w[1]), float(w[2]), math.radians(float(w[3])))
                elif w[:1] == ["route"]:
                    answer = " ".join("%.3f %.3f" % p for p in self.route(float(w[1]), float(w[2]), math.radians(float(w[3]))) or [])
                else:
                    continue
                r = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
                r.sendto(answer.encode(), w[-1])
                r.close()
            except (ValueError, IndexError, OSError) as e:
                self.note(f"[seek] {type(e).__name__}: {e}")
