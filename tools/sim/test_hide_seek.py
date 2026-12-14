"""Hide-and-seek: the hall's floor plan, the coin's place, the way to it, the coin file, the robot stepped along the
way with the firmware's own steering arithmetic, the firmware's coin line, and the watcher that ends the game."""
import base64
import copy
import ctypes
import math
import os
import random
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import backrooms_scene as br
import seek_game
import seek

X5EMU = os.environ.get("BENI_X5EMU", os.path.expanduser("~/Developer/beni-re/x5emu"))
FLOOR = br.Floor()
SOLIDS = br.json.loads((br.HERE / "scene.json").read_text())["solids"]
SPOTS = br.spots(SOLIDS)
STAND = FLOOR.inside & (FLOOR.dist >= br.WAY)
FAR = tuple(float(v) for v in max(SPOTS, key=lambda p: math.dist(p, br.START)))


def link(x, y, yaw, cutout=(2.0, -4.0), turn=None, floor=FLOOR):
    """A board link as seek.Seek uses it: the robot at (x, y) turned yaw, the cutout a fixed body at `cutout`, turned
    `turn` (as the scene turns it there if not given)."""
    if turn is None:
        turn = br.facing(SOLIDS, *cutout)
    m = mujoco.MjModel.from_xml_string(f"""<mujoco><worldbody>
      <body name="robot" pos="0 0 0.3"><freejoint/><geom size="0.1"/></body>
      <body name="cutout" pos="{cutout[0]} {cutout[1]} 0" quat="{math.cos(turn / 2)} 0 0 {math.sin(turn / 2)}">
        <geom size="0.1" contype="0" conaffinity="0"/></body>
    </worldbody></mujoco>""")
    d = mujoco.MjData(m)
    d.qpos[:7] = (x, y, 0.3, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
    s = seek.Seek.__new__(seek.Seek)
    s.L = types.SimpleNamespace(b=types.SimpleNamespace(m=m, d=d, lock=threading.Lock()))
    s.notes = []
    s.note, s.floor, s.walk, s.spot, s.given = s.notes.append, floor, None, False, None
    return s, m, d


def standable(s):
    """The cells the robot can stand on and walk to, the cutout standing in the hall."""
    g = s.ground()
    return g.inside & (g.dist >= br.WAY)


def put(d, x, y, yaw):
    d.qpos[:7] = (x, y, 0.3, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))


def before(spot):
    """The place FRONT m before the picture of a cutout at `spot`, as the scene turns it."""
    t = br.facing(SOLIDS, *spot)
    return spot[0] + math.sin(t) * seek.FRONT, spot[1] - math.cos(t) * seek.FRONT


def spots_where(test, every=97, most=4):
    """Some of the hall's spots for the cutout that pass `test(spot, place before its picture)`."""
    out = []
    for p in SPOTS[::every]:
        p = (float(p[0]), float(p[1]))
        if test(p, before(p)):
            out.append(p)
            if len(out) == most:
                break
    return out


class Floor(unittest.TestCase):
    def test_start_is_inside(self):
        self.assertTrue(FLOOR.inside[FLOOR.cell(*br.START)])

    def test_near_gives_reachable_clear_floor(self):
        for p in ((0., 0.), (100., 100.), (-100., -3.), br.START, (2.65, -4.29)):
            c = FLOOR.cell(*FLOOR.near(*p))
            self.assertTrue(FLOOR.inside[c], p)
            self.assertGreaterEqual(FLOOR.dist[c], br.CLEAR, p)

    def test_near_keeps_a_place_that_is_already_good(self):
        x, y = FLOOR.near(*SPOTS[100])
        self.assertLess(math.dist((x, y), FLOOR.near(x, y)), 1e-9)

    def test_way_is_connected_and_clear_of_walls(self):
        pts = FLOOR.way(br.START, FAR)
        self.assertLess(math.dist(pts[0], br.START), br.CELL)
        self.assertLess(math.dist(pts[-1], FAR), br.CELL)
        for a, b in zip(pts, pts[1:]):
            self.assertLessEqual(math.dist(a, b), br.CELL * 1.5)
        for p in pts:
            self.assertGreaterEqual(FLOOR.dist[FLOOR.cell(*p)], br.WAY)
        self.assertGreater(sum(math.dist(a, b) for a, b in zip(pts, pts[1:])), math.dist(br.START, FAR) - br.CELL)

    def test_way_to_a_place_inside_a_wall_ends_beside_it(self):
        wall = np.unravel_index(np.argmin(FLOOR.dist), FLOOR.dist.shape)
        pts = FLOOR.way(br.START, FLOOR.at(wall))
        self.assertGreaterEqual(FLOOR.dist[FLOOR.cell(*pts[-1])], br.WAY)
        self.assertGreater(len(pts), 1)

    def test_sees_along_open_floor_and_not_through_a_wall(self):
        wall = FLOOR.at(np.unravel_index(np.argmin(FLOOR.dist), FLOOR.dist.shape))
        self.assertFalse(FLOOR.sees(br.START, wall))
        self.assertFalse(FLOOR.sees(wall, br.START))
        x, y = br.START
        self.assertTrue(FLOOR.sees((x, y), (x + 0.2, y)))


class Cutout(unittest.TestCase):
    def test_it_is_a_fixed_body_and_nothing_moves_it(self):
        br.SPOT = None
        import xml.etree.ElementTree as ET
        import test_backrooms_cutout
        body = ET.fromstring(br.room(test_backrooms_cutout.WORLD)).find('worldbody/body[@name="cutout"]')
        self.assertIsNone(body.get("mocap"))
        self.assertIsNone(body.find("joint"))
        self.assertIsNone(body.find("freejoint"))
        self.assertFalse(hasattr(br, "place"))
        self.assertFalse(hasattr(seek.Seek, "hide"))
        here = Path(__file__).resolve().parent
        for name in ("beni_firmware.py", "board_robot.py", "seek.py", "seek_game.py"):
            text = (here / name).read_text()
            self.assertNotIn('"cutout" in b', text, name)
            self.assertNotIn('body["cutout"]', text, name)

    def test_cutout_is_read_from_the_scene_and_left_where_it_is(self):
        s, m, d = link(*br.START, 0., cutout=(1.5, -2.5), turn=1.2)
        was = (m.body_pos.copy(), m.body_quat.copy())
        x, y, turn = s.cutout()
        self.assertAlmostEqual(x, 1.5)
        self.assertAlmostEqual(y, -2.5)
        self.assertAlmostEqual(turn, 1.2, places=6)
        s.coin()
        s.route(0., 0., 0.)
        s.arrived()
        s.along()
        s.in_firmware(0., 0., 0.)
        np.testing.assert_array_equal(m.body_pos, was[0])
        np.testing.assert_array_equal(m.body_quat, was[1])
        self.assertEqual(m.nmocap, 0)


class Coin(unittest.TestCase):
    def test_before_the_picture_when_that_is_floor(self):
        found = spots_where(lambda p, w: STAND[FLOOR.cell(*w)] and FLOOR.sees(w, p))
        self.assertEqual(len(found), 4)
        for spot in found:
            s, _, _ = link(*br.START, 0., cutout=spot)
            coin, turn = s.coin(), s.cutout()[2]
            self.assertAlmostEqual(math.dist(coin, spot), seek.FRONT, places=6)
            # on the axis the picture faces along (the body's -y)
            self.assertAlmostEqual(math.atan2(coin[1] - spot[1], coin[0] - spot[0]), math.atan2(-math.cos(turn), math.sin(turn)), places=6)
            self.assertEqual(s.notes, [])

    def test_the_nearest_floor_when_that_is_not_floor(self):
        found = spots_where(lambda p, w: not STAND[FLOOR.cell(*w)] and math.dist(FLOOR.near(*w, clear=br.WAY), w) <= seek.MOVED)
        self.assertEqual(len(found), 4)
        for spot in found:
            s, _, _ = link(*br.START, 0., cutout=spot)
            self.nearest_seeing(s, spot)

    def nearest_seeing(self, s, spot):
        """The coin is floor to stand on that the cutout is seen from, and no such floor is nearer the place before
        the picture; it is said when that is more than MOVED m off."""
        coin, want, stand = s.coin(), before(spot), standable(s)
        self.assertTrue(stand[FLOOR.cell(*coin)])
        self.assertTrue(FLOOR.sees(coin, spot))
        cells = np.argwhere(stand)
        nearer = cells[np.hypot(FLOOR.xs[cells[:, 0]] - want[0], FLOOR.ys[cells[:, 1]] - want[1]) < math.dist(coin, want) - 1e-9]
        self.assertFalse(any(FLOOR.sees(FLOOR.at(c), spot) for c in nearer))
        self.assertEqual(len(s.notes), int(math.dist(coin, want) > seek.MOVED), s.notes)
        return coin

    def test_not_behind_a_wall_from_the_cutout(self):
        # floor before the picture, or near it, with a wall between it and the cutout: not the coin's place
        blind = spots_where(lambda p, w: STAND[FLOOR.cell(*w)] and not FLOOR.sees(w, p), every=7, most=2)
        blind += spots_where(lambda p, w: not STAND[FLOOR.cell(*w)] and math.dist(FLOOR.near(*w, clear=br.WAY), w) <= seek.MOVED
                             and not FLOOR.sees(FLOOR.near(*w, clear=br.WAY), p), every=7, most=3)
        self.assertEqual(len(blind), 5)
        for spot in blind:
            s, _, _ = link(*br.START, 0., cutout=spot)
            self.nearest_seeing(s, spot)
            pts = s.route(*br.START, 0.)
            np.testing.assert_allclose(pts[-1], s.coin(), atol=1e-9)

    def test_no_floor_before_the_picture(self):
        # the coin had to move more than MOVED m: logged, and it is the nearest floor to stand on with the cutout in
        # a straight clear line
        found = spots_where(lambda p, w: not STAND[FLOOR.cell(*w)] and math.dist(FLOOR.near(*w, clear=br.WAY), w) > seek.MOVED,
                            every=3, most=2)
        self.assertGreater(len(found), 0)
        for spot in found:
            s, _, _ = link(*br.START, 0., cutout=spot)
            coin = self.nearest_seeing(s, spot)
            self.assertEqual(len(s.notes), 1)
            self.assertIn("no floor before the cutout's picture", s.notes[0])
            pts = s.route(*br.START, 0.)
            np.testing.assert_allclose(pts[-1], coin, atol=1e-9)

    def test_no_place_to_stand_before_the_cutout(self):
        spot = spots_where(lambda p, w: not STAND[FLOOR.cell(*w)] and math.dist(FLOOR.near(*w, clear=br.WAY), w) > seek.MOVED,
                           every=3, most=1)[0]
        blind = copy.copy(FLOOR)
        blind.sees = lambda a, b: False
        s, _, _ = link(*br.START, 0., cutout=spot, floor=blind)
        self.assertIsNone(s.coin())
        self.assertEqual(s.notes[-1], "[seek] FAILED: no place to stand before the cutout")
        self.assertIsNone(s.route(*br.START, 0.))
        self.assertIsNone(s.coin())
        self.assertEqual(sum("FAILED" in t for t in s.notes), 1)         # found once, said once


class Route(unittest.TestCase):
    # cutouts with floor before the picture and room beyond the coin for the last leg
    PLACES = spots_where(lambda p, w: FLOOR.sees(w, p) and STAND[FLOOR.cell(*w)] and STAND[FLOOR.cell(*(np.array(w) + (np.array(w) - p) / seek.FRONT * 0.5))],
                         every=1777, most=8)

    def route(self, spot, A=0., T=(0., 0.), yaw=0.4, start=br.START):
        s, _, _ = link(*start, yaw, cutout=spot)
        fx = T[0] + math.cos(A) * start[0] - math.sin(A) * start[1]
        fy = T[1] + math.sin(A) * start[0] + math.cos(A) * start[1]
        return s, s.route(fx, fy, yaw + A)

    def test_the_last_point_is_the_coin(self):
        self.assertEqual(len(self.PLACES), 8)
        for spot in self.PLACES:
            s, pts = self.route(spot)
            np.testing.assert_allclose(pts[-1], s.coin(), atol=1e-9)
            self.assertLessEqual(len(pts), seek.POINTS)
            self.assertEqual(seek.POINTS, seek_game.POINTS)

    def test_every_point_is_floor_to_walk_on_and_there_is_no_jump(self):
        for spot in self.PLACES:
            s, pts = self.route(spot)
            for p in pts:
                self.assertTrue(standable(s)[FLOOR.cell(*p)], (spot, p))
            self.assertLess(math.dist(pts[0], br.START), 1.0)
            for a, b in zip(pts, pts[1:]):
                self.assertLess(math.dist(a, b), 1.0, spot)

    def test_the_way_goes_round_the_cutout_itself(self):
        # the robot begins behind the cutout, the coin is before its picture: the straight way is through the cutout
        through = 0
        for spot in self.PLACES:
            t = br.facing(SOLIDS, *spot)
            behind = (spot[0] - math.sin(t) * 1.2, spot[1] + math.cos(t) * 1.2)
            if not STAND[FLOOR.cell(*behind)]:
                continue
            s, pts = self.route(spot, start=behind)
            if not standable(s)[FLOOR.cell(*behind)]:
                continue
            through += 1
            np.testing.assert_allclose(pts[-1], s.coin(), atol=1e-9)
            whole = [behind] + pts
            for a, b in zip(whole, whole[1:]):
                for k in range(11):
                    p = (a[0] + (b[0] - a[0]) * k / 10, a[1] + (b[1] - a[1]) * k / 10)
                    self.assertGreaterEqual(math.dist(p, spot), br.REACH + 0.2, (spot, p))
            for p in pts:
                self.assertGreaterEqual(math.dist(p, spot), br.REACH + br.WAY - 1e-6, (spot, p))
        self.assertGreater(through, 0)

    def test_the_last_leg_points_at_the_cutout(self):
        for spot in self.PLACES:
            s, pts = self.route(spot)
            coin = s.coin()
            leg = math.atan2(pts[-1][1] - pts[-2][1], pts[-1][0] - pts[-2][0])
            to = math.atan2(spot[1] - coin[1], spot[0] - coin[0])
            self.assertAlmostEqual(seek.turned(leg - to), 0, places=6, msg=spot)
            # and it begins further out on that line, up to BEYOND m beyond the coin
            on = [p for p in pts if abs(seek.turned(math.atan2(coin[1] - p[1], coin[0] - p[0]) - to)) < 1e-6]
            self.assertGreaterEqual(len(on), 2)
            self.assertLessEqual(max(math.dist(p, coin) for p in on), seek.BEYOND + 1e-6)
            self.assertGreaterEqual(max(math.dist(p, coin) for p in on), 0.5 - 1e-6)

    def test_the_same_route_in_a_turned_and_moved_firmware_frame(self):
        for spot in self.PLACES[:3]:
            _, flat = self.route(spot)
            A, T = 0.9, (4., -7.)
            s, there = self.route(spot, A, T)
            want = [(T[0] + math.cos(A) * x - math.sin(A) * y, T[1] + math.sin(A) * x + math.cos(A) * y) for x, y in flat]
            np.testing.assert_allclose(there, want, atol=1e-6)
            fx = T[0] + math.cos(A) * br.START[0] - math.sin(A) * br.START[1]
            fy = T[1] + math.sin(A) * br.START[0] + math.cos(A) * br.START[1]
            look = (T[0] + math.cos(A) * spot[0] - math.sin(A) * spot[1], T[1] + math.sin(A) * spot[0] + math.cos(A) * spot[1])
            np.testing.assert_allclose(s.in_firmware(fx, fy, 0.4 + A), look, atol=1e-6)

    def test_the_frame_is_from_the_true_pose_that_goes_with_the_firmware_pose(self):
        # the firmware's pose line is of a moment ago: the frame is made with the true pose of that moment, wherever
        # the robot is now
        spot = self.PLACES[0]
        s, flat = self.route(spot)
        s2, _, d = link(br.START[0] + 0.4, br.START[1], 1.0, cutout=spot)
        late = s2.route(br.START[0], br.START[1], 0.4, at=(br.START[0], br.START[1], 0.4))
        np.testing.assert_allclose(late[-1], flat[-1], atol=1e-9)
        np.testing.assert_allclose(s2.in_firmware(br.START[0], br.START[1], 0.4, at=(br.START[0], br.START[1], 0.4)), spot, atol=1e-9)

    def test_arrived_is_the_true_distance_to_the_coin_and_angle_to_the_cutout(self):
        spot = self.PLACES[0]
        s, _, d = link(*br.START, 0., cutout=spot)
        coin = s.coin()
        to = math.atan2(spot[1] - coin[1], spot[0] - coin[0])
        put(d, coin[0], coin[1], to)
        m, a = s.arrived()
        self.assertAlmostEqual(m, 0)
        self.assertAlmostEqual(a, 0)
        put(d, coin[0] + 0.3, coin[1] - 0.4, to)
        self.assertAlmostEqual(s.arrived()[0], 0.5)
        put(d, coin[0], coin[1], to - math.radians(30))
        self.assertAlmostEqual(s.arrived()[1], 30)                       # the cutout is 30 degrees to the left
        put(d, coin[0], coin[1], to + math.radians(170))
        self.assertAlmostEqual(s.arrived()[1], -170)

    def test_along_is_the_distance_off_the_way_and_the_way_left(self):
        s, pts = self.route(self.PLACES[0])
        whole = math.dist(br.START, s.given[0]) + sum(math.dist(a, b) for a, b in zip(s.given, s.given[1:]))
        off, left = s.along()
        self.assertLess(off, 1.0)
        self.assertAlmostEqual(left, whole - math.dist(br.START, s.given[0]), delta=1.0)
        a, b = s.given[5], s.given[6]
        put(s.L.b.d, (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, 0.)
        off, mid = s.along()
        self.assertAlmostEqual(off, 0, places=6)
        self.assertAlmostEqual(mid, math.dist(a, b) / 2 + sum(math.dist(p, q) for p, q in zip(s.given[6:], s.given[7:])), places=6)
        put(s.L.b.d, *s.coin(), 0.)
        self.assertAlmostEqual(s.along()[1], 0, places=6)

    def test_route_and_cutout_over_the_socket(self):
        spot = self.PLACES[0]
        with tempfile.TemporaryDirectory(dir="/tmp") as t:
            os.mkdir(os.path.join(t, "run"))
            s, m, d = link(*br.START, 0., cutout=spot)
            live = seek.Seek(s.L, t, note=lambda text: None, game=False)
            to, back = os.path.join(t, "run", "seek.sock"), os.path.join(t, "run", "r.sock")
            for _ in range(200):
                if os.path.exists(to) and live.floor is not None:
                    break
                time.sleep(0.05)
            c = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            c.bind(back)
            c.settimeout(5)
            c.sendto(f"route {br.START[0]} {br.START[1]} 0 {back}".encode(), to)
            v = [float(x) for x in c.recv(8192).decode().split()]
            np.testing.assert_allclose(v[-2:], live.coin(), atol=1e-3)
            c.sendto(b"fw x y z " + back.encode(), to)                   # a bad message does not end the service
            c.sendto(f"fw {br.START[0]} {br.START[1]} 0 {back}".encode(), to)
            np.testing.assert_allclose([float(x) for x in c.recv(64).decode().split()], spot, atol=1e-3)
            c.close()


class CoinFile(unittest.TestCase):
    def read(self, line):
        with tempfile.TemporaryDirectory(dir="/tmp") as t:
            self.assertLess(len(line), 900)                              # one console line
            self.assertNotIn("\n", line)
            subprocess.run(["sh", "-c", line.replace("/tmp/coin", os.path.join(t, "coin"))], check=True)
            with open(os.path.join(t, "coin"), "rb") as f:
                data = f.read()
            self.assertFalse(os.path.exists(os.path.join(t, "coin.new")))
        return data

    def test_coin_then_the_place_to_look_at_then_the_way(self):
        pts = [(0.25 * i, -0.5 * i) for i in range(1, 58)]
        data = self.read(seek_game.way_file(pts[-1], (7.5, -3.25), pts))
        v = struct.unpack("<%df" % (len(data) // 4), data)
        self.assertEqual(v[0:2], pts[-1])                                # the coin
        self.assertEqual(v[2:4], (7.5, -3.25))                           # the place to look at
        self.assertEqual(list(zip(v[4::2], v[5::2])), pts)               # the way, its last point the coin

    def test_it_is_read_as_the_firmware_code_reads_it(self):
        # x5emu lab/game/hook.c: the coin from file[0], file[1]; the place to look at from file + 2; the way from
        # file + 4, (bytes - 16) / 8 points; room for POINTS points
        hook = Path(X5EMU, "lab/game/hook.c").read_text()
        self.assertIn(f"#define POINTS {seek_game.POINTS}\n", hook)
        self.assertIn("float file[4 + 2 * POINTS]", hook)
        self.assertIn("*(float *)(state + 0xc50) = file[at];", hook)      # at: 0 the coin, 2 the place to look at
        self.assertIn("*(float *)(state + 0xc54) = file[at + 1];", hook)
        self.assertIn("at = seek_steer(file + 4, (int)((unsigned long)(n - 16) >> 3), file + 2, rx, ry, yaw, &vx, &wz);", hook)
        self.assertIn("seek_steer(file + 4, (int)((unsigned long)(n - 16) >> 3), file + 2, rx, ry, yaw, &vx, &wz)", hook)
        pts = [(float(i), 0.) for i in range(100)]                       # a longer way keeps its end
        data = self.read(seek_game.way_file(pts[-1], (1., 2.), pts))
        self.assertEqual(len(data), 16 + 8 * seek_game.POINTS)
        v = struct.unpack("<%df" % (len(data) // 4), data)
        self.assertEqual(v[-2:], (99., 0.))
        self.assertEqual(v[:4], (99., 0., 1., 2.))


class Stepped(unittest.TestCase):
    """A robot that turns and moves as commanded, the command acting 0.3 s late, stepped along the route with the
    firmware's steering arithmetic itself (x5emu lab/game/seek_logic.h, compiled here), from the file's contents."""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        src = os.path.join(cls.tmp.name, "steer.c")
        with open(src, "w") as f:
            f.write('#include "seek_logic.h"\n'
                    "int steer(const float *pts, int n, const float *look, float rx, float ry, float yaw, float *vx, float *wz)\n"
                    "{ return seek_steer(pts, n, look, rx, ry, yaw, vx, wz); }\n")
        lib = os.path.join(cls.tmp.name, "steer.dylib")
        subprocess.run(["cc", "-O2", "-shared", "-I", os.path.join(X5EMU, "lab/game"), "-o", lib, src], check=True)
        cls.steer = ctypes.CDLL(lib).steer
        cls.steer.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p] + [ctypes.c_float] * 3 + [ctypes.c_void_p] * 2

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_ten_random_cutouts_four_headings_end_standing_at_the_coin_facing_the_cutout(self):
        rng = random.Random(20261213)
        done = 0
        while done < 10:
            spot = tuple(float(v) for v in SPOTS[rng.randrange(len(SPOTS))])
            s0, _, _ = link(*br.START, 0., cutout=spot)
            if s0.coin() is None:
                continue
            done += 1
            for yaw0 in (0., math.pi / 2, math.pi, -math.pi / 2):
                s, _, d = link(*br.START, yaw0, cutout=spot)
                pts = s.route(br.START[0], br.START[1], yaw0)
                data = base64.b64decode(seek_game.way_file(pts[-1], s.in_firmware(br.START[0], br.START[1], yaw0),
                                                           pts).split()[1])
                v = (ctypes.c_float * (len(data) // 4)).from_buffer_copy(data)
                way, look, n = ctypes.byref(v, 16), ctypes.byref(v, 8), (len(data) - 16) // 8
                x, y, yaw = br.START[0], br.START[1], yaw0
                vx, wz, late, still, found = ctypes.c_float(), ctypes.c_float(), [(0., 0.)] * 3, 0, None
                for t in range(6000):                                    # at most 600 s at the game's 10 a second
                    r = self.steer(way, n, look, x, y, yaw, ctypes.byref(vx), ctypes.byref(wz))
                    self.assertIn(r, (1, 2))
                    if r == 2 and found is None:                         # found: here the game ends itself
                        put(d, x, y, yaw)
                        found = s.arrived()
                    v_, w_ = late[t % 3]
                    late[t % 3] = (vx.value, wz.value)
                    yaw += w_ * 0.1
                    x += v_ * math.cos(yaw) * 0.1
                    y += v_ * math.sin(yaw) * 0.1
                    still = still + 1 if (v_, w_, vx.value, wz.value) == (0., 0., 0., 0.) else 0
                    if still >= 30:                                      # 3 s at rest with nothing commanded: standing
                        break
                put(d, x, y, yaw)
                metres, degrees = s.arrived()
                self.assertGreaterEqual(still, 30, (spot, yaw0, "never came to rest", metres, degrees))
                self.assertLessEqual(metres, 0.5, (spot, yaw0))
                self.assertLessEqual(abs(degrees), 6, (spot, yaw0))
                self.assertIsNotNone(found, (spot, yaw0))
                self.assertLessEqual(found[0], 0.5, (spot, yaw0))
                self.assertLessEqual(abs(found[1]), 6, (spot, yaw0))

    def test_a_firmware_position_that_comes_away_from_the_true_one_still_ends_at_the_coin_facing_the_cutout(self):
        # The firmware steers by its own position. Here that position counts every metre as 0.9 m and every turn as
        # 0.97 of it (seen on the board: 2 m short in 21 m). The way is given anew every second from the firmware's
        # pose and the true pose together, as seek_game does; the game ends where the firmware's code says found.
        rng = random.Random(7)
        done = 0
        while done < 6:
            spot = tuple(float(v) for v in SPOTS[rng.randrange(len(SPOTS))])
            s, _, d = link(*br.START, 0.7, cutout=spot)
            if s.coin() is None:
                continue
            done += 1
            x, y, yaw = br.START[0], br.START[1], 0.7                    # where the robot truly is
            fx, fy, fyaw = 3., -2., 2.0                                  # where the firmware has it: its own frame
            vx, wz, late, found = ctypes.c_float(), ctypes.c_float(), [(0., 0.)] * 3, None
            for t in range(6000):
                if t % 10 == 0:                                          # a look: the way anew
                    put(d, x, y, yaw)
                    pts = s.route(fx, fy, fyaw, at=(x, y, yaw))
                    data = base64.b64decode(seek_game.way_file(pts[-1], s.in_firmware(fx, fy, fyaw, at=(x, y, yaw)), pts).split()[1])
                    v = (ctypes.c_float * (len(data) // 4)).from_buffer_copy(data)
                    way, look, n = ctypes.byref(v, 16), ctypes.byref(v, 8), (len(data) - 16) // 8
                if self.steer(way, n, look, fx, fy, fyaw, ctypes.byref(vx), ctypes.byref(wz)) == 2:
                    put(d, x, y, yaw)
                    found = s.arrived()
                    break
                v_, w_ = late[t % 3]
                late[t % 3] = (vx.value, wz.value)
                yaw += w_ * 0.1
                x += v_ * math.cos(yaw) * 0.1
                y += v_ * math.sin(yaw) * 0.1
                fyaw += 0.97 * w_ * 0.1
                fx += 0.9 * v_ * math.cos(fyaw) * 0.1
                fy += 0.9 * v_ * math.sin(fyaw) * 0.1
            self.assertIsNotNone(found, (spot, "never found"))
            self.assertLessEqual(found[0], 0.5, spot)
            self.assertLessEqual(abs(found[1]), 8, spot)


class Line(unittest.TestCase):
    A = ("09:45:12.559 [COIN_DIAG] 距离=2.07m 方位=-9.4deg | 金币@(-0.38,-1.98) 机器人@(0.06,0.05) yaw=-92.9deg | "
         "音量=0.824 音高=389Hz 间隔=263ms | prox=0.59 aim=0.95 得分=3 | 存活=2.7s 拾取半径=0.75m 杆量=0.000 意图=0")
    B = ("12-14 09:53:50.510 I/MD_FUNCTION_V2( 1281): [X5] [2026-12-14 09:53:50.510001] |coin.rs: 906]  [COIN_DIAG] 距离=2.07m 方位=+11.2deg | 金币@(2.03,-0.08) 机器人@(-0.04,-0.15) yaw=-9.3deg | 音量=0.811 "
         "音高=389Hz 间隔=262ms | prox=0.60 aim=0.94 得分=0 | 存活=41.1s")

    def test_coin_lines_of_the_firmware(self):
        self.assertEqual(seek_game.parse(self.A), {"distance": 2.07, "bearing": -9.4, "coin": (-0.38, -1.98),
                                                   "robot": (0.06, 0.05), "yaw": -92.9, "score": 3, "time": "09:45:12.559", "alive": 2.7})
        self.assertEqual(seek_game.parse(self.B), {"distance": 2.07, "bearing": 11.2, "coin": (2.03, -0.08),
                                                   "robot": (-0.04, -0.15), "yaw": -9.3, "score": 0, "time": "09:53:50.510", "alive": 41.1})

    def test_newest_line_wins_and_noise_is_passed(self):
        g = seek_game.parse("[  625.13] noise\n" + self.A + "\n[  626.0] more\n" + self.B + "\n[rc=0]\n")
        self.assertEqual(g["bearing"], 11.2)
        self.assertIsNone(seek_game.parse("nothing here"))

    def test_the_firmware_frame_is_read_right(self):
        # the firmware's own figures agree with this reading of them: bearing = direction to the coin less the yaw
        for line in (self.A, self.B):
            g = seek_game.parse(line)
            b = math.degrees(math.atan2(g["coin"][1] - g["robot"][1], g["coin"][0] - g["robot"][0])) - g["yaw"]
            self.assertAlmostEqual((b - g["bearing"] + 180) % 360 - 180, 0, delta=0.4)
            self.assertAlmostEqual(math.dist(g["coin"], g["robot"]), g["distance"], delta=0.02)

    def test_the_start_of_a_game_is_read_from_the_firmware_line(self):
        line = ("12-14 10:02:11.345 I/MD_FUNCTION_V2( 1281): [X5] [2026-12-14 10:02:11.345001] |core.rs: 211]  "
                "[GameCore] preview -> preparing (event=Start game=treasure_hunt session=1)")
        self.assertEqual(seek_game.START.search(line).group(1), "10:02:11.345")
        self.assertIsNone(seek_game.START.search("[GameCore] inactive -> preview (event=SelectGame(TreasureHunt) game=treasure_hunt session=0)"))
        self.assertIsNone(seek_game.START.search("tail -c 200000 /x | grep -a 'GameCore. preview -> preparing' | tail -1"))


class Rig:
    """The watcher (seek_game.Game) with a fake board, a fake remote and a clock of its own. The firmware's frame is
    the scene's turned and moved (A, T), and its game line shows the robot where it truly is, in that frame."""

    def __init__(self, spot=None, floor=FLOOR, A=0., T=(0., 0.)):
        self.spot = spot or Route.PLACES[0]
        self.s, self.m, self.d = link(*br.START, 0.3, cutout=self.spot, floor=floor)
        self.t, self.n, self.sent, self.pressed = 1000., 0, [], []
        self.lines, self.score, self.started, self.A, self.T = True, 0, None, A, T
        self.game = seek_game.Game(self.s, "/nowhere", note=self.s.notes.append, board=self.board,
                                   remote=self.pressed.append, clock=lambda: self.t, wait=self.wait, run=False)
        self.notes = self.s.notes

    def wait(self, seconds):
        self.t += seconds

    def fw(self, p):
        c, s = math.cos(self.A), math.sin(self.A)
        return self.T[0] + c * p[0] - s * p[1], self.T[1] + s * p[0] + c * p[1]

    def board(self, cmd):
        self.sent.append(cmd)
        if "CoinEating" in cmd:
            return "12-14 09:00:00.000 I/X [GameCore] preview -> preparing (event=Start game=treasure_hunt session=1)\n"
        if "COIN_DIAG" not in cmd:
            return ""
        out = ""
        if self.lines:
            self.n += 1                                                  # a game: a new line at each look
        if self.n:
            x, y, yaw = self.s.pose()
            x, y = self.fw((x, y))
            out += (f"12-14 09:{self.n // 60:02d}:{self.n % 60:02d}.000 I/X [COIN_DIAG] 距离=2.07m 方位=+11.2deg | "
                    f"金币@(2.03,-0.08) 机器人@({x:.3f},{y:.3f}) yaw={math.degrees(yaw + self.A):.2f}deg | 音量=0.8 | "
                    f"prox=0.6 aim=0.9 得分={self.score} | 存活=30.0s 拾取半径=0.75m\n")
        if self.started:
            out += f"12-14 {self.started} I/X [GameCore] preview -> preparing (event=Start game=treasure_hunt session=1)\n"
        return out

    def look(self, times=1):
        for _ in range(times):
            self.t += seek_game.EVERY
            self.game.step()

    def files(self):
        """Every /tmp/coin written, as floats."""
        out = []
        for c in self.sent:
            if c.endswith("mv -f /tmp/coin.new /tmp/coin"):
                data = base64.b64decode(c.split()[1])
                out.append(struct.unpack("<%df" % (len(data) // 4), data))
        return out

    def removed(self):
        return sum(c.startswith("rm -f /tmp/coin") for c in self.sent)

    def at_the_coin(self, off=0., aside=0.):
        """The robot at the coin (aside m from it), its heading `off` degrees from the cutout."""
        coin = self.s.coin()
        to = math.atan2(self.spot[1] - coin[1], self.spot[0] - coin[0])
        x, y = coin[0] - math.sin(to) * aside, coin[1] + math.cos(to) * aside
        put(self.d, x, y, math.atan2(self.spot[1] - y, self.spot[0] - x) - math.radians(off))


class Watch(unittest.TestCase):
    def test_a_running_game_is_given_the_way_anew_at_every_look(self):
        r = Rig()
        r.look()
        self.assertEqual(len(r.files()), 0)                              # the first look: the next one tells
        r.look()
        self.assertEqual((len(r.files()), r.game.state), (1, "playing"))
        r.look(3)
        self.assertEqual(len(r.files()), 4)
        for v in r.files():
            np.testing.assert_allclose(v[0:2], r.s.coin(), atol=1e-3)    # the frames are equal here
            np.testing.assert_allclose(v[2:4], r.spot, atol=1e-3)
            np.testing.assert_allclose(v[-2:], r.s.coin(), atol=1e-3)
        self.assertEqual(r.pressed, [])                                  # the game is not ended from here
        self.assertEqual(sum("the way is given" in t for t in r.notes), 1)   # said once
        self.assertTrue(all("COIN_DIAG" in c or c.startswith("echo ") for c in r.sent), r.sent)

    def test_the_way_follows_the_firmwares_frame_wherever_it_has_gone(self):
        # the firmware's position comes away from the true one as the robot drives: at each look the coin, the
        # cutout and the way are where the firmware's frame of that moment has them
        r = Rig()
        r.look(2)
        want = []
        for k, p in enumerate(r.s.given[2:30:3]):
            put(r.d, p[0], p[1], 0.5)
            r.A, r.T = 0.02 * k, (0.3 * k, -0.2 * k)                     # the frame, gone further at every look
            want.append((r.fw(r.s.coin()), r.fw(r.spot), r.fw((p[0], p[1]))))
            r.look()
        got = r.files()[1:]
        self.assertEqual(len(got), len(want))
        for v, (coin, look, robot) in zip(got, want):
            np.testing.assert_allclose(v[0:2], coin, atol=2e-3)
            np.testing.assert_allclose(v[2:4], look, atol=2e-3)
            np.testing.assert_allclose(v[-2:], coin, atol=2e-3)
            self.assertLess(math.dist(v[4:6], robot), 1.0)               # the way begins where the firmware has the robot
        self.assertFalse(any("FAILED" in t for t in r.notes))
        self.assertEqual(r.pressed, [])

    def test_the_way_is_made_with_the_true_pose_of_the_lines_own_time(self):
        r = Rig()
        r.s.pose_at = lambda stamp: (br.START[0], br.START[1], 0.3)      # where the robot was when the line was written
        r.look(2)
        put(r.d, br.START[0] + 1.0, br.START[1], 0.3)                    # the robot has driven on; the line is of before
        real = r.s.pose
        r.s.pose = lambda: (br.START[0], br.START[1], 0.3)               # the firmware's line: the pose of then
        r.look()
        r.s.pose = real
        np.testing.assert_allclose(r.files()[-1][0:2], r.s.coin(), atol=1e-3)   # not moved by the metre driven since

    def test_the_game_is_not_ended_from_here_when_the_robot_is_at_the_coin(self):
        r = Rig()
        r.look(2)
        for off in (0., 5., 30., 170.):
            r.at_the_coin(off=off)
            r.score = 1
            r.look(4)
        self.assertEqual(r.pressed, [])
        self.assertEqual(r.removed(), 0)
        self.assertEqual(r.game.state, "playing")

    def test_when_the_game_has_ended_itself_at_the_coin_it_is_said_so(self):
        r = Rig()
        r.look(2)
        r.at_the_coin(off=4., aside=0.2)
        r.look()
        r.lines = False                                                  # the game has ended itself
        r.look(seek_game.LOOKS - 1)
        self.assertEqual(r.game.state, "playing")
        r.look()
        self.assertEqual(r.game.state, "idle")
        self.assertEqual(r.removed(), 1)
        self.assertEqual(r.pressed, [])
        said = [t for t in r.notes if "ended" in t]
        self.assertEqual(len(said), 1)
        self.assertRegex(said[0], r"^\[seek\] the game has ended: the robot stands 0\.20 m from the coin, its heading 4 degrees off the cutout$")
        r.look(5)
        self.assertEqual((r.removed(), len([t for t in r.notes if "ended" in t])), (1, 1))

    def test_a_game_that_ends_turned_off_the_cutout_or_short_of_the_coin_is_not_called_ended_at_the_coin(self):
        for off, aside, words in ((30., 0., "30 degrees off the cutout"), (0., 0.9, "0.90 m from it"), (9., 0., "9 degrees off")):
            r = Rig()
            r.look(2)
            r.at_the_coin(off=off, aside=aside)
            r.look()
            r.lines = False                                              # the robot folds, a fault stows it, or the game ends
            r.look(seek_game.LOOKS)
            said = [t for t in r.notes if "ended" in t]
            self.assertEqual(len(said), 1)
            self.assertTrue(said[0].startswith("[seek] the game ended before the coin"), said)
            self.assertIn(words, said[0])
            self.assertEqual(r.removed(), 1)
            self.assertEqual(r.pressed, [])

    def test_stuck_is_said_and_failed_after_three(self):
        r = Rig()
        r.look(2)
        for _ in range(60):
            if any("FAILED" in t for t in r.notes):
                break
            r.look()
        x, y = br.START
        self.assertEqual([t for t in r.notes if "FAILED" in t], [f"[seek] FAILED: stuck at ({x:.2f}, {y:.2f})"])
        self.assertEqual(sum("has not come nearer the coin for 6 s" in t for t in r.notes), 2)
        self.assertEqual(r.pressed, ["press 0x80 2.5"])                  # the game is ended
        self.assertEqual(r.removed(), 1)
        self.assertEqual(r.game.state, "over")
        self.assertFalse(any("the game has ended" in t for t in r.notes))
        n = len(r.files())
        r.look(5)
        self.assertEqual((len(r.files()), r.pressed), (n, ["press 0x80 2.5"]))

    def test_a_robot_coming_nearer_is_not_stuck(self):
        r = Rig()
        r.look(2)
        way = list(r.s.given)
        for p in way[2:40:2]:
            put(r.d, p[0], p[1], 0.)
            r.look(4)
        self.assertEqual(r.pressed, [])
        self.assertFalse(any("nearer" in t for t in r.notes), r.notes)

    def test_no_way_when_the_game_does_not_start(self):
        r = Rig()
        r.lines = False
        r.look(2)
        r.started = "09:30:00.000"                                       # the app's start is taken
        r.look()
        self.assertEqual(r.game.state, "starting")
        r.look(19)
        self.assertEqual(r.game.state, "starting")
        r.look(2)
        self.assertEqual(r.game.state, "idle")
        failed = [t for t in r.notes if "FAILED" in t]
        self.assertEqual(len(failed), 1)
        self.assertIn("the game did not start", failed[0])
        self.assertIn("[GameCore] preview -> preparing", failed[0])      # what the firmware's game lines said
        self.assertEqual(r.files(), [])
        self.assertEqual(r.pressed, [])
        r.look(30)
        self.assertEqual(sum("FAILED" in t for t in r.notes), 1)         # an old start is not a new one

    def test_a_start_from_before_the_scene_is_not_a_start(self):
        r = Rig()
        r.lines, r.started = False, "08:00:00.000"
        r.look(30)
        self.assertEqual(r.game.state, "idle")
        self.assertEqual(r.notes, [])

    def test_a_game_that_starts_is_given_the_way(self):
        r = Rig()
        r.lines = False
        r.look(2)
        r.started = "09:30:00.000"
        r.look(3)
        r.lines = True
        r.look(2)
        self.assertEqual((r.game.state, len(r.files())), ("playing", 1))

    def test_no_way_when_there_is_no_place_to_stand_before_the_cutout(self):
        spot = spots_where(lambda p, w: not STAND[FLOOR.cell(*w)] and math.dist(FLOOR.near(*w, clear=br.WAY), w) > seek.MOVED,
                           every=3, most=1)[0]
        blind = copy.copy(FLOOR)
        blind.sees = lambda a, b: False
        r = Rig(spot, floor=blind)
        r.look(6)
        self.assertEqual(r.files(), [])
        self.assertEqual([t for t in r.notes if "FAILED" in t], ["[seek] FAILED: no place to stand before the cutout"])
        self.assertEqual(r.pressed, [])

    def test_the_watcher_runs_by_itself_in_the_scene(self):
        r = Rig()
        every, seek_game.EVERY = seek_game.EVERY, 0.02
        try:
            seek_game.Game(r.s, "/nowhere", note=r.notes.append, board=r.board, remote=r.pressed.append)
            for _ in range(200):
                if r.files():
                    break
                time.sleep(0.02)
        finally:
            seek_game.EVERY = every
        self.assertGreaterEqual(len(r.files()), 1)


class PoseAt(unittest.TestCase):
    def test_the_true_pose_of_a_board_time(self):
        s, _, d = link(1., 2., 0.5)
        # this Mac is 5.25 s ahead of the board's common time and in another hour: 09:59:58.000 on the board is
        # this Mac's second 3603.25 of the hour before, and so on
        s.L.camera = types.SimpleNamespace(offset=5_250_000_000)
        base = 1_700_000_000 // 3600 * 3600
        s.past = [(base + 3600 + k * 0.05, float(k), 0., 0.) for k in range(200)]     # a pose every 50 ms, x = its number
        now = base + 3600 + 9.0
        board = lambda mac: time.strftime("%H:%M:", time.gmtime(mac - 5.25 + 7 * 3600)) + "%06.3f" % ((mac - 5.25) % 60)
        for k in (20, 77, 150):
            self.assertEqual(s.pose_at(board(base + 3600 + k * 0.05), now=now)[0], float(k))
        # a stamp of long ago, no clock from the board, or no poses kept: the pose now
        self.assertEqual(s.pose_at(board(base + 3600 - 100), now=now), s.pose())
        s.L.camera.offset = None
        self.assertEqual(s.pose_at(board(base + 3601), now=now), s.pose())
        s.L.camera.offset, s.past = 5_250_000_000, []
        self.assertEqual(s.pose_at(board(base + 3601), now=now), s.pose())
        del s.L.camera
        self.assertEqual(s.pose_at("09:00:00.000"), s.pose())


if __name__ == "__main__":
    unittest.main()
