"""Hide-and-seek: the hall's floor plan (places, ways), the cutout's place in the firmware's frame, the way's answer,
the firmware's coin line and the coin file."""
import math
import os
import socket
import struct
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

FLOOR = br.Floor()
SPOTS = br.spots(br.json.loads((br.HERE / "scene.json").read_text())["solids"])


def link(x, y, yaw, cutout=(2.0, -4.0), turn=0.3):
    """A board link as seek.Seek uses it: the robot at (x, y) turned yaw, the cutout at `cutout` turned `turn`."""
    m = mujoco.MjModel.from_xml_string(f"""<mujoco><worldbody>
      <body name="robot" pos="0 0 0.3"><freejoint/><geom size="0.1"/></body>
      <body name="cutout" mocap="true" pos="{cutout[0]} {cutout[1]} 0" quat="{math.cos(turn / 2)} 0 0 {math.sin(turn / 2)}">
        <geom size="0.1" contype="0" conaffinity="0"/></body>
    </worldbody></mujoco>""")
    d = mujoco.MjData(m)
    d.qpos[:7] = (x, y, 0.3, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
    s = seek.Seek.__new__(seek.Seek)
    s.L = types.SimpleNamespace(b=types.SimpleNamespace(m=m, d=d, lock=threading.Lock()))
    s.note, s.floor, s.front, s.before = (lambda t: None), FLOOR, None, False
    s.solids, s.moved = None, None
    return s, m, d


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
        far = max(SPOTS, key=lambda s: math.dist(s, br.START))
        pts = FLOOR.way(br.START, tuple(far))
        self.assertLess(math.dist(pts[0], br.START), br.CELL)
        self.assertLess(math.dist(pts[-1], far), br.CELL)
        for a, b in zip(pts, pts[1:]):
            self.assertLessEqual(math.dist(a, b), br.CELL * 1.5)
        for p in pts:
            self.assertGreaterEqual(FLOOR.dist[FLOOR.cell(*p)], br.WAY)
        self.assertGreater(sum(math.dist(a, b) for a, b in zip(pts, pts[1:])), math.dist(br.START, far) - br.CELL)

    def test_way_to_a_place_inside_a_wall_ends_beside_it(self):
        wall = np.unravel_index(np.argmin(FLOOR.dist), FLOOR.dist.shape)
        pts = FLOOR.way(br.START, FLOOR.at(wall))
        self.assertGreaterEqual(FLOOR.dist[FLOOR.cell(*pts[-1])], br.WAY)
        self.assertGreater(len(pts), 1)


class Seek(unittest.TestCase):
    def test_cutout_is_read_from_the_scene_and_never_moved(self):
        s, m, d = link(*br.START, 0., cutout=(1.5, -2.5), turn=1.2)
        before = (m.body_pos.copy(), m.body_quat.copy(), d.mocap_pos.copy())
        x, y, turn = s.cutout()
        self.assertAlmostEqual(x, 1.5)
        self.assertAlmostEqual(y, -2.5)
        self.assertAlmostEqual(turn, 1.2, places=6)
        s.way()
        s.in_firmware(0., 0., 0.)
        np.testing.assert_array_equal(m.body_pos, before[0])
        np.testing.assert_array_equal(m.body_quat, before[1])
        np.testing.assert_array_equal(d.mocap_pos, before[2])

    def test_cutout_in_the_firmware_frame(self):
        # the firmware's frame is the scene's turned by A and moved by T: the robot's pose and the cutout both go
        # through that, and the answer must be the cutout's place put through it
        for A, T in ((0., (0., 0.)), (0.7, (3., -2.)), (-2.4, (-10., 5.))):
            for rx, ry, ryaw in ((br.START[0], br.START[1], 0.3), (1., -3., -1.9)):
                s, _, _ = link(rx, ry, ryaw, cutout=(2.0, -4.0))
                turn = lambda p: (T[0] + math.cos(A) * p[0] - math.sin(A) * p[1], T[1] + math.sin(A) * p[0] + math.cos(A) * p[1])
                got = s.in_firmware(*turn((rx, ry)), ryaw + A)
                np.testing.assert_allclose(got, turn((2.0, -4.0)), atol=1e-9)

    def test_firmware_distance_and_bearing_follow(self):
        # with the coin there, the firmware's own distance and bearing (its [COIN_DIAG] reading) are the scene's
        s, _, _ = link(0., 0., 0.5, cutout=(3., 4.))
        fx, fy, fyaw = 7., -1., -1.0
        cx, cy = s.in_firmware(fx, fy, fyaw)
        self.assertAlmostEqual(math.hypot(cx - fx, cy - fy), 5.0)
        self.assertAlmostEqual(math.atan2(cy - fy, cx - fx) - fyaw, math.atan2(4., 3.) - 0.5)

    def test_way_leads_before_the_picture_first_then_to_the_cutout(self):
        spot = tuple(max(SPOTS, key=lambda p: math.dist(p, br.START)))
        s, m, d = link(*br.START, 0., cutout=spot, turn=br.facing(br.json.loads((br.HERE / "scene.json").read_text())["solids"], *spot))
        turn, left, straight = (float(v) for v in s.way().split())
        self.assertFalse(s.before)
        front = s.front
        self.assertGreaterEqual(FLOOR.dist[FLOOR.cell(*front)], br.WAY)
        self.assertTrue(FLOOR.inside[FLOOR.cell(*front)])
        self.assertAlmostEqual(straight, math.dist(br.START, spot), places=2)
        self.assertGreaterEqual(left, straight - 2 * seek.FRONT)
        d.qpos[:2] = front                                               # the robot gets there
        s.way()
        self.assertTrue(s.before)
        self.assertEqual(s.goal(*front), spot)
        d.qpos[:2] = br.START                                            # and it stays "been there"
        self.assertEqual(s.goal(*br.START), spot)

    def test_turn_follows_the_heading(self):
        x, y = br.START
        s, _, _ = link(x, y, 0.)
        s2, _, _ = link(x, y, math.pi / 2)
        t, t2 = float(s.way().split()[0]), float(s2.way().split()[0])
        self.assertAlmostEqual((t - t2 + 180) % 360 - 180, 90, places=0)
        for yaw in np.linspace(-math.pi, math.pi, 9):
            s3, _, _ = link(x, y, float(yaw))
            self.assertTrue(-180 <= float(s3.way().split()[0]) <= 180)

    def test_last_step_points_at_the_cutout(self):
        spot = tuple(SPOTS[len(SPOTS) // 2])
        s, _, d = link(spot[0] - 0.3, spot[1], 0., cutout=spot)
        s.before, s.front = True, spot
        self.assertLess(abs(float(s.way().split()[0])), 25)


class Socket(unittest.TestCase):
    def test_fw_and_way_over_the_socket(self):
        with tempfile.TemporaryDirectory(dir="/tmp") as t:
            os.mkdir(os.path.join(t, "run"))
            s, m, d = link(*br.START, 0.)
            live = seek.Seek(s.L, t, note=lambda text: None, game=False)
            to, back = os.path.join(t, "run", "seek.sock"), os.path.join(t, "run", "r.sock")
            for _ in range(200):
                if os.path.exists(to) and live.floor is not None:
                    break
                time.sleep(0.05)
            c = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            c.bind(back)
            c.settimeout(5)
            c.sendto(f"way {back}".encode(), to)
            self.assertEqual(len(c.recv(64).split()), 3)
            c.sendto(f"fw {br.START[0]} {br.START[1]} 0 {back}".encode(), to)
            x, y = (float(v) for v in c.recv(64).decode().split())
            self.assertAlmostEqual(x, 2.0, places=2)                     # frames equal: the cutout's own place
            self.assertAlmostEqual(y, -4.0, places=2)
            c.sendto(b"fw x y z " + back.encode(), to)                   # a bad message does not end the service
            c.sendto(f"way {back}".encode(), to)
            self.assertEqual(len(c.recv(64).split()), 3)
            c.close()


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


class Due(unittest.TestCase):
    def line(self, t, alive=30.):
        return {"time": t, "alive": alive, "score": 0, "robot": (0., 0.), "yaw": 0.}

    def test_no_game_no_way(self):
        self.assertFalse(seek_game.due(None, None, 0., 0., 100.))
        self.assertFalse(seek_game.due(self.line("a"), None, 0., 0., 100.))              # the first look
        self.assertFalse(seek_game.due(self.line("a"), self.line("a"), 0., 0., 100.))    # the same line: it has stopped

    def test_a_running_game_is_given_its_way_once(self):
        self.assertTrue(seek_game.due(self.line("b"), self.line("a"), 0., 100., 100.))
        self.assertFalse(seek_game.due(self.line("c"), self.line("b"), 100., 100., 103.))

    def test_a_coin_the_game_places_itself_is_no_reason(self):
        self.assertFalse(seek_game.due(self.line("c", alive=2.), self.line("b"), 100., 118., 120.))

    def test_a_robot_stopped_short_gets_the_way_again(self):
        self.assertTrue(seek_game.due(self.line("c"), self.line("b"), 100., 100., 120.))
        self.assertFalse(seek_game.due(self.line("c"), self.line("b"), 100., 115., 120.))            # it is coming nearer


class Watch(unittest.TestCase):
    def test_a_game_on_the_board_is_given_the_way_and_no_other_command_is_sent(self):
        spot = tuple(max(SPOTS, key=lambda p: math.dist(p, br.START)))
        s, _, _ = link(*br.START, 0.3, cutout=spot)
        sent, notes, n = [], [], [0]

        def board(cmd):
            sent.append(cmd)
            if "COIN_DIAG" not in cmd:
                return ""
            n[0] += 1                                                    # a game: a new line at each look
            return (f"12-14 09:00:{n[0]:02d}.000 I/X [COIN_DIAG] 距离=2.07m 方位=+11.2deg | 金币@(2.03,-0.08) "
                    "机器人@(1.00,2.00) yaw=45.0deg | 音量=0.8 | prox=0.6 aim=0.9 得分=0 | 存活=30.0s 拾取半径=0.75m\n")

        every, seek_game.EVERY = seek_game.EVERY, 0.05
        try:
            seek_game.Game(s, "/nowhere", note=notes.append, board=board)
            for _ in range(100):
                if any("mv -f" in c for c in sent):
                    break
                time.sleep(0.05)
            time.sleep(0.3)
        finally:
            seek_game.EVERY = every
        writes = [c for c in sent if c.startswith("printf")]
        self.assertTrue(writes and writes[-1].endswith("mv -f /tmp/coin.new /tmp/coin"))
        self.assertEqual(sum("mv -f" in c for c in sent), 1)             # given once, not at every look
        self.assertTrue(all("COIN_DIAG" in c or c.startswith("printf") for c in sent), sent)
        data = b"".join(bytes(int(h, 16) for h in c.split("'")[1].split("\\x")[1:]) for c in writes)
        v = struct.unpack("<%df" % (len(data) // 4), data)
        want = s.in_firmware(1.0, 2.0, math.radians(45.0))               # the cutout, where the firmware has the robot
        np.testing.assert_allclose(v[:2], want, atol=1e-3)
        np.testing.assert_allclose(v[-2:], want, atol=1e-3)
        self.assertTrue(any("coin is at the cutout" in t for t in notes))

    def test_the_win_is_the_tracker_reporting_a_person_and_the_cutout_hides_again(self):
        spot = tuple(max(SPOTS, key=lambda p: math.dist(p, br.START)))
        s, m, d = link(*br.START, 0.3, cutout=spot)
        sent, notes, n, tracked = [], [], [0], [0]

        def board(cmd):
            sent.append(cmd)
            if "COIN_DIAG" not in cmd:
                return ""
            n[0] += 1
            if n[0] == 6:
                tracked[0] = 3                                           # the firmware's tracker reports a target
            return (f"12-14 09:00:{n[0]:02d}.000 I/X [COIN_DIAG] 距离=2.07m 方位=+11.2deg | 金币@(2.03,-0.08) "
                    "机器人@(1.00,2.00) yaw=45.0deg | 音量=0.8 | prox=0.6 aim=0.9 得分=0 | 存活=30.0s 拾取半径=0.75m\n"
                    f"SEEN {tracked[0]}\n")

        every, seek_game.EVERY = seek_game.EVERY, 0.05
        try:
            seek_game.Game(s, "/nowhere", note=notes.append, board=board)
            for _ in range(200):
                if s.moved is not None and sum("mv -f" in c for c in sent) >= 2:
                    break
                time.sleep(0.05)
        finally:
            seek_game.EVERY = every
        self.assertEqual(sum("FOUND" in t for t in notes), 1, notes)     # one win for one sighting, not one a look
        self.assertIsNotNone(s.moved)
        self.assertGreaterEqual(math.dist(s.moved[:2], spot), 4.0)
        self.assertGreaterEqual(math.dist(s.moved[:2], br.START), 4.0)
        c = FLOOR.cell(*s.moved[:2])
        self.assertTrue(FLOOR.inside[c])
        self.assertGreaterEqual(FLOOR.dist[c], br.CLEAR)
        np.testing.assert_allclose(s.cutout()[:2], s.moved[:2], atol=1e-9)   # the scene's cutout is there now
        self.assertEqual(sum("mv -f" in c for c in sent), 2)             # the first way, and the way to the new place

    def test_no_win_before_the_way_was_given_or_without_a_sighting(self):
        s, _, _ = link(*br.START, 0.3)
        notes = []

        def board(cmd):
            return "SEEN 7\n" if "COIN_DIAG" in cmd else ""              # old sightings, no game running

        every, seek_game.EVERY = seek_game.EVERY, 0.05
        try:
            seek_game.Game(s, "/nowhere", note=notes.append, board=board)
            time.sleep(0.5)
        finally:
            seek_game.EVERY = every
        self.assertFalse(any("FOUND" in t for t in notes))
        self.assertIsNone(s.moved)


class Route(unittest.TestCase):
    SPOT = tuple(max(SPOTS, key=lambda p: math.dist(p, br.START)))

    def route(self, A=0., T=(0., 0.), yaw=0.4):
        s, _, _ = link(*br.START, yaw, cutout=self.SPOT, turn=1.0)
        fx = T[0] + math.cos(A) * br.START[0] - math.sin(A) * br.START[1]
        fy = T[1] + math.sin(A) * br.START[0] + math.cos(A) * br.START[1]
        return s, s.route(fx, fy, yaw + A)

    def test_route_ends_at_the_cutout_and_fits_the_hook(self):
        s, pts = self.route()
        self.assertLessEqual(len(pts), seek_game.POINTS - 1)
        np.testing.assert_allclose(pts[-1], self.SPOT, atol=1e-6)
        self.assertLess(math.dist(pts[0], br.START), 1.0)
        steps = [math.dist(a, b) for a, b in zip(pts, pts[1:])]
        self.assertLess(max(steps[:-1]), 1.0)                            # no jump along the way
        for p in pts[:-1]:                                               # every point but the cutout is floor to walk on
            self.assertGreaterEqual(FLOOR.dist[FLOOR.cell(*p)], br.WAY - br.CELL)

    def test_route_passes_before_the_picture(self):
        s, pts = self.route()
        self.assertLess(min(math.dist(p, s.front) for p in pts), 0.3)

    def test_route_in_a_turned_and_moved_firmware_frame(self):
        _, flat = self.route()
        A, T = 0.9, (4., -7.)
        _, turned = self.route(A, T)
        want = [(T[0] + math.cos(A) * x - math.sin(A) * y, T[1] + math.sin(A) * x + math.cos(A) * y) for x, y in flat]
        np.testing.assert_allclose(turned, want, atol=1e-6)

    def test_route_over_the_socket(self):
        with tempfile.TemporaryDirectory(dir="/tmp") as t:
            os.mkdir(os.path.join(t, "run"))
            s, m, d = link(*br.START, 0., cutout=self.SPOT)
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
            c.close()
            self.assertEqual(len(v) % 2, 0)
            np.testing.assert_allclose(v[-2:], self.SPOT, atol=1e-3)


class WayFile(unittest.TestCase):
    def test_shell_lines_write_the_coin_then_the_way(self):
        import subprocess
        pts = [(0.25 * i, -0.5 * i) for i in range(1, 58)]
        with tempfile.TemporaryDirectory(dir="/tmp") as t:
            for line in seek_game.way_file(pts):
                self.assertLess(len(line), 900)                          # a console line
                subprocess.run(["sh", "-c", line.replace("/tmp/coin", os.path.join(t, "coin"))], check=True)
            with open(os.path.join(t, "coin"), "rb") as f:
                data = f.read()
            self.assertFalse(os.path.exists(os.path.join(t, "coin.new")))
        v = struct.unpack("<%df" % (len(data) // 4), data)
        self.assertEqual(v[:2], pts[-1])                                 # the coin: the way's last point
        self.assertEqual(list(zip(v[2::2], v[3::2])), pts)
        self.assertLessEqual(len(data), 8 + 8 * seek_game.POINTS)        # what the game's hook reads

    def test_a_longer_way_keeps_its_end(self):
        pts = [(float(i), 0.) for i in range(100)]
        data = b""
        for line in seek_game.way_file(pts):
            esc = line.split("'")[1]
            data += bytes(int(h, 16) for h in esc.split("\\x")[1:])
        v = struct.unpack("<%df" % (len(data) // 4), data)
        self.assertEqual(len(v), 2 + 2 * seek_game.POINTS)
        self.assertEqual(v[-2:], (99., 0.))


if __name__ == "__main__":
    unittest.main()
