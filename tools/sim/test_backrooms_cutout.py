"""The caveman cutout in the backrooms: where it may stand, and that each launch puts it somewhere else."""
import json
import math
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import backrooms_scene as br

SOLIDS = json.loads((br.HERE / "scene.json").read_text())["solids"]
WORLD = '<mujoco><asset><material name="mat_beni"/></asset><visual><map/></visual><worldbody><geom name="floor" type="plane" size="1 1 1"/></worldbody></mujoco>'


def outside(p, poly):
    """How far point p is outside a convex counter-clockwise polygon (exact)."""
    d = np.inf
    for a, b in zip(poly, np.roll(poly, -1, 0)):
        t = np.clip(np.dot(p - a, b - a) / np.dot(b - a, b - a), 0, 1)
        d = min(d, np.linalg.norm(p - a - t * (b - a)))
    e = np.roll(poly, -1, 0) - poly
    inside = np.all(e[:, 0] * (p[1] - poly[:, 1]) - e[:, 1] * (p[0] - poly[:, 0]) >= 0)
    return -d if inside else d


class Spots(unittest.TestCase):
    def setUp(self):
        self.spots = br.spots(SOLIDS)
        self.polys = [br.hull(np.array(s["vertex"]).reshape(-1, 3)[:, :2]) for s in SOLIDS]

    def test_many_and_spread_over_the_rooms(self):
        self.assertGreater(len(self.spots), 1000)
        self.assertTrue(np.all(np.ptp(self.spots, axis=0) > 10))

    def test_every_spot_clear_of_every_wall(self):
        for p in self.spots[::37]:
            self.assertGreaterEqual(min(outside(p, poly) for poly in self.polys), br.CLEAR - 1e-6)

    def test_no_spot_at_the_robot_start(self):
        self.assertGreaterEqual(np.hypot(*(self.spots - br.START).T).min(), br.AWAY)

    def test_no_spot_outside_the_outer_walls(self):
        lo = np.min([p.min(0) for p in self.polys], 0)
        hi = np.max([p.max(0) for p in self.polys], 0)
        self.assertTrue(np.all(self.spots > lo + br.CLEAR) and np.all(self.spots < hi - br.CLEAR))

    def test_a_closed_room_is_left_out(self):
        box = lambda x0, y0, x1, y1: dict(vertex=[x0, y0, 0, x1, y0, 0, x1, y1, 0, x0, y1, 0])
        # an outer wall around 10 x 10 m, and a closed 4 x 4 m room in its +x +y corner
        walls = [box(-5, -5, 5, -4.9), box(-5, 4.9, 5, 5), box(-5, -5, -4.9, 5), box(4.9, -5, 5, 5),
                 box(0, 0, 0.1, 5), box(0, 0, 5, 0.1)]
        s = br.spots(walls, start=(-3, -3))
        self.assertGreater(len(s), 100)
        self.assertFalse(np.any((s[:, 0] > 0) & (s[:, 1] > 0)))


class Facing(unittest.TestCase):
    box = staticmethod(lambda x0, y0, x1, y1: dict(vertex=[x0, y0, 0, x1, y0, 0, x1, y1, 0, x0, y1, 0]))

    def front(self, walls, x, y):
        yaw = br.facing(walls, x, y)
        return np.array([math.sin(yaw), -math.cos(yaw)])     # the body's -y, where the picture faces, in the world

    def test_away_from_the_nearest_wall(self):
        walls = [self.box(-5, -5, 5, -4.9), self.box(-5, 4.9, 5, 5), self.box(-5, -5, -4.9, 5), self.box(4.9, -5, 5, 5)]
        np.testing.assert_allclose(self.front(walls, 0, -4), (0, 1), atol=1e-6)
        np.testing.assert_allclose(self.front(walls, 0, 4), (0, -1), atol=1e-6)
        np.testing.assert_allclose(self.front(walls, -4, 0), (1, 0), atol=1e-6)
        np.testing.assert_allclose(self.front(walls, 4, 1), (-1, 0), atol=1e-6)

    def test_out_of_a_corner(self):
        walls = [self.box(-5, -5, 5, -4.9), self.box(-5, 4.9, 5, 5), self.box(-5, -5, -4.9, 5), self.box(4.9, -5, 5, 5)]
        np.testing.assert_allclose(self.front(walls, -4, -4), (math.sqrt(.5), math.sqrt(.5)), atol=1e-6)
        f = self.front(walls, 4.2, -4)                        # nearer the +x wall: turned more away from that one
        self.assertTrue(f[0] < 0 < f[1] and -f[0] > f[1])

    def test_away_from_a_wall_end(self):
        np.testing.assert_allclose(self.front([self.box(0, 0, 1, 0.1)], -1, -1), (-math.sqrt(.5), -math.sqrt(.5)), atol=1e-6)

    def test_every_spot_of_the_rooms_faces_off_its_nearest_wall(self):
        polys = [br.hull(np.array(s["vertex"]).reshape(-1, 3)[:, :2]) for s in SOLIDS]
        for p in br.spots(SOLIDS)[::211]:
            f, step = self.front(SOLIDS, *p), 0.05
            wall = min(polys, key=lambda poly: outside(p, poly))
            self.assertGreater(outside(p + step * f, wall), outside(p, wall))   # a step the way it faces is a step off that wall

    def test_between_two_walls_it_faces_off_one_of_them(self):
        walls = [self.box(-5, -1.1, 5, -1), self.box(-5, 1, 5, 1.1)]
        f = self.front(walls, 0, 0)
        self.assertAlmostEqual(abs(f[1]), 1, places=6)


class Placed(unittest.TestCase):
    def test_in_the_scene_at_one_of_the_spots(self):
        br.SPOT = None
        root = ET.fromstring(br.room(WORLD))
        body = root.find('worldbody/body[@name="cutout"]')
        x, y, z = map(float, body.get("pos").split())
        self.assertEqual(z, 0)
        self.assertLess(np.hypot(*(br.spots(SOLIDS) - (x, y)).T).min(), 1e-3)
        self.assertEqual(len(body.findall("geom")), 2 * 11 + 2)
        w, _, _, qz = map(float, body.get("quat").split())
        self.assertAlmostEqual(math.remainder(2 * math.atan2(qz, w) - br.facing(SOLIDS, x, y), math.tau), 0, places=4)
        # built again in the same launch (a second Sim): the same place
        again = ET.fromstring(br.room(WORLD)).find('worldbody/body[@name="cutout"]')
        self.assertEqual((again.get("pos"), again.get("quat")), (body.get("pos"), body.get("quat")))

    def test_compiles_and_the_robot_meets_it(self):
        import mujoco
        br.SPOT = None
        m = mujoco.MjModel.from_xml_string(br.room(WORLD))
        ids = [m.geom(f"co_wall{i}").id for i in range(2)]
        self.assertTrue(all(m.geom_contype[i] and m.geom_conaffinity[i] for i in ids))
        top = max(m.geom_rbound[i] for i in ids)
        self.assertGreater(top, 0.9)      # the board is 1.88 m tall

    def test_another_place_each_launch(self):
        code = ("import sys; sys.path.insert(0, %r); import backrooms_scene as br; br.room(%r); print(br.SPOT)"
                % (str(Path(__file__).resolve().parent), WORLD))
        got = {subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True).stdout.splitlines()[-1]
               for _ in range(3)}
        self.assertEqual(len(got), 3)


if __name__ == "__main__":
    unittest.main()
