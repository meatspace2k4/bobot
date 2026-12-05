#!/usr/bin/env python3
"""Unit tests for the Pi bridge adapter and the map-built room.  ../.venv-sim/bin/python -m unittest tests/test_bridge.py"""
import argparse, json, math, sys, tempfile, time, unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "bridge"))
sys.path.insert(0, str(HERE.parent.parent / "tools" / "sim"))
import bridge_robot as br

H = 0.19


def picture(points, cam, yaw, pitch):
    """World floor points (x, y; z = 0, x forward, y left) -> pixels in a pinhole camera of the adapter's size and field
    of view at cam (x, y), lens H up, turned `yaw` (counter-clockwise) and tilted `pitch` up. Written from the
    world, independently of the adapter's own frames."""
    f = (br.GW / 2) / math.tan(math.radians(br.HFOV_DEG / 2))
    fwd = np.array([math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), math.sin(pitch)])
    right = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    down = np.cross(fwd, right)
    v = np.column_stack([points[:, 0] - cam[0], points[:, 1] - cam[1], np.full(len(points), -H)])
    z = v @ fwd
    return np.column_stack([(v @ right) / z * f + (br.GW - 1) / 2, (v @ down) / z * f + (br.GH - 1) / 2]).astype(np.float32)


class Plane(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.eyes = br.Eyes(H)
        rng = np.random.default_rng(1)
        cls.floor = np.column_stack([rng.uniform(0.4, 2.0, 120), rng.uniform(-0.8, 0.8, 120)])

    def move(self, to, yaw, pitch0=0.0, pitch1=0.0):
        a, b = picture(self.floor, (0, 0), 0.0, pitch0), picture(self.floor, to, yaw, pitch1)
        return self.eyes.plane(a, b, pitch0, 0.0)

    def test_forward(self):
        fwd, right, turn, n = self.move((0.05, 0.0), 0.0)
        self.assertAlmostEqual(fwd, 0.05, 3); self.assertAlmostEqual(right, 0.0, 3); self.assertAlmostEqual(turn, 0.0, 3)

    def test_right_is_minus_y(self):
        fwd, right, turn, n = self.move((0.0, -0.03), 0.0)
        self.assertAlmostEqual(fwd, 0.0, 3); self.assertAlmostEqual(right, 0.03, 3)

    def test_turn_left_is_negative(self):
        fwd, right, turn, n = self.move((0.0, 0.0), math.radians(4))
        self.assertAlmostEqual(turn, -math.radians(4), 3); self.assertAlmostEqual(math.hypot(fwd, right), 0.0, 3)

    def test_move_and_turn_tilted_camera(self):
        fwd, right, turn, n = self.move((0.04, 0.02), math.radians(-3), pitch0=math.radians(-12), pitch1=math.radians(-10))
        self.assertAlmostEqual(fwd, 0.04, 3); self.assertAlmostEqual(right, -0.02, 3); self.assertAlmostEqual(turn, math.radians(3), 3)

    def test_too_few_points(self):
        a = picture(self.floor[:5], (0, 0), 0.0, 0.0)
        self.assertIsNone(self.eyes.plane(a, a, 0.0, 0.0))

    def test_pose_accumulates_in_the_start_frame(self):
        """A quarter circle to the left in 30 steps ends a radius ahead and a radius to the left, facing left."""
        e, r, n = br.Eyes(H), 0.5, 30
        for k in range(n):
            a0, a1 = math.pi / 2 * k / n, math.pi / 2 * (k + 1) / n
            c0, c1 = (r * math.sin(a0), r * (1 - math.cos(a0))), (r * math.sin(a1), r * (1 - math.cos(a1)))
            near = self.floor @ np.array([[math.cos(a0), math.sin(a0)], [-math.sin(a0), math.cos(a0)]]) + c0   # floor in view
            fwd, right, turn, _ = e.plane(picture(near, c0, a0, 0.0), picture(near, c1, a1, 0.0), 0.0, 0.0)
            c, s = math.cos(e.yaw), math.sin(e.yaw)
            e.x += fwd * c + right * s; e.y += fwd * s - right * c; e.yaw -= turn
        self.assertAlmostEqual(e.x, r, 2); self.assertAlmostEqual(e.y, r, 2); self.assertAlmostEqual(e.yaw, math.pi / 2, 2)


class Sticks(unittest.TestCase):
    def robot(self):
        r = br.Robot.__new__(br.Robot)
        r.lock, r.gesture, r.standing, r.changing, r.head = __import__("threading").Lock(), None, True, False, br.HeadModel()
        r.intent = dict(forward=0.0, turn=0.0, gimbal_yaw=0.0, pitch=0.0, t=0.0)
        return r

    def test_scaled_as_the_daemon_scales(self):
        r = self.robot()
        r.intent = dict(forward=1.0, turn=-1.0, gimbal_yaw=1.0, pitch=1.0, t=time.monotonic())
        t, y, h, v = r.sticks(0.02)
        self.assertEqual((t, y, h), (0.45, -0.45, 0.6)); self.assertAlmostEqual(v, 20 / 31)

    def test_deadman(self):
        r = self.robot()
        r.intent = dict(forward=1.0, turn=0.0, gimbal_yaw=0.0, pitch=0.0, t=time.monotonic() - 0.3)
        self.assertEqual(r.sticks(0.02), (0.0, 0.0, 0.0, 0.0))

    def test_nothing_moves_sitting(self):
        r = self.robot(); r.standing = False
        r.intent = dict(forward=1.0, turn=1.0, gimbal_yaw=1.0, pitch=1.0, t=time.monotonic())
        self.assertEqual(r.sticks(0.02), (0.0, 0.0, 0.0, 0.0))

    def test_head_model_follows_the_head_stick(self):
        r = self.robot()
        r.intent = dict(forward=0.0, turn=0.0, gimbal_yaw=1.0, pitch=0.0, t=time.monotonic())
        r.sticks(0.5)
        self.assertAlmostEqual(r.head.q, -0.6 * br.HeadModel.RATE * 0.5)      # the model's + is left

    def test_shake_head_is_the_daemons_curve(self):
        r = self.robot()
        r.gesture = dict(kind="shake_head", t=time.monotonic() - 0.35, dur=1.4)      # a quarter of the way: the wave's peak
        self.assertAlmostEqual(r.sticks(0.0)[2], 0.28, 2)


class Room(unittest.TestCase):
    def test_boxes_stand_on_the_occupied_cells_only(self):
        import mujoco, beni_sim
        cells = [[10, 0, 2.0], [11, 0, 0.85], [12, 0, 3.5], [10, 1, 0.85], [20, -5, 1.0], [5, 5, -1.2], [13, 0, -0.4]]
        with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as fh:
            json.dump({"res": 0.1, "top": 0.6, "frames": 3, "cells": cells}, fh)
        a = argparse.Namespace(open_beni=str(HERE.parent.parent / "third_party" / "open-beni"), policy=None, room=fh.name)
        sim = beni_sim.Sim(a)
        names = [mujoco.mj_id2name(sim.m, mujoco.mjtObj.mjOBJ_GEOM, g) or "" for g in range(sim.m.ngeom)]
        self.assertEqual(sum(n.startswith("real") for n in names), 3)        # runs: (10..12, 0), (10, 1), (20, -5)
        self.assertFalse(any(n.startswith("block") for n in names))
        base = sim.m.body_rootid[mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "head")]

        def under(ix, iy):
            gid = np.array([-1], np.int32)
            d = mujoco.mj_ray(sim.m, sim.d, np.array([ix * 0.1, iy * 0.1, 3.0]), np.array([0, 0, -1.0]), None, 1, base, gid)
            return names[gid[0]], 3.0 - d
        for ix, iy, l in cells:
            name, top = under(ix, iy)
            self.assertEqual(name.startswith("real"), l > 0, (ix, iy))
            if l > 0: self.assertAlmostEqual(top, 0.6, 3)


if __name__ == "__main__":
    unittest.main()
