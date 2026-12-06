#!/usr/bin/env python3
"""Unit tests for the Pi bridge adapter and the map-built room.  ../.venv-sim/bin/python -m unittest tests/test_bridge.py"""
import argparse, json, math, sys, tempfile, time, unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "bridge"))
sys.path.insert(0, str(HERE.parent.parent / "tools" / "sim"))
import bridge_robot as br
import sight

H = 0.19
W_PX, H_PX = 960, 720      # the camera's picture
WD, HD = 504, 378          # the depth model's picture


def axes(yaw, pitch, roll):
    """The camera's right, down and forward in the world (x forward, y left, z up), written from the world:
    forward turned `yaw` counter-clockwise and tilted `pitch` up, then rolled `roll` right side down about it."""
    fwd = np.array([math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), math.sin(pitch)])
    right = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    down = np.cross(fwd, right)
    c, s = math.cos(roll), math.sin(roll)
    return right * c + down * s, down * c - right * s, fwd


def depth_picture(cam, yaw, pitch, roll, scale=1.0):
    """What the depth model would give of a room (a floor, a wall across x = 3 m) from this camera: the distance
    along the camera's forward axis for every pixel, times `scale` (the model's own scale)."""
    f = (WD / 2) / math.tan(math.radians(br.HFOV_DEG / 2))
    right, down, fwd = axes(yaw, pitch, roll)
    u, v = np.meshgrid(np.arange(WD), np.arange(HD))
    ray = ((u - (WD - 1) / 2) / f)[..., None] * right + ((v - (HD - 1) / 2) / f)[..., None] * down + fwd
    with np.errstate(divide="ignore", invalid="ignore"):
        t_floor = np.where(ray[..., 2] < 0, -cam[2] / ray[..., 2], np.inf)
        t_wall = np.where(ray[..., 0] > 0, (3.0 - cam[0]) / ray[..., 0], np.inf)
    return (np.minimum(t_floor, t_wall) * scale).astype(np.float32)


def points_of(fwd):
    f = (WD / 2) / math.tan(math.radians(br.HFOV_DEG / 2))
    u, v = np.meshgrid(np.arange(WD, dtype=np.float32), np.arange(HD, dtype=np.float32))
    return np.stack([(u - (WD - 1) / 2) / f * fwd, (v - (HD - 1) / 2) / f * fwd, fwd], -1)


class Seeing(unittest.TestCase):
    def test_placed_and_pose_of_agree(self):
        T = sight.placed(0.4, -0.2, H, math.radians(35), math.radians(8), math.radians(-3))
        x, y, yaw, pitch, roll = sight.pose_of(T)
        for got, want in zip((x, y, yaw, pitch, roll), (0.4, -0.2, math.radians(35), math.radians(8), math.radians(-3))):
            self.assertAlmostEqual(got, want, 6)

    def test_placed_is_the_camera_written_from_the_world(self):
        T = sight.placed(0, 0, H, math.radians(20), math.radians(10), math.radians(4))
        for col, axis in zip(T[:3, :3].T, axes(math.radians(20), math.radians(10), math.radians(4))):
            np.testing.assert_allclose(col, axis, atol=1e-9)

    def test_floor_gives_tilt_and_distance_whatever_the_models_scale(self):
        pitch, roll = math.radians(9), math.radians(-4)
        got = sight.floor_plane(points_of(depth_picture((0, 0, H), 0.0, pitch, roll, scale=1.4)), 0.0, 0.0)
        self.assertIsNotNone(got)
        p, r = sight.tilt_of(got[0])
        self.assertAlmostEqual(p, pitch, 3); self.assertAlmostEqual(r, roll, 3); self.assertAlmostEqual(got[1], H * 1.4, 3)

    def test_no_floor_in_view(self):
        """Looking up at a wall, with the tilt known from the points followed: the wall is not taken for the floor."""
        up = math.radians(60)
        self.assertIsNone(sight.floor_plane(points_of(depth_picture((0, 0, H), 0.0, up, 0.0)), up, 0.0))

    def test_pose_from_known_points(self):
        s = sight.Sight(br.HFOV_DEG, H, W_PX, H_PX)
        rng = np.random.default_rng(2)
        Xw = np.column_stack([rng.uniform(1.0, 3.0, 80), rng.uniform(-1.5, 1.5, 80), rng.uniform(0.0, 1.2, 80)])
        T = sight.placed(0.30, 0.10, H, math.radians(12), math.radians(6), math.radians(2))
        G = np.linalg.inv(T)
        Xc = Xw @ G[:3, :3].T + G[:3, 3]
        uv = np.column_stack([Xc[:, 0] / Xc[:, 2] * s.f + (W_PX - 1) / 2, Xc[:, 1] / Xc[:, 2] * s.f + (H_PX - 1) / 2]).astype(np.float32)
        got, _, n = s.solve(uv, Xw.astype(np.float32))
        self.assertEqual(n, 80)
        np.testing.assert_allclose(sight.pose_of(got), sight.pose_of(T), atol=2e-3)

    def test_too_few_points(self):
        s = sight.Sight(br.HFOV_DEG, H, W_PX, H_PX)
        self.assertIsNone(s.solve(np.zeros((5, 2), np.float32), np.zeros((5, 3), np.float32))[0])

    def test_first_measured_picture_starts_the_pose_on_the_floor(self):
        """The first key picture: the pose is zero at the lens height with the floor's tilt, and its points lie
        where the room is, at the true scale, though the model's own scale is off."""
        s = sight.Sight(br.HFOV_DEG, H, W_PX, H_PX)
        rgb = np.random.default_rng(3).integers(0, 255, (H_PX, W_PX, 3), np.uint8)
        seq = s.see(rgb)
        self.assertIsNone(s.pose()); self.assertTrue(s.wants_key())
        self.assertTrue(s.keyframe(seq, depth_picture((0, 0, H), 0.0, math.radians(7), 0.0, scale=0.8)))
        np.testing.assert_allclose(s.pose(), (0, 0, 0, math.radians(7), 0), atol=2e-3)
        uv, Xw = s.pts
        # every point is on the floor or on the wall 3 m ahead
        off = np.minimum(np.abs(Xw[:, 2]), np.abs(Xw[:, 0] - 3.0))
        self.assertLess(float(np.percentile(off, 95)), 0.03)
        self.assertFalse(s.wants_key())

    def test_a_picture_nothing_was_followed_into_has_no_pose(self):
        s = sight.Sight(br.HFOV_DEG, H, W_PX, H_PX)
        rng = np.random.default_rng(4)
        seq = s.see(rng.integers(0, 255, (H_PX, W_PX, 3), np.uint8))
        s.keyframe(seq, depth_picture((0, 0, H), 0.0, 0.0, 0.0))
        s.see(np.zeros((H_PX, W_PX, 3), np.uint8))
        self.assertIsNone(s.pose()); self.assertEqual(s.lost, 1); self.assertTrue(s.wants_key())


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


class Twin(unittest.TestCase):
    """What the twin window is told, in its frame (x forward, y right, yaw + right)."""

    def told(self, ch5, pose, tilt, q=0.0):
        r = br.Robot.__new__(br.Robot)
        r.lock, r.status, r.ch5, r.head, r.pose, r.tilt = __import__("threading").Lock(), {"ch": [1200, 900, 1000, 31, 32]}, ch5, br.HeadModel(), pose, tilt
        r.head.q = q
        r.a = argparse.Namespace(cam_h=H)
        got = []
        r.twin = argparse.Namespace(state=lambda *a: got.append(a))
        r.tell()
        return got[0]

    def test_sitting_until_the_stand_is_through(self):
        for ch5, posture in ((562, "sit"), (816, "sit"), (801, "sit"), (546, "stand"), (554, "sit")):
            ch, body, cam, hfov, got = self.told(ch5, None, None)
            self.assertEqual(got, posture); self.assertEqual(ch[5], ch5); self.assertEqual(ch[:3], [1200, 900, 1000])

    def test_the_bridges_first_status_has_two_channels(self):
        r = br.Robot.__new__(br.Robot)
        r.lock, r.status, r.ch5, r.head, r.pose, r.tilt = __import__("threading").Lock(), {"ch": [1000, 1000]}, 562, br.HeadModel(None), None, None
        r.a = argparse.Namespace(cam_h=H)
        got = []
        r.twin = argparse.Namespace(state=lambda *a: got.append(a))
        r.tell()
        self.assertEqual(got[0][0], [1000, 1000, 1000, 1984 | 31, 32, 562])

    def test_pose_in_the_twins_frame(self):
        # body 1 m ahead, 0.5 m to the left, turned 30 degrees left; head turned 10 degrees left of the body
        ch, body, cam, hfov, _ = self.told(546, {"x": 1.0, "y": 0.5, "yaw": math.radians(30)}, (math.radians(5), 0.0), q=math.radians(10))
        np.testing.assert_allclose(body, (1.0, -0.5, -math.radians(30)))
        np.testing.assert_allclose(cam, (1.0, -0.5, H, -math.radians(40), math.radians(5), 0.0))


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
