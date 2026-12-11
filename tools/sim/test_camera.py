"""The viewer's cameras: the F10 cycle, the fixed camera, and the free camera a two-finger drag gives.
  .venv-sim/bin/python -m unittest tools/sim/test_camera.py -v"""
import math, os, sys, types, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mujoco
import numpy as np
import beni_view as bv

TRACKING, FREE, FIXED = mujoco.mjtCamera.mjCAMERA_TRACKING, mujoco.mjtCamera.mjCAMERA_FREE, mujoco.mjtCamera.mjCAMERA_FIXED
ns = types.SimpleNamespace


class Cameras(unittest.TestCase):
    def setUp(self):
        self.heading, bv.heading = bv.heading, lambda d: d.heading
        self.cam = ns(type=FREE, trackbodyid=-1, fixedcamid=-1, distance=0., elevation=0., azimuth=0., lookat=np.zeros(3))
        self.d = ns(heading=0., qpos=[math.radians(30)], subtree_com=np.array([[9., 9., 9.], [1., 2., .3]]))
        m = ns(stat=ns(center=np.zeros(3)))
        self.f = bv.FollowCamera(ns(cam=self.cam), m, 1, self.d, distance=1.2, elevation=-20., head_q=0, pov_cam=7)

    def tearDown(self):
        bv.heading = self.heading

    def test_f10_goes_through_the_cameras_one_at_a_time(self):
        self.assertEqual((self.f.mode, self.cam.type, self.cam.trackbodyid), ("body", TRACKING, 1))
        self.assertEqual([self.f.cycle(self.d) for _ in range(5)], ["head", "head camera", "fixed", "body", "head"])

    def test_what_each_camera_is(self):
        f, c, d = self.f, self.cam, self.d
        f.cycle(d)                                           # head: still tracking, the view angle kept
        self.assertEqual((c.type, f.head), (TRACKING, True))
        f.update(d)
        self.assertAlmostEqual(c.azimuth, 0.)                # the angle it had following the body
        d.qpos[0] = math.radians(50)                         # the head turns 20 degrees more: so does the view
        f.update(d)
        self.assertAlmostEqual(c.azimuth, 20.)
        f.cycle(d)                                           # head camera: through the model's camera
        self.assertEqual((c.type, c.fixedcamid), (FIXED, 7))
        f.cycle(d)                                           # fixed: loose from Beni, looking at where it was
        self.assertEqual((f.mode, c.type), ("fixed", FREE))
        np.testing.assert_allclose(c.lookat, [1., 2., .3])
        az = c.azimuth
        d.heading, d.subtree_com[1] = math.radians(90), [5., 5., .3]      # Beni turns and drives away
        f.update(d)
        self.assertEqual(c.azimuth, az)                      # the fixed camera has not moved
        np.testing.assert_allclose(c.lookat, [1., 2., .3])
        f.cycle(d)                                           # body again: following, at the default view
        f.update(d)
        self.assertEqual((f.mode, c.type, f.head, c.distance, c.elevation), ("body", TRACKING, False, 1.2, -20.))
        self.assertAlmostEqual(c.azimuth, 90.)

    def test_a_two_finger_drag_gives_a_free_camera_from_the_view_as_it_is(self):
        f, c, d = self.f, self.cam, self.d
        c.azimuth += 40                                      # the user had orbited
        f.update(d)
        c.distance = 2.5
        f.free(d)
        self.assertEqual((f.mode, c.type, c.distance), ("free", FREE, 2.5))
        self.assertAlmostEqual(c.azimuth, 40.)
        np.testing.assert_allclose(c.lookat, [1., 2., .3])
        c.lookat[:] = [3., 0., .5]                           # the drag pans it
        d.heading = math.radians(45)
        f.update(d)
        np.testing.assert_allclose(c.lookat, [3., 0., .5])   # and nothing pulls it back
        self.assertAlmostEqual(c.azimuth, 40.)
        f.free(d)                                            # another drag: the same free camera, not moved back to Beni
        np.testing.assert_allclose(c.lookat, [3., 0., .5])

    def test_f10_from_the_free_camera_starts_the_cycle_again(self):
        f, d = self.f, self.d
        for start in (0, 1, 2, 3):                           # from wherever in the cycle the drag came
            f.set("body", d)
            for _ in range(start):
                f.cycle(d)
            f.free(d)
            self.assertEqual([f.cycle(d) for _ in range(4)], ["body", "head", "head camera", "fixed"], start)

    def test_a_model_without_a_head_or_head_camera_leaves_them_out(self):
        f = bv.FollowCamera(ns(cam=self.cam), ns(stat=ns(center=np.zeros(3))), 1, self.d)
        self.assertEqual([f.cycle(self.d) for _ in range(3)], ["fixed", "body", "fixed"])

    def test_align_brings_back_the_body_camera_but_not_out_of_fixed_or_free(self):
        f, c, d = self.f, self.cam, self.d
        f.cycle(d)                                           # head
        c.type, c.lookat[:] = FREE, 0.                       # MuJoCo's Align: a free camera at the model's centre
        f.update(d)
        self.assertEqual((f.mode, c.type, f.head), ("body", TRACKING, False))
        f.free(d)
        c.lookat[:] = 0.                                     # panned to the centre: still the free camera
        f.update(d)
        self.assertEqual((f.mode, c.type), ("free", FREE))


if __name__ == "__main__":
    unittest.main()
