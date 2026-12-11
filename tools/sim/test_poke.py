"""Option + drag on the robot: taking hold of a body under the pointer and pulling it, in the running physics.
  .venv-sim/bin/python -m unittest tools/sim/test_poke.py -v"""
import os, sys, types, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mujoco
import numpy as np
import beni_view as bv
import board_robot as br

XML = """<mujoco><option gravity="0 0 0"/><worldbody>
<geom name="floor" type="plane" size="5 5 .1"/>
<body name="box" pos="0 0 1"><freejoint/><geom type="box" size=".2 .2 .2" mass="1"/></body>
<body name="far" pos="3 0 1"><freejoint/><geom type="sphere" size=".1" mass="1"/></body>
</worldbody></mujoco>"""


class Hand(unittest.TestCase):
    def setUp(self):
        self.m = mujoco.MjModel.from_xml_string(XML)
        self.d = mujoco.MjData(self.m)
        mujoco.mj_forward(self.m, self.d)
        self.opt, self.cam, self.pert = mujoco.MjvOption(), mujoco.MjvCamera(), mujoco.MjvPerturb()
        self.cam.lookat[:] = [0, 0, 1]                    # looking at the box from the side, level
        self.cam.distance, self.cam.azimuth, self.cam.elevation = 4., 90., 0.
        self.poke = bv.Poke(self.m)
        self.box = self.m.body("box").id

    def test_a_press_on_the_box_takes_hold_of_it_where_it_was_pressed(self):
        self.assertEqual(self.poke.down(self.m, self.d, self.opt, self.cam, self.pert, 0.5, 0.5, 1.5), self.box)
        self.assertEqual((self.pert.select, self.pert.active), (self.box, int(mujoco.mjtPertBit.mjPERT_TRANSLATE)))
        held = self.d.xpos[self.box] + self.d.xmat[self.box].reshape(3, 3) @ self.pert.localpos
        self.assertLess(np.abs(held - [0, -0.2, 1]).max(), 0.02)             # the middle of the face towards the camera

    def test_a_press_on_the_floor_or_on_nothing_holds_nothing(self):
        self.assertEqual(self.poke.down(self.m, self.d, self.opt, self.cam, self.pert, 0.5, 0.02, 1.5), 0)       # sky / floor edge
        self.assertEqual(self.poke.body, 0)
        self.assertIsNone(self.poke.force(self.m, self.d, self.pert))
        self.poke.move(self.m, self.d, self.pert, 0.9, 0.9, 1.5, False)                                          # a drag with nothing held
        self.assertEqual(self.poke.up(self.d, self.pert), 0)

    def pull(self, x, y, flat=False, steps=400):
        self.poke.down(self.m, self.d, self.opt, self.cam, self.pert, 0.5, 0.5, 1.5)
        start = self.d.xpos[self.box].copy()
        self.poke.move(self.m, self.d, self.pert, x, y, 1.5, flat)
        first = self.poke.force(self.m, self.d, self.pert)
        for _ in range(steps):
            self.poke.force(self.m, self.d, self.pert)
            mujoco.mj_step(self.m, self.d)
        return np.array(first), self.d.xpos[self.box] - start

    def test_dragging_up_pulls_it_up_and_the_physics_moves_it(self):
        first, moved = self.pull(0.5, 0.7)
        self.assertGreater(first[2], 0.)                                     # the force is upward
        self.assertLess(abs(first[0]), 1e-6 + abs(first[2]) * 0.05)
        self.assertGreater(moved[2], 0.2)                                    # and the box has risen, by the physics
        self.assertLess(abs(moved[0]), 0.05)

    def test_dragging_sideways_pulls_it_sideways(self):
        first, moved = self.pull(0.7, 0.5)
        self.assertGreater(abs(moved[0]), 0.2)
        self.assertLess(abs(moved[2]), 0.05)
        self.assertEqual(np.sign(first[0]), np.sign(moved[0]))

    def test_with_shift_it_is_moved_over_the_floor(self):
        first, moved = self.pull(0.5, 0.7, flat=True)
        self.assertGreater(abs(moved[1]), 0.2)                               # along the camera's line of sight, on the floor plane
        self.assertLess(abs(moved[2]), 0.05)

    def test_letting_go_takes_the_force_off(self):
        self.pull(0.5, 0.7, steps=10)
        self.assertEqual(self.poke.up(self.d, self.pert), self.box)
        self.assertEqual((np.abs(self.d.xfrc_applied).max(), self.pert.active, self.poke.body), (0., 0, 0))
        self.assertIsNone(self.poke.force(self.m, self.d, self.pert))

    def test_only_the_body_held_is_pushed(self):
        self.pull(0.5, 0.7, steps=50)
        self.assertEqual(np.abs(self.d.xfrc_applied[self.m.body("far").id]).max(), 0.)
        self.assertLess(np.abs(self.d.xpos[self.m.body("far").id] - [3, 0, 1]).max(), 1e-9)


class InTheLinksProcess(unittest.TestCase):
    """The board's body is stepped in another process: the force is sent there and held only while it is repeated."""

    def test_a_push_is_applied_and_dropped_when_it_stops_coming(self):
        d = types.SimpleNamespace(xfrc_applied=np.zeros((4, 6)))
        p = br.Push(d)
        p.set(2, [1, 2, 3, 0, 0, 0], now=10.)
        self.assertEqual(d.xfrc_applied[2].tolist(), [1, 2, 3, 0, 0, 0])
        p.tick(10. + br.PUSH_HOLD / 2)
        self.assertEqual(d.xfrc_applied[2][0], 1.)
        p.set(2, [4, 0, 0, 0, 0, 0], now=10.2)                               # repeated: the newer force, held on
        p.tick(10.2 + br.PUSH_HOLD / 2)
        self.assertEqual(d.xfrc_applied[2][0], 4.)
        p.tick(10.2 + br.PUSH_HOLD)                                          # the viewer stopped sending: let go
        self.assertEqual((np.abs(d.xfrc_applied).max(), p.body), (0., 0))

    def test_letting_go_and_changing_body(self):
        d = types.SimpleNamespace(xfrc_applied=np.zeros((4, 6)))
        p = br.Push(d)
        p.set(1, [1, 0, 0, 0, 0, 0], now=0.)
        p.set(3, [0, 2, 0, 0, 0, 0], now=0.1)                                # another body taken: the first is let go
        self.assertEqual((d.xfrc_applied[1][0], d.xfrc_applied[3][1]), (0., 2.))
        p.set(3, None, now=0.2)
        self.assertEqual((np.abs(d.xfrc_applied).max(), p.body), (0., 0))

    def test_the_viewer_sends_it_to_every_link_and_nothing_without_a_body(self):
        sent, old = [], br._links[:]
        br._links[:] = [types.SimpleNamespace(send=sent.append)]
        try:
            br.push(0, [1] * 6)
            br.push(5, np.arange(6.))
            br.push(5, None)
        finally:
            br._links[:] = old
        self.assertEqual(sent, [("push", 5, [0., 1., 2., 3., 4., 5.]), ("push", 5, None)])


if __name__ == "__main__":
    unittest.main()
