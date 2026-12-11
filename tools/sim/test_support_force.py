"""What the sim's motors report must read to md_control as it would on the robot: its support-force figure
(md_control_force.py, the firmware's own formulas) from the sim's reported positions and motor torques.
  .venv-sim/bin/python -m unittest tools/sim/test_support_force.py -v
The body tests need the board model the viewer saves when the board scene starts ($TMPDIR/beni_board_model.mjb) and
x5emu's firmware configuration; without them they are skipped."""
import os, sys, types, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import md_control_force as fw

MODEL = os.path.join(os.environ.get("TMPDIR", "/tmp"), "beni_board_model.mjb")
X5EMU = os.environ.get("BENI_X5EMU", os.path.expanduser("~/Developer/beni-re/x5emu"))
LEGS = (("L1", "L2"), ("R1", "R2"))


class FirmwareFormulas(unittest.TestCase):
    def test_the_knee_spring_as_md_control_figures_it(self):
        self.assertAlmostEqual(fw.knee_spring_torque(0.5), -0.249524, places=5)
        self.assertAlmostEqual(fw.knee_spring_torque(1.0), +0.011182, places=5)
        self.assertLess(fw.knee_spring_torque(0.0), fw.knee_spring_torque(0.9))        # weaker as the knee folds

    def test_a_limp_leg_at_the_standing_pose_reads_as_carrying_weight(self):
        """No motor torque at all: the spring term alone is 4 N a leg, 8 N the pair: not off the ground. Only a motor
        torque that holds the leg against its spring brings the figure down."""
        self.assertAlmostEqual(float(fw.fr(0.3, 0.5, 0., 0.)), 4.0132, places=3)
        self.assertLess(abs(float(fw.fr(0.3, 0.5, 0., -fw.knee_spring_torque(0.5)))), 0.01)


@unittest.skipUnless(os.path.exists(MODEL) and os.path.isdir(X5EMU), "no saved board model or no x5emu checkout")
class WhatTheBodyReports(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import mujoco, board_robot as br
        cls.mujoco, cls.br = mujoco, br
        cls.m = mujoco.MjModel.from_binary_path(MODEL)
        cls.d = mujoco.MjData(cls.m)
        pnc = br.board_pnc(X5EMU)
        cls.b = br.Body(types.SimpleNamespace(m=cls.m, d=cls.d), {n: pnc["joint_motor_config"][br.CONFIG[n]] for n in br.JOINTS}, pnc)
        cls.b.imu_sample = lambda: None

    def held_up(self, hip, knee, seconds=2.0):
        """The body pinned in the air, the legs held at a pose by a plain position hold on the motors."""
        m, d, b = self.m, self.d, self.b
        self.mujoco.mj_resetData(m, d)
        d.qpos[2] = 1.0
        for n in ("L1", "L2", "R1", "R2"):
            d.qpos[b.jq[n]] = hip if n[1] == "1" else knee
        pin = d.qpos[:7].copy()
        self.mujoco.mj_forward(m, d)
        b.out = {n: 0. for n in self.br.JOINTS}
        for _ in range(int(seconds * 800)):
            d.qpos[:7], d.qvel[:6] = pin, 0.
            for n in ("L1", "L2", "R1", "R2"):
                b.cmd[n] = 3.0 * ((hip if n[1] == "1" else knee) - d.qpos[b.jq[n]]) - 0.05 * d.qvel[b.jv[n]]
            b.tick(0.00125)
        return b.snap

    def test_the_torque_reported_is_the_motors_not_the_motor_and_the_spring(self):
        b, d = self.b, self.d
        self.held_up(0.3, 0.5, seconds=0.01)
        b.cmd.update(L2=0.2, R2=99.)
        b.tick(0.002)
        self.assertEqual(b.snap["L2"][2], 0.2)                              # as asked of the motor
        self.assertNotAlmostEqual(float(d.ctrl[b.ja["L2"]]), 0.2, places=2)  # the joint also has the spring on it
        self.assertEqual(b.snap["R2"][2], b.motor_lim["R2"])                # and no more than the motor can make
        frame = b.state("L2", 1)
        cur = int.from_bytes(frame[4 + 7:4 + 9], "little", signed=True) if len(frame) >= 13 else None
        c = b.motor["L2"]
        self.assertEqual(cur, self.br.i16(0.2 * c["kt"] / c["ratio"]))      # the state frame's current is that torque

    def test_picked_up_reads_as_off_the_ground_to_md_control(self):
        """Held in the air with the legs held at a pose, the pair's support force is under md_control's 5 N, at the
        standing pose and at others. With the spring in the reported torque (as it was) it read 9 N: never off."""
        for hip, knee in ((0.3, 0.5), (0.3, 0.9), (0.0, 0.2)):
            s = self.held_up(hip, knee)
            now = sum(float(fw.fr(s[h][0], s[k][0], s[h][2], s[k][2])) for h, k in LEGS)
            self.assertLess(abs(now), 2.0, (hip, knee))                     # the legs' own weight, about nothing
            self.assertLess(now, 5.0)
        s = self.held_up(0.3, 0.5)
        was = sum(float(fw.fr(s[h][0], s[k][0], s[h][2], float(self.d.ctrl[self.b.ja[k]]))) for h, k in LEGS)
        self.assertGreater(was, 8.0)                                        # what md_control was told before: on the ground


if __name__ == "__main__":
    unittest.main()
