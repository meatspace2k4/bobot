"""The torque the sim's motors make and report, pinned. A change here changes whether the robot can stand.

  .venv-sim/bin/python -m unittest tools/sim/test_motor_torque.py -v

2026-12-10: commit 6237e6d capped each motor at its own limit before the leg spring was added (a knee: 3.6 Nm where
4.6 Nm reached the joint) and reported the motor's share to the firmware. The robot failed to stand; nothing failed
in the tests. These do, on that commit (checked) and on anything else that makes a motor weaker, stronger, or report
a torque other than the one on its joint.

Needs the board model the viewer saves when the board scene starts ($TMPDIR/beni_board_model.mjb) and x5emu's
firmware configuration. Without them the tests FAIL (not skip): a skipped guard guards nothing."""
import math, os, sys, types, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

MODEL = os.path.join(os.environ.get("TMPDIR", "/tmp"), "beni_board_model.mjb")
X5EMU = os.environ.get("BENI_X5EMU", os.path.expanduser("~/Developer/beni-re/x5emu"))

# Nm on the joint, the most the sim lets through for a commanded torque (beni_sim.MOTOR: sim_lim, else lim).
JOINT_LIMIT = {"L1": 1.375, "R1": 1.375, "L2": 4.6, "R2": 4.6, "LW": 0.6, "RW": 0.6, "head_yaw_joint": 0.1}
KNEES = ("L2", "R2")


def spring(b, n, q):
    """The leg's parallel spring on a knee, as Body.tick adds it."""
    a = q - 1.0
    return b.spring[n] * (.22 * math.sin(a) + .15 * math.sin(2 * a)) if n in b.spring else 0.


class MotorTorque(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        assert os.path.exists(MODEL), f"no saved board model at {MODEL}: start the viewer's board scene once"
        assert os.path.isdir(X5EMU), f"no x5emu checkout at {X5EMU}"
        import mujoco, board_robot as br
        cls.mujoco, cls.br = mujoco, br
        cls.m = mujoco.MjModel.from_binary_path(MODEL)
        cls.d = mujoco.MjData(cls.m)
        pnc = br.board_pnc(X5EMU)
        cls.b = br.Body(types.SimpleNamespace(m=cls.m, d=cls.d),
                        {n: pnc["joint_motor_config"][br.CONFIG[n]] for n in br.JOINTS}, pnc)
        cls.b.imu_sample = lambda: None

    def one_step(self, **cmd):
        """The body held in the air at the standing pose, one physics step with these torques commanded. Returns
        {joint: (knee angle before the step, torque put on the joint)}."""
        m, d, b = self.m, self.d, self.b
        self.mujoco.mj_resetData(m, d)
        d.qpos[2] = 1.0
        for n, q in (("L1", .3), ("R1", .3), ("L2", .5), ("R2", .5)):
            d.qpos[b.jq[n]] = q
        self.mujoco.mj_forward(m, d)
        b.damp.clear()
        for n in self.br.JOINTS:
            b.cmd[n] = cmd.get(n, 0.)
        before = {n: float(d.qpos[b.jq[n]]) for n in self.br.JOINTS}
        b.due = 0.
        b.tick(m.opt.timestep * 1.5)                      # exactly one step
        return {n: (before[n], float(d.ctrl[b.ja[n]])) for n in self.br.JOINTS}

    def test_the_limits_are_these(self):
        self.assertEqual({n: round(v, 4) for n, v in self.b.lim.items()}, JOINT_LIMIT)

    def test_a_torque_inside_the_limit_reaches_the_joint_whole(self):
        """Each joint at 95 % of its limit, both signs: all of it arrives (a knee: plus its spring)."""
        for sign in (1, -1):
            ask = {n: sign * .95 * JOINT_LIMIT[n] for n in JOINT_LIMIT}
            got = self.one_step(**ask)
            for n in JOINT_LIMIT:
                q, t = got[n]
                want = max(-JOINT_LIMIT[n], min(JOINT_LIMIT[n], ask[n] + spring(self.b, n, q)))
                self.assertAlmostEqual(t, want, places=6, msg=f"{n} asked {ask[n]:+.3f} Nm")

    def test_a_knee_can_make_4_Nm(self):
        """The case 6237e6d broke: 4.0 Nm asked of a knee, over the motor's 3.6 and under the joint's 4.6."""
        got = self.one_step(L2=4.0, R2=4.0)
        for n in KNEES:
            q, t = got[n]
            self.assertAlmostEqual(t, min(4.6, 4.0 + spring(self.b, n, q)), places=6)
            self.assertGreater(t, 3.7)

    def test_past_the_limit_it_is_the_limit(self):
        got = self.one_step(**{n: 99. for n in JOINT_LIMIT})
        for n in JOINT_LIMIT:
            self.assertAlmostEqual(got[n][1], JOINT_LIMIT[n], places=6, msg=n)

    def test_the_torque_reported_is_the_torque_on_the_joint(self):
        """What the ESC's state frame carries is what the joint got: the firmware's stand logic reads it."""
        got = self.one_step(L1=.5, R1=-.5, L2=2.0, R2=-2.0, LW=.3, RW=-.3)
        for n in JOINT_LIMIT:
            self.assertAlmostEqual(self.b.snap[n][2], got[n][1], places=6, msg=n)
        b = self.b
        c = b.motor["L2"]
        frame = b.state("L2", 1)
        i = bytes(frame).index(bytes([0x41]))
        cur = int.from_bytes(frame[i + 7:i + 9], "little", signed=True)
        self.assertEqual(cur, self.br.i16(got["L2"][1] * c["kt"] / c["ratio"]))


if __name__ == "__main__":
    unittest.main()
