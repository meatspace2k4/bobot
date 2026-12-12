"""The board scene runs no policy of the sim's: the board's firmware is the robot's controller there. Every other
scene still runs the sim's policy as before.
  .venv-sim/bin/python -m unittest tools/sim/test_board_no_policy.py -v"""
import argparse, os, sys, types, unittest
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import beni_sim
import beni_firmware as bf

OB = Path(__file__).resolve().parents[2] / "third_party/open-beni"


def sim():
    return beni_sim.Sim(argparse.Namespace(open_beni=str(OB), room=None, policy=None, beni_firmware=None))


@unittest.skipUnless((OB / "assets/models/policy.onnx").exists(), "needs third_party/open-beni")
class NoPolicyOnTheBoard(unittest.TestCase):
    def test_a_policy_file_is_loaded_on_its_first_step_only(self):
        n = beni_sim.Net(OB / "assets/models/policy.onnx")
        self.assertFalse(n.loaded)
        self.assertFalse(hasattr(n, "s"))
        a, h = n(np.zeros((1, 40), np.float32), np.zeros((1, 1, 512), np.float32))
        self.assertTrue(n.loaded)
        self.assertEqual(a.shape, (7,))

    def test_the_sim_made_for_the_board_scene_has_loaded_no_policy(self):
        self.assertFalse(sim().walk.loaded)

    def test_the_board_scene_shows_the_links_body_and_steps_nothing(self):
        s = sim()
        stepped, fw_drive = [], []
        s.step = lambda *a: stepped.append(a)
        src = bf.BoardSource.__new__(bf.BoardSource)
        q, v = s.d.qpos.copy(), s.d.qvel.copy()
        q[0] = 0.5                                   # the board's body has moved
        src.sim, src.link = s, types.SimpleNamespace(rc=None, eyes=None, down=None, body={"q": q.tolist(), "v": v.tolist()})
        old, bf.FirmwareSource.drive = bf.FirmwareSource.drive, lambda *a: fw_drive.append(a)
        try:
            for _ in range(50):
                src.drive([1999, 1000, 1000, 31, 32 | (1 << 6), 816], 0.02)
        finally:
            bf.FirmwareSource.drive = old
        self.assertEqual((stepped, fw_drive), ([], []))   # no sim step, no firmware-scene work (fold switch, detections)
        self.assertAlmostEqual(float(s.d.qpos[0]), 0.5)
        self.assertEqual(src.link.rc, (0, 100, 1))        # the keys still go out as the remote
        self.assertFalse(s.walk.loaded)

    def test_the_viewer_counts_only_the_board_source_as_the_board(self):
        import beni_view as bv
        self.assertTrue(bv.on_board(bf.BoardSource.__new__(bf.BoardSource)))
        self.assertFalse(bv.on_board(bf.FirmwareSource.__new__(bf.FirmwareSource)))
        self.assertFalse(bv.on_board(bv.KeyboardSource()))

    def test_other_scenes_still_step_the_sims_policy(self):
        s = sim()
        for _ in range(20):
            s.step(0., 0., 0.)
        self.assertTrue(s.walk.loaded)


if __name__ == "__main__":
    unittest.main()
