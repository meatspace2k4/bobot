"""The viewer's saved preferences (window frame, toggles).
  .venv-sim/bin/python -m unittest tools/sim/test_view_prefs.py -v"""
import json, os, sys, tempfile, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import beni_view as bv


class WindowFrame(unittest.TestCase):
    def test_a_frame_is_kept(self):
        self.assertEqual(bv.window_frame([100, 50, 1280, 800]), [100.0, 50.0, 1280.0, 800.0])
        self.assertEqual(bv.window_frame([-1900.5, 20, 900, 700]), [-1900.5, 20.0, 900.0, 700.0])   # a display to the left

    def test_what_cannot_be_put_back_is_refused(self):
        for bad in (None, "x", [1, 2, 3], [1, 2, 3, 4, 5], [0, 0, 100, 800], [0, 0, 1280, 20],
                    [0, 0, float("nan"), 800], [0, 0, float("inf"), 800], [0, 0, "1280", 800], [True, 0, 1280, 800]):
            self.assertIsNone(bv.window_frame(bad), bad)


class Prefs(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.old, bv.PREFS = bv.PREFS, os.path.join(self.dir.name, "sub", "prefs.json")

    def tearDown(self):
        bv.PREFS = self.old
        self.dir.cleanup()

    def test_missing_file_is_empty(self):
        self.assertEqual(bv.load_prefs(), {})

    def test_round_trip(self):
        p = {"mute": True, "cam_keep": False, "stand": True, "cam_pose": None, "window": [10.0, 20.0, 1200.0, 900.0]}
        bv.save_prefs(p)
        self.assertEqual(bv.load_prefs(), p)
        self.assertEqual(bv.window_frame(bv.load_prefs()["window"]), [10.0, 20.0, 1200.0, 900.0])

    def test_a_damaged_file_is_empty_not_an_error(self):
        os.makedirs(os.path.dirname(bv.PREFS))
        with open(bv.PREFS, "w") as f:
            f.write("{not json")
        self.assertEqual(bv.load_prefs(), {})


if __name__ == "__main__":
    unittest.main()
