"""The board scene must not start at a lowered priority (beni_view.not_niced): niced, its board link answers the
firmware late and every motor drops offline.   .venv-sim/bin/python -m unittest tools/sim/test_launch_priority.py"""
import os, sys, unittest
from unittest import mock
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import beni_view


class LaunchPriority(unittest.TestCase):
    def test_niced_the_board_scene_refuses_to_start(self):
        with mock.patch.object(os, "getpriority", return_value=5):       # what zsh's background job gets
            with self.assertRaises(SystemExit) as e:
                beni_view.not_niced("board")
        self.assertIn("nice 5", str(e.exception))

    def test_at_normal_priority_it_starts(self):
        with mock.patch.object(os, "getpriority", return_value=0):
            beni_view.not_niced("board")

    def test_other_scenes_have_no_firmware_to_answer(self):
        with mock.patch.object(os, "getpriority", return_value=5):
            beni_view.not_niced("ego")


if __name__ == "__main__":
    unittest.main()
