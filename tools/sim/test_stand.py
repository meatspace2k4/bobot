"""The stand flag: set by the Stand menu item at launch and by F11; the stand command goes out when the board is ready.
  .venv-sim/bin/python -m unittest tools/sim/test_stand.py -v"""
import os, sys, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import beni_view as bv


class StandFlag(unittest.TestCase):
    def run_board(self, s, start, seconds, ticking=True, t0=0):
        """Step at 20 Hz for a while; the board's ticks advance or stand still. The times the command went out."""
        sent = []
        for i in range(int(seconds * 20)):
            now = start + i / 20
            if s.step(t0 + (i if ticking else 0), now):
                sent.append(round(now - start, 2))
        return sent

    def test_menu_checked_at_launch_the_command_goes_out_once_when_the_board_is_ready(self):
        s = bv.Stand(True)
        self.assertEqual(self.run_board(s, 0., 5., ticking=False), [])                  # no board yet
        sent = self.run_board(s, 5., 30.)
        self.assertEqual(len(sent), 1)
        self.assertAlmostEqual(sent[0], bv.READY_S + 0.05, places=1)
        self.assertFalse(s.flag)
        self.assertEqual(self.run_board(s, 35., 60., t0=1000), [])                      # once

    def test_menu_unchecked_nothing_is_sent(self):
        self.assertEqual(self.run_board(bv.Stand(False), 0., 40.), [])

    def test_f11_with_the_board_ready_sends_it_at_once_each_time(self):
        s = bv.Stand(False)
        self.run_board(s, 0., 20.)
        s.set()
        self.assertEqual(self.run_board(s, 20., 5., t0=1000), [0.0])
        self.assertEqual(self.run_board(s, 25., 5., t0=2000), [])
        s.set()
        self.assertEqual(self.run_board(s, 30., 5., t0=3000), [0.0])

    def test_f11_before_the_board_is_ready_sends_it_when_it_is(self):
        s = bv.Stand(False)
        self.assertEqual(self.run_board(s, 0., 2.), [])
        s.set(); s.set()                                                                # pressed twice while waiting: one flag
        self.assertEqual(len(self.run_board(s, 2., 30., t0=100)), 1)

    def test_the_flag_waits_through_a_board_that_went_away(self):
        s = bv.Stand(False)
        self.run_board(s, 0., 20.)
        self.assertEqual(self.run_board(s, 20., 5., ticking=False, t0=5000), [])        # the board stopped
        s.set()
        self.assertEqual(self.run_board(s, 25., 5., ticking=False, t0=5000), [])        # not sent to a board that is not there
        self.assertEqual(len(self.run_board(s, 30., 20., t0=6000)), 1)                  # sent when it is back and ready


if __name__ == "__main__":
    unittest.main()
