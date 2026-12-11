"""ESC behaviours the board link models, against the numbers read from the ESC firmware.
  .venv-sim/bin/python -m unittest tools/sim/test_board_robot.py -v"""
import os, sys, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import board_robot as br


class Mode9(unittest.TestCase):
    def test_opposes_motion(self):
        self.assertLess(br.mode9_current(100), 0)
        self.assertGreater(br.mode9_current(-100), 0)
        self.assertEqual(br.mode9_current(0), 0)

    def test_gain_is_2460_over_1024(self):
        self.assertEqual(br.mode9_current(-100), (100 * 2460) >> 10)        # 240
        self.assertEqual(br.mode9_current(100), (-100 * 2460) >> 10)        # -241: an arithmetic shift, as the ESC's

    def test_limit_2000(self):
        self.assertEqual(br.mode9_current(-832), 1998)                      # last speed below the limit
        self.assertEqual(br.mode9_current(-833), 2000)
        self.assertEqual(br.mode9_current(-32768), 2000)
        self.assertEqual(br.mode9_current(32767), -2000)

    def test_not_a_cutoff(self):
        # the trip does not switch the motor off: a moving joint is driven against its motion
        self.assertNotEqual(br.mode9_current(500), 0)


class Watchdog(unittest.TestCase):
    def test_500_ticks_at_2khz(self):
        self.assertEqual(br.WATCHDOG, 0.25)

    def test_trips_after_250ms_of_silence(self):
        self.assertFalse(br.watchdog_tripped(10.249, 10.0))
        self.assertTrue(br.watchdog_tripped(10.251, 10.0))

    def test_never_commanded_never_trips(self):
        self.assertFalse(br.watchdog_tripped(1e6, None))


if __name__ == "__main__":
    unittest.main()
