"""ESC behaviours the board link models, against the numbers read from the ESC firmware.
  .venv-sim/bin/python -m unittest tools/sim/test_board_robot.py -v"""
import os, sys, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import board_robot as br


class RemoteJump(unittest.TestCase):
    """What the remote's report carries for a jump, as md_sys reads it (flags bits 0-2: a code)."""

    def test_the_viewers_action_becomes_the_remotes_code(self):
        self.assertEqual(br.jump_field(32 | (1 << 6)), 1)                    # Space: the in-place jump
        self.assertEqual([br.jump_field(32 | (c << 6)) for c in (2, 4, 6, 8)], [2, 3, 4, 5])      # flips: front, back, left, right
        self.assertEqual(br.jump_field(32), 0)                               # no action asked
        self.assertEqual(br.jump_field(1 << 6), 0)                           # a code without the action bit
        self.assertEqual(br.jump_field(32 | (3 << 6)), 0)                    # a code the remote has none for
        self.assertTrue(all(0 <= v <= 5 for v in br.JUMP_FIELD.values()))    # 6 and 7 are refused by md_sys

    def test_it_is_in_the_reports_flags_with_the_lock_bit_untouched(self):
        idle, jump = br.rc_frame(0, 0, 0), br.rc_frame(0, 0, br.jump_field(32 | (1 << 6)))
        self.assertEqual((idle[4] & 7, jump[4] & 7, jump[4] & 0x20), (0, 1, 0))
        self.assertEqual(br.rc_frame(0, 0, 1 | 0x20)[4], 0x21)               # with the lock held as well
        self.assertEqual(len(idle), len(jump))
        self.assertNotEqual(idle[-1], jump[-1])                              # the checksum covers it


class BoardScene(unittest.TestCase):
    """The board scene hands the viewer's controls to the link as the remote's sticks and flags."""

    def drive(self, ch):
        import types
        import beni_firmware as bf
        src = bf.BoardSource.__new__(bf.BoardSource)
        src.link = types.SimpleNamespace(rc=None, eyes=None)
        old, bf.FirmwareSource.drive = bf.FirmwareSource.drive, lambda self, ch, dt: None
        try:
            src.drive(ch, 0.02)
        finally:
            bf.FirmwareSource.drive = old
        return src.link.rc

    def test_space_is_the_jump_code_and_no_action_is_zero(self):
        ch = [1000, 1000, 1000, 31, 32, 0]
        self.assertEqual(self.drive(ch), (0, 0, 0))
        ch[4] = 32 | (1 << 6)                                # what the viewer's Space puts on its action channel
        self.assertEqual(self.drive(ch), (0, 0, 1))
        ch[0], ch[1] = 1999, 1                               # full throttle, full left, jumping
        self.assertEqual(self.drive(ch), (-100, 100, 1))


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
