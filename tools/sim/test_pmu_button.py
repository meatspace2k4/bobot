#!/usr/bin/env python3
"""The PMU battery-button model against what the PMU firmware does (see pmu_button.py).
  .venv-sim/bin/python -m unittest tools/sim/test_pmu_button.py"""
import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pmu_button as pb
import v1proto


class Frame(unittest.TestCase):
    def test_the_firmwares_own_bytes(self):
        # built from the PMU's send path (0x9864 -> 0x9c94 -> 0x740c) for tick 123456, sequence 0x2a, a 2000 long press
        want = bytes.fromhex("55 17 20 e3 00 00 05 00 03 2a 00 05 40 00 27 40 e2 01 00 d0 07 9f f5")
        self.assertEqual(pb.key_frame(pb.EV_LONG, 123456, 2000, 0x2A), want)


class Button(unittest.TestCase):
    def setUp(self):
        self.out, self.off = [], []
        self.b = pb.PmuButton(self.out.append, lambda: self.off.append(self.b.t))

    def run_to(self, ms):
        self.b.advance(ms)

    def press(self, at, for_ms):
        self.run_to(at)
        self.b.set(True)
        self.run_to(at + for_ms)
        self.b.set(False)

    def events(self):
        """[(event, hold_time, tick)] of the frames sent."""
        got = []
        for raw in self.out:
            f, _ = v1proto.parse(raw)
            self.assertEqual((f["a"], f["b"], f["cmd_set"], f["cmd_id"], f["hflags"], f["f4"]), (0x0500, 0x0300, 5, 0x40, 8, 0))
            key, ev, tick, hold = struct.unpack("<BBIH", f["payload"])
            self.assertEqual(key, 0)
            got.append((ev, hold, tick))
        return got

    def test_a_hold_sends_2000_then_5000_while_still_down(self):
        self.run_to(1000)
        self.b.set(True)
        self.run_to(1000 + 1700)
        self.assertEqual(self.events(), [])                            # 1.70 s in: not yet
        self.run_to(1000 + 1730)
        self.assertEqual([(e, h) for e, h, _ in self.events()], [(0x27, 2000)])
        tick = self.events()[0][2]
        self.assertTrue(1000 + 1705 <= tick <= 1000 + 1730, tick)       # debounce 15 + long start 505 + 1200
        self.run_to(1000 + 4700)
        self.assertEqual(len(self.out), 1)
        self.run_to(1000 + 4740)
        self.assertEqual([(e, h) for e, h, _ in self.events()], [(0x27, 2000), (0x27, 5000)])
        self.run_to(20000)                                             # held on: nothing more
        self.assertEqual(len(self.out), 2)

    def test_a_three_second_hold_sends_only_2000_and_nothing_on_release(self):
        self.press(100, 3000)
        self.run_to(10000)
        self.assertEqual([(e, h) for e, h, _ in self.events()], [(0x27, 2000)])
        self.assertEqual(self.off, [])

    def test_a_hold_let_go_before_the_threshold_sends_nothing(self):
        self.press(100, 1500)                                          # a long press, but under 1.7 s
        self.run_to(10000)
        self.assertEqual(self.out, [])

    def test_a_click_is_reported_305_ms_after_release(self):
        self.press(100, 100)
        self.run_to(200 + 300)
        self.assertEqual(self.out, [])
        self.run_to(200 + 340)
        (ev,) = self.events()
        self.assertEqual(ev[:2], (0x21, 0))

    def test_a_double_click_sends_nothing(self):
        self.press(100, 80)
        self.press(300, 80)
        self.run_to(5000)
        self.assertEqual(self.out, [])
        self.assertEqual(self.off, [])                                 # the second press was let go: power-off cancelled

    def test_a_bounce_shorter_than_the_debounce_is_not_a_press(self):
        self.press(100, 10)
        self.run_to(3000)
        self.assertEqual(self.out, [])

    def test_the_press_after_a_click_is_a_power_off_press(self):
        self.press(100, 100)
        self.run_to(1000)
        self.assertEqual(len(self.out), 1)                             # the click
        self.b.set(True)                                               # LEDs in "button prepare": this press powers off
        self.run_to(1000 + 1290)
        self.assertEqual(self.off, [])
        self.run_to(1000 + 1330)
        self.assertEqual(len(self.off), 1)
        self.run_to(8000)                                              # held on for 7 s: no long-press frames
        self.assertEqual(len(self.out), 1)
        self.assertEqual(len(self.off), 1)

    def test_a_cancelled_power_off_press_leaves_the_next_hold_normal(self):
        self.press(100, 100)
        self.press(1000, 400)                                          # power-off press, let go at 0.4 s
        self.press(3000, 2500)
        self.run_to(9000)
        self.assertEqual(self.off, [])
        # the cancelled press was short, so the button library reports it as a click too (the click sender 0xbe84
        # checks only that the robot is on); the hold after it is an ordinary one
        self.assertEqual([(e, h) for e, h, _ in self.events()], [(0x21, 0), (0x21, 0), (0x27, 2000)])

    def test_the_sequence_counts_from_1(self):
        self.press(100, 3000)
        self.press(5000, 3000)
        self.run_to(9000)
        self.assertEqual([v1proto.parse(r)[0]["seq"] for r in self.out], [1, 2])


if __name__ == "__main__":
    unittest.main()
