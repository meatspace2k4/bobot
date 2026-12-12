#!/usr/bin/env python3
"""The viewer's faults tab: which console lines are fault events, and which faults it holds as active.
The lines are the board's own, from x5emu's run/uart0.log.  .venv-sim/bin/python -m unittest tools/sim/test_faults.py"""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import beni_view as bv

KNEE_UP = ("[  145.217631] 1970-01-01T00:02:25.204610Z  INFO md_hmsd::router: ASSERT control::pnc_motor_offline"
           "(电机在 500ms 内无通信反馈) inst=l_knee(1) sev=Fatal")
HIP_UP = KNEE_UP.replace("l_knee(1)", "l_hip(0)")
KNEE_DOWN = ("[  145.238473] 1970-01-01T00:02:25.225460Z  INFO md_hmsd::router: CLEAR control::pnc_motor_offline"
             "(电机在 500ms 内无通信反馈) inst=l_knee(1) sev=Info")
VIDEO_UP = "[  720.400749] 1970-01-01T00:12:00.4Z  INFO md_hmsd::router: ASSERT video_trans::signal_no_liveview_data(无图传数据) sev=Error"
NOT_FAULTS = [
    "[  133.857849] vin sensor: flow_id 1 sif_frame_id 3522 ctl_frameid 3519 sensor_frame_event_2a",
    "[  133.108786] 1970-01-01T00:02:13.095764Z  INFO md_hmsd::action::durable_dispatch: HMS durable delivery status; phase=\"OUTBOX_STATUS\"",
    "", "lz110@x5:/# ",
]


class Event(unittest.TestCase):
    def test_assert_with_an_instance(self):
        self.assertEqual(bv.fault_event(KNEE_UP), ("145.218", True, "control::pnc_motor_offline l_knee(1)",
                                                   "control::pnc_motor_offline", "l_knee(1)", "电机在 500ms 内无通信反馈", "Fatal"))

    def test_assert_without_an_instance(self):
        t, raised, key, name, inst, desc, sev = bv.fault_event(VIDEO_UP)
        self.assertEqual((raised, key, inst, desc, sev), (True, "video_trans::signal_no_liveview_data", "", "无图传数据", "Error"))

    def test_clear(self):
        e = bv.fault_event(KNEE_DOWN)
        self.assertEqual((e[1], e[2]), (False, "control::pnc_motor_offline l_knee(1)"))

    def test_a_line_with_the_kernels_spelled_out_bytes(self):
        # as the board's kernel writes a /dev/kmsg record to the console: colour codes and UTF-8 as \\xNN text
        line = ("[  935.720805] \\x1b[2m2026-12-12T20:39:02.240378Z\\x1b[0m \\x1b[32m INFO\\x1b[0m "
                "\\x1b[2mmd_hmsd::router\\x1b[0m\\x1b[2m:\\x1b[0m ASSERT control::pnc_rc_lost("
                "\\xe5\\xa4\\xb1\\xe6\\x8e\\xa7 (ctrl_cmd \\xe6\\x96\\xad\\xe6\\xb5\\x81)) inst=rc(0) sev=Info\r")
        self.assertEqual(bv.fault_event(line), ("935.721", True, "control::pnc_rc_lost rc(0)", "control::pnc_rc_lost",
                                                "rc(0)", "失控 (ctrl_cmd 断流)", "Info"))

    def test_other_lines_are_not_faults(self):
        for line in NOT_FAULTS:
            self.assertIsNone(bv.fault_event(line), line)

    def test_a_description_with_its_own_brackets(self):
        line = ("[   29.740507] 1970-01-01T00:00:29.728073Z  INFO md_hmsd::router: ASSERT control::pnc_wheel_check_failed"
                "(起身前大小轮自检异常 (无轮/一大一小/检测失败)，仅上报，不阻止起身) inst=wheels(0) sev=Error")
        e = bv.fault_event(line)
        self.assertEqual((e[2], e[5]), ("control::pnc_wheel_check_failed wheels(0)", "起身前大小轮自检异常 (无轮/一大一小/检测失败)，仅上报，不阻止起身"))

    def test_colour_codes_do_not_hide_a_fault(self):
        self.assertIsNotNone(bv.fault_event("\x1b[32m" + KNEE_UP + "\x1b[0m\r"))


class Log(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.dir.name, "uart0.log")
        self.log = bv.FaultLog(self.dir.name)

    def tearDown(self):
        self.dir.cleanup()

    def write(self, *lines, mode="a"):
        with open(self.path, mode) as f:
            f.write("".join(ln + "\n" for ln in lines))
        self.log.poll()

    def test_waits_without_a_file(self):
        self.log.poll()
        self.assertEqual(self.log.view(10), ([], bv.FaultLog.WAITING))

    def test_a_clear_ends_only_its_own_instance(self):
        self.write(KNEE_UP, HIP_UP, NOT_FAULTS[0], VIDEO_UP, KNEE_DOWN)
        self.assertEqual(self.log.active, {"control::pnc_motor_offline l_hip(0)": "Fatal",
                                           "video_trans::signal_no_liveview_data": "Error"})
        rows, status = self.log.view(10)
        self.assertEqual([r[3] for r in rows], ["Fatal", "Fatal", "Error", "clear"])       # the vin line made no row
        self.assertTrue(status.startswith("2 active: control::pnc_motor_offline l_hip(0) (Fatal), video_trans"), status)
        self.assertIn("l_knee(1)", rows[0][4])
        self.assertEqual(rows[0][0], "145.218")

    def test_nothing_active_says_so(self):
        self.write(KNEE_UP, KNEE_DOWN)
        self.assertTrue(self.log.view(10)[1].startswith("0 active   |"), self.log.view(10)[1])

    def test_a_board_restart_clears_what_was_active(self):
        self.write(KNEE_UP, HIP_UP)
        self.assertEqual(len(self.log.active), 2)
        self.write(VIDEO_UP, mode="w")               # the console file started again, shorter
        self.assertEqual(self.log.active, {"video_trans::signal_no_liveview_data": "Error"})


if __name__ == "__main__":
    unittest.main()
