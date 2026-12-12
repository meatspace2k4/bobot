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


class Speaker(unittest.TestCase):
    """The board's speaker output is turned down before it is played, and never turned up."""

    def test_the_command_plays_the_stream_as_it_is_formatted_and_turns_it_down(self):
        c = br.speaker_command("/x/play", -18.)
        self.assertEqual(c[:12], ["/x/play", "-q", "-t", "raw", "-r", "48000", "-e", "signed", "-b", "32", "-c", "2"])
        self.assertEqual(c[12:], ["-", "vol", "-18dB"])
        self.assertEqual(br.speaker_command("/x/play", 0.)[-1], "-")              # as the board sends it: no effect added
        self.assertEqual(br.speaker_command("/x/play", 12.)[-1], "-")             # never louder

    def test_the_default_and_the_environment(self):
        import os
        old = os.environ.pop("BENI_SPEAKER_DB", None)
        try:
            self.assertEqual(br.speaker_command("p")[-1], f"{br.SPEAKER_DB:g}dB")
            os.environ["BENI_SPEAKER_DB"] = "-6"
            self.assertEqual(br.speaker_command("p")[-1], "-6dB")
            os.environ["BENI_SPEAKER_DB"] = "loud"
            self.assertEqual(br.speaker_command("p")[-1], f"{br.SPEAKER_DB:g}dB")
        finally:
            os.environ.pop("BENI_SPEAKER_DB", None)
            if old is not None:
                os.environ["BENI_SPEAKER_DB"] = old

    def test_sox_takes_it_and_the_level_comes_down_by_that_much(self):
        import shutil, subprocess, struct
        sox = shutil.which("sox")
        if not sox:
            self.skipTest("no sox")
        raw = struct.pack("<2i", 2 ** 31 - 1, -(2 ** 31)) * 4800                  # a full-scale square wave, 0.1 s
        args = br.speaker_command(sox, -18.)[1:]                                  # the same options, to a file instead of the speaker
        i = args.index("-")
        out = subprocess.run([sox, *args[:i + 1], "-n", *args[i + 1:], "stat"], input=raw, capture_output=True).stderr.decode()
        peak = float(next(l for l in out.splitlines() if l.startswith("Maximum amplitude")).split()[-1])
        self.assertAlmostEqual(peak, 10 ** (-18 / 20), places=3)                  # 0.126 of full scale


class Keys(unittest.TestCase):
    """The remote model's held keys, speed gear and held sticks, report by report."""

    def test_a_press_lasts_its_time_then_goes(self):
        k = br.RemoteKeys()
        k.press(br.K_LOCK, 1.2, now=10.)
        self.assertEqual(k.report((5, -5, 0), 10.5), (5, -5, 0x20))
        self.assertEqual(k.report((5, -5, 0), 11.19), (5, -5, 0x20))
        self.assertEqual(k.report((5, -5, 0), 11.2), (5, -5, 0))
        self.assertEqual(k.presses, [])

    def test_a_jump_code_from_the_console_is_not_mixed_with_the_keyboards(self):
        k = br.RemoteKeys()
        k.press(2, 0.2, now=0.)                              # a front flip asked for
        self.assertEqual(k.report((0, 0, 1), 0.1)[2] & br.K_JUMP, 2)       # while Space says jump: one code, not 1|2
        self.assertEqual(k.report((0, 0, 1), 0.3)[2] & br.K_JUMP, 1)

    def test_the_speed_gear_stays_and_other_keys_add(self):
        k = br.RemoteKeys()
        k.set(br.K_SPEED, 2 << 3)
        k.press(br.K_CAMERA | br.K_MIDK, 0.1, now=0.)
        self.assertEqual(k.report((0, 0, 0), 0.05)[2], 0x10 | 0x40 | 0x400)
        self.assertEqual(k.report((0, 0, 0), 5.)[2], 0x10)
        k.set(br.K_SPEED, 0)
        self.assertEqual(k.report((0, 0, 0), 5.)[2], 0)

    def test_held_sticks_replace_the_live_ones_until_they_end_or_are_stopped(self):
        k = br.RemoteKeys()
        k.move(0, 50, 1., now=0.)
        self.assertEqual(k.report((30, 0, 0), 0.5)[:2], (0, 50))
        self.assertEqual(k.report((30, 0, 0), 1.0)[:2], (30, 0))
        k.move(-100, 100, 5., now=2.)
        k.stop()
        self.assertEqual(k.report((0, 0, 0), 2.5)[:2], (0, 0))

    def test_the_centre_button_is_in_the_reports_second_byte(self):
        f = br.rc_frame(0, 0, br.K_MIDK | br.K_GAME, dev=0)
        self.assertEqual((f[4], f[5]), (0x80, 0x04))
        self.assertEqual(br.rc_frame(0, 0, br.K_MIDK, dev=1)[5], 0x24)      # beside the device number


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


class StateFrameSurvivesThePhysics(unittest.TestCase):
    """23:22:42 in the sim log: MuJoCo reported "Nan, Inf or huge value in QACC" while the robot was being pulled,
    the next state frame's position did not fit its field, the two leg lines' threads raised and never answered
    again. The body was then reset but the robot could not stand."""
    def body(self, q, qd=0., tq=0.):
        b = br.Body.__new__(br.Body)
        b.motor = {"l_hip": {"ratio": 9.0, "kt": 1.0}}
        b.snap = {"l_hip": (q, qd, tq)}
        return b

    def position(self, frame):
        import struct
        i = bytes(frame).index(bytes([0x41]))          # ident 1 | 1 << 6, the frame's first payload byte
        return struct.unpack_from("<i", frame, i + 1)[0]

    def test_an_ordinary_position_is_its_count(self):
        self.assertEqual(self.position(self.body(1.0).state("l_hip", 1)), round(1.0 * 9.0 * br.COUNTS))

    def test_a_position_past_the_field_wraps_and_the_frame_is_still_made(self):
        q = 1e9                                         # far past 2**31 counts
        want = (round(q * 9.0 * br.COUNTS) + 2**31) % 2**32 - 2**31
        self.assertEqual(self.position(self.body(q).state("l_hip", 1)), want)

    def test_no_number_repeats_the_last_count(self):
        b = self.body(1.0)
        first = self.position(b.state("l_hip", 1))
        b.snap = {"l_hip": (float("nan"), float("nan"), float("nan"))}
        self.assertEqual(self.position(b.state("l_hip", 1)), first)
        b.snap = {"l_hip": (float("inf"), 0., 0.)}
        self.assertEqual(self.position(b.state("l_hip", 1)), first)


class StepBeforeAnswer(unittest.TestCase):
    """The clock line steps the body under md_control's 0x03 before answering it: the state it gets back is the one
    its command produced. Answered first, every state was a control period older than the command, and the robot
    went over under JointPosCtrl (reset_verify grav_z -0.138 on entering NetControl)."""
    def test_the_step_comes_before_the_answer(self):
        import socket, struct, threading
        order = []

        class FakeBody:
            ticks, motor, cmd, damp = 0, {j: {"ratio": 1.0, "kt": 1.0} for j in ("A", "B", "C")}, {}, set()
            def tick(self, dt, control=True):
                order.append("step")
            def state(self, j, ident, faults=0):
                return bytes(29)

        ln = br.Line.__new__(br.Line)
        ln.port, ln.joints, ln.body, ln.esc, ln.uwb, ln.held, ln.seen = 3, ("A", "B", "C"), FakeBody(), {}, None, False, set()
        ln.last03, ln.n03, ln.gap_max, ln.tick03 = None, 0, 0., None
        ln.clock, ln.dt, ln.clock_t, ln.clock_lock, ln.wlock = True, 0.001, None, threading.Lock(), threading.Lock()
        ln.path, ln.sock = "", None
        sent = []
        class S:
            def sendall(self, d):
                order.append("answer"); sent.append(d)
            def recv(self, n, _d=[__import__('v1core').short_frame(0x03, struct.pack("<3h", 0, 0, 0)), b""]):
                return _d.pop(0)
            def close(self):
                pass
        ln.v1 = None
        ln.serve_once(S())
        self.assertEqual(order, ["step", "answer"])
        self.assertEqual(len(sent[0]), 87)



class SetDownOnBoardBoot(unittest.TestCase):
    """A board that goes away and comes back has been switched off and on: the body is set down at its start, not
    left where it fell. Not on the link's first connection (the board was already running)."""
    def test_the_second_connection_sets_it_down(self):
        import os, socket, tempfile, threading, time
        d = tempfile.mkdtemp()
        path = os.path.join(d, "uart3.sock")
        srv = socket.socket(socket.AF_UNIX)
        srv.bind(path)
        srv.listen(1)
        ln = br.Line.__new__(br.Line)
        ln.port, ln.joints, ln.button, ln.path, ln.sock = 3, (), None, path, None
        ln.v1 = type("V", (), {"devs": {}})()
        ln.was_up, calls = False, []
        ln.booted = lambda: calls.append(1)
        ln.serve_once = lambda s: None                  # the board closes at once
        threading.Thread(target=ln.serve, daemon=True).start()
        c, _ = srv.accept(); c.close()
        time.sleep(0.2)
        self.assertEqual(calls, [])
        c, _ = srv.accept(); c.close()
        time.sleep(0.2)
        self.assertEqual(calls, [1])


if __name__ == "__main__":
    unittest.main()
