"""The developer console: its commands and manners (after the Source engine's), and the robot's commands in it.
  .venv-sim/bin/python -m unittest tools/sim/test_console.py -v"""
import os, sys, types, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import beni_view as bv
import board_robot as br
import devconsole as dc


class Tokenizer(unittest.TestCase):
    """The rules of Source's CCommand::Tokenize."""

    def test_words_and_quotes(self):
        self.assertEqual(dc.tokenize("bind  w   +forward"), ["bind", "w", "+forward"])
        self.assertEqual(dc.tokenize('say "hello there" now'), ["say", "hello there", "now"])
        self.assertEqual(dc.tokenize('say ""'), ["say", ""])                      # an empty argument is an argument
        self.assertEqual(dc.tokenize('say "never closed ; rest'), ["say", "never closed ; rest"])
        self.assertEqual(dc.tokenize('a"b c"d'), ["a", "b c", "d"])              # a quote ends the word before it
        self.assertEqual(dc.tokenize(r'echo "a\"b"'), ["echo", "a\\", "b", ""])   # no escapes: the quote after \ closes,
                                                                                # and the last one opens an empty argument

    def test_break_characters_stand_alone(self):
        self.assertEqual(dc.tokenize("echo a:b"), ["echo", "a", ":", "b"])
        self.assertEqual(dc.tokenize("connect 10.0.0.1:27015"), ["connect", "10.0.0.1", ":", "27015"])
        self.assertEqual(dc.tokenize("x{y}(z)'"), ["x", "{", "y", "}", "(", "z", ")", "'"])
        self.assertEqual(dc.tokenize('echo "a:b"'), ["echo", "a:b"])              # not inside quotes

    def test_comments_and_white_space(self):
        self.assertEqual(dc.tokenize("jump // not this"), ["jump"])
        self.assertEqual(dc.tokenize("jump//nor this"), ["jump"])
        self.assertEqual(dc.tokenize('echo "// kept"'), ["echo", "// kept"])
        self.assertEqual(dc.tokenize("\t jump\r\n"), ["jump"])
        self.assertEqual(dc.tokenize("   "), [])
        self.assertEqual(dc.tokenize("// only a comment"), [])

    def test_too_long_or_too_many_is_refused(self):
        self.assertIsNone(dc.tokenize("echo " + "x" * 520))
        self.assertIsNone(dc.tokenize(" ".join(["a"] * 66)))
        self.assertEqual(len(dc.tokenize(" ".join(["a"] * 64))), 64)


class ShellTest(unittest.TestCase):
    def setUp(self):
        self.lines = []
        self.sh = dc.Shell(lambda text, rgb: self.lines.append(text))
        self.sh.variable("speed", 0, "Remote: the speed gear, 0 to 3.")
        self.sh.command("jump", "Remote: jump in place.", lambda a: "jumped " + " ".join(a))

    def said(self, line):
        self.lines.clear()
        self.sh.enter(line)
        return self.lines

    def test_a_line_is_echoed_then_run(self):
        self.assertEqual(self.said("jump"), ["] jump", "jumped "])
        self.assertEqual(self.said("/jump now"), ["] /jump now", "jumped now"])      # a leading slash is allowed
        self.assertEqual(self.said("/emote wave"), ["] /emote wave", 'Unknown command "emote"'])
        self.assertEqual(self.said("// jump"), ["] // jump"])                          # two slashes: a comment
        self.assertEqual(self.said("echo a:b"), ["] echo a:b", "a : b"])               # as Source prints it
        self.assertEqual(self.said(""), ["] "])

    def test_an_unknown_name_as_source_says_it(self):
        self.assertEqual(self.said("noclip"), ["] noclip", 'Unknown command "noclip"'])

    def test_a_variable_prints_and_sets_as_a_convar_does(self):
        self.assertEqual(self.said("speed"), ["] speed", '"speed" = "0" ( def. "0" )', " - Remote: the speed gear, 0 to 3."])
        self.assertEqual(self.said("speed 2"), ["] speed 2"])
        self.assertEqual(self.said("speed")[1], '"speed" = "2" ( def. "0" )')

    def test_a_refused_value_is_not_kept(self):
        def changed(v):
            raise ValueError("no")
        self.sh.variable("gear", 1, "x", changed)
        self.assertEqual(self.said("gear 9"), ["] gear 9", "no"])
        self.assertEqual(self.sh.variables["gear"]["value"], "1")

    def test_several_commands_on_a_line_and_quotes(self):
        self.assertEqual(self.said('echo a; jump; echo "b; c"'), ['] echo a; jump; echo "b; c"', "a", "jumped ", "b; c"])
        self.assertEqual(dc.split('a;b;"c;d";;'), ["a", "b", '"c;d"'])

    def test_help_and_find(self):
        self.assertEqual(self.said("help")[1], "Usage:  help <cvarname>")
        self.assertEqual(self.said("help jump")[1:], ['"jump"', " - Remote: jump in place."])
        self.assertEqual(self.said("help nope")[1], "help:  no cvar or command named nope")
        self.assertEqual(self.said("find gear")[1:], ['"speed" = "0" ( def. "0" )', " - Remote: the speed gear, 0 to 3."])
        self.assertEqual(self.said("find")[1], "Usage:  find <string>")

    def test_cvarlist(self):
        out = self.said("cvarlist")
        self.assertEqual(out[1:3], ["cvar list", "--------------"])
        self.assertEqual(out[-1], "  6 total convars/concommands")          # help find cvarlist echo jump speed
        self.assertTrue(any(l.startswith("speed") and ": 0 " in l for l in out))
        self.assertEqual(self.said("cvarlist ju")[-1], "  1 convars/concommands for [ju]")

    def test_history_keeps_each_line_once_in_a_row(self):
        for line in ("jump", "jump", "speed 1", "jump"):
            self.sh.enter(line)
        self.assertEqual(self.sh.history, ["jump", "speed 1", "jump"])

    def test_the_list_while_a_name_is_typed(self):
        for i in range(12):
            self.sh.command(f"zz{i:02d}", "", lambda a: None)
        self.assertEqual(self.sh.complete("sp"), ["speed"])
        self.assertEqual(self.sh.complete("J"), ["jump"])
        self.assertEqual(self.sh.complete("/ju"), ["/jump"])                # with the slash it was typed with
        self.assertEqual(len(self.sh.complete("zz")), dc.SHOWN)             # ten at most
        self.assertEqual(self.sh.complete(""), [])
        self.assertEqual(self.sh.complete("// ju"), [])                     # a comment

    def test_the_list_after_a_name_is_its_arguments(self):
        self.sh.command("flip", "", lambda a: None, lambda: ["front", "back", "left", "right"])
        self.assertEqual(self.sh.complete("flip "), ["flip front", "flip back", "flip left", "flip right"])
        self.assertEqual(self.sh.complete("flip b"), ["flip back"])
        self.assertEqual(self.sh.complete("/flip l"), ["/flip left"])
        self.assertEqual(self.sh.complete("flip back"), [])                 # already whole
        self.assertEqual(self.sh.complete("flip back "), [])                # past the first argument
        self.assertEqual(self.sh.complete("jump "), [])                     # a command that takes none
        self.assertEqual(self.sh.complete("speed "), ["speed 0"])           # a variable: its value
        self.sh.enter("speed 2")
        self.assertEqual(self.sh.complete("speed "), ["speed 2"])
        self.assertEqual(self.sh.complete("help sp"), ["help speed"])       # help takes a name
        self.assertEqual(self.sh.complete("jump; fl"), [])                  # only the first command of a line

    def test_a_command_that_fails_does_not_take_the_console_down(self):
        self.sh.command("boom", "", lambda a: 1 / 0)
        self.assertEqual(self.said("boom; jump")[1:], ["boom: ZeroDivisionError: division by zero", "jumped "])


class RobotCommands(unittest.TestCase):
    """Each command is one message to the remote model, with the key bits md_sys reads."""

    def setUp(self):
        self.sent, self.lines = [], []
        self.links = 1
        self.K = types.SimpleNamespace(**{n: getattr(br, n) for n in ("K_JUMP", "K_SPEED", "K_LOCK", "K_CAMERA", "K_GAME", "K_MIDK")},
                                       remote=lambda *m: (self.sent.append(m), self.links)[1])
        self.sh = dc.Shell(lambda text, rgb: self.lines.append(text))
        bv.robot_commands(types.SimpleNamespace(shell=self.sh), self.K)

    def run_line(self, line):
        self.sent.clear(); self.lines.clear()
        self.sh.enter(line)
        return self.sent

    def test_the_remotes_keys(self):
        self.assertEqual(self.run_line("jump"), [("press", 1, 0.2)])
        self.assertEqual([self.run_line(f"flip {d}")[0] for d in ("front", "back", "left", "right")],
                         [("press", c, 0.2) for c in (2, 3, 4, 5)])
        self.assertEqual(self.run_line("lock"), [("press", 0x20, 1.2)])            # over md_sys's 999 ms: a long press
        self.assertEqual(self.run_line("lock_tap"), [("press", 0x20, 0.2)])        # under it: a short press
        self.assertEqual(self.run_line("camera"), [("press", 0x40, 0.1)])
        self.assertEqual(self.run_line("game 1500"), [("press", 0x80, 1.5)])
        self.assertEqual(self.run_line("midk"), [("press", 0x400, 0.1)])

    def test_sticks_and_speed(self):
        self.assertEqual(self.run_line("move 50 -20"), [("move", -20, 50, 1.)])     # the report's ch0 is turn, ch1 forward
        self.assertEqual(self.run_line("move 500 0 2.5"), [("move", 0, 100, 2.5)])
        self.assertEqual(self.run_line("stop"), [("stop",)])
        self.assertEqual(self.run_line("speed 3"), [("level", 0x18, 0x18)])
        self.assertEqual(self.run_line("speed 1"), [("level", 0x18, 0x08)])

    def test_wrong_arguments_send_nothing(self):
        for line in ("flip", "flip up", "move", "move a b", "move 1 2 3 4", "camera soon", "speed 4", "speed fast"):
            self.assertEqual(self.run_line(line), [], line)
        self.run_line("speed 4")
        self.assertEqual(self.lines[1], '"speed" is 0, 1, 2 or 3')
        self.assertEqual(self.sh.variables["speed"]["value"], "0")
        self.run_line("flip up")
        self.assertEqual(self.lines[1], "Usage:  flip <front|back|left|right>")

    def test_without_a_board_it_says_so(self):
        self.links = 0
        self.run_line("jump")
        self.assertEqual(self.lines[1], "no board link in this scene: there is no remote to send it through")

    def test_every_key_fits_the_report(self):
        for line in ("jump", "flip right", "lock", "camera", "game", "midk"):
            (_, bits, _), = self.run_line(line)
            f = br.rc_frame(0, 0, bits)
            self.assertEqual((f[4] | (f[5] & 0x1F) << 8), bits, line)


class ViewerCommands(unittest.TestCase):
    """The viewer's own actions and its logs, from the console."""

    def setUp(self):
        self.lines, self.keys, self.toggled = [], [], []
        self.st = {"col": 0, "cur": 1, "mute": False, "cam_keep": True, "stand": False}
        scenes = lambda *names: [types.SimpleNamespace(name=n, status=lambda: "BOARD  md_control driving") for n in names]
        self.cols = [("firmware", scenes("vm", "board")), ("ego", scenes("walk"))]
        log = bv.PacketLog()
        log.add(bv.console_rows("[    1.000000] boot") + bv.console_rows("[    2.500000] bmi270_spi spi6.0: DMA transaction timed out")
                + bv.console_rows("[    3.000000] 1970-01-01T00:00:03Z  INFO md_hmsd::router: ASSERT control::pnc_motor_offline"))
        self.overlay = types.SimpleNamespace(nets={3: log, 5: object()}, bus_tab=0, next_ui=9., chose=lambda i: self.toggled.append(("tab", i)))
        self.sh = dc.Shell(lambda text, rgb: self.lines.append(text))

        def toggle(name):
            self.st[name] = not self.st[name]
            self.toggled.append(name)
        bv.viewer_commands(types.SimpleNamespace(shell=self.sh), dict(
            st=self.st, toggle=toggle, key=self.keys.append, cols=self.cols, overlay=self.overlay,
            source=lambda: self.cols[self.st["col"]][1][self.st["cur"]]))

    def said(self, line):
        self.lines.clear()
        self.sh.enter(line)
        return self.lines[1:]

    def test_scenes_and_collections(self):
        self.assertEqual(self.said("scene"), ["  0 vm", "* 1 board"])
        self.assertEqual((self.said("scene prev"), self.st["cur"], self.st["pending"]), (["scene: vm"], 0, True))
        self.assertEqual((self.said("scene board"), self.st["cur"]), (["scene: board"], 1))
        self.assertEqual((self.said("collection ego"), self.st["col"], self.st["cur"]), (["collection: ego"], 1, 0))
        self.assertEqual(self.said("collection 7"), ["Usage:  collection [next|prev|<number>|<name>]"])
        self.said("reset")
        self.assertEqual(self.keys, [bv.KEY_F5])

    def test_camera_and_knock_are_left_for_the_sim_loop(self):
        self.said("camera")
        self.assertTrue(self.st["toggle_head"])
        self.assertEqual((self.said("camera headcam"), self.st["cam_set"]), (["camera: head camera"], "head camera"))
        self.assertEqual(self.said("camera up"), ["Usage:  camera [body|head|headcam|fixed|free]"])
        self.said("knock")
        self.assertTrue(self.st["knock"])

    def test_the_toggles_are_variables(self):
        self.assertEqual(self.said("mute")[0], '"mute" = "0" ( def. "0" )')
        self.said("mute 1")
        self.assertEqual((self.st["mute"], self.toggled), (True, ["mute"]))
        self.said("mute 1")                                  # already on: not toggled back
        self.assertEqual(self.toggled, ["mute"])
        self.assertEqual(self.said("cam_keep 2"), ['"cam_keep" is 0 or 1'])

    def test_tabs(self):
        self.assertEqual(self.said("tab")[0], "* bus")
        self.assertEqual((self.said("tab console"), self.overlay.bus_tab, self.overlay.next_ui), (["tab: console"], 3, 0.))
        self.assertEqual(self.toggled, [("tab", 3)])         # remembered, as a click is
        self.assertTrue(self.said("tab nope")[0].startswith("Usage:  tab ["))

    def test_tail_and_grep_a_tabs_log(self):
        out = self.said("tail console 2")
        self.assertEqual(len(out), 2)
        self.assertIn("bmi270_spi spi6.0: DMA transaction timed out", out[0])
        self.assertTrue(out[1].startswith("3.000") and "md_hmsd" in out[1] and out[1].endswith("ASSERT control::pnc_motor_offline"), out[1])
        self.assertEqual(len(self.said("tail console")), 3)
        self.assertEqual(len(self.said("grep console dma")), 1)             # any case
        self.assertEqual(self.said("grep console nothing-like-this"), ["(nothing)"])
        for bad in ("tail", "tail wifi", "tail blackbox", "tail console x", "grep console"):     # no such log here, or not a log
            self.assertTrue(self.said(bad)[0].startswith("Usage:"), bad)

    def test_their_arguments_drop_down(self):
        self.assertEqual(self.sh.complete("scene "), ["scene next", "scene prev", "scene vm", "scene board"])
        self.assertEqual(self.sh.complete("camera h"), ["camera head", "camera headcam"])
        self.assertEqual(self.sh.complete("tail c"), ["tail console"])
        self.assertNotIn("tail blackbox", self.sh.complete("tail b"))        # not a log of lines
        self.assertEqual(self.sh.complete("tab s"), ["tab serial"])
        self.assertEqual(self.sh.complete("mute "), ["mute 0"])

    def test_status(self):
        self.assertEqual(self.said("status"), ["scene: board", "BOARD  md_control driving"])


if __name__ == "__main__":
    unittest.main()
