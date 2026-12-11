"""The developer console: its commands and manners (after the Source engine's), and the robot's commands in it.
  .venv-sim/bin/python -m unittest tools/sim/test_console.py -v"""
import os, sys, types, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import beni_view as bv
import board_robot as br
import devconsole as dc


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

    def test_names_listed_while_typing(self):
        for i in range(12):
            self.sh.command(f"zz{i:02d}", "", lambda a: None)
        self.assertEqual(self.sh.complete("sp"), ["speed"])
        self.assertEqual(self.sh.complete("J"), ["jump"])
        self.assertEqual(len(self.sh.complete("zz")), dc.SHOWN)             # ten at most
        self.assertEqual(self.sh.complete("speed 2"), [])                   # past the name: nothing to list
        self.assertEqual(self.sh.complete(""), [])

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


if __name__ == "__main__":
    unittest.main()
