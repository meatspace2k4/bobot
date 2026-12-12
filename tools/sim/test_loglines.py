"""The copy button's references and tools/sim/loglines.py: the viewer's text tabs number rows by the file's lines, and
the reader prints the lines a reference names.
  .venv-sim/bin/python -m unittest tools/sim/test_loglines.py -v"""
import io, os, sys, tempfile, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import loglines as ll

LOG = (b"[    0.000000] Booting Linux\r\n"
       b"[    0.100000] one\r\n"
       b"progress 10%\rprogress 100%\r\n"
       b"\r\n"
       b"[    1.000000] md_hmsd::router: ASSERT pnc_motor_offline(\\xe7\\x94\\xb5\\xe6\\x9c\\xba) inst=L1 sev=Error\r\n"
       b"[    2.000000] last\r\n"
       b"partial, no line feed yet")


def write(path):
    with open(path, "wb") as f:
        f.write(LOG)


class Reference(unittest.TestCase):
    def test_runs_are_joined(self):
        self.assertEqual(ll.reference("uart0.log", [5, 3, 4, 9, 11, 12]), "[uart0.log lines 3-5, 9, 11-12]")
        self.assertIsNone(ll.reference("uart0.log", []))

    def test_the_reader_reads_back_what_the_button_writes(self):
        text = "see " + ll.reference("uart0.log", [3, 4, 5, 9]) + " please"
        name, spec = ll.REF.findall(text)[0]
        self.assertEqual((name, ll.numbers_of(spec)), ("uart0.log", [3, 4, 5, 9]))


class Reader(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        write(os.path.join(self.dir, "uart0.log"))

    def show(self, nums):
        out = io.StringIO()
        ll.show("uart0.log", nums, self.dir, out)
        return out.getvalue().splitlines()

    def test_lines_by_number_as_sed_counts_them(self):
        self.assertEqual(self.show([2, 6]), ["2: [    0.100000] one", "6: [    2.000000] last"])

    def test_a_carriage_return_does_not_start_a_new_number(self):
        self.assertEqual(self.show([3, 4]), ["3: progress 10%", " : progress 100%", "4: "])

    def test_the_kernels_spelled_out_bytes_are_decoded(self):
        self.assertIn("pnc_motor_offline(电机)", self.show([5])[0])

    def test_a_line_not_ended_or_past_the_end_is_missing(self):
        self.assertTrue(all("missing" in s for s in self.show([7, 99])))


class Numbering(unittest.TestCase):
    """The viewer's console tab gives each row the number the reader uses."""

    def test_rows_carry_their_file_line_from_a_start_inside_the_file(self):
        import beni_view as bv
        d = tempfile.mkdtemp()
        write(os.path.join(d, "uart0.log"))
        log = bv.ConsoleLog(d)
        log.FIRST = len(LOG) - LOG.index(b"one")        # the first read begins inside line 2
        log.poll()
        rows, _ = log.view(50)
        self.assertEqual(log.in_view, [3, 3, 5, 6])     # line 2 cut, 3 in two pieces, 4 blank (no row), 7 not ended
        self.assertEqual(rows[0][4], "progress 10%")
        with open(os.path.join(d, "uart0.log"), "ab") as f:
            f.write(b"\n[    3.000000] more\n")
        log.poll()
        log.view(50)
        self.assertEqual(log.in_view[-2:], [7, 8])

    def test_a_line_shown_before_its_line_feed_keeps_its_number(self):
        import beni_view as bv
        d = tempfile.mkdtemp()
        path = os.path.join(d, "uart0.log")
        with open(path, "wb") as f:
            f.write(b"first\nloading 10%\r")
        log = bv.ConsoleLog(d)
        log.poll()
        log.view(50)
        self.assertEqual(log.in_view, [1, 2])
        with open(path, "ab") as f:
            f.write(b"loading 100%\r\nthird\n")
        log.poll()
        log.view(50)
        self.assertEqual(log.in_view, [1, 2, 2, 3])

    def test_a_drag_selects_the_lines_and_a_click_on_the_one_selected_lets_it_go(self):
        import beni_view as bv
        o = bv.Overlay.__new__(bv.Overlay)                 # the handler alone, without a window
        o.bus_tab, o.sel, o.anchor = 3, {}, None
        net = type("N", (), {"in_view": [10, 11, 11, 14, 20]})()
        o.select(net, "down", 15)                          # row 1 (14 points a row)
        o.select(net, "move", 50)
        o.select(net, "up", 50)                            # row 3
        self.assertEqual(o.sel[3], (11, 14))
        o.select(net, "down", 300)                         # below the last row: the last row
        o.select(net, "up", 300)
        self.assertEqual(o.sel[3], (20, 20))
        o.select(net, "down", 60)
        o.select(net, "up", 60)
        self.assertNotIn(3, o.sel)

    def test_faults_rows_are_the_fault_lines(self):
        import beni_view as bv
        d = tempfile.mkdtemp()
        write(os.path.join(d, "uart0.log"))
        log = bv.FaultLog(d)
        log.poll()
        log.view(50)
        self.assertEqual(log.in_view, [5])


if __name__ == "__main__":
    unittest.main()
