"""The shade button of the viewer's two top panels (the state card, the bus panel): where it is, and what a panel is
when shaded."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hud

GROUPS = [[("throttle", "ch0", "1000"), ("yaw", "ch1", "1000")], [("speed", "", "+0.00 m/s")]]
NAMES = ["firmware bus", "monitor", "wifi", "console", "emulator", "blackbox", "faults"]
ROWS = [("207.892", "", "", "kernel", "a line")] * 3


def panels(shaded):
    return {"card": hud.table("board", "board", GROUPS, 2, shaded),
            "bus": hud.bus(NAMES, 0, "3 programs", [("TOPICS", [("/a", "10 Hz", "x")])], ROWS, "live", 2, shaded),
            "tab": hud.netlog(NAMES, 3, "uart0  3 lines  live", ROWS, 2, copy="copy view", shaded=shaded)}


class T(unittest.TestCase):
    def test_the_button_is_at_the_top_right_of_each_panel_open_or_shaded(self):
        for shaded in (False, True):
            for name, p in panels(shaded).items():
                x, y, w, h = p.shade_rect
                self.assertAlmostEqual(x + w, p.w - 12, msg=name)     # ends at the panel's right padding
                self.assertTrue(0 <= y and y + h <= hud.SHADED_H, name)     # in the title row
                self.assertGreater(w, 0)

    def test_shaded_a_panel_is_its_title_row_and_as_wide_as_before(self):
        opened, shut = panels(False), panels(True)
        for name in opened:
            self.assertEqual(shut[name].h, hud.SHADED_H, name)
            self.assertGreater(opened[name].h, 3 * hud.SHADED_H, name)
            self.assertEqual(shut[name].w, opened[name].w, name)

    def test_the_button_does_not_cover_a_tab(self):
        for shaded in (False, True):
            for name in ("bus", "tab"):
                p = panels(shaded)[name]
                self.assertEqual(len(p.tab_rects), len(NAMES))
                self.assertLessEqual(max(x + w for x, _, w, _ in p.tab_rects), p.shade_rect[0], name)

    def test_shaded_the_bus_panel_has_no_rows_to_click_scroll_or_copy(self):
        for name in ("bus", "tab"):
            p = panels(True)[name]
            self.assertEqual((p.body[2] * p.body[3], p.head[2] * p.head[3]), (0, 0))
        self.assertIsNone(panels(True)["tab"].copy_rect)
        self.assertIsNotNone(panels(False)["tab"].copy_rect)


class Toggle(unittest.TestCase):
    def test_a_click_shades_that_panel_alone_and_another_opens_it(self):
        import beni_view
        o = beni_view.Overlay.__new__(beni_view.Overlay)
        o.shaded, o.next_ui, o.panels_next, o.rows_next = {"card": False, "bus": False}, 9., 9., 9.
        o.shade("card")
        self.assertEqual(o.shaded, {"card": True, "bus": False})
        self.assertEqual((o.next_ui, o.panels_next, o.rows_next), (0., 0., 0.))     # drawn again at once
        o.shade("bus"), o.shade("card")
        self.assertEqual(o.shaded, {"card": False, "bus": True})


if __name__ == "__main__":
    unittest.main()
