"""The normal view's panels: drawn with the system font and laid over the viewer's window by the window system.

MuJoCo's own overlays are redrawn on every screen frame: its text (set_texts, figure labels) one letter at a time,
each letter a separate upload to the graphics card, and its pictures (set_images) pixel by pixel. In the bench
window that took most of a processor core. Here each panel is drawn by the window system's own drawing when what it
shows changes, and sits in a see-through window kept on top of the viewer's (Glass); a screen frame then costs this
process nothing for them. Sizes are in points; `dots` is the display's dots per point (2 on a Retina display).

What the panels show and how they are laid out is here. The drawing and the windows are the system's: hud_mac.py
(AppKit, Quartz) on macOS, hud_win.py (GDI+, layered windows) on Windows. Each gives Canvas (a picture to draw on:
box, line, text), width (of a text), Picture (a camera picture) and Glass (the panels over the viewer's window).
"""
import math
import sys

import numpy as np

if sys.platform == "darwin":
    import hud_mac as system
elif sys.platform == "win32":
    import hud_win as system
else:
    raise ImportError(f"hud: the viewer's panels are made for macOS and Windows, not {sys.platform}")

INK, DIM, FAINT = (232, 235, 240), (150, 157, 168), (104, 111, 123)
PANEL, RULE = (17, 19, 23), (52, 57, 66)
SHADE = .82       # how solid a panel is over the scene
GREEN, AMBER, BLUE = (96, 211, 148), (240, 173, 78), (110, 168, 254)

Picture, Glass, width = system.Picture, system.Glass, system.width


class Panel(system.Canvas):
    """A panel: a picture w x h points with its origin at the top left, on the panels' dark see-through ground.
    Used as `with Panel(...) as p:`, then p.image and p.w, p.h."""

    def __enter__(self):
        super().__enter__()
        self.box(0, 0, self.w, self.h, PANEL, 8, SHADE)
        return self

    def text(self, x, y, s, size, rgb=INK, mono=False, bold=False, right=False):
        """Text with its top at y; with right, ending at x. Returns its width."""
        return super().text(x, y, s, size, rgb, mono, bold, right)


def kept(draw):
    """A panel is drawn again only when what it shows has changed."""
    last = {}

    def same(*args, **named):
        key = repr((args, sorted(named.items())))
        if last.get("key") != key:
            last["key"], last["image"] = key, draw(*args, **named)
        return last["image"]
    return same


SHADED_H = 36     # a shaded panel: its title row alone
SHADE_W = 20      # the shade button


def shade_button(p, pad, shaded):
    """The shade button at a panel's top right: a click rolls the panel up to its title row (shaded), and again rolls
    it back down. The glyph points the way the panel will go. Leaves its rectangle (x, y, w, h from the panel's top
    left) in p.shade_rect, for the Glass window to take the click. Returns the x where it begins."""
    x = p.w - pad - SHADE_W
    p.box(x, pad - 4, SHADE_W, 18, (36, 58, 96), 4)
    p.text(x + SHADE_W / 2 - width("▾", 12) / 2, pad - 3, "▾" if shaded else "▴", 12, INK)
    p.shade_rect = (x, pad - 4, SHADE_W, 18)
    return x


@kept
def table(title, sub, groups, dots, shaded=False):
    """The state card: a title line and groups of (label, tag, value) rows, values in one right-hand column.
    shaded: the title line alone (see shade_button)."""
    row, pad, w = 18, 12, 224
    h = SHADED_H if shaded else pad + 20 + sum(10 + row * len(g) for g in groups) + pad - 4
    p = Panel(w, h, dots)
    with p:
        x = pad + p.text(pad, pad - 2, title, 13, bold=True)
        p.text(x + 8, pad, fitted(sub, 11, shade_button(p, pad, shaded) - 8 - x - 8), 11, DIM)
        y = pad + 20
        for g in () if shaded else groups:
            p.line([(pad, y + 4.5), (w - pad, y + 4.5)], RULE)
            y += 10
            for label, tag, value in g:
                p.text(pad, y + 1, label, 12, DIM)
                p.text(pad + 86, y + 2, tag, 10, FAINT, mono=True)
                p.text(w - pad, y + 1, value, 12, INK, mono=True, right=True)
                y += row
    return p


NET_ROWS = 16     # packet rows the network-log tab shows at once


def tab_row(p, pad, names, chosen):
    """The bus panel's title row as tab labels, the chosen one boxed. A name ending in * is drawn with a star after
    it (its list is scrolled away from the newest row); every tab has the room for one, so a star coming or going
    moves nothing. Leaves the tabs' rectangles (x, y, w, h from the panel's top left) in p.tab_rects, for the Glass
    window to take clicks on. Returns where the row ends."""
    x, p.tab_rects, star = pad, [], width("*", 13, bold=True)
    for i, n in enumerate(names):
        marked, n = n.endswith("*"), n.rstrip("*")
        nw = width(n, 13, bold=True)
        if i == chosen:
            p.box(x - 6, pad - 5, nw + star + 13, 22, (36, 58, 96), 5)
        p.text(x, pad - 2, n, 13, INK if i == chosen else DIM, bold=True)
        if marked:
            p.text(x + nw + 1, pad - 2, "*", 13, AMBER, bold=True)
        p.tab_rects.append((x - 6, pad - 5, nw + star + 13, 22))
        x += nw + star + 13
    return x + 4


BUS_ROWS = 8      # rows of the firmware bus tab's log, under its values


PANEL_W, PANEL_PAD = 610, 12       # the bus panel: every tab is this wide


def chars(at, size=9):
    """How many characters of the fixed-width font fit a content section's last column when it begins `at` points
    after the panel's padding. What is put there is wrapped or cut to this, so no row runs past the panel's edge."""
    if size not in CHAR_W:
        CHAR_W[size] = width("0" * 100, size, mono=True) / 100
    return int((PANEL_W - PANEL_PAD - (PANEL_PAD + at)) // CHAR_W[size])


CHAR_W = {}


def content(p, y, rows, n, heads, at, cut=None, note="", pad=12, row=14, marked=()):
    """A tab's content section, from y down: a rule, the column headings, then n rows of five columns (time,
    direction, length, protocol or source, text; a tab leaves the ones it has no use for empty). heads names the
    columns, at places the last four (the third ends there, the others start there), cut is how many characters of
    the last column are drawn (as many as fit, if not given), note is written at the right of the headings, marked are
    the rows (from the top of the view) drawn selected. Leaves p.head and p.body (x, y, w, h from the
    panel's top left: the headings, and the rows, where a scroll moves through them). Returns where the section ends."""
    x_dir, x_len, x_sum, x_pay = (pad + x for x in at)
    cut = min(cut or 10 ** 6, chars(at[3]))
    p.line([(pad, y + 4.5), (p.w - pad, y + 4.5)], RULE)
    for label, xx, right in zip(heads, (pad, x_dir, x_len, x_sum, x_pay), (False, False, True, False, False)):
        p.text(xx, y + 9, label, 10, FAINT, bold=True, right=right)
    if note:
        p.text(p.w - pad, y + 9, note, 10, FAINT, right=True)
    p.head = (0, y, p.w, 26)
    y += 26
    p.body = (0, y, p.w, row * n)
    if not rows:
        p.text(pad, y + 1, "nothing yet", 10, FAINT, mono=True)
    for i in marked:
        if 0 <= i < min(n, len(rows)):
            p.box(pad - 4, y + row * i, p.w - 2 * pad + 8, row, (36, 58, 96))
    for i, (t, d, length, summary, payload) in enumerate(rows[:n]):
        yy = y + row * i
        p.text(pad, yy + 1, t, 9, DIM, mono=True)
        p.text(x_dir, yy + 1, d, 9, GREEN if d == "TX" else BLUE if d == "RX" else AMBER, mono=True, bold=True)
        p.text(x_len, yy + 1, length, 9, FAINT, mono=True, right=True)
        p.text(x_sum, yy + 1, summary, 9, DIM, mono=True)
        p.text(x_pay, yy + 1, payload if len(payload) <= cut else payload[:cut - 1] + "…", 9, INK, mono=True)
    return y + row * n


def content_height(n, row=14):
    return 26 + row * n


def shaded_tabs(names, chosen, dots):
    """The bus panel shaded: its title row of tabs and the shade button, nothing under them. A click on a tab still
    chooses it; there are no rows to scroll, select or copy (the rectangles for those are empty)."""
    p = Panel(PANEL_W, SHADED_H, dots)
    with p:
        tab_row(p, PANEL_PAD, names, chosen)
        shade_button(p, PANEL_PAD, True)
        p.head = p.body = (0, 0, 0, 0)
        p.copy_rect = None
    return p


@kept
def bus(names, chosen, sub, groups, rows, note, dots, shaded=False):
    """The firmware bus tab. Its values: groups of (heading, [(topic, rate, what it carries)]). Under them its
    content section, as every tab has one: the link's log, rows of (time, "", "", from, line), BUS_ROWS of them.
    names/chosen: the panel's tabs (see tab_row); note: the log's status. shaded: see shaded_tabs."""
    if shaded:
        return shaded_tabs(names, chosen, dots)
    row, pad, w = 16, PANEL_PAD, PANEL_W
    h = pad + 20 + sum(26 + row * max(1, len(rs)) for _, rs in groups) + content_height(BUS_ROWS) + pad - 4
    p = Panel(w, h, dots)
    with p:
        x = tab_row(p, pad, names, chosen)
        p.text(x, pad, fitted(sub, 11, shade_button(p, pad, False) - 8 - x), 11, DIM)
        y = pad + 20
        for head, rs in groups:
            p.line([(pad, y + 4.5), (w - pad, y + 4.5)], RULE)
            p.text(pad, y + 9, head, 10, FAINT, bold=True)
            y += 26
            for topic, rate, what in rs or [("nothing yet", "", "")]:
                p.text(pad, y + 1, topic, 10, DIM, mono=True)
                p.text(pad + 290, y + 1, rate, 10, FAINT, mono=True, right=True)
                p.text(w - pad, y + 1, what, 10, INK, mono=True, right=True)
                y += row
        content(p, y, rows, BUS_ROWS, ("TIME", "", "", "FROM", "LOG"), TEXT_AT, None, note)
    return p


TEXT_AT = (66, 66, 66, 150)       # the columns of a tab of lines: a time, who wrote it, the line
PACKET_AT = (78, 132, 142, 188)   # the columns of a tab of packets: time, direction, length, protocol, what it says


def fitted(text, size, room, **kind):
    """text, or its beginning and an ellipsis, in no more than `room` points."""
    if width(text, size, **kind) <= room:
        return text
    lo, hi = 0, len(text)
    while lo < hi:                               # the most characters that fit with the ellipsis
        mid = (lo + hi + 1) // 2
        if width(text[:mid] + "…", size, **kind) <= room:
            lo = mid
        else:
            hi = mid - 1
    return text[:lo] + "…"


STATUS_H = 16     # the status line of a tab that is all content, between its title row and its headings


COPY = "\u29c9"     # the copy button's glyph: two pages, one over the other


@kept
def netlog(names, chosen, sub, rows, dots, heads=("TIME", "DIR", "LEN", "PROTO", "WHAT IT SAYS"), at=PACKET_AT,
           marked=(), copy=None, shaded=False):
    """A tab that is all content (monitor, wifi, console, emulator, blackbox, faults): the title row, the
    tab's status (sub) on a line of its own, cut to the panel's width, then one content section of NET_ROWS rows.
    Same width and title row as bus(). heads, at, marked: see content(). copy: the copy button's words (the glyph is
    drawn before them) at the right of the status line, or None for no button; its rectangle is left in p.copy_rect.
    shaded: see shaded_tabs."""
    if shaded:
        return shaded_tabs(names, chosen, dots)
    pad = PANEL_PAD
    p = Panel(PANEL_W, pad + 20 + STATUS_H + content_height(NET_ROWS) + pad - 4, dots)
    with p:
        tab_row(p, pad, names, chosen)
        shade_button(p, pad, False)
        room, p.copy_rect = PANEL_W - 2 * pad, None
        if copy is not None:
            label = f"{COPY} {copy}"
            cw = width(label, 11) + 12
            p.box(PANEL_W - pad - cw, pad + 18, cw, 17, (36, 58, 96), 4)
            p.text(PANEL_W - pad - 6, pad + 21, label, 11, INK, right=True)
            p.copy_rect, room = (PANEL_W - pad - cw, pad + 18, cw, 17), room - cw - 8
        p.text(pad, pad + 21, fitted(sub, 11, room), 11, DIM)
        content(p, pad + 20 + STATUS_H, rows, NET_ROWS, heads, at, marked=marked)
    return p


@kept
def note(s, dots):
    """One line: the scene's status."""
    p = Panel(width(s, 11) + 24, 24, dots)
    with p:
        p.text(12, 5, s, 11, DIM)
    return p


@kept
def tabs(rows, dots):
    """Rows of (keys, label, names, chosen): the chosen name is marked."""
    pad, row, gap = 10, 22, 14
    left = pad + max(width(k, 10, mono=True) for k, _, _, _ in rows) + 8 + max(width(l, 11) for _, l, _, _ in rows) + gap
    w = max(left + sum(width(n, 11) + gap for n in names) for _, _, names, _ in rows) + pad
    p = Panel(w, pad + row * len(rows) + pad - 4, dots)
    with p:
        keyw = max(width(k, 10, mono=True) for k, _, _, _ in rows)
        for i, (keys, label, names, chosen) in enumerate(rows):
            y = pad + row * i
            p.text(pad, y + 3, keys, 10, FAINT, mono=True)
            p.text(pad + keyw + 8, y + 2, label, 11, DIM)
            x = left
            for j, n in enumerate(names):
                nw = width(n, 11)
                if j == chosen:
                    p.box(x - 6, y, nw + 12, 18, (36, 58, 96), 4)
                p.text(x, y + 2, n, 11, INK if j == chosen else DIM)
                x += nw + gap
    return p


def modes(p, right, names, chosen):
    """Small buttons in a graph panel's top line, ending at x = right: which graph the panel shows. Leaves their
    rectangles (x, y, w, h from the panel's top left) in p.mode_rects and returns the x where they begin."""
    p.mode_rects, x = [], right
    for j in reversed(range(len(names))):
        nw = width(names[j], 10)
        x -= nw + 10
        if j == chosen:
            p.box(x, 4, nw + 10, 16, (36, 58, 96), 4)
        p.text(x + 5, 6, names[j], 10, INK if j == chosen else DIM)
        p.mode_rects.insert(0, (x, 4, nw + 10, 16))
        x -= 4
    return x


@kept
def wave(columns, state, span, picked, dots, w=300, h=104):
    """The graph panel showing a waveform: columns of (lowest, highest) sample over the last `span` seconds, newest at
    the right, full scale = 1. The vertical range is the smallest of 1, 0.3, 0.1, 0.03, 0.01 that holds the peak."""
    p = Panel(w, h, dots)
    pad, x0, y0, y1 = 10, 28, 30, h - 10
    peak = max((max(-lo, hi) for lo, hi in columns), default=0.)
    top = next((t for t in (0.01, 0.03, 0.1, 0.3) if peak <= t), 1.)
    with p:
        p.box(pad, 14, 8, 2, BLUE)
        x = pad + 12 + p.text(pad + 12, 7, "mic 0", 11, INK)
        level = f"peak {20 * math.log10(peak):.0f} dBFS" if peak > 0 else "silence"
        p.text(x + 8, 8, state or level, 10, DIM)
        modes(p, w - pad, *picked)
        mid = (y0 + y1) / 2
        for v in (top, 0, -top):
            y = mid - v / top * (y1 - y0) / 2
            p.line([(x0, y), (w - pad, y)], FAINT if v == 0 else RULE)
            p.text(x0 - 6, y - 6, f"{v:+g}" if v else "0", 9, DIM, mono=True, right=True)
        k = len(columns)
        if k:
            step = (w - pad - x0) / 260           # micscope.COLUMNS across the graph: a short history starts at the right
            pts = []
            for i, (lo, hi) in enumerate(columns):
                xi = (w - pad) - (k - 1 - i) * step
                pts += [(xi, mid - max(-top, lo) / top * (y1 - y0) / 2), (xi, mid - min(top, hi) / top * (y1 - y0) / 2)]
            p.line(pts, BLUE, 1.)
    return p


@kept
def chart(series, span, top, dots, picked=None, w=300, h=104):
    """Lines of (name, unit, values, colour) over the last `span` seconds, newest at the right, between -top and +top.
    picked: (names, chosen) for the small buttons that choose what the panel shows (modes), or None for none."""
    p = Panel(w, h, dots)
    pad, x0, y0, y1 = 10, 28, 30, h - 10
    with p:
        x = pad
        for name, unit, values, rgb in series:
            p.box(x, 14, 8, 2, rgb)
            x += 12 + p.text(x + 12, 7, name, 11, INK)
            x += 4 + p.text(x + 16, 8, unit, 10, DIM) + 26
        if picked:
            modes(p, w - pad, *picked)
        else:
            p.mode_rects = []
            p.text(w - pad, 8, f"last {span:.0f} s", 10, DIM, right=True)
        mid = (y0 + y1) / 2
        for v in (top, 0, -top):
            y = mid - v / top * (y1 - y0) / 2
            p.line([(x0, y), (w - pad, y)], FAINT if v == 0 else RULE)
            p.text(x0 - 6, y - 6, f"{v:+.0f}" if v else "0", 9, DIM, mono=True, right=True)
        for name, unit, values, rgb in series:
            k = len(values)
            if k > 1:
                xs = (w - pad) + (np.arange(k) - k + 1) / 30 / span * (w - pad - x0)
                ys = mid - np.clip(np.asarray(values), -top, top) / top * (y1 - y0) / 2
                p.line(list(zip(xs.tolist(), ys.tolist())), rgb, 1.5)
    return p
