"""The normal view's panels: drawn with the system font and laid over the viewer's window by the window system.

MuJoCo's own overlays are redrawn on every screen frame: its text (set_texts, figure labels) one letter at a time,
each letter a separate upload to the graphics card, and its pictures (set_images) pixel by pixel. In the bench
window that took most of a processor core. Here each panel is drawn by AppKit when what it shows changes, and sits
in a see-through window kept on top of the viewer's (Glass); a screen frame then costs this process nothing for
them. Sizes are in points; `dots` is the display's dots per point (2 on a Retina display).
"""
import threading

import AppKit
import Quartz
import objc
import numpy as np

INK, DIM, FAINT = (232, 235, 240), (150, 157, 168), (104, 111, 123)
PANEL, RULE = (17, 19, 23), (52, 57, 66)
SHADE = .82       # how solid a panel is over the scene
GREEN, AMBER, BLUE = (96, 211, 148), (240, 173, 78), (110, 168, 254)


def colour(rgb, a=1.):
    return AppKit.NSColor.colorWithSRGBRed_green_blue_alpha_(rgb[0] / 255, rgb[1] / 255, rgb[2] / 255, a)


FONTS = {}


def font(size, mono=False, bold=False):
    key = (size, mono, bold)
    if key not in FONTS:
        weight = AppKit.NSFontWeightSemibold if bold else AppKit.NSFontWeightRegular
        FONTS[key] = (AppKit.NSFont.monospacedSystemFontOfSize_weight_ if mono else AppKit.NSFont.systemFontOfSize_weight_)(size, weight)
    return FONTS[key]


def string(text, size, rgb=INK, mono=False, bold=False):
    return AppKit.NSAttributedString.alloc().initWithString_attributes_(
        text, {AppKit.NSFontAttributeName: font(size, mono, bold), AppKit.NSForegroundColorAttributeName: colour(rgb)})


class Panel:
    """A picture w x h points with its origin at the top left. Used as `with Panel(...) as p:`, then p.image
    (a CGImage) and p.w, p.h."""

    def __init__(self, w, h, dots):
        self.w, self.h, self.dots = w, h, dots
        self.pw, self.ph = int(round(w * dots)), int(round(h * dots))
        self.rep = AppKit.NSBitmapImageRep.alloc().initWithBitmapDataPlanes_pixelsWide_pixelsHigh_bitsPerSample_samplesPerPixel_hasAlpha_isPlanar_colorSpaceName_bytesPerRow_bitsPerPixel_(
            None, self.pw, self.ph, 8, 4, True, False, AppKit.NSDeviceRGBColorSpace, self.pw * 4, 32)

    def __enter__(self):
        AppKit.NSGraphicsContext.saveGraphicsState()
        AppKit.NSGraphicsContext.setCurrentContext_(AppKit.NSGraphicsContext.graphicsContextWithBitmapImageRep_(self.rep))
        t = AppKit.NSAffineTransform.transform()
        t.scaleBy_(self.dots)
        t.concat()
        self.box(0, 0, self.w, self.h, PANEL, 8, SHADE)
        return self

    def __exit__(self, *exc):
        AppKit.NSGraphicsContext.currentContext().flushGraphics()
        AppKit.NSGraphicsContext.restoreGraphicsState()
        self.image = self.rep.CGImage()

    def box(self, x, y, w, h, rgb, radius=0, a=1.):
        colour(rgb, a).setFill()
        AppKit.NSBezierPath.bezierPathWithRoundedRect_xRadius_yRadius_(((x, self.h - y - h), (w, h)), radius, radius).fill()

    def line(self, pts, rgb, width=1.):
        path = AppKit.NSBezierPath.bezierPath()
        path.setLineWidth_(width)
        path.setLineJoinStyle_(AppKit.NSLineJoinStyleRound)
        path.moveToPoint_((pts[0][0], self.h - pts[0][1]))
        for x, y in pts[1:]:
            path.lineToPoint_((x, self.h - y))
        colour(rgb).setStroke()
        path.stroke()

    def text(self, x, y, s, size, rgb=INK, mono=False, bold=False, right=False):
        """Text with its top at y; with right, ending at x. Returns its width."""
        a = string(s, size, rgb, mono, bold)
        sz = a.size()
        a.drawAtPoint_((x - sz.width if right else x, self.h - y - sz.height))
        return sz.width


def width(s, size, mono=False, bold=False):
    return string(s, size, INK, mono, bold).size().width


def kept(draw):
    """A panel is drawn again only when what it shows has changed."""
    last = {}

    def same(*args):
        key = repr(args)
        if last.get("key") != key:
            last["key"], last["image"] = key, draw(*args)
        return last["image"]
    return same


@kept
def table(title, sub, groups, dots):
    """The state card: a title line and groups of (label, tag, value) rows, values in one right-hand column."""
    row, pad, w = 18, 12, 224
    h = pad + 20 + sum(10 + row * len(g) for g in groups) + pad - 4
    p = Panel(w, h, dots)
    with p:
        x = pad + p.text(pad, pad - 2, title, 13, bold=True)
        p.text(x + 8, pad, sub, 11, DIM)
        y = pad + 20
        for g in groups:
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


@kept
def bus(names, chosen, sub, groups, rows, note, dots):
    """The firmware bus tab. Its values: groups of (heading, [(topic, rate, what it carries)]). Under them its
    content section, as every tab has one: the link's log, rows of (time, "", "", from, line), BUS_ROWS of them.
    names/chosen: the panel's tabs (see tab_row); note: the log's status."""
    row, pad, w = 16, PANEL_PAD, PANEL_W
    h = pad + 20 + sum(26 + row * max(1, len(rs)) for _, rs in groups) + content_height(BUS_ROWS) + pad - 4
    p = Panel(w, h, dots)
    with p:
        x = tab_row(p, pad, names, chosen)
        p.text(x, pad, sub, 11, DIM)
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
           marked=(), copy=None):
    """A tab that is all content (monitor, wifi, console, emulator, blackbox, faults): the title row, the
    tab's status (sub) on a line of its own, cut to the panel's width, then one content section of NET_ROWS rows.
    Same width and title row as bus(). heads, at, marked: see content(). copy: the copy button's words (the glyph is
    drawn before them) at the right of the status line, or None for no button; its rectangle is left in p.copy_rect."""
    pad = PANEL_PAD
    p = Panel(PANEL_W, pad + 20 + STATUS_H + content_height(NET_ROWS) + pad - 4, dots)
    with p:
        tab_row(p, pad, names, chosen)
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


@kept
def chart(series, span, top, dots, w=300, h=104):
    """Lines of (name, unit, values, colour) over the last `span` seconds, newest at the right, between -top and +top."""
    p = Panel(w, h, dots)
    pad, x0, y0, y1 = 10, 28, 30, h - 10
    with p:
        x = pad
        for name, unit, values, rgb in series:
            p.box(x, 14, 8, 2, rgb)
            x += 12 + p.text(x + 12, 7, name, 11, INK)
            x += 4 + p.text(x + 16, 8, unit, 10, DIM) + 26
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


class Picture:
    """A camera picture (h x w x 3, RGB) shown w x h points."""

    def __init__(self, rgb, w, h):
        self.w, self.h = w, h
        ph, pw = rgb.shape[:2]
        self.image = Quartz.CGImageCreate(pw, ph, 8, 24, pw * 3, Quartz.CGColorSpaceCreateDeviceRGB(), Quartz.kCGImageAlphaNone,
                                          Quartz.CGDataProviderCreateWithCFData(rgb.tobytes()), None, True, Quartz.kCGRenderingIntentDefault)


VIEW = []


def glass_view():
    """The Glass window's view (made once, on first use). A click or scroll on one of glass.hot is taken here;
    every other mouse event is handed to the viewer's own view unchanged."""
    if VIEW:
        return VIEW[0]

    class GlassView(AppKit.NSView):
        glass = objc.ivar()
        panning = objc.ivar.bool()
        poking = objc.ivar.bool()
        dragging = objc.ivar()

        def acceptsFirstMouse_(self, e):
            return True

        @objc.python_method       # a helper, not an Objective-C method
        def over(self, e, kind):
            pt = self.convertPoint_fromView_(e.locationInWindow(), None)
            return next(((call, rect) if kind in ("point", "drag") else call
                         for rect, k, call in self.glass.hot if k == kind and AppKit.NSPointInRect(pt, rect)), None)

        @objc.python_method       # a helper, not an Objective-C method
        def under(self):
            return self.glass.parent.contentView()

        def mouseDown_(self, e):
            self.glass.parent.makeKeyWindow()      # this window cannot be key: the viewer's keeps the keyboard
            call, at, drag = self.over(e, "click"), self.over(e, "point"), self.over(e, "drag")
            self.poking, self.dragging = False, None
            if drag and not call:
                # a press on rows that can be selected: the drag selects them (it does not reach the camera)
                self.dragging = drag
                self.drag_(e, "down")
            elif not call and not at and e.modifierFlags() & AppKit.NSEventModifierFlagOption and self.glass.on_poke:
                self.poking = True                 # Option + press off the panels: a hand on the robot, not the camera
                self.poke_(e, "down")
            elif call:
                call()
            elif at:
                call, rect = at
                pt = self.convertPoint_fromView_(e.locationInWindow(), None)
                call(pt.x - rect.origin.x, rect.origin.y + rect.size.height - pt.y)      # from the region's top left
            else:
                self.under().mouseDown_(e)

        def scrollWheel_(self, e):
            call = self.over(e, "scroll")
            if call:
                call(e.scrollingDeltaY() * (1 if e.hasPreciseScrollingDeltas() else 10))
            else:
                self.under().scrollWheel_(e)

        @objc.python_method
        def poke_(self, e, kind):
            """Tell glass.on_poke(kind, x, y, aspect, shift): where the pointer is in the window, 0..1 from its
            left and from its bottom, the window's width over its height, and whether Shift is down."""
            b = self.bounds()
            pt = self.convertPoint_fromView_(e.locationInWindow(), None)
            self.glass.on_poke(kind, pt.x / b.size.width, pt.y / b.size.height, b.size.width / b.size.height,
                               bool(e.modifierFlags() & AppKit.NSEventModifierFlagShift))

        @objc.python_method
        def drag_(self, e, kind):
            """Tell a "drag" region's callback(kind, x, y): kind down, move or up, from the region's top left."""
            call, rect = self.dragging
            pt = self.convertPoint_fromView_(e.locationInWindow(), None)
            call(kind, pt.x - rect.origin.x, rect.origin.y + rect.size.height - pt.y)

        def mouseDragged_(self, e):
            if self.dragging:
                self.drag_(e, "move")
            elif self.poking:
                self.poke_(e, "move")
            else:
                self.under().mouseDragged_(e)

        def mouseUp_(self, e):
            if self.dragging:
                self.drag_(e, "up")
                self.dragging = None
            elif self.poking:
                self.poking = False
                self.poke_(e, "up")
            else:
                self.under().mouseUp_(e)
        def rightMouseDown_(self, e):
            self.panning = False
            self.under().rightMouseDown_(e)

        def rightMouseDragged_(self, e):
            # A two-finger click and drag on a trackpad (a right-button drag): the viewer pans its camera with it.
            # glass.on_pan is told once as each such drag begins.
            if not self.panning:
                self.panning = True
                if self.glass.on_pan:
                    self.glass.on_pan()
            self.under().rightMouseDragged_(e)

        def rightMouseUp_(self, e): self.under().rightMouseUp_(e)
        def otherMouseDown_(self, e): self.under().otherMouseDown_(e)
        def otherMouseDragged_(self, e): self.under().otherMouseDragged_(e)
        def otherMouseUp_(self, e): self.under().otherMouseUp_(e)

    VIEW.append(GlassView)
    return GlassView


class Glass:
    """A window kept over the viewer's window, holding the panels as layers. The window system puts
    it on the screen; nothing here runs per screen frame. Its work is done on the application's main thread."""

    def __init__(self):
        self.lock = threading.Lock()
        self.next, self.queued = None, False
        self.parent = self.win = None
        self.layers = {}
        self.hot = []       # [(rect in the window, "click" | "scroll", callback)], main thread only
        self.on_pan = None  # called (main thread) as a right-button drag begins anywhere in the window
        self.on_poke = None # called (main thread) for an Option + left press, drag and release off the panels (see poke_)

    def show(self, items, regions=()):
        """items: name -> (panel, place), place(W, H, w, h) -> the panel's bottom left corner in the window (points).
        regions: (item name, (x, y, w, h) from that panel's top left, "click" | "point" | "scroll" | "drag", callback). A
        click on a "click" region calls callback(), on a "point" region callback(x, y) from the region's top left; a
        scroll calls callback(points, up positive); a press, drag and release that start on a "drag" region call
        callback("down" | "move" | "up", x, y), x and y from the region's top left (y past its edges while the pointer
        is). All on the main thread."""
        with self.lock:
            self.next = (items, regions)
            if self.queued:
                return
            self.queued = True
        # The pool lets go of this thread's hold on the queued block now. Left in the thread's own pool, the last one
        # is released as the thread exits, after Python has shut down: the viewer crashed (SIGSEGV) on closing.
        with objc.autorelease_pool():
            AppKit.NSOperationQueue.mainQueue().addOperationWithBlock_(self.put)

    def put(self):
        with self.lock:
            (items, regions), self.queued = self.next, False
        if self.win is None:
            self.parent = next((w for w in AppKit.NSApplication.sharedApplication().windows() if w.isVisible() and str(w.title()).startswith("MuJoCo")), None)
            if self.parent is None:      # the viewer's window is not on the screen yet: the next update finds it
                return
            self.win = AppKit.NSWindow.alloc().initWithContentRect_styleMask_backing_defer_(
                self.parent.contentRectForFrameRect_(self.parent.frame()), AppKit.NSWindowStyleMaskBorderless, AppKit.NSBackingStoreBuffered, False)
            self.win.setReleasedWhenClosed_(False)
            self.win.setOpaque_(False)
            self.win.setBackgroundColor_(AppKit.NSColor.clearColor())
            self.win.setHasShadow_(False)
            # The window takes the mouse (its panels have things to click). What is not on one of self.hot goes on
            # to the viewer's own view, which then orbits, pans and zooms the camera as it always did.
            self.win.setIgnoresMouseEvents_(False)
            view = glass_view().alloc().initWithFrame_(self.win.contentView().frame())
            view.glass = self
            self.win.setContentView_(view)
            self.win.contentView().setWantsLayer_(True)
            self.parent.addChildWindow_ordered_(self.win, AppKit.NSWindowAbove)
        frame = self.parent.contentRectForFrameRect_(self.parent.frame())
        if not AppKit.NSEqualRects(frame, self.win.frame()):
            self.win.setFrame_display_(frame, True)
        W, H = frame.size.width, frame.size.height
        root = self.win.contentView().layer()
        Quartz.CATransaction.begin()
        Quartz.CATransaction.setDisableActions_(True)
        for name, (panel, place) in items.items():
            layer = self.layers.get(name)
            if layer is None:
                layer = self.layers[name] = Quartz.CALayer.layer()
                root.addSublayer_(layer)
            if layer.contents() is not panel.image:
                layer.setContents_(panel.image)
            x, y = place(W, H, panel.w, panel.h)
            layer.setFrame_(((x, y), (panel.w, panel.h)))
            panel.at = (x, y)
        hot = []
        for name, (rx, ry, rw, rh), kind, call in regions:
            panel = items[name][0]
            x, y = panel.at                       # the panel's rectangles are from its top left, the window's from its bottom left
            hot.append((AppKit.NSMakeRect(x + rx, y + panel.h - ry - rh, rw, rh), kind, call))
        self.hot = hot
        for name, layer in self.layers.items():
            layer.setHidden_(name not in items)
        Quartz.CATransaction.commit()
