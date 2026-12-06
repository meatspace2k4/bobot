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


@kept
def bus(title, sub, groups, lines, dots):
    """The firmware's bus: groups of (heading, [(topic, rate, what it carries)]) and the firmware's last log lines."""
    row, pad, w = 16, 12, 610
    h = pad + 20 + sum(26 + row * max(1, len(rows)) for _, rows in groups) + (10 + 14 * len(lines) if lines else 0) + pad - 4
    p = Panel(w, h, dots)
    with p:
        x = pad + p.text(pad, pad - 2, title, 13, bold=True)
        p.text(x + 8, pad, sub, 11, DIM)
        y = pad + 20
        for head, rows in groups:
            p.line([(pad, y + 4.5), (w - pad, y + 4.5)], RULE)
            p.text(pad, y + 9, head, 10, FAINT, bold=True)
            y += 26
            for topic, rate, what in rows or [("nothing yet", "", "")]:
                p.text(pad, y + 1, topic, 10, DIM, mono=True)
                p.text(pad + 290, y + 1, rate, 10, FAINT, mono=True, right=True)
                p.text(w - pad, y + 1, what, 10, INK, mono=True, right=True)
                y += row
        if lines:
            p.line([(pad, y + 4.5), (w - pad, y + 4.5)], RULE)
            y += 10
            for s in lines:
                p.text(pad, y, s, 9, FAINT, mono=True)
                y += 14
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


class Glass:
    """A see-through window kept over the viewer's window, holding the panels as layers. The window system puts
    it on the screen; nothing here runs per screen frame. Its work is done on the application's main thread."""

    def __init__(self):
        self.lock = threading.Lock()
        self.next, self.queued = None, False
        self.parent = self.win = None
        self.layers = {}

    def show(self, items):
        """items: name -> (panel, place), place(W, H, w, h) -> the panel's bottom left corner in the window (points)."""
        with self.lock:
            self.next = items
            if self.queued:
                return
            self.queued = True
        # The pool lets go of this thread's hold on the queued block now. Left in the thread's own pool, the last one
        # is released as the thread exits, after Python has shut down: the viewer crashed (SIGSEGV) on closing.
        with objc.autorelease_pool():
            AppKit.NSOperationQueue.mainQueue().addOperationWithBlock_(self.put)

    def put(self):
        with self.lock:
            items, self.queued = self.next, False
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
            self.win.setIgnoresMouseEvents_(True)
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
        for name, layer in self.layers.items():
            layer.setHidden_(name not in items)
        Quartz.CATransaction.commit()
