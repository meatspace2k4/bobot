"""hud's panels on macOS: drawn by AppKit with the system font and laid over the viewer's window by the window
system (a see-through child window holding the panels as layers). Imported by hud.py; nothing here knows what the
panels show. Sizes are in points; `dots` is the display's dots per point (2 on a Retina display).
"""
import threading

import AppKit
import Quartz
import objc


def colour(rgb, a=1.):
    return AppKit.NSColor.colorWithSRGBRed_green_blue_alpha_(rgb[0] / 255, rgb[1] / 255, rgb[2] / 255, a)


FONTS = {}


def font(size, mono=False, bold=False):
    key = (size, mono, bold)
    if key not in FONTS:
        weight = AppKit.NSFontWeightSemibold if bold else AppKit.NSFontWeightRegular
        FONTS[key] = (AppKit.NSFont.monospacedSystemFontOfSize_weight_ if mono else AppKit.NSFont.systemFontOfSize_weight_)(size, weight)
    return FONTS[key]


def string(text, size, rgb, mono=False, bold=False):
    return AppKit.NSAttributedString.alloc().initWithString_attributes_(
        text, {AppKit.NSFontAttributeName: font(size, mono, bold), AppKit.NSForegroundColorAttributeName: colour(rgb)})


class Canvas:
    """A picture w x h points with its origin at the top left. Used as `with Canvas(...) as p:`, then p.image
    (a CGImage) and p.w, p.h. It starts fully see-through."""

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

    def text(self, x, y, s, size, rgb, mono=False, bold=False, right=False):
        """Text with its top at y; with right, ending at x. Returns its width."""
        a = string(s, size, rgb, mono, bold)
        sz = a.size()
        a.drawAtPoint_((x - sz.width if right else x, self.h - y - sz.height))
        return sz.width


def width(s, size, mono=False, bold=False):
    return string(s, size, (0, 0, 0), mono, bold).size().width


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
