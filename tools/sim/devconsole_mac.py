"""The developer console's panel on macOS: an AppKit panel (NSPanel, NSTextView, NSTextField) that drops down from
the top edge of the viewer's window. What the console is and does is in devconsole.py (Shell, Line); this is its
window. Imported by devconsole.py."""
import devconsole
import hud
import hud_mac


class Window(devconsole.Line):
    """The console's panel: a see-through child window across the top of the viewer's, which slides down when it is
    shown and back up when it is put away. All of it runs on the application's main thread; say() may be called from
    any thread. typing(on) is told when the panel takes or gives up the keyboard, so the viewer stops reading the
    keys as driving while a line is typed."""

    def __init__(self, typing=lambda on: None):
        super().__init__(typing)
        self.win = self.parent = self.text = self.entry = self.list = self.keep = self.box = None

    # ---- output ----
    def say(self, text, rgb=devconsole.TEXT):
        import AppKit
        self.pending.append((text, rgb))
        if AppKit.NSThread.isMainThread():
            self.flush()
        else:
            AppKit.NSOperationQueue.mainQueue().addOperationWithBlock_(self.flush)

    def flush(self):
        import AppKit
        if self.text is None:
            return
        lines, self.pending = self.pending, []
        store = self.text.textStorage()
        for text, rgb in lines:
            store.appendAttributedString_(AppKit.NSAttributedString.alloc().initWithString_attributes_(
                text + "\n", {AppKit.NSFontAttributeName: self.font, AppKit.NSForegroundColorAttributeName: hud_mac.colour(rgb)}))
        over = str(store.string()).count("\n") - devconsole.KEPT       # the output keeps its newest lines, as the tabs do
        if over > 0:
            text, at = str(store.string()), 0
            for _ in range(over):
                at = text.index("\n", at) + 1
            store.deleteCharactersInRange_((0, len(text[:at].encode("utf-16-le")) // 2))
        self.text.scrollRangeToVisible_((store.length(), 0))

    def clear(self):
        if self.text is not None:
            self.text.setString_("")

    # ---- the panel ----
    def size(self):
        """The viewer's content area and the panel's full height in it."""
        area = self.parent.contentRectForFrameRect_(self.parent.frame())
        return area, max(140., round(area.size.height * self.PART))

    def frame(self, shown):
        """The panel's place on the screen: hanging from the top edge of the viewer's content area, all of it
        (shown) or none of it yet."""
        import AppKit
        area, h = self.size()
        top = area.origin.y + area.size.height
        return AppKit.NSMakeRect(area.origin.x, top - (h if shown else 0), area.size.width, h if shown else 0)

    def build(self):
        import AppKit, objc
        self.parent = next((w for w in AppKit.NSApplication.sharedApplication().windows()
                            if w.isVisible() and str(w.title()).startswith("MuJoCo")), None)
        if self.parent is None:
            return False
        self.font = hud_mac.font(11, mono=True)
        global _Panel, _Box, _Keys, _List
        try:
            _Panel
        except NameError:
            class _Panel(AppKit.NSPanel):                    # a borderless window does not take the keyboard unless it says so
                def canBecomeKeyWindow(self):
                    return True

            class _Box(AppKit.NSView):                       # the glass: one dark see-through panel, rounded where it hangs
                def drawRect_(self, rect):
                    b, c = self.bounds(), self.console
                    hud_mac.colour(hud.PANEL, 0.9).setFill()     # a little more solid than the HUD's cards: it is read, not glanced at
                    AppKit.NSBezierPath.bezierPathWithRoundedRect_xRadius_yRadius_(
                        ((0, 0), (b.size.width, b.size.height + 8)), 8, 8).fill()       # the top corners are off the edge
                    y = c.PAD + c.LINE_H + 6.5
                    hud_mac.colour(hud.RULE).setStroke()
                    AppKit.NSBezierPath.strokeLineFromPoint_toPoint_((c.PAD, y), (b.size.width - c.PAD, y))
                    hud_mac.string("]", 11, hud.DIM, mono=True).drawAtPoint_((c.PAD, c.PAD + 7))

            class _List(AppKit.NSView):                      # the list that drops down under the line
                def isFlipped(self):
                    return True

                def acceptsFirstMouse_(self, e):
                    return True

                def drawRect_(self, rect):
                    c, b = self.console, self.bounds()
                    hud_mac.colour(hud.PANEL, 0.94).setFill()
                    AppKit.NSBezierPath.bezierPathWithRoundedRect_xRadius_yRadius_(b, 6, 6).fill()
                    for i, line in enumerate(c.picks):
                        y = 4 + i * c.ROW_H
                        if i == c.pick:
                            hud_mac.colour((36, 58, 96)).setFill()           # the HUD's mark for the chosen one
                            AppKit.NSBezierPath.bezierPathWithRoundedRect_xRadius_yRadius_(
                                ((3, y), (b.size.width - 6, c.ROW_H)), 4, 4).fill()
                        hud_mac.string(line, 11, hud.INK if i == c.pick else hud.DIM, mono=True).drawAtPoint_((8, y + 1))

                def mouseDown_(self, e):
                    c = self.console
                    i = int((self.convertPoint_fromView_(e.locationInWindow(), None).y - 4) // c.ROW_H)
                    if 0 <= i < len(c.picks):
                        c.choose(i)

            class _Keys(AppKit.NSObject):                    # the line's keys, and the panel's hold on the keyboard
                def control_textView_doCommandBySelector_(self, control, view, sel):
                    c, name = self.console, sel.decode() if isinstance(sel, bytes) else str(sel)
                    if name == "insertNewline:":
                        c.submit()
                    elif name == "cancelOperation:":
                        c.hide()
                    elif name in ("insertTab:", "moveDown:"):
                        c.step(1, history=name == "moveDown:")
                    elif name in ("insertBacktab:", "moveUp:"):
                        c.step(-1, history=name == "moveUp:")
                    else:
                        return False
                    return True

                def controlTextDidChange_(self, note):
                    self.console.changed()

                def windowDidBecomeKey_(self, note):
                    self.console.typing(True)

                def windowDidResignKey_(self, note):
                    self.console.typing(False)

                def viewerResized_(self, note):
                    self.console.fit()
        area, h = self.size()
        W = area.size.width
        self.win = _Panel.alloc().initWithContentRect_styleMask_backing_defer_(
            self.frame(False), AppKit.NSWindowStyleMaskBorderless, AppKit.NSBackingStoreBuffered, False)
        self.win.setReleasedWhenClosed_(False)
        self.win.setOpaque_(False)
        self.win.setBackgroundColor_(AppKit.NSColor.clearColor())
        self.win.setHasShadow_(False)
        # The panel's contents are laid out once at full height and kept against the window's bottom edge, so as the
        # window grows down from the top edge they come down with it.
        self.box = _Box.alloc().initWithFrame_(((0, 0), (W, h)))
        self.box.console = self
        self.box.setAutoresizingMask_(AppKit.NSViewWidthSizable)
        self.win.contentView().addSubview_(self.box)
        low = self.PAD + self.LINE_H + 12
        self.scroll = AppKit.NSScrollView.alloc().initWithFrame_(((self.PAD, low), (W - 2 * self.PAD, h - low - 6)))
        self.scroll.setHasVerticalScroller_(True)
        self.scroll.setDrawsBackground_(False)
        self.scroll.setAutoresizingMask_(AppKit.NSViewWidthSizable)
        self.text = AppKit.NSTextView.alloc().initWithFrame_(((0, 0), (W - 2 * self.PAD, h - low - 6)))
        self.text.setEditable_(False)
        self.text.setDrawsBackground_(False)
        self.text.setAutoresizingMask_(AppKit.NSViewWidthSizable)
        self.scroll.setDocumentView_(self.text)
        self.box.addSubview_(self.scroll)
        self.entry = AppKit.NSTextField.alloc().initWithFrame_(((self.PAD + 14, self.PAD), (W - 2 * self.PAD - 14, self.LINE_H)))
        self.entry.setBezeled_(False)
        self.entry.setDrawsBackground_(False)
        self.entry.setTextColor_(hud_mac.colour(devconsole.INPUT))
        self.entry.setFont_(self.font)
        self.entry.setFocusRingType_(AppKit.NSFocusRingTypeNone)
        self.entry.setAutoresizingMask_(AppKit.NSViewWidthSizable)
        self.keep = _Keys.alloc().init()
        self.keep.console = self
        self.entry.setDelegate_(self.keep)
        self.win.setDelegate_(self.keep)
        self.box.addSubview_(self.entry)
        AppKit.NSNotificationCenter.defaultCenter().addObserver_selector_name_object_(
            self.keep, "viewerResized:", AppKit.NSWindowDidResizeNotification, self.parent)
        # the names listed under the line: a window of its own, since the list hangs below the panel
        self.list = AppKit.NSPanel.alloc().initWithContentRect_styleMask_backing_defer_(
            ((0, 0), (10, 10)), AppKit.NSWindowStyleMaskBorderless, AppKit.NSBackingStoreBuffered, False)
        self.list.setReleasedWhenClosed_(False)
        self.list.setOpaque_(False)
        self.list.setHasShadow_(False)
        self.list.setBackgroundColor_(AppKit.NSColor.clearColor())
        self.list_view = _List.alloc().initWithFrame_(((0, 0), (10, 10)))
        self.list_view.console = self
        self.list_view.setAutoresizingMask_(AppKit.NSViewWidthSizable | AppKit.NSViewHeightSizable)
        self.list.setContentView_(self.list_view)
        self.flush()
        return True

    def fit(self):
        """The viewer's window changed size: the panel keeps its width and its share of the height."""
        if self.win is None:
            return
        area, h = self.size()
        low = self.PAD + self.LINE_H + 12
        self.box.setFrame_(((0, 0), (area.size.width, h)))
        self.scroll.setFrame_(((self.PAD, low), (area.size.width - 2 * self.PAD, h - low - 6)))
        self.win.setFrame_display_(self.frame(self.up), True)
        self.box.setNeedsDisplay_(True)
        self.relist()

    def slide(self, shown, then=None):
        import AppKit
        def run(context):
            context.setDuration_(self.SLIDE)
            self.win.animator().setFrame_display_(self.frame(shown), True)
        AppKit.NSAnimationContext.runAnimationGroup_completionHandler_(run, then)

    def show(self):
        if self.win is None and not self.build():
            return
        if self.up:
            return
        self.up = True
        self.fit()
        self.win.setFrame_display_(self.frame(False), True)
        self.parent.addChildWindow_ordered_(self.win, 1)        # NSWindowAbove
        self.win.makeKeyAndOrderFront_(None)
        self.win.makeFirstResponder_(self.entry)
        self.slide(True)

    def hide(self):
        if not self.up:
            return
        self.up = False
        self.unlist()
        self.parent.makeKeyWindow()
        self.typing(False)

        def gone():
            if not self.up:                  # not shown again while it was sliding away
                self.parent.removeChildWindow_(self.win)
                self.win.orderOut_(None)
        self.slide(False, gone)

    # ---- the line ----
    def put(self, s):
        self.entry.setStringValue_(s)
        editor = self.entry.currentEditor()
        if editor is not None:
            editor.setSelectedRange_((len(s), 0))

    def relist(self):
        if not self.picks or self.win is None or not self.up:
            return self.unlist(keep=True)
        w = max(200, max(hud.width(line, 11, mono=True) for line in self.picks) + 20)
        h = len(self.picks) * self.ROW_H + 8
        f = self.frame(True)
        self.list.setFrame_display_(((f.origin.x + self.PAD + 14, f.origin.y - h - 2), (w, h)), True)
        self.list_view.setNeedsDisplay_(True)
        if self.list.parentWindow() is None:
            self.win.addChildWindow_ordered_(self.list, 1)

    def unlist(self, keep=False):
        if not keep:
            self.picks, self.pick = [], -1
        if self.list is not None and self.list.parentWindow() is not None:
            self.win.removeChildWindow_(self.list)
            self.list.orderOut_(None)

    def line(self):
        return str(self.entry.stringValue())

    def empty(self):
        self.entry.setStringValue_("")

    def focus(self):
        self.win.makeFirstResponder_(self.entry)
