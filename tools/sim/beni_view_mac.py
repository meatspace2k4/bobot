"""beni_view's part that is macOS's: the keys as held keys, the clipboard, where the preferences are kept, how the
viewer's window first comes onto the screen, and (Host) the window's saved frame, the "Beni" menu and the keys taken
from the application's event queue. Run under mjpython: the application's main thread runs the viewer and AppKit,
the sim runs on a thread of its own. Imported by beni_view.py, which says what each of these is for."""
import os, time

import AppKit
import Quartz
import objc

PREFS = os.path.expanduser("~/Library/Application Support/beni_view/prefs.json")   # the Beni menu's toggles
UNNICED = "Launch it un-niced: /bin/sh -c 'nohup tools/sim/launch.sh board >> sim.log 2>&1 &'"


def lowered():
    """How the process's priority is lowered ("nice 5"), or None if it is not. zsh lowers its background jobs by 5
    (BG_NICE)."""
    nice = os.getpriority(os.PRIO_PROCESS, 0)
    return f"nice {nice}" if nice > 0 else None


class Keys:
    """The keyboard as held keys (macOS key state), and whether this process's window is the one in front."""
    UP, DOWN, LEFT, RIGHT, SPACE = 126, 125, 123, 124, 49  # macOS virtual key codes

    def __init__(self):
        self._Q, self._ws, self._pid = Quartz, AppKit.NSWorkspace.sharedWorkspace(), os.getpid()

    def window_in_front(self):
        """True when the front ordinary window on the screen is this process's (the window server's own order)."""
        Q = self._Q
        for w in Q.CGWindowListCopyWindowInfo(Q.kCGWindowListOptionOnScreenOnly | Q.kCGWindowListExcludeDesktopElements, 0) or []:
            if w.get("kCGWindowLayer") == 0:
                return w.get("kCGWindowOwnerPID") == self._pid
        return False

    def held(self, code):
        return bool(self._Q.CGEventSourceKeyState(self._Q.kCGEventSourceStateCombinedSessionState, code))


def scaling(render_scale):
    """--render-scale below 1 is a 1x backing store for the viewer's window. macOS takes that on the window itself,
    once it exists (Host.keep_window); there is nothing to settle for the process before (Windows has: beni_view_win)."""


def dots(render_scale):
    """The display's dots per point for the panels. The panels are their own window, so their text is drawn at the
    display's full resolution whatever --render-scale the 3D view uses."""
    return AppKit.NSScreen.mainScreen().backingScaleFactor()


def copy_text(text):
    pb = AppKit.NSPasteboard.generalPasteboard()
    pb.clearContents()
    pb.setString_forType_(text, AppKit.NSPasteboardTypeString)


PLACE = {"frame": None, "hooked": False, "behind": None, "until": 0., "placed": False}
LAUNCH_S = 6.       # seconds from launch in which the viewer's window is kept from coming to the front by itself


def front_window_of(pid):
    """The number of an application's frontmost ordinary window on the screen, or None."""
    for w in Quartz.CGWindowListCopyWindowInfo(Quartz.kCGWindowListOptionOnScreenOnly | Quartz.kCGWindowListExcludeDesktopElements, 0) or []:
        if w.get("kCGWindowOwnerPID") == pid and w.get("kCGWindowLayer") == 0:
            return w.get("kCGWindowNumber")
    return None


def open_window_at(frame, behind=None):
    """How the viewer's window first comes onto the screen. MuJoCo's viewer makes its window (a GLFWWindow) at a
    size of its own, shows it in front and makes its application the active one.
      frame (x, y, w, h in screen points, AppKit's bottom-left origin, or None): the window is given this frame as
        it is first ordered onto the screen, so it is never seen at the other size and then moved.
      behind (the application that has the keyboard at launch, or None): the window is put behind that
        application's front window instead of in front of everything, and for the first LAUNCH_S seconds the viewer
        does not make itself the active application. The user's click on the window brings it forward as usual."""
    PLACE.update(frame=frame, behind=behind, until=time.monotonic() + LAUNCH_S if behind is not None else 0., placed=False)
    if PLACE["hooked"]:
        return
    PLACE["hooked"] = True
    shows = {name: AppKit.NSWindow.instanceMethodForSelector_(name) for name in ("orderFront:", "makeKeyAndOrderFront:")}
    activate = AppKit.NSApplication.instanceMethodForSelector_("activateIgnoringOtherApps:")

    def launching():
        return time.monotonic() < PLACE["until"]

    def show(win, name, sender):
        if str(win.className()) != "GLFWWindow":
            return shows[name](win, sender)                  # a panel of ours: as AppKit does it
        if not PLACE["placed"]:
            PLACE["placed"] = True
            fr = PLACE["frame"]
            if fr is not None:
                rect = AppKit.NSMakeRect(*fr)
                if any(AppKit.NSIntersectsRect(rect, sc.frame()) for sc in AppKit.NSScreen.screens()):   # that display is still there
                    win.setFrame_display_(rect, False)
            if launching():
                other = front_window_of(PLACE["behind"].processIdentifier())
                if other is not None:
                    return win.orderWindow_relativeTo_(AppKit.NSWindowBelow, other)      # shown, behind the user's window
        elif launching():
            return                                           # the viewer asking again for the front, as it starts
        shows[name](win, sender)

    class NSWindow(objc.Category(AppKit.NSWindow)):
        def orderFront_(self, sender):
            show(self, "orderFront:", sender)

        def makeKeyAndOrderFront_(self, sender):
            show(self, "makeKeyAndOrderFront:", sender)

    class NSApplication(objc.Category(AppKit.NSApplication)):
        def activateIgnoringOtherApps_(self, flag):
            if not launching():
                activate(self, flag)


class Host:
    """The viewer's window among the desktop's: where it opens and how it is kept, the "Beni" menu in the
    application's menu bar, and the keys, taken from the application's event queue before the viewer's window gets
    them. beni_view.run() makes one and says what each part is for.
      st: the viewer's state (window: the saved frame; the toggles by name); a: the arguments (render_scale)
      console: the developer console; chord: the chord keys' state (quiet: keys are dropped until the user comes)
      keep(): save the preferences; toggle(name): flip a toggle; stand(): the menu's Stand
      on_key(kind, ...) -> True to let the event go on to the viewer (beni_view.run's chord_key)
      window_frame(f): f if it is a frame that can be put back; toggles: ((name, title), ...); stand_title."""

    def __init__(self, st, a, console, chord, keep, toggle, stand, on_key, window_frame, toggles, stand_title):
        self.st, self.a, self.console, self.chord = st, a, console, chord
        self.keep, self.toggle, self.stand, self.on_key, self.window_frame = keep, toggle, stand, on_key, window_frame
        self.toggles, self.stand_title = toggles, stand_title

    def frame(self):
        """Around one turn of the sim's loop. Cocoa objects made on the sim's thread (the panels' strings, colours,
        paths, images) are autoreleased; that thread has no run loop to drain them, so each loop drains its own
        (without it they piled up, ~200 MB/s)."""
        return objc.autorelease_pool()

    def keep_window(self):
        """Main thread, once the viewer's window exists: put it where it was when the sim last ran, and from then on
        keep its position and size whenever the user moves or resizes it."""
        st, a = self.st, self.a
        app = AppKit.NSApplication.sharedApplication()
        wins = [w for w in app.windows() if w.isVisible() and w.canBecomeMainWindow()]
        if not wins:
            return
        win = max(wins, key=lambda w: w.frame().size.width * w.frame().size.height)
        if a.render_scale < 1:          # 1x backing store: a quarter of the pixels to render on a Retina screen
            win.contentView().setWantsBestResolutionOpenGLSurface_(False)
            f = win.frame(); win.setFrame_display_(AppKit.NSMakeRect(f.origin.x, f.origin.y, f.size.width, f.size.height + 1), True)
            win.setFrame_display_(f, True)   # nudge a resize so GLFW and the viewer pick up the new framebuffer size
        if st["window"]:                 # it was opened there already (open_window_at); this only catches a miss
            x, y, w, h = st["window"]
            fr = AppKit.NSMakeRect(x, y, w, h)
            if not AppKit.NSEqualRects(fr, win.frame()) and any(AppKit.NSIntersectsRect(fr, sc.frame()) for sc in AppKit.NSScreen.screens()):
                win.setFrame_display_(fr, True)

        def moved(note):
            f = win.frame()
            cur = [f.origin.x, f.origin.y, f.size.width, f.size.height]
            if self.window_frame(cur) and cur != st["window"]:
                st["window"] = cur
                self.keep()
        nc = AppKit.NSNotificationCenter.defaultCenter()
        q = AppKit.NSOperationQueue.mainQueue()
        st["window_obs"] = [nc.addObserverForName_object_queue_usingBlock_(n, win, q, moved) for n in
                            (AppKit.NSWindowDidMoveNotification, AppKit.NSWindowDidEndLiveResizeNotification,
                             AppKit.NSWindowDidResizeNotification)]
        moved(None)                     # and where it is now, so a window never touched is kept too

    def show_toggles(self):              # main thread: the menu's check marks follow the toggles
        for k, it in self.st["items"].items():
            it.setState_(1 if self.st[k] else 0)

    def toggled(self):
        """A toggle was flipped (any thread): the menu's check marks are brought up to date."""
        AppKit.NSOperationQueue.mainQueue().addOperationWithBlock_(self.show_toggles)

    def add_menu(self):
        """A "Beni" menu in the application's menu bar: Mute, Persist Camera, and Stand (the app's request over Wi-Fi)."""
        st = self.st
        global _MenuTarget
        try:
            _MenuTarget
        except NameError:
            class _MenuTarget(AppKit.NSObject):
                def toggle_(self, sender):
                    self.flip(str(sender.representedObject()))

                def stand_(self, sender):
                    self.stood()
        tgt = _MenuTarget.alloc().init()
        tgt.flip, tgt.stood = self.toggle, self.stand
        st["menu_target"] = tgt          # a menu item does not keep its target alive
        app = AppKit.NSApplication.sharedApplication()
        bar = app.mainMenu()
        if bar is None:
            bar = AppKit.NSMenu.alloc().init()
            app.setMainMenu_(bar)
        top = AppKit.NSMenuItem.alloc().initWithTitle_action_keyEquivalent_("Beni", None, "")
        menu = AppKit.NSMenu.alloc().initWithTitle_("Beni")
        menu.setAutoenablesItems_(False)
        for k, title in self.toggles:
            it = AppKit.NSMenuItem.alloc().initWithTitle_action_keyEquivalent_(title, "toggle:", "")
            it.setTarget_(tgt)
            it.setRepresentedObject_(k)
            menu.addItem_(it)
            st["items"][k] = it
        menu.addItem_(AppKit.NSMenuItem.separatorItem())
        it = AppKit.NSMenuItem.alloc().initWithTitle_action_keyEquivalent_(self.stand_title, "stand:", "")
        it.setTarget_(tgt)
        menu.addItem_(it)
        top.setSubmenu_(menu)
        bar.addItem_(top)
        self.show_toggles()

    def chord_key(self, ev):
        """An event from the application's queue, as on_key takes it. The chord's first key is Cmd+K; the console's
        key is the one under Esc (key code 50) with Control."""
        console = self.console
        kind = {AppKit.NSEventTypeKeyDown: "down", AppKit.NSEventTypeKeyUp: "up"}.get(ev.type(), "click")
        typing = console.win is not None and ev.window() == console.win      # typed in the console
        if kind == "click":
            return ev if self.on_key(kind, typing=typing) else None
        flags = ev.modifierFlags()
        on = self.on_key(kind, code=ev.keyCode(), c=(ev.charactersIgnoringModifiers() or "").lower(),
                         repeat=bool(kind == "down" and ev.isARepeat()), grave=ev.keyCode() == 50, esc=ev.keyCode() == 53,
                         ctrl=bool(flags & AppKit.NSEventModifierFlagControl), primary=bool(flags & AppKit.NSEventModifierFlagCommand),
                         other=bool(flags & (AppKit.NSEventModifierFlagControl | AppKit.NSEventModifierFlagOption)), typing=typing)
        return ev if on else None

    def take_keys(self):
        self.st["monitor"] = AppKit.NSEvent.addLocalMonitorForEventsMatchingMask_handler_(
            AppKit.NSEventMaskKeyDown | AppKit.NSEventMaskKeyUp | AppKit.NSEventMaskLeftMouseDown, self.chord_key)

    def hand_back(self):
        """Give the keyboard back to the application that had it when the viewer was launched."""
        st, chord = self.st, self.chord
        prev = st.get("front")
        me = AppKit.NSRunningApplication.currentApplication()
        if prev is None or prev.processIdentifier() == me.processIdentifier():
            chord["quiet"] = False
            return
        if not AppKit.NSApplication.sharedApplication().isActive():
            chord["quiet"] = False      # the viewer came up behind (open_window_at): the keyboard never left `prev`
            return

        def left(_note):                # the keyboard is back where it was: from here a key means the user came here
            chord["quiet"] = False
        st["left"] = AppKit.NSNotificationCenter.defaultCenter().addObserverForName_object_queue_usingBlock_(
            AppKit.NSApplicationDidResignActiveNotification, None, AppKit.NSOperationQueue.mainQueue(), left)
        app = AppKit.NSApplication.sharedApplication()
        if hasattr(app, "yieldActivationToApplication_") and hasattr(prev, "activateFromApplication_options_"):
            app.yieldActivationToApplication_(prev)
            prev.activateFromApplication_options_(me, 0)
        else:
            prev.activateWithOptions_(AppKit.NSApplicationActivateIgnoringOtherApps)

    def launch(self, m, d, key, ui):
        """Open MuJoCo's passive viewer (key: its key callback; ui: the normal view, its panels folded) with the
        keys taken, the window where it was left, the menu added. Returns the viewer's handle."""
        from mujoco import viewer as mjviewer
        st = self.st
        st["front"] = AppKit.NSWorkspace.sharedWorkspace().frontmostApplication()   # who has the keyboard now
        with objc.autorelease_pool():       # queued before the window exists: no key reaches the viewer untaken
            AppKit.NSOperationQueue.mainQueue().addOperationWithBlock_(self.take_keys)
        # the window comes up where it was left, and behind the application the user is in, not in front of it first
        mine = AppKit.NSRunningApplication.currentApplication().processIdentifier()
        open_window_at(st["window"], st["front"] if st["front"] is not None and st["front"].processIdentifier() != mine else None)
        v = mjviewer.launch_passive(m, d, key_callback=key, show_left_ui=not ui, show_right_ui=not ui)
        # Event monitors belong to the main thread. The pool lets go of this thread's hold on the queued block now:
        # left in the thread's own pool it is released as the thread exits, after Python has shut down (a crash on quit).
        with objc.autorelease_pool():
            AppKit.NSOperationQueue.mainQueue().addOperationWithBlock_(self.hand_back)
            AppKit.NSOperationQueue.mainQueue().addOperationWithBlock_(self.add_menu)   # after the window: its menu bar exists
            AppKit.NSOperationQueue.mainQueue().addOperationWithBlock_(self.keep_window)
        return v
