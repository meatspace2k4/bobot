"""beni_view's part that is Windows': the keys as held keys, the clipboard, where the preferences are kept, how the
viewer's window first comes onto the screen, and (Host) the window's saved frame, the "Beni" menu and the keys taken
from the window's messages. Run by plain python: the sim runs on the main thread, MuJoCo's passive viewer makes its
window on a thread of its own, and everything that touches a window here runs on that thread (hud_win.VIEWER).
Imported by beni_view.py, which says what each of these is for.

How it differs from macOS, where Windows has no like for like:
  the chord's first key is Ctrl+K (macOS: Cmd+K), a hand on the robot is Alt + press (macOS: Option + press);
  the "Beni" menu is a menu bar on the viewer's window (macOS: in the application's menu bar);
  --render-scale below 1 leaves the process unaware of the display's scaling, so the viewer renders one pixel to the
  96 dpi point and Windows scales its window up (macOS: a 1x backing store on a Retina display);
  the saved window frame is the window's rectangle in screen pixels, from the top left."""
import contextlib, ctypes, os, time
from ctypes import wintypes as wt

import hud_win as W
from hud_win import P, api, user32, kernel32, VIEWER

PREFS = os.path.join(os.environ["APPDATA"], "beni_view", "prefs.json")       # the Beni menu's toggles
UNNICED = "Launch it at normal priority: tools\\sim\\launch.cmd board (not from `start /low` or `start /belownormal`; a scheduled task runs below normal unless its priority is set)"


class WINDOWPOS(ctypes.Structure):
    _fields_ = [("hwnd", wt.HWND), ("hwndInsertAfter", wt.HWND), ("x", ctypes.c_int), ("y", ctypes.c_int), ("cx", ctypes.c_int),
                ("cy", ctypes.c_int), ("flags", wt.UINT)]


class CREATESTRUCTW(ctypes.Structure):
    _fields_ = [("lpCreateParams", P), ("hInstance", P), ("hMenu", P), ("hwndParent", wt.HWND), ("cy", ctypes.c_int), ("cx", ctypes.c_int),
                ("y", ctypes.c_int), ("x", ctypes.c_int), ("style", wt.LONG), ("lpszName", P), ("lpszClass", P), ("dwExStyle", wt.DWORD)]


class CBT_CREATEWNDW(ctypes.Structure):
    _fields_ = [("lpcs", ctypes.POINTER(CREATESTRUCTW)), ("hwndInsertAfter", wt.HWND)]


class CBTACTIVATESTRUCT(ctypes.Structure):
    _fields_ = [("fMouse", wt.BOOL), ("hWndActive", wt.HWND)]


HOOKPROC = ctypes.WINFUNCTYPE(W.LRESULT, ctypes.c_int, wt.WPARAM, wt.LPARAM)
GetCurrentThreadId = api(kernel32, "GetCurrentThreadId", wt.DWORD)
GetCurrentProcess = api(kernel32, "GetCurrentProcess", P)
GetPriorityClass = api(kernel32, "GetPriorityClass", wt.DWORD, P, fails=0)
GlobalAlloc = api(kernel32, "GlobalAlloc", P, wt.UINT, ctypes.c_size_t, fails=None)
GlobalLock = api(kernel32, "GlobalLock", P, P, fails=None)
GlobalUnlock = api(kernel32, "GlobalUnlock", wt.BOOL, P)
GlobalFree = api(kernel32, "GlobalFree", P, P)
OpenClipboard = api(user32, "OpenClipboard", wt.BOOL, wt.HWND)
EmptyClipboard = api(user32, "EmptyClipboard", wt.BOOL, fails=0)
SetClipboardData = api(user32, "SetClipboardData", P, wt.UINT, P, fails=None)
CloseClipboard = api(user32, "CloseClipboard", wt.BOOL, fails=0)
GetAsyncKeyState = api(user32, "GetAsyncKeyState", ctypes.c_short, ctypes.c_int)
GetDpiForSystem = api(user32, "GetDpiForSystem", wt.UINT, fails=0)
SetProcessDpiAwarenessContext = api(user32, "SetProcessDpiAwarenessContext", wt.BOOL, P, fails=0)
SetWindowsHookExW = api(user32, "SetWindowsHookExW", P, ctypes.c_int, HOOKPROC, P, wt.DWORD, fails=None)
CallNextHookEx = api(user32, "CallNextHookEx", W.LRESULT, P, ctypes.c_int, wt.WPARAM, wt.LPARAM)
GetDC = api(user32, "GetDC", P, wt.HWND, fails=None)
ReleaseDC = api(user32, "ReleaseDC", ctypes.c_int, wt.HWND, P)
GetDeviceCaps = api(W.gdi32, "GetDeviceCaps", ctypes.c_int, P, ctypes.c_int)
MonitorFromRect = api(user32, "MonitorFromRect", P, ctypes.POINTER(W.RECT), wt.DWORD)
CreateMenu = api(user32, "CreateMenu", P, fails=None)
CreatePopupMenu = api(user32, "CreatePopupMenu", P, fails=None)
GetMenu = api(user32, "GetMenu", P, wt.HWND)
SetMenu = api(user32, "SetMenu", wt.BOOL, wt.HWND, P, fails=0)
AppendMenuW = api(user32, "AppendMenuW", wt.BOOL, P, wt.UINT, ctypes.c_size_t, wt.LPCWSTR, fails=0)
CheckMenuItem = api(user32, "CheckMenuItem", wt.DWORD, P, wt.UINT, wt.UINT, fails=0xFFFFFFFF)

WM_ACTIVATEAPP, WM_WINDOWPOSCHANGING, WM_COMMAND, SWP_SHOWWINDOW = 0x001C, 0x0046, 0x0111, 0x0040
WM_KEYDOWN, WM_KEYUP, WM_CHAR, WM_SYSKEYDOWN, WM_SYSKEYUP, WM_SYSCHAR = 0x0100, 0x0101, 0x0102, 0x0104, 0x0105, 0x0106
WM_ENTERSIZEMOVE, WM_EXITSIZEMOVE = 0x0231, 0x0232
VK_ESCAPE, VK_CONTROL, GRAVE = 0x1B, 0x11, 0x29      # GRAVE: the scan code of the key under Esc
MF_STRING, MF_POPUP, MF_SEPARATOR, MF_CHECKED = 0x0000, 0x0010, 0x0800, 0x0008
STAND_ID, TOGGLE_ID = 0x7100, 0x7101


def lowered():
    """How the process's priority is lowered ("priority class below normal"), or None if it is not."""
    return {0x00000040: "priority class idle", 0x00004000: "priority class below normal"}.get(GetPriorityClass(GetCurrentProcess()))


def ours(hwnd):
    """Is this window this process's?"""
    pid = wt.DWORD()
    W.GetWindowThreadProcessId(hwnd, ctypes.byref(pid))
    return pid.value == W.GetCurrentProcessId()


class Keys:
    """The keyboard as held keys (the system's key state), and whether this process's window is the one in front."""
    UP, DOWN, LEFT, RIGHT, SPACE = 0x26, 0x28, 0x25, 0x27, 0x20  # Windows virtual key codes

    def window_in_front(self):
        """True when the window that has the keyboard (the foreground window) is this process's."""
        front = W.GetForegroundWindow()
        return front is not None and ours(front)

    def held(self, code):
        return bool(GetAsyncKeyState(code) & 0x8000)


SCALING = []        # [the process is unaware of the display's scaling]: decided once, before any window is made


def scaling(render_scale):
    """--render-scale below 1: the viewer renders one pixel to the 96 dpi point and Windows scales its window up to
    the display's scaling (at 150 %, four ninths of the pixels to render). The process is made unaware of the
    display's scaling for that; otherwise it is aware of each display's. This is the process's for good and must be
    settled before anything makes a window or a graphics context (GLFW settles it itself if it comes first), so
    main() calls this first; a later call that asks for the other is an error."""
    unaware = render_scale < 1
    if not SCALING:
        SetProcessDpiAwarenessContext(P(-1 if unaware else -4))       # unaware; per monitor aware v2
        SCALING.append(unaware)
    if SCALING[0] != unaware:
        raise RuntimeError(f"the process's display scaling is already set for --render-scale {'below 1' if SCALING[0] else '1 or more'}")


def dots(render_scale):
    """The display's dots per point for the panels: 1 when the viewer renders at 1x (--render-scale below 1)."""
    scaling(render_scale)
    return 1.0 if render_scale < 1 else GetDpiForSystem() / 96


def copy_text(text):
    data = text.encode("utf-16-le") + b"\0\0"
    if not OpenClipboard(VIEWER.hwnd):
        raise ctypes.WinError(ctypes.get_last_error(), "the clipboard could not be opened")
    try:
        EmptyClipboard()
        block = GlobalAlloc(0x0002, len(data))        # moveable: the clipboard's own once it is set
        ctypes.memmove(GlobalLock(block), data, len(data))
        GlobalUnlock(block)
        try:
            SetClipboardData(13, block)               # CF_UNICODETEXT
        except OSError:
            GlobalFree(block)
            raise
    finally:
        CloseClipboard()


PLACE = {"frame": None, "hooked": False, "behind": None, "until": 0., "placed": False}
LAUNCH_S = 6.       # seconds from launch in which the viewer's window is kept from coming to the front by itself


def launching():
    return time.monotonic() < PLACE["until"]


def on_a_display(x, y, w, h):
    return MonitorFromRect(ctypes.byref(W.RECT(x, y, x + w, y + h)), 0) is not None       # 0: none if it touches no display


def cbt(code, wp, lp):
    """The viewer's thread's window hook. As MuJoCo's window is made it is taken (VIEWER.adopt: from its first
    message on, the filters see what it gets). While launching, the viewer making itself the active window is
    refused; the user's click on it is not."""
    if code == 3 and VIEWER.hwnd is None:                      # HCBT_CREATEWND
        name = ctypes.cast(lp, ctypes.POINTER(CBT_CREATEWNDW)).contents.lpcs.contents.lpszName
        if name and ctypes.wstring_at(name).startswith("MuJoCo") and W.text_of(W.GetClassNameW, wp).startswith("GLFW"):
            VIEWER.adopt(wp)
    elif code == 5 and wp == VIEWER.hwnd and launching():      # HCBT_ACTIVATE
        if not ctypes.cast(lp, ctypes.POINTER(CBTACTIVATESTRUCT)).contents.fMouse:
            return 1
    return CallNextHookEx(None, code, wp, lp)


CBT = HOOKPROC(cbt)


def open_window_at(frame, behind=None):
    """How the viewer's window first comes onto the screen. MuJoCo's viewer makes its window (a GLFW window) at a
    size of its own, shows it in front and makes it the foreground window.
      frame (x, y, w, h: the window's rectangle in screen pixels from the top left, or None): the window is given
        this frame as it is first shown, so it is never seen at the other size and then moved.
      behind (the window that has the keyboard at launch, or None): the window is put behind that window instead of
        in front of everything, and until the viewer is up (LAUNCH_S seconds at most) it does not make itself the
        active window. The user's click on the window brings it forward as usual.
    The viewer makes its window on a thread it starts itself, which runs mujoco.viewer._launch_internal: that
    function is wrapped, to put a window hook (cbt) on that thread before the window exists. Host.message does the
    placing, as the window system is about to show the window."""
    PLACE.update(frame=frame, behind=behind, until=time.monotonic() + LAUNCH_S if behind is not None else 0., placed=False)
    if PLACE["hooked"]:
        return
    PLACE["hooked"] = True
    from mujoco import viewer as mjviewer
    launch_internal = mjviewer._launch_internal

    def hooked(*args, **kwargs):
        PLACE["hook"] = SetWindowsHookExW(5, CBT, None, GetCurrentThreadId())       # WH_CBT
        return launch_internal(*args, **kwargs)
    mjviewer._launch_internal = hooked


class Host:
    """The viewer's window among the desktop's: where it opens and how it is kept, the "Beni" menu on it, and the
    keys, taken from the window's messages before GLFW gets them. beni_view.run() makes one and says what each part
    is for.
      st: the viewer's state (window: the saved frame; the toggles by name); a: the arguments (render_scale)
      console: the developer console; chord: the chord keys' state (quiet: keys are dropped until the user comes)
      keep(): save the preferences; toggle(name): flip a toggle; stand(): the menu's Stand
      on_key(kind, ...) -> True to let the event go on to the viewer (beni_view.run's chord_key)
      window_frame(f): f if it is a frame that can be put back; toggles: ((name, title), ...); stand_title."""

    def __init__(self, st, a, console, chord, keep, toggle, stand, on_key, window_frame, toggles, stand_title):
        self.st, self.a, self.console, self.chord = st, a, console, chord
        self.keep, self.toggle, self.stand, self.on_key, self.window_frame = keep, toggle, stand, on_key, window_frame
        self.toggles, self.stand_title = toggles, stand_title
        self.front = self.menu = None
        self.ids, self.keeping, self.sizing, self.left, self.dropped = {}, False, False, False, False

    def frame(self):
        """Around one turn of the sim's loop: nothing to do here (macOS drains its autoreleased objects)."""
        return contextlib.nullcontext()

    # ---- the window's messages, before GLFW ----
    def message(self, msg, wp, lp):
        if msg in (WM_KEYDOWN, WM_KEYUP, WM_SYSKEYDOWN, WM_SYSKEYUP):
            return self.key(msg, wp, lp)
        if msg in (WM_CHAR, WM_SYSCHAR):
            return 0 if self.dropped else None          # the character of a key that was not let through
        if msg == W.WM_LBUTTONDOWN:
            self.on_key("click")
        elif msg == W.WM_MOUSEACTIVATE:
            PLACE["until"] = 0.                          # the user's click: the window comes forward as usual
        elif msg == WM_WINDOWPOSCHANGING:
            pos = ctypes.cast(lp, ctypes.POINTER(WINDOWPOS)).contents
            if not PLACE["placed"]:
                if pos.flags & SWP_SHOWWINDOW:
                    self.place(pos)
            elif launching():
                pos.flags |= W.SWP_NOZORDER             # the viewer asking for the front, as it starts
        elif msg == WM_ACTIVATEAPP and not wp and self.left:
            self.left = self.chord["quiet"] = False     # the keyboard is back where it was: from here a key means the user came here
        elif msg == WM_COMMAND and not lp and not (wp >> 16) & 0xFFFF:       # from the menu
            if wp & 0xFFFF == STAND_ID:
                self.stand()
                return 0
            if wp & 0xFFFF in self.ids:
                self.toggle(self.ids[wp & 0xFFFF])
                return 0
        elif msg == WM_ENTERSIZEMOVE:
            self.sizing = True
        elif msg == WM_EXITSIZEMOVE:
            self.sizing = False
            self.moved()
        elif msg == W.WM_WINDOWPOSCHANGED and not self.sizing:
            self.moved()
        return None

    def key(self, msg, wp, lp):
        """A key, as on_key takes it. The chord's first key is Ctrl+K; the console's key is the one under Esc with
        Ctrl. A key not let through is not GLFW's, and neither is the character it types."""
        down = msg in (WM_KEYDOWN, WM_SYSKEYDOWN)
        ctrl = W.GetKeyState(VK_CONTROL) < 0
        on = self.on_key("down" if down else "up", code=(lp >> 16) & 0x1FF, c=chr(wp).lower() if 0x41 <= wp <= 0x5A else "",
                         repeat=bool(down and lp & (1 << 30)), grave=(lp >> 16) & 0x1FF == GRAVE, esc=wp == VK_ESCAPE,
                         ctrl=ctrl, primary=ctrl, other=W.GetKeyState(W.VK_MENU) < 0)
        if down:
            self.dropped = not on
        return None if on else 0

    def place(self, pos):
        """The window is about to be shown for the first time (pos: the change of place the window system is about
        to make, which is only "show it"): it is shown with its saved frame, and behind the user's window."""
        PLACE["placed"] = True
        fr, other = PLACE["frame"], PLACE["behind"] if launching() else None
        if fr is not None and on_a_display(*(int(round(v)) for v in fr)):     # that display is still there
            x, y, w, h = (int(round(v)) for v in fr)
        elif SCALING[0]:
            # No frame to put back, and the process is unaware of the display's scaling: MuJoCo sized its window as
            # two thirds of the display's own pixels, and Windows will scale that up. Brought back to two thirds of
            # the display as this process counts it.
            dc = GetDC(None)
            part = GetDeviceCaps(dc, 8) / GetDeviceCaps(dc, 118)         # the display's width as counted here / in its own pixels
            ReleaseDC(None, dc)
            x, y, w, h = self.rect()
            w, h = int(round(w * part)), int(round(h * part))
        else:
            x, y, w, h = self.rect()
        pos.x, pos.y, pos.cx, pos.cy = x, y, w, h
        pos.flags &= ~(W.SWP_NOMOVE | W.SWP_NOSIZE)
        if other:
            pos.hwndInsertAfter = other
            pos.flags &= ~W.SWP_NOZORDER

    def keep_window(self):
        """Viewer's thread, once the viewer's window exists: put it where it was when the sim last ran, and from
        then on keep its position and size whenever the user moves or resizes it."""
        if self.st["window"]:                # it was opened there already (open_window_at); this only catches a miss
            x, y, w, h = (int(round(v)) for v in self.st["window"])
            if [x, y, w, h] != self.rect() and on_a_display(x, y, w, h):
                W.SetWindowPos(VIEWER.hwnd, None, x, y, w, h, W.SWP_NOZORDER | W.SWP_NOACTIVATE)
        self.keeping = True
        self.moved()                         # and where it is now, so a window never touched is kept too

    def rect(self):
        r = W.RECT()
        W.GetWindowRect(VIEWER.hwnd, ctypes.byref(r))
        return [r.left, r.top, r.right - r.left, r.bottom - r.top]

    def moved(self):
        if not self.keeping or W.IsIconic(VIEWER.hwnd):       # put away in the taskbar it has no place to keep
            return
        cur = [float(v) for v in self.rect()]
        if self.window_frame(cur) and cur != self.st["window"]:
            self.st["window"] = cur
            self.keep()

    # ---- the menu ----
    def show_toggles(self):              # viewer's thread: the menu's check marks follow the toggles
        for i, k in self.ids.items():
            CheckMenuItem(self.menu, i, MF_CHECKED if self.st[k] else 0)

    def toggled(self):
        """A toggle was flipped (any thread): the menu's check marks are brought up to date."""
        VIEWER.post(self.show_toggles)

    def add_menu(self):
        """A "Beni" menu in a menu bar on the viewer's window: Mute, Persist Camera, and Stand (the app's request
        over Wi-Fi). The bar takes its height from the window's client area."""
        bar = GetMenu(VIEWER.hwnd) or CreateMenu()
        self.menu = CreatePopupMenu()
        for i, (k, title) in enumerate(self.toggles):
            AppendMenuW(self.menu, MF_STRING, TOGGLE_ID + i, title)
            self.ids[TOGGLE_ID + i] = k
        AppendMenuW(self.menu, MF_SEPARATOR, 0, None)
        AppendMenuW(self.menu, MF_STRING, STAND_ID, self.stand_title)
        AppendMenuW(bar, MF_POPUP, self.menu, "Beni")
        SetMenu(VIEWER.hwnd, bar)
        self.show_toggles()

    # ---- launch ----
    def hand_back(self):
        """Give the keyboard back to the window that had it when the viewer was launched."""
        PLACE["until"] = 0.                  # the viewer asks for the front only as its window is made: it is up now
        front = W.GetForegroundWindow()
        if self.front is None or front is None or not ours(front):
            self.chord["quiet"] = False      # launched from itself, or the viewer came up behind (open_window_at): the keyboard never left
            return
        self.left = True                     # message() hears the keyboard go
        W.SetForegroundWindow(self.front)

    def launch(self, m, d, key, ui):
        """Open MuJoCo's passive viewer (key: its key callback; ui: the normal view, its panels folded) with the
        keys taken, the window where it was left, the menu added. Returns the viewer's handle."""
        from mujoco import viewer as mjviewer
        scaling(self.a.render_scale)
        front = W.GetForegroundWindow()      # who has the keyboard now
        self.front = front if front is not None and not ours(front) else None
        VIEWER.filters.insert(0, self.message)       # before the window exists: no key reaches the viewer untaken
        # the window comes up where it was left, and behind the window the user is in, not in front of it first
        open_window_at(self.st["window"], self.front)
        v = mjviewer.launch_passive(m, d, key_callback=key, show_left_ui=not ui, show_right_ui=not ui)
        if VIEWER.hwnd is None:
            raise RuntimeError("mujoco.viewer's window was not taken as it was made (beni_view_win.open_window_at: its thread did not "
                               "run mujoco.viewer._launch_internal, or made no GLFW window titled MuJoCo): it would have no saved "
                               "frame, menu or keys")
        VIEWER.post(self.hand_back)
        VIEWER.post(self.add_menu)
        VIEWER.post(self.keep_window)
        return v
