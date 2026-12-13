"""The developer console's panel on Windows: a window owned by the viewer's that drops down from the top edge of its
client area, with a rich edit control for the output and an edit control for the line. What the console is and
does is in devconsole.py (Shell, Line); this is its window. Imported by devconsole.py.

How it differs from the macOS panel, where Windows has no like for like:
  the panel is see-through as one window (the system's constant alpha for a layered window, 0.9), its text with it;
  on macOS only the ground is see-through and the text is solid;
  its bottom corners are rounded by a window region, which has no smoothed edge;
  the output's scroll bar is the system's."""
import collections, ctypes, time
from ctypes import wintypes as wt

import devconsole
import hud
import hud_win as W
from hud_win import P, api, user32, gdi32, kernel32, VIEWER


class CHARFORMATW(ctypes.Structure):
    _fields_ = [("cbSize", wt.UINT), ("dwMask", wt.DWORD), ("dwEffects", wt.DWORD), ("yHeight", wt.LONG), ("yOffset", wt.LONG),
                ("crTextColor", wt.COLORREF), ("bCharSet", ctypes.c_ubyte), ("bPitchAndFamily", ctypes.c_ubyte), ("szFaceName", wt.WCHAR * 32)]


class CHARRANGE(ctypes.Structure):
    _fields_ = [("cpMin", wt.LONG), ("cpMax", wt.LONG)]


class PAINTSTRUCT(ctypes.Structure):
    _fields_ = [("hdc", P), ("fErase", wt.BOOL), ("rcPaint", W.RECT), ("fRestore", wt.BOOL), ("fIncUpdate", wt.BOOL), ("rgbReserved", ctypes.c_ubyte * 32)]


LoadLibraryW = api(kernel32, "LoadLibraryW", P, wt.LPCWSTR, fails=None)
GetCurrentThreadId = api(kernel32, "GetCurrentThreadId", wt.DWORD)
SetLayeredWindowAttributes = api(user32, "SetLayeredWindowAttributes", wt.BOOL, wt.HWND, wt.COLORREF, ctypes.c_ubyte, wt.DWORD, fails=0)
SetWindowRgn = api(user32, "SetWindowRgn", ctypes.c_int, wt.HWND, P, wt.BOOL, fails=0)
SetTimer = api(user32, "SetTimer", ctypes.c_size_t, wt.HWND, ctypes.c_size_t, wt.UINT, P, fails=0)
KillTimer = api(user32, "KillTimer", wt.BOOL, wt.HWND, ctypes.c_size_t)
SetFocus = api(user32, "SetFocus", wt.HWND, wt.HWND)
SetActiveWindow = api(user32, "SetActiveWindow", wt.HWND, wt.HWND)
GetActiveWindow = api(user32, "GetActiveWindow", wt.HWND)
SetWindowTextW = api(user32, "SetWindowTextW", wt.BOOL, wt.HWND, wt.LPCWSTR, fails=0)
GetWindowTextLengthW = api(user32, "GetWindowTextLengthW", ctypes.c_int, wt.HWND)
InvalidateRect = api(user32, "InvalidateRect", wt.BOOL, wt.HWND, P, wt.BOOL)
BeginPaint = api(user32, "BeginPaint", P, wt.HWND, ctypes.POINTER(PAINTSTRUCT), fails=None)
EndPaint = api(user32, "EndPaint", wt.BOOL, wt.HWND, ctypes.POINTER(PAINTSTRUCT))
FillRect = api(user32, "FillRect", ctypes.c_int, P, ctypes.POINTER(W.RECT), P, fails=0)
CreateSolidBrush = api(gdi32, "CreateSolidBrush", P, wt.COLORREF, fails=None)
CreateRoundRectRgn = api(gdi32, "CreateRoundRectRgn", P, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, fails=None)
CreateFontW = api(gdi32, "CreateFontW", P, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, wt.DWORD, wt.DWORD, wt.DWORD,
                  wt.DWORD, wt.DWORD, wt.DWORD, wt.DWORD, wt.DWORD, wt.LPCWSTR, fails=None)
SetTextColor = api(gdi32, "SetTextColor", wt.COLORREF, P, wt.COLORREF)
SetBkColor = api(gdi32, "SetBkColor", wt.COLORREF, P, wt.COLORREF)
SetBkMode = api(gdi32, "SetBkMode", ctypes.c_int, P, ctypes.c_int)
TextOutW = api(gdi32, "TextOutW", wt.BOOL, P, ctypes.c_int, ctypes.c_int, wt.LPCWSTR, ctypes.c_int, fails=0)
SetWindowTheme = api(ctypes.WinDLL("uxtheme"), "SetWindowTheme", ctypes.c_long, wt.HWND, wt.LPCWSTR, wt.LPCWSTR)

WM_SETFONT, WM_SETTEXT, WM_PAINT, WM_ERASEBKGND, WM_ACTIVATE, WM_COMMAND, WM_TIMER = 0x0030, 0x000C, 0x000F, 0x0014, 0x0006, 0x0111, 0x0113
WM_KEYDOWN, WM_CHAR, WM_VSCROLL, WM_CTLCOLOREDIT = 0x0100, 0x0102, 0x0115, 0x0133
EM_SETSEL, EM_REPLACESEL, EM_SETREADONLY, EN_CHANGE = 0x00B1, 0x00C2, 0x00CF, 0x0300
EM_EXSETSEL, EM_SETBKGNDCOLOR, EM_SETCHARFORMAT = 0x0400 + 55, 0x0400 + 67, 0x0400 + 68
WS_CHILD, WS_VISIBLE, WS_VSCROLL, WS_CLIPCHILDREN = 0x40000000, 0x10000000, 0x00200000, 0x02000000
ES_MULTILINE, ES_AUTOVSCROLL, ES_AUTOHSCROLL, ES_READONLY = 0x0004, 0x0040, 0x0080, 0x0800
VK_TAB, VK_RETURN, VK_ESCAPE, VK_UP, VK_DOWN, VK_CONTROL = 0x09, 0x0D, 0x1B, 0x26, 0x28, 0x11
GRAVE = 0x29        # the scan code of the key under Esc, whatever the layout prints on it
SOLID = 0.9         # how solid the panel is: a little more than the HUD's cards, it is read, not glanced at


def ref(rgb):
    """A colour as GDI takes it."""
    return rgb[0] | (rgb[1] << 8) | (rgb[2] << 16)


PANELS = {}         # window -> its console: the windows' procedures find their console here


def panel_proc(hwnd, msg, wp, lp):
    """The panel's window: it tells when it takes or gives up the keyboard, and steps its slide."""
    c = PANELS.get(hwnd)
    if c is not None:
        if msg == WM_ACTIVATE:
            c.typing(bool(wp & 0xFFFF))
            if wp & 0xFFFF:
                SetFocus(c.entry)
            return 0
        if msg == WM_TIMER:
            c.tick()
            return 0
    return W.DefWindowProcW(hwnd, msg, wp, lp)


def box_proc(hwnd, msg, wp, lp):
    """The panel's ground, which holds the output and the line: it draws itself and colours the line."""
    c = PANELS.get(hwnd)
    if c is not None:
        if msg == WM_ERASEBKGND:
            return 1
        if msg == WM_PAINT:
            c.paint()
            return 0
        if msg == WM_CTLCOLOREDIT:
            SetTextColor(wp, ref(devconsole.INPUT))
            SetBkColor(wp, ref(hud.PANEL))
            return c.ground
        if msg == WM_COMMAND and (wp >> 16) & 0xFFFF == EN_CHANGE and lp == c.entry and not c.setting:
            c.changed()
            return 0
    return W.DefWindowProcW(hwnd, msg, wp, lp)


def entry_proc(hwnd, msg, wp, lp):
    """The line's keys, before the edit control: Enter runs the line, Esc puts the console away, Tab / Shift+Tab and
    Down / Up go through the list or the lines entered before, Ctrl+~ puts the console away."""
    c = PANELS[hwnd]
    if msg == WM_KEYDOWN:
        if (lp >> 16) & 0x1FF == GRAVE and W.GetKeyState(VK_CONTROL) < 0:
            if not lp & (1 << 30):       # not a key held down repeating
                c.toggle()
            return 0
        if wp == VK_RETURN:
            c.submit()
        elif wp == VK_ESCAPE:
            c.hide()
        elif wp == VK_TAB:
            c.step(-1 if W.GetKeyState(W.VK_SHIFT) < 0 else 1, history=False)
        elif wp in (VK_DOWN, VK_UP):
            c.step(1 if wp == VK_DOWN else -1, history=True)
        else:
            return W.CallWindowProcW(c.entry_orig, hwnd, msg, wp, lp)
        return 0
    if msg == WM_CHAR and wp in (9, 13, 27):         # the characters of the keys taken above
        return 0
    return W.CallWindowProcW(c.entry_orig, hwnd, msg, wp, lp)


def list_proc(hwnd, msg, wp, lp):
    """The list under the line: a click picks from it; it never takes the keyboard from the line."""
    c = PANELS.get(hwnd)
    if msg == W.WM_MOUSEACTIVATE:
        return W.MA_NOACTIVATE
    if msg == W.WM_LBUTTONDOWN and c is not None:
        i = int((W.xy(lp)[1] / c.k - 4) // c.ROW_H)
        if 0 <= i < len(c.picks):
            c.choose(i)
        return 0
    return W.DefWindowProcW(hwnd, msg, wp, lp)


class Window(devconsole.Line):
    """The console's panel: a see-through window across the top of the viewer's, owned by it, which slides down when
    it is shown and back up when it is put away. All of it runs on the viewer's thread (hud_win.VIEWER); say() may be
    called from any thread. typing(on) is told when the panel takes or gives up the keyboard, so the viewer stops
    reading the keys as driving while a line is typed."""

    def __init__(self, typing=lambda on: None):
        super().__init__(typing)
        self.win = self.parent = self.box = self.text = self.entry = self.list = None
        self.kept, self.setting, self.k, self.cur, self.sliding = collections.deque(), False, None, 0, None

    # ---- output ----
    def say(self, text, rgb=devconsole.TEXT):
        self.pending.append((text, rgb))
        if VIEWER.hwnd is not None and GetCurrentThreadId() == W.GetWindowThreadProcessId(VIEWER.hwnd, None):
            self.flush()
        else:
            VIEWER.post(self.flush)

    def flush(self):
        if self.text is None:
            return
        lines, self.pending = self.pending, []
        W.SendMessageW(self.text, EM_SETREADONLY, 0, 0)
        for text, rgb in lines:
            text = text.replace("\r", "")
            W.SendMessageW(self.text, EM_EXSETSEL, 0, ctypes.addressof(CHARRANGE(-1, -1)))       # the end
            W.SendMessageW(self.text, EM_SETCHARFORMAT, 1, ctypes.addressof(self.format(rgb)))    # of what is put there
            W.SendMessageW(self.text, EM_REPLACESEL, 0, ctypes.cast(ctypes.c_wchar_p(text + "\n"), P).value)
            # the control counts as the system's strings do, in 16-bit units, and a line's end as one
            self.kept.append(sum(len(part.encode("utf-16-le")) // 2 + 1 for part in text.split("\n")))
        over = len(self.kept) - devconsole.KEPT            # the output keeps its newest lines, as the tabs do
        if over > 0:
            W.SendMessageW(self.text, EM_EXSETSEL, 0, ctypes.addressof(CHARRANGE(0, sum(self.kept.popleft() for _ in range(over)))))
            W.SendMessageW(self.text, EM_REPLACESEL, 0, ctypes.cast(ctypes.c_wchar_p(""), P).value)
        W.SendMessageW(self.text, EM_SETREADONLY, 1, 0)
        W.SendMessageW(self.text, EM_EXSETSEL, 0, ctypes.addressof(CHARRANGE(-1, -1)))
        W.SendMessageW(self.text, WM_VSCROLL, 7, 0)         # to the bottom

    def clear(self):
        if self.text is not None:
            SetWindowTextW(self.text, "")
            self.kept.clear()

    def format(self, rgb):
        """The output's font in a colour: Consolas, 11 points of the viewer's (a point is a pixel at 96 dpi; the
        control counts in twentieths of a printer's point, 72 to the inch)."""
        f = CHARFORMATW(cbSize=ctypes.sizeof(CHARFORMATW), dwMask=0x40000000 | 0x20000000 | 0x80000000, yHeight=165,
                        crTextColor=ref(rgb), szFaceName="Consolas")      # colour, face, size
        return f

    # ---- the panel ----
    def size(self):
        """The viewer's client area on the screen (left, top, width) and the panel's full height in it, in pixels."""
        left, top, w, h = VIEWER.area()
        return left, top, w, int(max(140. * self.k, round(h * self.PART)))

    def build(self):
        if VIEWER.hwnd is None:          # the viewer's window is not there yet
            return False
        self.parent, self.k = VIEWER.hwnd, VIEWER.dots()
        LoadLibraryW("Msftedit.dll")     # the rich edit control's class
        self.ground = CreateSolidBrush(ref(hud.PANEL))
        self.win = W.CreateWindowExW(W.WS_EX_LAYERED | W.WS_EX_TOOLWINDOW, W.window_class("BeniConsole", panel_proc), "Beni console",
                                     W.WS_POPUP | WS_CLIPCHILDREN, 0, 0, 10, 10, self.parent, None, W.INSTANCE, None)
        SetLayeredWindowAttributes(self.win, 0, int(round(SOLID * 255)), 2)       # the whole window at one alpha
        # The panel's contents are laid out once at full height in the box, and the box is kept against the window's
        # bottom edge, so as the window grows down from the top edge they come down with it.
        self.box = W.CreateWindowExW(0, W.window_class("BeniConsoleBox", box_proc), "", WS_CHILD | WS_VISIBLE | WS_CLIPCHILDREN,
                                     0, 0, 10, 10, self.win, None, W.INSTANCE, None)
        self.text = W.CreateWindowExW(0, "RICHEDIT50W", "", WS_CHILD | WS_VISIBLE | WS_VSCROLL | ES_MULTILINE | ES_AUTOVSCROLL | ES_READONLY,
                                      0, 0, 10, 10, self.box, None, W.INSTANCE, None)
        W.SendMessageW(self.text, EM_SETBKGNDCOLOR, 0, ref(hud.PANEL))
        W.SendMessageW(self.text, EM_SETCHARFORMAT, 4, ctypes.addressof(self.format(devconsole.TEXT)))       # all of it
        SetWindowTheme(self.text, "DarkMode_Explorer", None)      # the system's dark scroll bar
        self.entry = W.CreateWindowExW(0, "EDIT", "", WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL, 0, 0, 10, 10, self.box, None, W.INSTANCE, None)
        PANELS[self.win] = PANELS[self.box] = PANELS[self.entry] = self
        self.entry_ref = W.WNDPROC(entry_proc)
        self.entry_orig = W.SetWindowLongPtrW(self.entry, W.GWLP_WNDPROC, ctypes.cast(self.entry_ref, P))
        # the names listed under the line: a window of its own, since the list hangs below the panel
        self.list = W.Sheet(self.win, "BeniConsoleList", list_proc)
        PANELS[self.list.hwnd] = self
        VIEWER.filters.append(self.viewer_message)
        self.fonts()
        self.flush()
        return True

    def fonts(self):
        """The line's font, for the display the viewer is on."""
        self.font = CreateFontW(-int(round(11 * self.k)), 0, 0, 0, 400, 0, 0, 0, 1, 0, 0, 5, 0x31, "Consolas")
        W.SendMessageW(self.entry, WM_SETFONT, self.font, 1)

    def viewer_message(self, msg, wp, lp):
        if msg == W.WM_WINDOWPOSCHANGED and self.up:
            self.fit()
        return None

    def paint(self):
        ps = PAINTSTRUCT()
        dc = BeginPaint(self.box, ctypes.byref(ps))
        r, k = W.RECT(), self.k
        W.GetClientRect(self.box, ctypes.byref(r))
        FillRect(dc, ctypes.byref(r), self.ground)
        y = r.bottom - int(round((self.PAD + self.LINE_H + 6.5) * k))
        rule = CreateSolidBrush(ref(hud.RULE))
        FillRect(dc, ctypes.byref(W.RECT(int(self.PAD * k), y, r.right - int(self.PAD * k), y + max(1, int(round(k))))), rule)
        W.DeleteObject(rule)
        old = W.SelectObject(dc, self.font)
        SetBkMode(dc, 1)                 # the text over the ground as it is
        SetTextColor(dc, ref(hud.DIM))
        TextOutW(dc, int(self.PAD * k), self.line_top(r.bottom), "]", 1)
        W.SelectObject(dc, old)
        EndPaint(self.box, ctypes.byref(ps))

    def line_top(self, h):
        """Where the line's text begins, from the box's top, in a box h pixels high."""
        return h - int(round((self.PAD + self.LINE_H - 4) * self.k))

    def place(self):
        """The panel on the screen: hanging from the top edge of the viewer's client area, self.cur pixels of it
        showing (all of it, or none yet, or part while it slides)."""
        left, top, w, h = self.size()
        k = self.k
        W.SetWindowPos(self.box, None, 0, self.cur - h, w, h, W.SWP_NOZORDER | W.SWP_NOACTIVATE)
        low = int(round((self.PAD + self.LINE_H + 12) * k))
        pad = int(round(self.PAD * k))
        W.SetWindowPos(self.text, None, pad, int(6 * k), w - 2 * pad, h - low - int(6 * k), W.SWP_NOZORDER | W.SWP_NOACTIVATE)
        W.SetWindowPos(self.entry, None, pad + int(14 * k), self.line_top(h), w - 2 * pad - int(14 * k), int(round((self.LINE_H - 6) * k)),
                       W.SWP_NOZORDER | W.SWP_NOACTIVATE)
        # rounded where it hangs: the top corners of the rounding are off the window's top edge
        SetWindowRgn(self.win, CreateRoundRectRgn(0, -int(16 * k), w + 1, self.cur + 1, int(16 * k), int(16 * k)), True)
        W.SetWindowPos(self.win, None, left, top, w, self.cur, W.SWP_NOZORDER | W.SWP_NOACTIVATE)

    def fit(self):
        """The viewer's window moved or changed size: the panel keeps its place, its width and its share of the height."""
        if self.win is None:
            return
        if VIEWER.dots() != self.k:      # the viewer is on another display now
            self.k = VIEWER.dots()
            W.DeleteObject(self.font)
            self.fonts()
        if self.sliding is None:
            self.cur = self.size()[3] if self.up else 0
        self.place()
        InvalidateRect(self.box, None, True)
        self.relist()

    def slide(self, shown, then=None):
        """Over SLIDE seconds the panel comes down to its full height, or goes back up to none."""
        self.sliding = (time.monotonic(), self.cur, shown, then)
        SetTimer(self.win, 1, 10, None)

    def tick(self):
        if self.sliding is None:
            return
        began, start, shown, then = self.sliding
        t = min(1., (time.monotonic() - began) / self.SLIDE)
        end = self.size()[3] if shown else 0
        self.cur = int(round(start + (end - start) * t))
        if t >= 1.:
            self.sliding = None
            KillTimer(self.win, 1)
        self.place()
        if t >= 1.:
            self.relist()
            if then:
                then()

    def show(self):
        if self.win is None and not self.build():
            return
        if self.up:
            return
        self.up = True
        self.slide(True)                 # from none of it showing
        self.fit()
        W.ShowWindow(self.win, 5)        # shown, and made the active window
        W.SetForegroundWindow(self.win)
        SetFocus(self.entry)

    def hide(self):
        if not self.up:
            return
        self.up = False
        self.unlist()
        if GetActiveWindow() == self.win:
            SetActiveWindow(self.parent)     # the keyboard back to the viewer
        self.typing(False)

        def gone():
            if not self.up:                  # not shown again while it was sliding away
                W.ShowWindow(self.win, W.SW_HIDE)
        self.slide(False, gone)

    # ---- the line ----
    def line(self):
        n = GetWindowTextLengthW(self.entry)
        buf = ctypes.create_unicode_buffer(n + 1)
        W.GetWindowTextW(self.entry, buf, n + 1)
        return buf.value

    def put(self, s):
        self.setting = True              # the control tells of every change; this one is not the user's typing
        SetWindowTextW(self.entry, s)
        self.setting = False
        n = GetWindowTextLengthW(self.entry)
        W.SendMessageW(self.entry, EM_SETSEL, n, n)

    def empty(self):
        self.put("")

    def focus(self):
        SetFocus(self.entry)

    def relist(self):
        if not self.picks or self.win is None or not self.up or self.sliding is not None:
            return self.unlist(keep=True)
        w = max(200, max(hud.width(line, 11, mono=True) for line in self.picks) + 20)
        h = len(self.picks) * self.ROW_H + 8
        p = W.Canvas(w, h, self.k)
        with p:
            p.box(0, 0, w, h, hud.PANEL, 6, 0.94)
            for i, line in enumerate(self.picks):
                y = 4 + i * self.ROW_H
                if i == self.pick:
                    p.box(3, y, w - 6, self.ROW_H, (36, 58, 96), 4)          # the HUD's mark for the chosen one
                p.text(8, y + 1, line, 11, hud.INK if i == self.pick else hud.DIM, mono=True)
        left, top, _, full = self.size()
        self.list.put(p, left + int(round((self.PAD + 14) * self.k)), top + full + int(round(2 * self.k)), p.pw, p.ph)

    def unlist(self, keep=False):
        if not keep:
            self.picks, self.pick = [], -1
        if self.list is not None:
            self.list.show(False)
