"""hud's panels on Windows: drawn by GDI+ with the system's fonts (Segoe UI, Consolas) and laid over the viewer's
window by the window system. Imported by hud.py; nothing here knows what the panels show.

Each panel is a layered window of its own, owned by the viewer's window (so it is always above it and goes away with
it) and given its picture, with its transparency, by UpdateLayeredWindow: the desktop compositor puts it on the
screen, and a screen frame costs this process nothing. A pixel of such a window that is fully see-through lets the
mouse through to the viewer; what lands on a panel is taken here if it is on one of the Glass's regions and
otherwise handed to the viewer's window unchanged.

The viewer's window is MuJoCo's (GLFW's), made and served by the viewer's own thread. That thread is this module's
"main thread": VIEWER.post(call) runs call on it, and VIEWER.filters see the window's messages before GLFW does.
Sizes are in points; a point is a pixel at 96 dpi (`dots` = the display's dpi / 96).
"""
import collections, ctypes, os, threading
from ctypes import wintypes as wt

import numpy as np

user32 = ctypes.WinDLL("user32", use_last_error=True)
gdi32 = ctypes.WinDLL("gdi32", use_last_error=True)
kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
gdiplus = ctypes.WinDLL("gdiplus")

LRESULT = ctypes.c_ssize_t
WNDPROC = ctypes.WINFUNCTYPE(LRESULT, wt.HWND, wt.UINT, wt.WPARAM, wt.LPARAM)
ENUMPROC = ctypes.WINFUNCTYPE(wt.BOOL, wt.HWND, wt.LPARAM)
P = ctypes.c_void_p


def api(dll, name, restype, *argtypes, fails=()):
    """A system function with its types. A result in `fails` raises the system's error for it."""
    f = getattr(dll, name)
    f.restype, f.argtypes = restype, argtypes
    if fails != ():
        def check(result, func, args):
            if result == fails or (fails is None and not result):
                raise ctypes.WinError(ctypes.get_last_error(), f"{name} failed")
            return result
        f.errcheck = check
    return f


def gp(name, *argtypes):
    """A GDI+ function: every one returns a status, and any status but Ok raises."""
    f = getattr(gdiplus, name)
    f.restype, f.argtypes = ctypes.c_int, argtypes

    def check(status, func, args):
        if status:
            raise OSError(f"GDI+ {name}: status {status}")
        return status
    f.errcheck = check
    return f


class RECT(ctypes.Structure):
    _fields_ = [("left", wt.LONG), ("top", wt.LONG), ("right", wt.LONG), ("bottom", wt.LONG)]


class POINT(ctypes.Structure):
    _fields_ = [("x", wt.LONG), ("y", wt.LONG)]


class SIZE(ctypes.Structure):
    _fields_ = [("cx", wt.LONG), ("cy", wt.LONG)]


class RectF(ctypes.Structure):
    _fields_ = [("x", ctypes.c_float), ("y", ctypes.c_float), ("w", ctypes.c_float), ("h", ctypes.c_float)]


class PointF(ctypes.Structure):
    _fields_ = [("x", ctypes.c_float), ("y", ctypes.c_float)]


class WNDCLASSEXW(ctypes.Structure):
    _fields_ = [("cbSize", wt.UINT), ("style", wt.UINT), ("lpfnWndProc", WNDPROC), ("cbClsExtra", ctypes.c_int),
                ("cbWndExtra", ctypes.c_int), ("hInstance", P), ("hIcon", P), ("hCursor", P), ("hbrBackground", P),
                ("lpszMenuName", wt.LPCWSTR), ("lpszClassName", wt.LPCWSTR), ("hIconSm", P)]


class BITMAPINFOHEADER(ctypes.Structure):
    _fields_ = [("biSize", wt.DWORD), ("biWidth", wt.LONG), ("biHeight", wt.LONG), ("biPlanes", wt.WORD),
                ("biBitCount", wt.WORD), ("biCompression", wt.DWORD), ("biSizeImage", wt.DWORD),
                ("biXPelsPerMeter", wt.LONG), ("biYPelsPerMeter", wt.LONG), ("biClrUsed", wt.DWORD), ("biClrImportant", wt.DWORD)]


class BLENDFUNCTION(ctypes.Structure):
    _fields_ = [("BlendOp", ctypes.c_ubyte), ("BlendFlags", ctypes.c_ubyte), ("SourceConstantAlpha", ctypes.c_ubyte),
                ("AlphaFormat", ctypes.c_ubyte)]


class GdiplusStartupInput(ctypes.Structure):
    _fields_ = [("GdiplusVersion", ctypes.c_uint32), ("DebugEventCallback", P), ("SuppressBackgroundThread", wt.BOOL),
                ("SuppressExternalCodecs", wt.BOOL)]


# ---- the window system ----
GetModuleHandleW = api(kernel32, "GetModuleHandleW", P, wt.LPCWSTR, fails=None)
GetCurrentProcessId = api(kernel32, "GetCurrentProcessId", wt.DWORD)
RegisterClassExW = api(user32, "RegisterClassExW", wt.ATOM, ctypes.POINTER(WNDCLASSEXW), fails=0)
CreateWindowExW = api(user32, "CreateWindowExW", wt.HWND, wt.DWORD, wt.LPCWSTR, wt.LPCWSTR, wt.DWORD, ctypes.c_int, ctypes.c_int,
                      ctypes.c_int, ctypes.c_int, wt.HWND, P, P, P, fails=None)
DestroyWindow = api(user32, "DestroyWindow", wt.BOOL, wt.HWND)
DefWindowProcW = api(user32, "DefWindowProcW", LRESULT, wt.HWND, wt.UINT, wt.WPARAM, wt.LPARAM)
CallWindowProcW = api(user32, "CallWindowProcW", LRESULT, P, wt.HWND, wt.UINT, wt.WPARAM, wt.LPARAM)
SetWindowLongPtrW = api(user32, "SetWindowLongPtrW", P, wt.HWND, ctypes.c_int, P)
GetWindowLongPtrW = api(user32, "GetWindowLongPtrW", P, wt.HWND, ctypes.c_int)
PostMessageW = api(user32, "PostMessageW", wt.BOOL, wt.HWND, wt.UINT, wt.WPARAM, wt.LPARAM)
SendMessageW = api(user32, "SendMessageW", LRESULT, wt.HWND, wt.UINT, wt.WPARAM, wt.LPARAM)
EnumWindows = api(user32, "EnumWindows", wt.BOOL, ENUMPROC, wt.LPARAM)
GetClassNameW = api(user32, "GetClassNameW", ctypes.c_int, wt.HWND, wt.LPWSTR, ctypes.c_int)
GetWindowTextW = api(user32, "GetWindowTextW", ctypes.c_int, wt.HWND, wt.LPWSTR, ctypes.c_int)
GetWindowThreadProcessId = api(user32, "GetWindowThreadProcessId", wt.DWORD, wt.HWND, ctypes.POINTER(wt.DWORD))
IsWindowVisible = api(user32, "IsWindowVisible", wt.BOOL, wt.HWND)
IsIconic = api(user32, "IsIconic", wt.BOOL, wt.HWND)
GetClientRect = api(user32, "GetClientRect", wt.BOOL, wt.HWND, ctypes.POINTER(RECT), fails=0)
GetWindowRect = api(user32, "GetWindowRect", wt.BOOL, wt.HWND, ctypes.POINTER(RECT), fails=0)
ClientToScreen = api(user32, "ClientToScreen", wt.BOOL, wt.HWND, ctypes.POINTER(POINT), fails=0)
ScreenToClient = api(user32, "ScreenToClient", wt.BOOL, wt.HWND, ctypes.POINTER(POINT), fails=0)
SetWindowPos = api(user32, "SetWindowPos", wt.BOOL, wt.HWND, wt.HWND, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, wt.UINT, fails=0)
ShowWindow = api(user32, "ShowWindow", wt.BOOL, wt.HWND, ctypes.c_int)
GetWindow = api(user32, "GetWindow", wt.HWND, wt.HWND, wt.UINT)
SetForegroundWindow = api(user32, "SetForegroundWindow", wt.BOOL, wt.HWND)
GetForegroundWindow = api(user32, "GetForegroundWindow", wt.HWND)
SetCapture = api(user32, "SetCapture", wt.HWND, wt.HWND)
ReleaseCapture = api(user32, "ReleaseCapture", wt.BOOL)
GetKeyState = api(user32, "GetKeyState", ctypes.c_short, ctypes.c_int)
LoadCursorW = api(user32, "LoadCursorW", P, P, P, fails=None)
GetDpiForWindow = api(user32, "GetDpiForWindow", wt.UINT, wt.HWND, fails=0)
SystemParametersInfoW = api(user32, "SystemParametersInfoW", wt.BOOL, wt.UINT, wt.UINT, P, wt.UINT, fails=0)
UpdateLayeredWindow = api(user32, "UpdateLayeredWindow", wt.BOOL, wt.HWND, P, ctypes.POINTER(POINT), ctypes.POINTER(SIZE), P,
                          ctypes.POINTER(POINT), wt.COLORREF, ctypes.POINTER(BLENDFUNCTION), wt.DWORD, fails=0)
CreateCompatibleDC = api(gdi32, "CreateCompatibleDC", P, P, fails=None)
DeleteDC = api(gdi32, "DeleteDC", wt.BOOL, P)
SelectObject = api(gdi32, "SelectObject", P, P, P, fails=None)
DeleteObject = api(gdi32, "DeleteObject", wt.BOOL, P)
CreateDIBSection = api(gdi32, "CreateDIBSection", P, P, ctypes.POINTER(BITMAPINFOHEADER), wt.UINT, ctypes.POINTER(P), P, wt.DWORD, fails=None)

WM_NCDESTROY, WM_MOUSEACTIVATE, WM_MOUSEMOVE, WM_LBUTTONDOWN, WM_LBUTTONUP = 0x0082, 0x0021, 0x0200, 0x0201, 0x0202
WM_RBUTTONDOWN, WM_RBUTTONUP, WM_MBUTTONDOWN, WM_MBUTTONUP, WM_MOUSEWHEEL = 0x0204, 0x0205, 0x0207, 0x0208, 0x020A
WM_WINDOWPOSCHANGED, WM_APP = 0x0047, 0x8000
WM_CALL = WM_APP + 0x3B1          # to the viewer's window: run what VIEWER.post queued
WS_POPUP, WS_EX_LAYERED, WS_EX_NOACTIVATE, WS_EX_TOOLWINDOW = 0x80000000, 0x00080000, 0x08000000, 0x00000080
SWP_NOSIZE, SWP_NOMOVE, SWP_NOZORDER, SWP_NOACTIVATE = 0x0001, 0x0002, 0x0004, 0x0010
SW_HIDE, SW_SHOWNOACTIVATE = 0, 4
MK_RBUTTON, VK_SHIFT, VK_MENU, GWLP_WNDPROC, MA_NOACTIVATE = 0x0002, 0x10, 0x12, -4, 3
INSTANCE = GetModuleHandleW(None)


def text_of(get, hwnd):
    buf = ctypes.create_unicode_buffer(256)
    get(hwnd, buf, 256)
    return buf.value


def xy(lp):
    """A mouse message's position (signed: a captured mouse goes past the window's edges)."""
    return ctypes.c_short(lp & 0xFFFF).value, ctypes.c_short((lp >> 16) & 0xFFFF).value


def lparam(x, y):
    return ctypes.c_ssize_t(((int(y) & 0xFFFF) << 16) | (int(x) & 0xFFFF)).value


def moved(hwnd, x, y, other):
    """A point of one window's client area (or of the screen: hwnd None) in another's."""
    p = POINT(x, y)
    if hwnd is not None:
        ClientToScreen(hwnd, ctypes.byref(p))
    if other is not None:
        ScreenToClient(other, ctypes.byref(p))
    return p.x, p.y


CLASSES = {}      # name -> (atom, the procedure kept alive)


def window_class(name, proc, brush=None):
    """A window class of this process, registered once. Returns its name."""
    if name not in CLASSES:
        ref = WNDPROC(proc)
        c = WNDCLASSEXW(cbSize=ctypes.sizeof(WNDCLASSEXW), lpfnWndProc=ref, hInstance=INSTANCE, lpszClassName=name,
                        hCursor=LoadCursorW(None, P(32512)), hbrBackground=brush)       # the arrow
        CLASSES[name] = (RegisterClassExW(ctypes.byref(c)), ref)
    return name


class Viewer:
    """The viewer's window and the thread that serves it.

    MuJoCo's viewer makes its window (a GLFW window titled "MuJoCo ...") on a thread of its own and reads its
    messages there. Its window procedure is replaced by proc(), which runs what post() queued, shows every message
    to the filters (filter(msg, wparam, lparam) -> None to let it go on, or the message's result to take it), and
    hands the rest to GLFW's own procedure. The window is found by its title when something is first posted, unless
    adopt() was given it before (beni_view_win does, as the window is made)."""

    def __init__(self):
        self.hwnd = self.orig = None
        self.closed = False
        self.calls, self.filters, self.lock = collections.deque(), [], threading.Lock()
        self.ref = WNDPROC(self.proc)

    def post(self, call):
        """Run call() on the viewer's thread. Before the window exists it waits for it; after the window has been
        closed there is no thread to run it and it is dropped (the viewer is quitting)."""
        if self.closed:
            return
        self.calls.append(call)
        if self.hwnd is None:
            self.find()
        if self.hwnd is not None:
            PostMessageW(self.hwnd, WM_CALL, 0, 0)

    def find(self):
        found, pid = [], GetCurrentProcessId()

        def each(hwnd, _):
            owner = wt.DWORD()
            GetWindowThreadProcessId(hwnd, ctypes.byref(owner))
            if owner.value == pid and IsWindowVisible(hwnd) and text_of(GetClassNameW, hwnd).startswith("GLFW") \
                    and text_of(GetWindowTextW, hwnd).startswith("MuJoCo"):
                found.append(hwnd)
            return True
        EnumWindows(ENUMPROC(each), 0)
        if found:
            self.adopt(found[0])

    def adopt(self, hwnd):
        with self.lock:
            if self.hwnd is not None:
                return
            self.orig = SetWindowLongPtrW(hwnd, GWLP_WNDPROC, ctypes.cast(self.ref, P))
            if not self.orig:
                raise ctypes.WinError(ctypes.get_last_error(), "the viewer's window procedure could not be replaced")
            self.hwnd = hwnd
        PostMessageW(hwnd, WM_CALL, 0, 0)

    def proc(self, hwnd, msg, wp, lp):
        if msg == WM_CALL:
            while self.calls:
                self.calls.popleft()()
            return 0
        for f in list(self.filters):
            r = f(msg, wp, lp)
            if r is not None:
                return r
        if msg == WM_NCDESTROY:
            self.closed = True
            self.calls.clear()
        return CallWindowProcW(self.orig, hwnd, msg, wp, lp)

    def under(self, msg, wp, lp):
        """A message for GLFW's own procedure, past the filters."""
        return CallWindowProcW(self.orig, self.hwnd, msg, wp, lp)

    def dots(self):
        return GetDpiForWindow(self.hwnd) / 96

    def area(self):
        """The window's client area: its top left corner on the screen, its width and height, in pixels."""
        r = RECT()
        GetClientRect(self.hwnd, ctypes.byref(r))
        x, y = moved(self.hwnd, 0, 0, None)
        return x, y, r.right, r.bottom


VIEWER = Viewer()


# ---- drawing: GDI+ ----
GDI = threading.RLock()       # GDI+ objects serve one thread at a time: panels are drawn on the sim's thread, the
                              # console's list and the pictures' scaling on the viewer's
_token = ctypes.c_size_t()
gp("GdiplusStartup", ctypes.POINTER(ctypes.c_size_t), ctypes.POINTER(GdiplusStartupInput), P)(
    ctypes.byref(_token), ctypes.byref(GdiplusStartupInput(1, None, False, False)), None)
GdipCreateBitmapFromScan0 = gp("GdipCreateBitmapFromScan0", ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, P, ctypes.POINTER(P))
GdipGetImageGraphicsContext = gp("GdipGetImageGraphicsContext", P, ctypes.POINTER(P))
GdipDeleteGraphics = gp("GdipDeleteGraphics", P)
GdipDisposeImage = gp("GdipDisposeImage", P)
GdipFlush = gp("GdipFlush", P, ctypes.c_int)
GdipSetSmoothingMode = gp("GdipSetSmoothingMode", P, ctypes.c_int)
GdipSetTextRenderingHint = gp("GdipSetTextRenderingHint", P, ctypes.c_int)
GdipSetPixelOffsetMode = gp("GdipSetPixelOffsetMode", P, ctypes.c_int)
GdipSetInterpolationMode = gp("GdipSetInterpolationMode", P, ctypes.c_int)
GdipSetCompositingMode = gp("GdipSetCompositingMode", P, ctypes.c_int)
GdipScaleWorldTransform = gp("GdipScaleWorldTransform", P, ctypes.c_float, ctypes.c_float, ctypes.c_int)
GdipCreateSolidFill = gp("GdipCreateSolidFill", ctypes.c_uint32, ctypes.POINTER(P))
GdipDeleteBrush = gp("GdipDeleteBrush", P)
GdipCreatePen1 = gp("GdipCreatePen1", ctypes.c_uint32, ctypes.c_float, ctypes.c_int, ctypes.POINTER(P))
GdipSetPenLineJoin = gp("GdipSetPenLineJoin", P, ctypes.c_int)
GdipDeletePen = gp("GdipDeletePen", P)
GdipCreatePath = gp("GdipCreatePath", ctypes.c_int, ctypes.POINTER(P))
GdipAddPathArc = gp("GdipAddPathArc", P, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float)
GdipClosePathFigure = gp("GdipClosePathFigure", P)
GdipFillPath = gp("GdipFillPath", P, P, P)
GdipDeletePath = gp("GdipDeletePath", P)
GdipFillRectangle = gp("GdipFillRectangle", P, P, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float)
GdipDrawLines = gp("GdipDrawLines", P, P, ctypes.POINTER(PointF), ctypes.c_int)
GdipCreateFontFamilyFromName = gp("GdipCreateFontFamilyFromName", wt.LPCWSTR, P, ctypes.POINTER(P))
GdipCreateFont = gp("GdipCreateFont", P, ctypes.c_float, ctypes.c_int, ctypes.c_int, ctypes.POINTER(P))
GdipStringFormatGetGenericTypographic = gp("GdipStringFormatGetGenericTypographic", ctypes.POINTER(P))
GdipCloneStringFormat = gp("GdipCloneStringFormat", P, ctypes.POINTER(P))
GdipGetStringFormatFlags = gp("GdipGetStringFormatFlags", P, ctypes.POINTER(ctypes.c_int))
GdipSetStringFormatFlags = gp("GdipSetStringFormatFlags", P, ctypes.c_int)
GdipMeasureString = gp("GdipMeasureString", P, wt.LPCWSTR, ctypes.c_int, P, ctypes.POINTER(RectF), P, ctypes.POINTER(RectF),
                       ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int))
GdipDrawString = gp("GdipDrawString", P, wt.LPCWSTR, ctypes.c_int, P, ctypes.POINTER(RectF), P, P)
GdipCreateImageAttributes = gp("GdipCreateImageAttributes", ctypes.POINTER(P))
GdipSetImageAttributesWrapMode = gp("GdipSetImageAttributesWrapMode", P, ctypes.c_int, ctypes.c_uint32, wt.BOOL)
GdipDisposeImageAttributes = gp("GdipDisposeImageAttributes", P)
GdipDrawImageRectRectI = gp("GdipDrawImageRectRectI", P, P, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                            ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, P, P, P)

PARGB = 0x000E200B        # 32 bits a pixel, blue green red alpha, the colours already multiplied by the alpha: what
                          # a layered window takes
FAMILY = {False: ("Segoe UI", "Segoe UI Semibold"), True: ("Consolas", "Consolas")}     # mono -> (regular, semibold)


def made(create, *args):
    out = P()
    create(*args, ctypes.byref(out))
    return out


def argb(rgb, a=1.):
    return (int(round(a * 255)) << 24) | (rgb[0] << 16) | (rgb[1] << 8) | rgb[2]


FONTS = {}


def font(size, mono=False, bold=False):
    """The system font (Segoe UI), or the fixed-width one (Consolas), `size` points to the em."""
    key = (size, mono, bold)
    if key not in FONTS:
        family = made(GdipCreateFontFamilyFromName, FAMILY[mono][bold], None)
        FONTS[key] = made(GdipCreateFont, family, size, 1 if mono and bold else 0, 2)      # style bold; unit pixel
    return FONTS[key]


def _typographic():
    f = made(GdipCloneStringFormat, made(GdipStringFormatGetGenericTypographic))
    flags = ctypes.c_int()
    GdipGetStringFormatFlags(f, ctypes.byref(flags))
    GdipSetStringFormatFlags(f, flags.value | 0x0800)        # a trailing space has its width
    return f


FORMAT = _typographic()       # text set as its font's own widths say: no padding, no fitting to pixels


def graphics(bitmap, dots=1.):
    g = made(GdipGetImageGraphicsContext, bitmap)
    GdipSetSmoothingMode(g, 4)            # anti-aliased
    GdipSetTextRenderingHint(g, 4)        # anti-aliased, not fitted to the pixel grid: the same widths at every scale
    GdipSetPixelOffsetMode(g, 4)          # a pixel's centre is at .5, as in the points the panels are laid out in
    if dots != 1.:
        GdipScaleWorldTransform(g, dots, dots, 0)
    return g


_MEASURE = graphics(made(GdipCreateBitmapFromScan0, 1, 1, 4, PARGB, ctypes.cast((ctypes.c_ubyte * 4)(), P)))


def width(s, size, mono=False, bold=False):
    if not s:
        return 0.
    box = RectF()
    with GDI:
        GdipMeasureString(_MEASURE, s, -1, font(size, mono, bold), ctypes.byref(RectF(0, 0, 0, 0)), FORMAT, ctypes.byref(box), None, None)
    return box.w


def rounded(x, y, w, h, radius):
    """A path: the rectangle with its corners rounded."""
    path, d = made(GdipCreatePath, 0), 2 * radius
    for cx, cy, start in ((x, y, 180), (x + w - d, y, 270), (x + w - d, y + h - d, 0), (x, y + h - d, 90)):
        GdipAddPathArc(path, cx, cy, d, d, start, 90)
    GdipClosePathFigure(path)
    return path


class Canvas:
    """A picture w x h points with its origin at the top left, drawn `dots` pixels to the point. Used as
    `with Canvas(...) as p:`, then p.image (its pixels: pw x ph, PARGB) and p.w, p.h. It starts fully see-through."""

    def __init__(self, w, h, dots):
        self.w, self.h, self.dots = w, h, dots
        self.pw, self.ph = int(round(w * dots)), int(round(h * dots))
        self.image = (ctypes.c_ubyte * (self.pw * self.ph * 4))()

    def __enter__(self):
        GDI.acquire()
        self.bitmap = made(GdipCreateBitmapFromScan0, self.pw, self.ph, self.pw * 4, PARGB, ctypes.cast(self.image, P))
        self.g = graphics(self.bitmap, self.dots)
        return self

    def __exit__(self, *exc):
        GdipFlush(self.g, 1)
        GdipDeleteGraphics(self.g)
        GdipDisposeImage(self.bitmap)
        self.g = self.bitmap = None
        GDI.release()

    def box(self, x, y, w, h, rgb, radius=0, a=1.):
        brush = made(GdipCreateSolidFill, argb(rgb, a))
        if radius:
            path = rounded(x, y, w, h, radius)
            GdipFillPath(self.g, brush, path)
            GdipDeletePath(path)
        else:
            GdipFillRectangle(self.g, brush, x, y, w, h)
        GdipDeleteBrush(brush)

    def line(self, pts, rgb, width=1.):
        pen = made(GdipCreatePen1, argb(rgb), width, 0)       # the width in the panel's points
        GdipSetPenLineJoin(pen, 2)                            # round
        GdipDrawLines(self.g, pen, (PointF * len(pts))(*[PointF(x, y) for x, y in pts]), len(pts))
        GdipDeletePen(pen)

    def text(self, x, y, s, size, rgb, mono=False, bold=False, right=False):
        """Text with its top at y; with right, ending at x. Returns its width."""
        w = width(s, size, mono, bold)
        if s:
            brush = made(GdipCreateSolidFill, argb(rgb))
            GdipDrawString(self.g, s, -1, font(size, mono, bold), ctypes.byref(RectF(x - w if right else x, y, 0, 0)), FORMAT, brush)
            GdipDeleteBrush(brush)
        return w


class Picture:
    """A camera picture (h x w x 3, RGB, its first row the top) shown w x h points."""

    def __init__(self, rgb, w, h):
        self.w, self.h = w, h
        self.ph, self.pw = rgb.shape[:2]
        self.pixels = np.empty((self.ph, self.pw, 4), np.uint8)       # blue green red alpha, solid
        self.pixels[..., 0], self.pixels[..., 1], self.pixels[..., 2], self.pixels[..., 3] = rgb[..., 2], rgb[..., 1], rgb[..., 0], 255
        self.image = ctypes.cast(self.pixels.ctypes.data, P)


# ---- the panels' windows ----
def sheet_proc(hwnd, msg, wp, lp):
    """A panel's window: it never takes the keyboard, and its mouse is the viewer's. A press, a release or a wheel
    turn on it is given to the viewer's window procedure as if it had landed on the viewer's window at that point:
    the filters (the Glass's regions among them) see it first, GLFW gets what they leave."""
    if msg == WM_MOUSEACTIVATE:
        return MA_NOACTIVATE
    if msg == WM_MOUSEWHEEL:              # its position is the screen's
        return VIEWER.proc(VIEWER.hwnd, msg, wp, lp)
    if msg in (WM_LBUTTONDOWN, WM_LBUTTONUP, WM_RBUTTONDOWN, WM_RBUTTONUP, WM_MBUTTONDOWN, WM_MBUTTONUP):
        at = lparam(*moved(hwnd, *xy(lp), VIEWER.hwnd))
        if msg in (WM_LBUTTONDOWN, WM_RBUTTONDOWN, WM_MBUTTONDOWN):
            SetForegroundWindow(VIEWER.hwnd)          # this window cannot be the active one: the viewer's keeps the keyboard
            VIEWER.proc(VIEWER.hwnd, WM_MOUSEMOVE, wp, at)       # the viewer has not seen the pointer come here
        return VIEWER.proc(VIEWER.hwnd, msg, wp, at)
    return DefWindowProcW(hwnd, msg, wp, lp)


class Sheet:
    """A layered window that shows one picture with its own transparency, owned by `owner` (viewer's thread only):
    a panel of the Glass, unless another window class and procedure are given."""

    def __init__(self, owner, name="BeniHudPanel", proc=sheet_proc):
        self.owner = owner
        self.hwnd = CreateWindowExW(WS_EX_LAYERED | WS_EX_NOACTIVATE | WS_EX_TOOLWINDOW, window_class(name, proc), "",
                                    WS_POPUP, 0, 0, 1, 1, owner, None, INSTANCE, None)
        self.dc = CreateCompatibleDC(None)
        self.dib = self.bits = self.shows = None
        self.size, self.at, self.up = None, None, False

    def put(self, panel, x, y, w, h):
        """Show panel's picture w x h pixels with its top left at screen pixel (x, y)."""
        if (w, h) != self.size:
            bits = P()
            head = BITMAPINFOHEADER(ctypes.sizeof(BITMAPINFOHEADER), w, -h, 1, 32, 0, 0, 0, 0, 0, 0)        # first row the top
            dib = CreateDIBSection(None, ctypes.byref(head), 0, ctypes.byref(bits), None, 0)
            SelectObject(self.dc, dib)
            if self.dib:
                DeleteObject(self.dib)
            self.dib, self.bits, self.size, self.shows = dib, bits, (w, h), None
        if panel.image is not self.shows:
            if (panel.pw, panel.ph) == (w, h):
                ctypes.memmove(self.bits, panel.image, w * h * 4)
            else:                                     # as the window system scales a picture to its place: smoothly
                with GDI:
                    src = made(GdipCreateBitmapFromScan0, panel.pw, panel.ph, panel.pw * 4, PARGB, panel.image)
                    dst = made(GdipCreateBitmapFromScan0, w, h, w * 4, PARGB, self.bits)
                    g, edge = made(GdipGetImageGraphicsContext, dst), made(GdipCreateImageAttributes)
                    GdipSetCompositingMode(g, 1)      # the pixels themselves, not laid over what was there
                    GdipSetInterpolationMode(g, 7)    # high quality bicubic
                    GdipSetPixelOffsetMode(g, 4)
                    GdipSetImageAttributesWrapMode(edge, 3, 0, False)        # past its edge the picture is mirrored, not black
                    GdipDrawImageRectRectI(g, src, 0, 0, w, h, 0, 0, panel.pw, panel.ph, 2, edge, None, None)
                    GdipFlush(g, 1)
                    GdipDisposeImageAttributes(edge)
                    GdipDeleteGraphics(g)
                    GdipDisposeImage(dst)
                    GdipDisposeImage(src)
            self.shows, self.at = panel.image, (x, y)
            UpdateLayeredWindow(self.hwnd, None, ctypes.byref(POINT(x, y)), ctypes.byref(SIZE(w, h)), self.dc, ctypes.byref(POINT(0, 0)),
                                0, ctypes.byref(BLENDFUNCTION(0, 0, 255, 1)), 2)        # source over, each pixel's own alpha
        elif (x, y) != self.at:
            self.at = (x, y)
            SetWindowPos(self.hwnd, None, x, y, 0, 0, SWP_NOSIZE | SWP_NOZORDER | SWP_NOACTIVATE)
        self.show(True)

    def show(self, on):
        if on != self.up:
            self.up = on
            if on:
                # A new window is made in front of every other. Its place is just in front of its owner, which may
                # be behind another application's window: it goes behind whatever is in front of the owner.
                SetWindowPos(self.hwnd, GetWindow(self.owner, 3), 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE | SWP_NOACTIVATE)      # 3: the window before it
            ShowWindow(self.hwnd, SW_SHOWNOACTIVATE if on else SW_HIDE)


def wheel_points(wp):
    """A wheel turn as the points it scrolls, up positive: the system's lines a notch, a line a row of 14 points."""
    lines = wt.UINT()
    SystemParametersInfoW(0x0068, 0, ctypes.byref(lines), 0)          # SPI_GETWHEELSCROLLLINES
    return ctypes.c_short((wp >> 16) & 0xFFFF).value / 120 * lines.value * 14


class Glass:
    """The panels over the viewer's window, each a layered window owned by it. The window system puts them on the
    screen; nothing here runs per screen frame. Its work is done on the viewer's thread."""

    def __init__(self):
        self.lock = threading.Lock()
        self.next, self.queued = None, False
        self.parent = None
        self.sheets, self.placed = {}, {}
        self.hot = []       # [((x, y, w, h) in the window, points from its top left, "click" | "point" | "scroll" | "drag", callback)], viewer's thread only
        self.on_pan = None  # called (viewer's thread) as a right-button drag begins anywhere in the window
        self.on_poke = None # called (viewer's thread) for an Alt + left press, drag and release off the panels (see poke)
        self.panning = self.poking = self.right = self.took = False
        self.dragging = None

    def show(self, items, regions=()):
        """items: name -> (panel, place), place(W, H, w, h) -> the panel's bottom left corner in the window (points,
        from the window's bottom left).
        regions: (item name, (x, y, w, h) from that panel's top left, "click" | "point" | "scroll" | "drag", callback). A
        click on a "click" region calls callback(), on a "point" region callback(x, y) from the region's top left; a
        scroll calls callback(points, up positive); a press, drag and release that start on a "drag" region call
        callback("down" | "move" | "up", x, y), x and y from the region's top left (y past its edges while the pointer
        is). All on the viewer's thread."""
        with self.lock:
            self.next = (items, regions)
            if self.queued:
                return
            self.queued = True
        VIEWER.post(self.put)

    def put(self):
        with self.lock:
            (items, regions), self.queued = self.next, False
        if self.parent is None:
            self.parent = VIEWER.hwnd
            VIEWER.filters.append(self.message)
        self.placed = {}
        if IsIconic(self.parent):        # put away in the taskbar: the window system has hidden its panels with it
            return
        left, top, cw, ch = VIEWER.area()
        k = self.k = VIEWER.dots()
        W, H = cw / k, ch / k
        for name, (panel, place) in items.items():
            sheet = self.sheets.get(name)
            if sheet is None:
                sheet = self.sheets[name] = Sheet(self.parent)
            x, y = place(W, H, panel.w, panel.h)
            y = H - y - panel.h                       # from the window's top
            sheet.put(panel, left + int(round(x * k)), top + int(round(y * k)), int(round(panel.w * k)), int(round(panel.h * k)))
            panel.at = self.placed[name] = (x, y)
        self.hot = [((items[name][0].at[0] + rx, items[name][0].at[1] + ry, rw, rh), kind, call)
                    for name, (rx, ry, rw, rh), kind, call in regions]
        self.shown = items
        for name, sheet in self.sheets.items():
            if name not in items:
                sheet.show(False)

    def follow(self):
        """The viewer's window moved or changed size: its panels go with it."""
        if IsIconic(self.parent) or not self.placed:
            return
        left, top, cw, ch = VIEWER.area()
        k = VIEWER.dots()
        for name, (panel, place) in self.shown.items():
            x, y = place(cw / k, ch / k, panel.w, panel.h)
            self.sheets[name].put(panel, left + int(round(x * k)), top + int(round((ch / k - y - panel.h) * k)),
                                  int(round(panel.w * k)), int(round(panel.h * k)))

    def over(self, pt, kind):
        return next(((call, rect) if kind in ("point", "drag") else call for rect, k, call in self.hot
                     if k == kind and rect[0] <= pt[0] < rect[0] + rect[2] and rect[1] <= pt[1] < rect[1] + rect[3]), None)

    def poke(self, pt, kind):
        """Tell on_poke(kind, x, y, aspect, shift): where the pointer is in the window, 0..1 from its left and from
        its bottom, the window's width over its height, and whether Shift is down."""
        _, _, cw, ch = VIEWER.area()
        self.on_poke(kind, pt[0] * self.k / cw, 1 - pt[1] * self.k / ch, cw / ch, GetKeyState(VK_SHIFT) < 0)

    def drag(self, pt, kind):
        """Tell a "drag" region's callback(kind, x, y): kind down, move or up, from the region's top left."""
        call, rect = self.dragging
        call(kind, pt[0] - rect[0], pt[1] - rect[1])

    def message(self, msg, wp, lp):
        """The viewer's window's messages, before GLFW (and the panels' mouse, see sheet_proc). A click or scroll on
        one of self.hot is taken here; every other mouse event goes on to the viewer unchanged."""
        if msg == WM_WINDOWPOSCHANGED:
            self.follow()
            return None
        if msg == WM_MOUSEWHEEL:
            x, y = moved(None, *xy(lp), self.parent)
            call = self.over((x / self.k, y / self.k), "scroll")
            if call:
                call(wheel_points(wp))
                return 0
            return None
        if msg not in (WM_MOUSEMOVE, WM_LBUTTONDOWN, WM_LBUTTONUP, WM_RBUTTONDOWN):
            return None
        x, y = xy(lp)
        pt = (x / self.k, y / self.k)
        if msg == WM_LBUTTONDOWN:
            call, at, drag = self.over(pt, "click"), self.over(pt, "point"), self.over(pt, "drag")
            self.poking, self.dragging, self.took = False, None, True
            if drag and not call:
                # a press on rows that can be selected: the drag selects them (it does not reach the camera)
                self.dragging = drag
                SetCapture(self.parent)
                self.drag(pt, "down")
            elif not call and not at and GetKeyState(VK_MENU) < 0 and self.on_poke:
                self.poking = True                 # Alt + press off the panels: a hand on the robot, not the camera
                SetCapture(self.parent)
                self.poke(pt, "down")
            elif call:
                call()
            elif at:
                call, rect = at
                call(pt[0] - rect[0], pt[1] - rect[1])      # from the region's top left
            else:
                self.took = False
                return None
            return 0
        if msg == WM_MOUSEMOVE:
            if self.dragging:
                self.drag(pt, "move")
            elif self.poking:
                self.poke(pt, "move")
            else:
                # A right-button drag: the viewer pans its camera with it. on_pan is told once as each such drag begins.
                if wp & MK_RBUTTON and self.right and not self.panning:
                    self.panning = True
                    if self.on_pan:
                        self.on_pan()
                return None
            return 0
        if msg == WM_LBUTTONUP:
            if self.dragging:
                self.drag(pt, "up")
                self.dragging = None
                ReleaseCapture()
            elif self.poking:
                self.poking = False
                self.poke(pt, "up")
                ReleaseCapture()
            elif not self.took:
                return None
            self.took = False                      # the release of a press taken here is not the viewer's either
            return 0
        self.panning, self.right = False, True     # WM_RBUTTONDOWN
        return None
