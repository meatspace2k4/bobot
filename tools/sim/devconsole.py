"""The viewer's developer console, made after the Source engine's (the window Half-Life 2 and its relatives open
on the ~ key): a "Console" window with the output above, a line to type on and a Submit button below, and the same
manners. Here it is opened and closed with Ctrl+~.

What is reproduced of Source's console (engine cmd.cpp / cvar.cpp, vgui_controls consoledialog.cpp):
  a line entered is echoed as "] line", then run; commands on one line are separated by ';', arguments by spaces,
    "quotes" keep spaces in one argument;
  a name that is neither a command nor a variable:      Unknown command "name"
  a variable's name alone prints it, with a value sets it:   "name" = "value" ( def. "default" )  /  - help text
  help <name>, find <string>, cvarlist [prefix], echo, clear, toggleconsole, hideconsole, showconsole;
  Up / Down go through the lines entered; typing lists the names that begin with what is typed (ten at most) under
    the line, Tab / Shift+Tab or Down / Up go through that list, Enter runs, Esc closes.
The colours and metrics are the classic Source scheme's (sourcescheme.res): the olive frame, darker text panels,
white title, Lucida Console text. They are set from memory of that file, not read from a copy of it.

Shell is the console's commands and has no window (it is what the tests exercise); Window is the AppKit window."""
import shlex

TEXT, INPUT, DEV, WARN = (216, 222, 211), (216, 222, 211), (196, 181, 80), (255, 90, 90)
FRAME, PANEL, DARK, LIGHT, TITLE = (76, 88, 68), (62, 70, 55), (40, 46, 34), (136, 145, 128), (255, 255, 255)
SHOWN = 10          # names listed under the line while typing


class Shell:
    """Commands and variables by name, the lines entered, and what they print.
    command(name, help, run): run(args) -> text, a list of lines, or None. variable(name, default, help, changed):
    kept as a string; changed(value) may return text to print, or raise ValueError(message) to refuse the value."""

    def __init__(self, out):
        self.out = out                      # out(text, rgb): a line for the output
        self.commands, self.variables, self.history = {}, {}, []
        self.command("help", "Find help about a convar/concommand.", self.help)
        self.command("find", "Find concommands with the specified string in their name/help text.", self.find)
        self.command("cvarlist", "Show the list of convars/concommands.", self.cvarlist)
        self.command("echo", "Echo text to console.", lambda a: " ".join(a))

    def command(self, name, text, run):
        self.commands[name] = (text, run)

    def variable(self, name, default, text, changed=None):
        self.variables[name] = {"value": str(default), "default": str(default), "help": text, "changed": changed}

    def names(self):
        return sorted(list(self.commands) + list(self.variables))

    def describe(self, name):
        """A name's description, as Source's ConVar_PrintDescription prints it."""
        if name in self.variables:
            v = self.variables[name]
            return [f'"{name}" = "{v["value"]}" ( def. "{v["default"]}" )', f" - {v['help']}"]
        return [f'"{name}"', f" - {self.commands[name][0]}"]

    def help(self, args):
        if len(args) != 1:
            return "Usage:  help <cvarname>"
        if args[0] not in self.commands and args[0] not in self.variables:
            return f"help:  no cvar or command named {args[0]}"
        return self.describe(args[0])

    def find(self, args):
        if len(args) != 1:
            return "Usage:  find <string>"
        s = args[0].lower()
        texts = {**{n: c[0] for n, c in self.commands.items()}, **{n: v["help"] for n, v in self.variables.items()}}
        return [line for n in self.names() if s in n.lower() or s in texts[n].lower() for line in self.describe(n)]

    def cvarlist(self, args):
        pre = args[0].lower() if args else ""
        rows = [n for n in self.names() if n.lower().startswith(pre)]
        out = ["cvar list", "--------------"]
        for n in rows:
            if n in self.variables:
                out.append(f"{n:<40} : {self.variables[n]['value']:<8} : {self.variables[n]['help']}")
            else:
                out.append(f"{n:<40} : {'cmd':<8} : {self.commands[n][0]}")
        return out + ["--------------", f"{len(rows):3d} " + ("convars/concommands for [" + pre + "]" if pre else "total convars/concommands")]

    def complete(self, typed):
        """The names to list under the line: those that begin with what is typed (its first word), SHOWN at most."""
        word = typed.lstrip()
        if not word or " " in word:
            return []
        return [n for n in self.names() if n.lower().startswith(word.lower())][:SHOWN]

    def enter(self, line):
        """A line from the user: echoed, remembered, run."""
        self.out(f"] {line}", INPUT)
        line = line.strip()
        if not line:
            return
        if not self.history or self.history[-1] != line:
            self.history.append(line)
        for part in split(line):
            self.run(part)

    def run(self, part):
        try:
            words = shlex.split(part)
        except ValueError:                   # an unclosed quote: Source takes the rest of the line as the argument
            words = part.replace('"', " ").split()
        if not words:
            return
        name, args = words[0].lstrip("/"), words[1:]      # /jump is taken as jump
        if name in self.commands:
            try:
                self.say(self.commands[name][1](args))
            except Exception as e:           # a command's own failure is shown, the console stays up
                self.out(f"{name}: {type(e).__name__}: {e}", WARN)
        elif name in self.variables:
            v = self.variables[name]
            if not args:
                self.say(self.describe(name))
                return
            try:
                said = v["changed"](args[0]) if v["changed"] else None
            except ValueError as e:
                self.out(str(e), WARN)
                return
            v["value"] = args[0]
            self.say(said)
        else:
            self.out(f'Unknown command "{name}"', TEXT)

    def say(self, what, rgb=TEXT):
        for line in ([what] if isinstance(what, str) else what or []):
            self.out(line, rgb)


def split(line):
    """A line into its commands at each ';' that is not inside quotes."""
    parts, cur, quoted = [], "", False
    for c in line:
        if c == '"':
            quoted = not quoted
        if c == ";" and not quoted:
            parts.append(cur)
            cur = ""
        else:
            cur += c
    return [p for p in parts + [cur] if p.strip()]


class Window:
    """The console's window, a child of the viewer's. All of it runs on the application's main thread; say() may be
    called from any thread. typing(on) is told when the window takes or gives up the keyboard, so the viewer stops
    reading the keys as driving while a line is typed."""
    W, H, PAD, TITLE_H, ENTRY_H, BUTTON_W = 560, 400, 8, 26, 22, 64

    def __init__(self, typing=lambda on: None):
        self.typing = typing
        self.shell = Shell(self.say)
        self.shell.command("clear", "Clear console output.", lambda a: self.clear())
        self.shell.command("toggleconsole", "Show/hide the console.", lambda a: self.toggle())
        self.shell.command("hideconsole", "Hide the console.", lambda a: self.hide())
        self.shell.command("showconsole", "Show the console.", lambda a: self.show())
        self.win = self.parent = self.text = self.entry = self.list = self.keep = None
        self.pending, self.at, self.picks, self.pick, self.typed = [], None, [], -1, ""

    # ---- output ----
    def say(self, text, rgb=TEXT):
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
                text + "\n", {AppKit.NSFontAttributeName: self.font, AppKit.NSForegroundColorAttributeName: colour(rgb)}))
        self.text.scrollRangeToVisible_((store.length(), 0))

    def clear(self):
        if self.text is not None:
            self.text.setString_("")

    # ---- the window ----
    def build(self):
        import AppKit, objc
        self.parent = next((w for w in AppKit.NSApplication.sharedApplication().windows()
                            if w.isVisible() and str(w.title()).startswith("MuJoCo")), None)
        if self.parent is None:
            return False
        console = self
        self.font = (AppKit.NSFont.fontWithName_size_("Lucida Console", 10) or AppKit.NSFont.fontWithName_size_("Monaco", 10)
                     or AppKit.NSFont.userFixedPitchFontOfSize_(10))
        ui = AppKit.NSFont.fontWithName_size_("Tahoma", 11) or AppKit.NSFont.systemFontOfSize_(11)
        bold = AppKit.NSFont.fontWithName_size_("Tahoma-Bold", 11) or AppKit.NSFont.boldSystemFontOfSize_(11)
        global _Panel, _Frame, _Keys
        try:
            _Panel
        except NameError:
            class _Panel(AppKit.NSPanel):                    # a borderless window does not take the keyboard unless it says so
                def canBecomeKeyWindow(self):
                    return True

            class _Frame(AppKit.NSView):                     # the frame: title bar, bevels, the x, the Submit button
                def isFlipped(self):
                    return True

                def drawRect_(self, rect):
                    b = self.bounds()
                    W, H, c = b.size.width, b.size.height, self.console
                    fill(FRAME, b)
                    bevel(b, LIGHT, DARK)
                    AppKit.NSAttributedString.alloc().initWithString_attributes_(
                        "Console", {AppKit.NSFontAttributeName: bold, AppKit.NSForegroundColorAttributeName: colour(TITLE)}).drawAtPoint_((c.PAD + 2, 6))
                    AppKit.NSAttributedString.alloc().initWithString_attributes_(
                        "x", {AppKit.NSFontAttributeName: bold, AppKit.NSForegroundColorAttributeName: colour(TITLE)}).drawAtPoint_((W - c.PAD - 10, 5))
                    for view in (c.scroll, c.entry):         # sunken edges round the two text panels
                        f = view.frame()
                        bevel(AppKit.NSInsetRect(f, -1, -1), DARK, LIGHT)
                    r = c.button_rect()
                    bevel(r, LIGHT, DARK)
                    s = AppKit.NSAttributedString.alloc().initWithString_attributes_(
                        "Submit", {AppKit.NSFontAttributeName: ui, AppKit.NSForegroundColorAttributeName: colour(TITLE)})
                    s.drawAtPoint_((r.origin.x + (r.size.width - s.size().width) / 2, r.origin.y + (r.size.height - s.size().height) / 2))

                def acceptsFirstMouse_(self, e):
                    return True

                def mouseDown_(self, e):
                    p = self.convertPoint_fromView_(e.locationInWindow(), None)
                    c = self.console
                    if p.y < c.TITLE_H and p.x > self.bounds().size.width - c.PAD - 18:
                        c.hide()
                    elif AppKit.NSPointInRect(p, c.button_rect()):
                        c.submit()
                    elif p.y < c.TITLE_H:
                        self.window().performWindowDragWithEvent_(e)       # the title bar moves the window

            class _Keys(AppKit.NSObject):                    # the line's keys, and the window's hold on the keyboard
                def control_textView_doCommandBySelector_(self, control, view, sel):
                    c, name = self.console, str(sel)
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
        pf = self.parent.frame()
        frame = AppKit.NSMakeRect(pf.origin.x + 40, pf.origin.y + pf.size.height - self.H - 70, self.W, self.H)
        self.win = _Panel.alloc().initWithContentRect_styleMask_backing_defer_(
            frame, AppKit.NSWindowStyleMaskBorderless, AppKit.NSBackingStoreBuffered, False)
        self.win.setReleasedWhenClosed_(False)
        self.win.setHasShadow_(True)
        root = _Frame.alloc().initWithFrame_(((0, 0), (self.W, self.H)))
        root.console = self
        self.win.setContentView_(root)
        inner = self.W - 2 * self.PAD
        out_h = self.H - self.TITLE_H - self.ENTRY_H - 3 * self.PAD
        self.scroll = AppKit.NSScrollView.alloc().initWithFrame_(((self.PAD, self.TITLE_H), (inner, out_h)))
        self.scroll.setHasVerticalScroller_(True)
        self.scroll.setDrawsBackground_(True)
        self.scroll.setBackgroundColor_(colour(PANEL))
        self.text = AppKit.NSTextView.alloc().initWithFrame_(((0, 0), (inner, out_h)))
        self.text.setEditable_(False)
        self.text.setDrawsBackground_(False)
        self.text.setTextContainerInset_((3, 3))
        self.scroll.setDocumentView_(self.text)
        root.addSubview_(self.scroll)
        self.entry = AppKit.NSTextField.alloc().initWithFrame_(
            ((self.PAD, self.H - self.PAD - self.ENTRY_H), (inner - self.BUTTON_W - self.PAD, self.ENTRY_H)))
        self.entry.setBezeled_(False)
        self.entry.setDrawsBackground_(True)
        self.entry.setBackgroundColor_(colour(PANEL))
        self.entry.setTextColor_(colour(INPUT))
        self.entry.setFont_(self.font)
        self.entry.setFocusRingType_(AppKit.NSFocusRingTypeNone)
        self.keep = _Keys.alloc().init()
        self.keep.console = self
        self.entry.setDelegate_(self.keep)
        self.win.setDelegate_(self.keep)
        root.addSubview_(self.entry)
        # the names listed under the line: a window of its own, since the list hangs below the console's frame
        self.list = AppKit.NSPanel.alloc().initWithContentRect_styleMask_backing_defer_(
            ((0, 0), (10, 10)), AppKit.NSWindowStyleMaskBorderless, AppKit.NSBackingStoreBuffered, False)
        self.list.setReleasedWhenClosed_(False)
        self.list.setIgnoresMouseEvents_(True)
        self.list.setBackgroundColor_(colour(PANEL))
        self.list_text = AppKit.NSTextField.labelWithString_("")
        self.list_text.setFont_(self.font)
        self.list.contentView().addSubview_(self.list_text)
        self.flush()
        return True

    def button_rect(self):
        import AppKit
        return AppKit.NSMakeRect(self.W - self.PAD - self.BUTTON_W, self.H - self.PAD - self.ENTRY_H, self.BUTTON_W, self.ENTRY_H)

    def shown(self):
        return self.win is not None and self.win.isVisible()

    def show(self):
        if self.win is None and not self.build():
            return
        if not self.shown():
            self.parent.addChildWindow_ordered_(self.win, 1)        # NSWindowAbove
        self.win.makeKeyAndOrderFront_(None)
        self.win.makeFirstResponder_(self.entry)

    def hide(self):
        if self.shown():
            self.unlist()
            self.parent.removeChildWindow_(self.win)
            self.win.orderOut_(None)
            self.parent.makeKeyWindow()
            self.typing(False)

    def toggle(self):
        self.hide() if self.shown() else self.show()

    # ---- the line ----
    def submit(self):
        line = str(self.entry.stringValue())
        self.entry.setStringValue_("")
        self.at, self.typed = None, ""
        self.unlist()
        self.shell.enter(line)

    def changed(self):
        """The line was typed in: list the names that begin with it."""
        self.typed, self.at = str(self.entry.stringValue()), None
        self.picks, self.pick = self.shell.complete(self.typed), -1
        self.relist()

    def step(self, by, history):
        """Tab / Shift+Tab (and Down / Up while names are listed) go through the listed names; Up / Down otherwise
        go through the lines entered before."""
        if self.picks:
            self.pick = (self.pick + by) % len(self.picks) if self.pick >= 0 or by > 0 else len(self.picks) - 1
            self.put(self.picks[self.pick] + " ")
            self.relist()
        elif history and self.shell.history:
            h = self.shell.history
            self.at = max(0, (len(h) if self.at is None else self.at) + by)
            self.put(h[self.at] if self.at < len(h) else "")
            if self.at >= len(h):
                self.at = None

    def put(self, s):
        self.entry.setStringValue_(s)
        editor = self.entry.currentEditor()
        if editor is not None:
            editor.setSelectedRange_((len(s), 0))

    def relist(self):
        import AppKit
        if not self.picks or self.win is None:
            return self.unlist()
        text = AppKit.NSMutableAttributedString.alloc().init()
        for i, n in enumerate(self.picks):
            text.appendAttributedString_(AppKit.NSAttributedString.alloc().initWithString_attributes_(
                n + ("\n" if i < len(self.picks) - 1 else ""),
                {AppKit.NSFontAttributeName: self.font, AppKit.NSForegroundColorAttributeName: colour(TITLE if i == self.pick else TEXT)}))
        self.list_text.setAttributedStringValue_(text)
        size = text.size()
        w, h = max(160, size.width + 12), size.height + 8
        self.list_text.setFrame_(((6, 4), (w - 12, size.height)))
        f = self.win.frame()
        self.list.setFrame_display_(((f.origin.x + self.PAD, f.origin.y - h + self.PAD - 2), (w, h)), True)
        if self.list.parentWindow() is None:
            self.win.addChildWindow_ordered_(self.list, 1)

    def unlist(self):
        self.picks, self.pick = [], -1
        if self.list is not None and self.list.parentWindow() is not None:
            self.win.removeChildWindow_(self.list)
            self.list.orderOut_(None)


def colour(rgb):
    import AppKit
    return AppKit.NSColor.colorWithSRGBRed_green_blue_alpha_(rgb[0] / 255, rgb[1] / 255, rgb[2] / 255, 1.)


def fill(rgb, rect):
    import AppKit
    colour(rgb).setFill()
    AppKit.NSBezierPath.fillRect_(rect)


def bevel(rect, top_left, bottom_right):
    """A one-point edge in a flipped view: top and left in one colour, bottom and right in the other (raised when the
    first is the lighter, sunken when it is the darker)."""
    import AppKit
    x, y, w, h = rect.origin.x, rect.origin.y, rect.size.width, rect.size.height
    fill(top_left, AppKit.NSMakeRect(x, y, w, 1))
    fill(top_left, AppKit.NSMakeRect(x, y, 1, h))
    fill(bottom_right, AppKit.NSMakeRect(x, y + h - 1, w, 1))
    fill(bottom_right, AppKit.NSMakeRect(x + w - 1, y, 1, h))
