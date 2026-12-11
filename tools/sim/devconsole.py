"""The viewer's developer console: a panel that drops down from the top edge of the viewer's window, for
debugging, opened and put away with Ctrl+~. It behaves as the Source engine's console does and looks like the rest
of the viewer's glass HUD (hud.py: the dark see-through panel, its fonts and colours).

What is kept of Source's console (engine cmd.cpp / cvar.cpp, vgui_controls consoledialog.cpp):
  a line entered is echoed as "] line", then run;
  the line is read as Source reads it (split(), tokenize(): Cbuf_Execute and CCommand::Tokenize): commands on one
    line are separated by ';' outside quotes; arguments by white space; "quotes" make one argument of what is
    between them, with no escapes; // begins a comment; each of { } ( ) ' : is an argument by itself (which is why
    Source prints  echo a:b  as  a : b); 64 arguments and 512 characters at most;
  a command may be written with a leading slash (/jump): that is this console's addition, not Source's;
  a name that is neither a command nor a variable:      Unknown command "name"
  a variable's name alone prints it, with a value sets it:   "name" = "value" ( def. "default" )  /  - help text
  help <name>, find <string>, cvarlist [prefix], echo, clear, toggleconsole, hideconsole, showconsole;
  Up / Down go through the lines entered;
  while a line is typed a list drops down under it with what it could become: the commands and variables that
    begin with the word typed, and after a command's name the arguments it takes (a variable: its value). Tab /
    Shift+Tab or Down / Up move through the list, a click picks from it, Enter runs, Esc puts the console away.

Shell is the console's commands and has no window (it is what the tests exercise); Window is the AppKit panel."""
import hud

TEXT, INPUT, WARN = hud.DIM, hud.INK, hud.AMBER      # what a command prints; the echoed line; a refusal or failure
SHOWN = 10          # names listed under the line while typing
KEPT = 2000         # lines of output kept; older ones are dropped
BREAKS = "{}()':"   # CCommand's default break set: each is a token by itself
MAX_ARGS, MAX_LENGTH = 64, 512      # CCommand::COMMAND_MAX_ARGC, COMMAND_MAX_LENGTH


def tokenize(text):
    """A command's arguments as Source's CCommand::Tokenize gives them (tier1/commandbuffer and COM_Parse's rules).
    None if the command is too long or has too many arguments, as Source refuses those."""
    if len(text) >= MAX_LENGTH:
        return None
    args, i, n = [], 0, len(text)
    while True:
        while i < n and text[i] <= " ":          # white space: anything up to the space character
            i += 1
        if i >= n or text.startswith("//", i):   # the end, or a comment to the end
            return args
        if text[i] == '"':                       # a quoted argument: to the next quote, or the end; no escapes
            j = text.find('"', i + 1)
            j = n if j < 0 else j
            args.append(text[i + 1:j])
            i = j + 1
        elif text[i] in BREAKS:
            args.append(text[i])
            i += 1
        else:                                    # a word: to white space, a break character or a quote
            j = i
            while j < n and text[j] > " " and text[j] not in BREAKS and text[j] != '"' and not text.startswith("//", j):
                j += 1
            args.append(text[i:j])
            i = j
        if len(args) > MAX_ARGS:
            return None


class Shell:
    """Commands and variables by name, the lines entered, and what they print.
    command(name, help, run, args): run(args) -> text, a list of lines, or None; args() -> the words its first
    argument can be, for the list that drops down while it is typed. variable(name, default, help, changed):
    kept as a string; changed(value) may return text to print, or raise ValueError(message) to refuse the value."""

    def __init__(self, out):
        self.out = out                      # out(text, rgb): a line for the output
        self.commands, self.variables, self.history, self.arguments = {}, {}, [], {}
        self.command("help", "Find help about a convar/concommand.", self.help, self.names)
        self.command("find", "Find concommands with the specified string in their name/help text.", self.find)
        self.command("cvarlist", "Show the list of convars/concommands.", self.cvarlist)
        self.command("echo", "Echo text to console.", lambda a: " ".join(a))

    def command(self, name, text, run, args=None):
        self.commands[name] = (text, run)
        if args:
            self.arguments[name] = args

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
        """What the line typed so far could become, SHOWN at most, each a whole line: while its first word is typed,
        the names that begin with it; after a command's name, that command with each first argument that begins
        with what follows; after a variable's name, the variable with its value. Nothing once a second argument has
        begun, or after a ';'."""
        slash = "/" if typed.lstrip().startswith("/") and not typed.lstrip().startswith("//") else ""
        word = typed.lstrip()[len(slash):]
        if not word or ";" in word:
            return []
        low = word.lower()
        if " " not in word:
            return [slash + n for n in self.names() if n.lower().startswith(low)][:SHOWN]
        name, _, rest = word.partition(" ")
        rest = rest.lstrip()
        if " " in rest:
            return []
        if name in self.variables:
            value = self.variables[name]["value"]
            return [f"{slash}{name} {value}"] if value.startswith(rest) and value != rest else []
        options = self.arguments[name]() if name in self.arguments else []
        return [f"{slash}{name} {o}" for o in options if o.lower().startswith(rest.lower()) and o != rest][:SHOWN]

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
        if part.lstrip().startswith("/") and not part.lstrip().startswith("//"):
            part = part.lstrip()[1:]         # /jump is taken as jump
        words = tokenize(part)
        if words is None:
            self.out("CCommand::Tokenize: Encountered command which overflows the tokenizer buffer.. Skipping!", WARN)
            return
        if not words:
            return
        name, args = words[0], words[1:]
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
    """The console's panel: a see-through child window across the top of the viewer's, which slides down when it is
    shown and back up when it is put away. All of it runs on the application's main thread; say() may be called from
    any thread. typing(on) is told when the panel takes or gives up the keyboard, so the viewer stops reading the
    keys as driving while a line is typed."""
    PART, PAD, LINE_H, SLIDE = 0.45, 12, 22, 0.14       # of the viewer's height; points; points; seconds to slide
    ROW_H = 16                                          # a row of the list that drops down

    def __init__(self, typing=lambda on: None):
        self.typing = typing
        self.shell = Shell(self.say)
        self.shell.command("clear", "Clear console output.", lambda a: self.clear())
        self.shell.command("toggleconsole", "Show/hide the console.", lambda a: self.toggle())
        self.shell.command("hideconsole", "Hide the console.", lambda a: self.hide())
        self.shell.command("showconsole", "Show the console.", lambda a: self.show())
        self.win = self.parent = self.text = self.entry = self.list = self.keep = self.box = None
        self.pending, self.at, self.picks, self.pick, self.typed, self.up = [], None, [], -1, "", False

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
                text + "\n", {AppKit.NSFontAttributeName: self.font, AppKit.NSForegroundColorAttributeName: hud.colour(rgb)}))
        over = str(store.string()).count("\n") - KEPT       # the output keeps its newest lines, as the tabs do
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
        self.font = hud.font(11, mono=True)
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
                    hud.colour(hud.PANEL, 0.9).setFill()     # a little more solid than the HUD's cards: it is read, not glanced at
                    AppKit.NSBezierPath.bezierPathWithRoundedRect_xRadius_yRadius_(
                        ((0, 0), (b.size.width, b.size.height + 8)), 8, 8).fill()       # the top corners are off the edge
                    y = c.PAD + c.LINE_H + 6.5
                    hud.colour(hud.RULE).setStroke()
                    AppKit.NSBezierPath.strokeLineFromPoint_toPoint_((c.PAD, y), (b.size.width - c.PAD, y))
                    hud.string("]", 11, hud.DIM, mono=True).drawAtPoint_((c.PAD, c.PAD + 7))

            class _List(AppKit.NSView):                      # the list that drops down under the line
                def isFlipped(self):
                    return True

                def acceptsFirstMouse_(self, e):
                    return True

                def drawRect_(self, rect):
                    c, b = self.console, self.bounds()
                    hud.colour(hud.PANEL, 0.94).setFill()
                    AppKit.NSBezierPath.bezierPathWithRoundedRect_xRadius_yRadius_(b, 6, 6).fill()
                    for i, line in enumerate(c.picks):
                        y = 4 + i * c.ROW_H
                        if i == c.pick:
                            hud.colour((36, 58, 96)).setFill()           # the HUD's mark for the chosen one
                            AppKit.NSBezierPath.bezierPathWithRoundedRect_xRadius_yRadius_(
                                ((3, y), (b.size.width - 6, c.ROW_H)), 4, 4).fill()
                        hud.string(line, 11, hud.INK if i == c.pick else hud.DIM, mono=True).drawAtPoint_((8, y + 1))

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
        self.entry.setTextColor_(hud.colour(INPUT))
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

    def shown(self):
        return self.up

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

    def toggle(self):
        self.hide() if self.up else self.show()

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
        """Tab / Shift+Tab (and Down / Up while the list is down) move through the list; Up / Down otherwise go
        through the lines entered before."""
        if self.picks:
            # one line in the list: take it, and the list is made again for what follows (a command's arguments);
            # several: move the mark through them
            self.choose((self.pick + by) % len(self.picks) if self.pick >= 0 or by > 0 else len(self.picks) - 1,
                        keep=len(self.picks) > 1)
        elif history and self.shell.history:
            h = self.shell.history
            self.at = max(0, (len(h) if self.at is None else self.at) + by)
            self.put(h[self.at] if self.at < len(h) else "")
            if self.at >= len(h):
                self.at = None

    def choose(self, i, keep=False):
        """Put the list's i-th line on the line. keep: the list stays down with it marked (stepping through with
        Tab); otherwise (a click) the list is made again for the line as it now is."""
        self.pick = i
        line = self.picks[i]
        self.put(line + ("" if " " in line.strip() else " "))        # a bare name: ready for its argument
        if keep:
            self.relist()
        else:
            self.changed()
            self.win.makeFirstResponder_(self.entry)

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
