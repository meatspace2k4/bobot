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

Shell is the console's commands and has no window (it is what the tests exercise); Line is the line typed and its
list; Window is the panel, made by the system the viewer runs on: devconsole_mac.py (AppKit), devconsole_win.py
(Win32)."""
import sys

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


class Line:
    """The console's panel, as far as it is the same on every system: its shell, and the line typed into it with the
    list that drops down under it. The panel itself is the system's (Window: devconsole_mac.py, devconsole_win.py),
    which adds the windows and: say(text, rgb) from any thread, clear(), show(), hide(), line() (the text typed),
    empty() (the line cleared), put(text) (the line set, the caret at its end), focus() (the keyboard to the line),
    relist() / unlist() (the list shown for self.picks / put away). typing(on) is told when the panel takes or gives
    up the keyboard, so the viewer stops reading the keys as driving while a line is typed."""
    PART, PAD, LINE_H, SLIDE = 0.45, 12, 22, 0.14       # of the viewer's height; points; points; seconds to slide
    ROW_H = 16                                          # a row of the list that drops down

    def __init__(self, typing=lambda on: None):
        self.typing = typing
        self.shell = Shell(self.say)
        self.shell.command("clear", "Clear console output.", lambda a: self.clear())
        self.shell.command("toggleconsole", "Show/hide the console.", lambda a: self.toggle())
        self.shell.command("hideconsole", "Hide the console.", lambda a: self.hide())
        self.shell.command("showconsole", "Show the console.", lambda a: self.show())
        self.pending, self.at, self.picks, self.pick, self.typed, self.up = [], None, [], -1, "", False

    def shown(self):
        return self.up

    def toggle(self):
        self.hide() if self.up else self.show()

    # ---- the line ----
    def submit(self):
        line = self.line()
        self.empty()
        self.at, self.typed = None, ""
        self.unlist()
        self.shell.enter(line)

    def changed(self):
        """The line was typed in: list the names that begin with it."""
        self.typed, self.at = self.line(), None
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
            self.focus()


if sys.platform == "darwin":
    import devconsole_mac as system
elif sys.platform == "win32":
    import devconsole_win as system
else:
    raise ImportError(f"devconsole: the console's panel is made for macOS and Windows, not {sys.platform}")


def __getattr__(name):
    if name == "Window":      # looked up when asked for: this module and the system's import each other
        return system.Window
    raise AttributeError(f"module 'devconsole' has no attribute {name!r}")
