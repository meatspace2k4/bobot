#!/usr/bin/env python3
"""Beni sim: the bench sim driven by replay scenes from captures, scripted sources and the live twin.

  (none)  normal view: HUD, head-camera inset, history chart, scene tabs, follow camera
  --dev   debugger view: MuJoCo's stock viewer with its panels (for debugging only)

Each capture's stick timeline (topic_trace.py *.sticks.csv) is a collection; each burst of stick
activity is a scene. "Box tour" drives to each box in clockwise order through the same stick channels.
With --beni-firmware it opens on Ego (beni_motion.py): Beni's own Ego mode and motions; Cmd+K then a letter asks
for a motion (the line at the top lists them).
Keys: F5 reset the scene, F6/F7 scene, F8/F9 collection, F10 camera: body follow / head follow / through the head camera,
in the live collection F6/F7 switch watch / drive (drive: arrow keys drive the real Beni through the sim); everything else is MuJoCo's viewer (Tab panels, Space pause, ...).

usage: mjpython beni_view.py --open-beni PATH --traces DIR [--dev]
"""
import argparse, base64, bisect, collections, csv, glob, itertools, json, math, os, re, socket, struct, sys, threading, time, unicodedata

import mujoco

# --render-scale: below 1 the viewer renders at 1x pixels on a Retina screen (half each way); set by main().
RENDER_SCALE = 1.0
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from beni_sim import Sim, DT, DECIMATION, use_scene
from twin_view import TwinSource
from beni_firmware import FirmwareSource, BoardSource
import devconsole
import hud
import netdecode

STEP = DT * DECIMATION
NEUTRAL = [1000, 1000, 1000, 2015, 32, 546]
ACTION_NAMES = {1: "JUMP", 2: "FLIP FORWARD", 4: "FLIP BACK", 6: "FLIP LEFT", 8: "FLIP RIGHT"}
STRIP = 300
TYPING = [False]      # the developer console has the keyboard: the keys are text, not driving


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def heading(d):
    w, x, y, z = d.qpos[3:7]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class CaptureSource:
    def __init__(self, name, rows, where=""):
        self.name, self.rows, self.where = name, rows, where
        self.duration = rows[-1][0] - rows[0][0]

    def start(self, sim):
        self.t, self.j = 0., 0

    def sticks(self, sim):
        t0 = self.rows[0][0]
        while self.j + 1 < len(self.rows) and self.rows[self.j + 1][0] - t0 <= self.t:
            self.j += 1
        self.t += STEP
        return self.rows[self.j][1]

    def done(self):
        return self.t >= self.duration

    def status(self):
        return f"{self.where}  {min(self.t, self.duration):5.1f} / {self.duration:.0f} s"


class BoxTour:
    name = "Box tour"
    STICK_MAX = 0.6  # fraction of full stick

    def __init__(self, boxes):
        self.boxes = boxes  # [(x, y, half-size)]

    def start(self, sim):
        p, h = sim.d.qpos[0:2], heading(sim.d)
        # Clockwise sweep from the current heading, measured around the robot.
        key = lambda b: (h - math.atan2(b[1] - p[1], b[0] - p[0])) % (2 * math.pi)
        self.order = sorted(self.boxes, key=key)
        self.i, self.hold, self.t = 0, 0., 0.
        self.dist = 0.

    def target(self):
        return self.order[self.i] if self.i < len(self.order) else None

    def sticks(self, sim):
        self.t += STEP
        tgt = self.target()
        if tgt is None:
            return NEUTRAL
        d = sim.d
        dx, dy = tgt[0] - d.qpos[0], tgt[1] - d.qpos[1]
        self.dist = math.hypot(dx, dy)
        stop = tgt[2] + 0.25
        if self.hold > 0:
            self.hold -= STEP
            if self.hold <= 0:
                self.i += 1
            return NEUTRAL
        if self.dist <= stop:
            self.hold = 1.0
            return NEUTRAL
        err = wrap(math.atan2(dy, dx) - heading(d))
        turn = max(-1., min(1., 1.8 * err)) * self.STICK_MAX
        fwd = 0. if abs(err) > 0.6 else max(0., min(self.STICK_MAX, 0.6 * (self.dist - stop) + 0.1)) * math.cos(err)
        ch = list(NEUTRAL)
        ch[0] = int(round(1000 + fwd * 999))
        ch[1] = int(round(1000 - turn * 999))  # ch1 = 1 is full left
        return ch

    def done(self):
        return self.target() is None

    def status(self):
        if self.done():
            return f"all {len(self.order)} boxes visited  {self.t:.0f} s"
        return f"box {self.i + 1}/{len(self.order)}  {self.dist:.2f} m"


class KeyboardSource:
    """Arrow keys -> left stick: Up/Down throttle (ch0), Left/Right turn (ch1). Keys are read as held
    keys (macOS key state) and only while this window is in front. Values ramp: a tap nudges, a hold
    reaches full stick. Stand-in for the controller; analog input comes later."""
    name = "keyboard"
    RISE, FALL = 2.5, 6.0  # stick units per second
    UP, DOWN, LEFT, RIGHT, SPACE = 126, 125, 123, 124, 49  # macOS virtual key codes

    def __init__(self):
        import Quartz, AppKit
        self._Q, self._ws, self._pid = Quartz, AppKit.NSWorkspace.sharedWorkspace(), os.getpid()
        self.front, self._front_t = False, 0.

    def start(self, sim):
        self.thr = self.yaw = 0.
        self.t = 0.
        self.space_was, self.pulse_until = False, -1.

    def _window_in_front(self):
        """True when the front ordinary window on the screen is this process's (the window server's own order)."""
        Q = self._Q
        for w in Q.CGWindowListCopyWindowInfo(Q.kCGWindowListOptionOnScreenOnly | Q.kCGWindowListExcludeDesktopElements, 0) or []:
            if w.get("kCGWindowLayer") == 0:
                return w.get("kCGWindowOwnerPID") == self._pid
        return False

    def _held(self, code):
        return bool(self._Q.CGEventSourceKeyState(self._Q.kCGEventSourceStateCombinedSessionState, code))

    def _ramp(self, v, target):
        rate = self.RISE if target and (v == 0 or (v > 0) == (target > 0)) else self.FALL
        step = rate * STEP
        return min(target, v + step) if target > v else max(target, v - step)

    def sticks(self, sim):
        self.t += STEP
        # Who has the keyboard is asked of the window server, by the wall clock, and only while a key is down.
        # NSWorkspace.frontmostApplication() on this thread kept answering "this viewer" after the user had gone
        # to another app, so every Space typed there was a jump: 390 "ch4 JUMP" in one session's log, 1 to 4 a
        # second while the user typed (2026-12-11), each one md_sys's MOTION_JUMP and Ego leaving on manual_input.
        down = any(self._held(c) for c in (self.UP, self.DOWN, self.LEFT, self.RIGHT, self.SPACE))
        now = time.monotonic()
        if not down:
            self.front = False
        elif now - self._front_t > 0.05:
            self._front_t = now
            self.front = self._window_in_front()
        if TYPING[0]:
            self.front = False          # a line is being typed in the console: Space and the arrows are its own
        tt = ty = 0.
        if self.front:
            tt = float(self._held(self.UP)) - float(self._held(self.DOWN))
            ty = float(self._held(self.RIGHT)) - float(self._held(self.LEFT))
        self.thr, self.yaw = self._ramp(self.thr, tt), self._ramp(self.yaw, ty)
        space = self.front and self._held(self.SPACE)
        if space and not self.space_was:  # Space: jump, as the app's ~190 ms ch4 pulse
            self.pulse_until = self.t + 0.19
        self.space_was = space
        ch = list(NEUTRAL)
        if self.t < self.pulse_until:
            ch[4] = 32 | (1 << 6)
        ch[0] = int(round(1000 + self.thr * 999))
        ch[1] = int(round(1000 + self.yaw * 999))  # ch1 1999 = full right
        return ch

    def done(self):
        return False

    def status(self):
        return f"arrows  thr {self.thr:+.2f}  yaw {self.yaw:+.2f}" + ("" if self.front else "  (click the window)")


class EgoSource:
    """Beni's Ego mode from its firmware (beni_motion.Ego): at rest it gazes at a person it sees, searches when the
    person is lost, plays an idle motion after 40 s and plays the firmware's motions asked for; the arrow keys drive
    it as in manual (a stick moved stops Ego's motion). Motions are asked for with Cmd+K and a letter (KEYS)."""
    name = "ego"
    KEYS = {"n": 103, "h": 202, "j": 102, "u": 203, "d": 101, "p": 201, "c": 204, "z": 206, "m": 310,
            "l": 105, "r": 104, "f": 306, "b": 307, "s": 301, "i": 0}

    def __init__(self, sim, fw_root):
        from beni_motion import Ego
        self.kb, self.ego = KeyboardSource(), Ego(sim, fw_root)

    def start(self, sim):
        self.kb.start(sim)

    def sticks(self, sim):
        return self.kb.sticks(sim)

    def speeds(self, ch, n, a):
        return n(ch[0]) * a.vx_max, -n(ch[1]) * a.wz_max

    def done(self):
        return False

    def status(self):
        keys = "Cmd+K  K knock over  N nod  H no  J jump  D dance  P happy  C curious  Z dizzy  M rhythm  F B L R flips  I idle  E Ego on/off"
        return f"{self.ego.status()}    {keys}"


class PostureSource:
    """Sim-only posture scene: Beni sits (motors fold the legs) or stands (policy), sticks neutral."""

    def __init__(self, sit):
        self.sit = sit
        self.name = "sit" if sit else "stand"

    def start(self, sim):
        self.t = 0.
        self.fresh = not sim.sit and not getattr(sim, "_sat", False)

    def sticks(self, sim):
        self.t += STEP
        # the sit command reaches a standing Beni: after a reset the policy stands it for a second first
        sim.sit = self.sit and (self.t > 1.0 or not self.fresh)
        return list(NEUTRAL)

    def done(self):
        return False

    def status(self):
        return f"{self.name}  {self.t:4.1f} s"


def active(c):
    return (abs(c[0] - 1000) > 30 or abs(c[1] - 1000) > 30 or abs(c[2] - 1000) > 30
            or (c[3] & 0x3F) != 31 or bool((c[4] >> 6) if c[4] & 32 else 0))


def scene_label(rows):
    kinds = []
    if any(abs(c[0] - 1000) > 30 or abs(c[1] - 1000) > 30 for _, c in rows):
        kinds.append("drive")
    if any(abs(c[2] - 1000) > 30 or (c[3] & 0x3F) != 31 for _, c in rows):
        kinds.append("head")
    acts = []
    for _, c in rows:
        code = (c[4] >> 6) if c[4] & 32 else 0
        nm = ACTION_NAMES.get(code, f"code {code}").lower() if code else None
        if nm and nm not in acts:
            acts.append(nm)
    return "+".join(kinds + acts)


def capture_collections(trace_dir, gap=2.0, lead=1.0, tail=2.0):
    """One collection per capture; one scene per burst of stick activity (bursts closer than
    `gap` s merge), padded with `lead` s before and `tail` s after so each move settles."""
    cols = []
    for path in sorted(glob.glob(os.path.join(trace_dir, "*.sticks.csv"))):
        cap = os.path.basename(path).split(".")[0].replace("beni-", "").replace("rvi-20261112-", "rvi ")
        rows = [(float(r["t"]), [int(r[f"ch{i}"]) for i in range(6)]) for r in csv.DictReader(open(path))]
        spans = []
        for t, c in rows:
            if active(c):
                if spans and t - spans[-1][1] < gap:
                    spans[-1][1] = t
                else:
                    spans.append([t, t])
        scenes = []
        for k, (t0, t1) in enumerate(spans):
            sl = [r for r in rows if t0 - lead <= r[0] <= t1 + tail]
            if len(sl) < 2:
                continue
            off = sl[0][0] - rows[0][0]
            name = f"{k + 1} {scene_label(sl)} {sl[-1][0] - sl[0][0]:.0f}s"
            scenes.append(CaptureSource(name, sl, f"{cap} @ {int(off // 60)}:{int(off % 60):02d}"))
        if scenes:
            cols.append((cap, scenes))
    return cols


def find_boxes(m):
    boxes, geoms = [], []
    for g in range(m.ngeom):
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if nm.startswith("block"):
            boxes.append((m.geom_pos[g][0], m.geom_pos[g][1], m.geom_size[g][0]))
            geoms.append((g, m.geom_rgba[g].copy(), int(m.geom_contype[g]), int(m.geom_conaffinity[g])))
    return boxes, geoms


def show_boxes(m, geoms, on):
    for g, rgba, ct, ca in geoms:
        m.geom_rgba[g] = rgba if on else (0, 0, 0, 0)
        m.geom_contype[g], m.geom_conaffinity[g] = (ct, ca) if on else (0, 0)


# GLFW key codes; F1-F5 and most letters belong to MuJoCo's own viewer.
KEY_F5, KEY_F6, KEY_F7, KEY_F8, KEY_F9, KEY_F10, KEY_F12 = 294, 295, 296, 297, 298, 299, 301


class More(tuple):
    """A row that continues the one before it (a packet's further messages, the rest of a long line): it is in
    that row's group."""


def _rows(t, direction, length, decoded):
    """A packet's rows for a packet tab: (time, direction, length, protocol, what it says). A packet that
    carries several messages gives a row for each; the length is on the first."""
    rows = [(t, direction, str(length) if i == 0 else "", proto, text) for i, (proto, text) in enumerate(decoded)]
    return rows[:1] + [More(r) for r in rows[1:]]


def _parse_wlan(ln, link):
    """A line of x5emu's run/wlan.log (the Wi-Fi model's frame log, x5_lz110.c aic_wlan_log) -> rows:
        TIME DIR KIND LENGTH HEX     DIR: '>' the model to the station (from the X5, shown RX), '<' the station to the
                                     model (TX); KIND: 0 an 802.3 data frame, 1 an 802.11 management frame.
    TX/RX and data/mgmt are read as well. The model's first format, '> kind=K len=N HEX' with no time and the frame cut
    to 48 bytes, is still read (a board started before the format changed writes it): its time is when it was read here."""
    ln = ln.strip()
    m = re.search(r"^(\d\d:\d\d:\d\d(?:\.\d+)?)\s+(TX|RX|<|>)\s+(data|mgmt|0|1)\s+(\d+)\s+((?:[0-9a-fA-F]{2})*)$", ln)
    if m:
        t, dirn, kind, length, hexs = m.groups()
    else:
        m = re.search(r"^([<>]) kind=([01]) len=(\d+) ((?:[0-9a-fA-F]{2})*)$", ln)
        if not m:
            return []
        t, (dirn, kind, length, hexs) = time.strftime("%H:%M:%S"), m.groups()
    dirn = {">": "RX", "<": "TX"}.get(dirn, dirn)
    frame = bytes.fromhex(hexs)
    rows = _rows(t, dirn, length, netdecode.mgmt(frame) if kind in ("mgmt", "1") else netdecode.ethernet(frame, link, dirn))
    if len(frame) < int(length):             # a cut frame: what is decoded is from its start only
        rows = [r[:4] + (f"{r[4]}  (log has its first {len(frame)} B)",) for r in rows]
    return rows


def run_dir():
    """x5emu's run directory, where the emulator's sockets and logs are ($X5_RUN, else the checkout beside bobot)."""
    return os.environ.get("X5_RUN") or os.path.expanduser("~/Developer/beni-re/x5emu/run")


class PacketLog:
    """The rows of one of the bus panel's tabs, newest last, and the place the view is scrolled to. A subclass's
    thread reads its source and add()s rows of (time, direction, length, protocol or source, text).

    Rows are kept in groups, the way the oracle project's tree (~/ov-wt/oracle/oracle/web) keeps rows under a
    heading: a group's first columns (LABEL of them: its time and where it came from) are its label, shown once, on
    the group's first row. While a group's rows scroll through the top of the view its label stays on the top row,
    as a heading of that tree stays at the top until its own rows have gone by and the next heading takes its place.
    A group is a packet with all its messages, or (JOIN) a run of lines with the same label; a line with no label
    of its own belongs to the label before it."""
    CAP = 2000          # lines kept per tab; older ones are dropped
    SOURCE, WAITING, UNIT = "packets", "waiting for packets", "packets"
    LABEL, JOIN = 3, False

    def __init__(self):
        self.rows = collections.deque(maxlen=self.CAP)      # (group number, the group's label, the row's other columns)
        self.lock = threading.Lock()
        self.back = 0       # rows between the newest packet and the bottom of the view; 0 follows new packets
        self.seen = 0       # rows read since the viewer started (the rows kept are the last CAP of them)
        self.group, self.label = 0, ("",) * self.LABEL

    # A tab's source is read only while its tab is the one showing (the viewer calls use() as it draws it): a tab
    # not looked at reads, parses and decodes nothing, and holds no socket. When it is shown again it goes on from
    # where it stopped (a file), or from now (the monitor socket).
    AWAKE = 1.0         # seconds after the last use() for which the source is still read

    def use(self):
        self.used = time.monotonic()

    def awake(self):
        return time.monotonic() - getattr(self, "used", -1e9) < self.AWAKE

    def start(self):
        self.reading = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            if self.awake():
                self.catch_up()
            time.sleep(0.25)

    def catch_up(self):
        """Read what the source has now. Also called for a tab not showing by what asks for its rows (the console's
        tail and grep)."""
        with getattr(self, "reading", threading.Lock()):
            try:
                self.poll()
            except Exception as e:                   # one bad packet must not end the log
                print(f"{self.SOURCE}: {type(e).__name__}: {e}", flush=True)

    def poll(self):
        pass

    def add(self, got, also=None):
        """also: called under the same lock (a subclass's record kept beside the rows)."""
        if not got:
            return
        with self.lock:
            if also:
                also()
            for r in got:
                label = tuple(r[:self.LABEL])
                if not (isinstance(r, More) or (self.JOIN and (label == self.label or not any(label)))):
                    self.group, self.label = self.group + 1, label
                self.rows.append((self.group, self.label, tuple(r[self.LABEL:])))
            self.seen += len(got)
            if self.back:                    # scrolled back: the view stays on the rows it shows
                self.back = min(len(self.rows), self.back + len(got))

    following = property(lambda self: self.back == 0, doc="Whether the view is at the newest row and follows new ones.")

    def viewed(self, start, end):
        """Called by view(), under the lock, with the rows it gives (indices into self.rows)."""

    def last(self, n, has=None):
        """The newest n rows, whole (each with its group's label), oldest first; with `has`, the newest n whose text
        or source contains it (any case)."""
        with self.lock:
            rows = [label + rest for _, label, rest in self.rows]
        if has is not None:
            rows = [r for r in rows if has.lower() in " ".join(r).lower()]
        return rows[-n:] if n > 0 else []

    def scroll(self, rows):
        """Move the view: positive towards older rows. At the newest it follows new ones again."""
        with self.lock:
            self.back = max(0, min(len(self.rows), self.back + rows))

    def view(self, n):
        """The n rows in view and a status line. A row shows its group's label if it is the group's first row in
        view; the others leave those columns empty. So the top row always carries the label of the group there."""
        with self.lock:
            total = len(self.rows)
            self.back = min(self.back, max(0, total - n))
            end = total - self.back
            rows, last = [], None
            for group, label, rest in itertools.islice(self.rows, max(0, end - n), end):
                rows.append((label if group != last else ("",) * self.LABEL) + rest)
                last = group
            self.viewed(max(0, end - n), end)
            where = "live" if not self.back else f"{end} of {total}, scroll down for newer"
            return rows, f"{self.SOURCE}   {max(self.seen, total)} {self.UNIT}   {where}" if total else self.WAITING


class WifiLog(PacketLog):
    """The wifi tab: the frames between the X5's access point and the host-side station, tailed read-only from
    x5emu's run/wlan.log (the Wi-Fi socket itself takes one client, the station)."""
    SOURCE, WAITING = "wifi", "waiting for x5emu's run/wlan.log (the Wi-Fi model's frame log)"

    def __init__(self, run=None):
        super().__init__()
        self.path, self.at, self.link = os.path.join(run or run_dir(), "wlan.log"), None, None

    def poll(self):
        """Read what the file has gained since the last call."""
        try:
            sz = os.path.getsize(self.path)
        except OSError:
            return
        if self.at is None or self.at > sz:      # first read, or the file was started again: from its beginning,
            self.at = 0                          # since later packets are read by what earlier ones declared
            self.link = netdecode.AppLink()
        try:
            with open(self.path, "rb") as f:
                f.seek(self.at)
                data = f.read()
        except OSError:
            return
        text = data.decode("latin1", "replace")
        lines = text.split("\n")
        tail = "" if text.endswith("\n") else lines.pop()        # a partial last line waits for next time
        self.at += len(data) - len(tail.encode("latin1"))
        self.add([p for ln in lines for p in _parse_wlan(ln, self.link)])


# the console's line cleaner, shared with tools/sim/loglines.py (which prints the lines the copy button names)
from loglines import ANSI, CONTROL, KMSG_ESCAPE, kmsg_text, clean
import loglines


def wrap(text, wide):
    """text in pieces that each fit `wide` columns of the fixed-width font; a full-width character (the firmware's
    Chinese messages) takes two."""
    parts, part, used = [], "", 0
    for c in text:
        w = 2 if unicodedata.east_asian_width(c) in "WF" else 1
        if used + w > wide:
            parts.append(part)
            part, used = "", 0
        part, used = part + c, used + w
    return parts + [part] if part or not parts else parts


def text_lines(data):
    """Bytes of terminal output -> its lines. A carriage return ends a line as a line feed does."""
    return data.decode("utf-8", "replace").replace("\r\n", "\n").replace("\r", "\n").split("\n")


def emulator_rows(line, wide=None):
    """One line of the emulator's own output (x5emu run/qemu.out) -> rows (time read, "", "", kind, text) for the
    emulator tab. kind: stall for its timing reports (an interrupt taken late, a slow callback, a blocked hypervisor
    call, the lock held long), model for what a device model says it does not model, else qemu."""
    text = clean(line)
    if not text.strip():
        return []
    kind = ("stall" if re.match(r"^(dma |slow |hv_gic|bql |vcpu )", text) else
            "model" if re.search(r"ZERO-FILL|unmodelled|not modelled|never written", text) else "qemu")
    text = text.strip()
    parts = wrap(text, wide or text_wide())
    rows = [(time.strftime("%H:%M:%S") if i == 0 else "", "", "", kind if i == 0 else "", part) for i, part in enumerate(parts)]
    return rows[:1] + [More(r) for r in rows[1:]]


def text_wide():
    """Characters of a line that fit the text tabs' last column: lines are wrapped to it."""
    return hud.chars(hud.TEXT_AT[3])


def console_rows(line, wide=None):
    """One line of the board's serial console -> rows (time, "", "", from, text) for the console tab. The time is
    the kernel's, in seconds since boot. A line from one of the robot's own programs (its log line has a level and a
    module) is shown as from that program, the rest as from the kernel. A long line continues on further rows."""
    line = clean(line)
    if not line.strip():
        return []
    t, who, text = "", "", line
    m = re.match(r"^\[\s*(\d+\.\d+)\]\s?(.*)$", line)
    if m:
        t, who, text = f"{float(m.group(1)):.3f}", "kernel", m.group(2)
        p = re.match(r"^\S+Z\s+(TRACE|DEBUG|INFO|WARN|ERROR)\s+([\w:]+?):\s(.*)$", text)
        if p:
            level, who, text = p.group(1), p.group(2).split("::")[0], p.group(3)
            if level != "INFO":
                text = f"{level} {text}"
    parts = wrap(text, wide or text_wide())
    rows = [(t if i == 0 else "", "", "", who if i == 0 else "", part) for i, part in enumerate(parts)]
    return rows[:1] + [More(r) for r in rows[1:]]


def link_rows(line, wide=None):
    """One line of a link's log (the sim's board link, or the firmware in the VM) -> rows (time read, "", "", from,
    text) for the firmware bus tab's content. from: the line's leading [tag] (a serial line, a device), if it has one."""
    text = clean(line).strip()
    if not text:
        return []
    who = ""
    m = re.match(r"^\[([\w.:-]{1,12})\]\s*(.*)$", text)
    if m:
        who, text = m.groups()
    parts = wrap(text, wide or text_wide())
    rows = [(time.strftime("%H:%M:%S") if i == 0 else "", "", "", who if i == 0 else "", part) for i, part in enumerate(parts)]
    return rows[:1] + [More(r) for r in rows[1:]]


def robot_commands(console, board_robot):
    """The console's commands for the robot: the handheld remote's keys and sticks, sent in the remote's own report
    on the board's serial line (board_robot's remote model), as Space sends the jump. Nothing here moves the
    simulated body: the firmware gets a remote and decides. What md_sys does with each key is noted in board_robot
    (K_JUMP ... K_MIDK); what the firmware then does is its own."""
    sh, K = console.shell, board_robot

    def send(said, *message):
        return said if K.remote(*message) else "no board link in this scene: there is no remote to send it through"

    def flip(args):
        codes = {"front": 2, "forward": 2, "back": 3, "left": 4, "right": 5}
        if len(args) != 1 or args[0] not in codes:
            return "Usage:  flip <front|back|left|right>"
        return send(f"remote: flip {args[0]} (jump code {codes[args[0]]} for 0.2 s)", "press", codes[args[0]], 0.2)

    def key(bit, name):
        def run(args):
            try:
                ms = float(args[0]) if args else 100.
            except ValueError:
                return f"Usage:  {name} [milliseconds]"
            ms = max(20., min(10000., ms))
            return send(f"remote: {name} key held {ms:.0f} ms", "press", bit, ms / 1000)
        return run

    def move(args):
        try:
            forward, turn = (max(-100, min(100, int(float(x)))) for x in args[:2])
            seconds = max(0.02, min(60., float(args[2]))) if len(args) > 2 else 1.
            if len(args) not in (2, 3):
                raise ValueError
        except ValueError:
            return "Usage:  move <forward -100..100> <turn -100..100> [seconds]"
        return send(f"remote: sticks forward {forward} turn {turn} for {seconds:g} s", "move", turn, forward, seconds)

    def speed(value):
        if value not in ("0", "1", "2", "3"):
            raise ValueError('"speed" is 0, 1, 2 or 3')
        return send(f"remote: speed gear {value}", "level", K.K_SPEED, int(value) << 3)

    sh.command("jump", "Remote: jump in place (the jump code 1; md_sys acts on it once).",
               lambda a: send("remote: jump (jump code 1 for 0.2 s)", "press", 1, 0.2))
    sh.command("flip", "Remote: flip <front|back|left|right> (the jump codes 2 to 5).", flip,
               lambda: ["front", "back", "left", "right"])
    sh.command("stand", "App: the stand request (control word islock 0) over the robot's Wi-Fi, as the phone sends it.",
               lambda a: app_stand())
    sh.command("lock", "Remote: lock key, long press (held 1.2 s): stand/enable, or stow.",
               lambda a: send("remote: lock held 1.2 s (long press)", "press", K.K_LOCK, 1.2))
    sh.command("lock_tap", "Remote: lock key, short press (0.2 s): pause / emergency stop, or resume.",
               lambda a: send("remote: lock tapped (short press)", "press", K.K_LOCK, 0.2))
    sh.command("camera", "Remote: camera key, held [milliseconds] (100 if not given).", key(K.K_CAMERA, "camera"))
    sh.command("game", "Remote: game key, held [milliseconds] (100 if not given).", key(K.K_GAME, "game"))
    sh.command("midk", "Remote: the stick's centre button (md_sys: jump in place).",
               lambda a: send("remote: stick centre button pressed", "press", K.K_MIDK, 0.1))
    def battery(args):
        try:
            ms = float(args[0]) if args else 100.
        except ValueError:
            ms = -1.
        if len(args) > 1 or not 0 < ms <= 20000:
            return "Usage:  battery [milliseconds held, 100 if not given]"
        said = f"battery button held {ms:.0f} ms (the PMU reports a click, or a long press at about 1.7 s and 4.7 s)"
        return said if K.battery_button(ms / 1000.) else "no board link in this scene: there is no PMU to press it on"

    sh.command("battery", "Robot: the battery button, held [milliseconds] (100: a click; 2500: the hold that approves "
               "a Bluetooth pairing; 5000+: the reconnect hold).", battery)
    sh.command("move", "Remote: hold the sticks: move <forward> <turn> [seconds], percent, 1 s if not given.", move)
    sh.command("stop", "Remote: let the sticks go (ends a move).", lambda a: send("remote: sticks released", "stop"))
    sh.variable("speed", 0, "Remote: the speed gear, 0 to 3.", speed)


TABS = {"bus": 0, "monitor": 1, "wifi": 2, "console": 3, "emulator": 4, "blackbox": 5, "faults": 6}


def viewer_commands(console, v):
    """The console's commands for the viewer and for looking into the running system: what the keys and the Beni
    menu do, by name, and the tabs' logs printed and searched from the console. v gives the viewer's parts:
    st (its state), toggle(name), key(code), cols (the collections and their scenes), overlay (or None), source()
    (the scene showing). Commands run on the main thread; what belongs to the sim loop is left for it in st."""
    sh, st = console.shell, v["st"]

    def pick(kind, names, cur, set_to):
        def run(args):
            if not args:
                return [f"{'*' if i == cur() else ' '} {i} {n}" for i, n in enumerate(names())]
            a, ns = args[0], names()
            i = (cur() + 1) % len(ns) if a == "next" else (cur() - 1) % len(ns) if a == "prev" else \
                int(a) if a.isdigit() and int(a) < len(ns) else next((i for i, n in enumerate(ns) if n.lower() == a.lower()), None)
            if i is None:
                return f"Usage:  {kind} [next|prev|<number>|<name>]"
            set_to(i)
            st["pending"] = True
            return f"{kind}: {ns[i]}"
        return run

    def set_scene(i):
        st["cur"] = i

    def set_collection(i):
        st["col"], st["cur"] = i, 0

    def camera(args):
        modes = {"body": "body", "head": "head", "headcam": "head camera", "fixed": "fixed", "free": "free"}
        if not args:
            st["toggle_head"] = True
            return "camera: next"
        if args[0] not in modes:
            return "Usage:  camera [body|head|headcam|fixed|free]"
        st["cam_set"] = modes[args[0]]
        return f"camera: {modes[args[0]]}"

    def tab(args):
        o = v["overlay"]
        if o is None:
            return "this view has no bus panel"
        if not args:
            return [f"{'*' if i == o.bus_tab else ' '} {n}" for n, i in TABS.items()]
        if args[0] not in TABS:
            return "Usage:  tab [" + "|".join(TABS) + "]"
        o.bus_tab, o.next_ui, o.rows_next = TABS[args[0]], 0., 0.
        if o.chose:
            o.chose(o.bus_tab)
        return f"tab: {args[0]}"

    def rows_of(name):
        o = v["overlay"]
        net = o.nets.get(TABS.get(name)) if o is not None else None
        if not hasattr(net, "last"):
            return None
        if hasattr(net, "catch_up"):
            net.catch_up()                   # a tab not showing has not been read: read it now
        return net

    def show(rows):
        return [" ".join(x for x in (f"{r[0]:<13}", f"{r[1]:<2}" if r[1] else "", f"{r[2]:>5}" if r[2] else "", f"{r[3]:<8}", r[4]) if x) for r in rows] or ["(nothing)"]

    def tail(args):
        net = rows_of(args[0]) if args else None
        if net is None or len(args) > 2 or (len(args) == 2 and not args[1].isdigit()):
            return "Usage:  tail <" + "|".join(t for t in TABS if t != "blackbox") + "> [lines]"
        return show(net.last(int(args[1]) if len(args) == 2 else 20))

    def grep(args):
        net = rows_of(args[0]) if args else None
        if net is None or len(args) != 2:
            return "Usage:  grep <" + "|".join(t for t in TABS if t != "blackbox") + "> <text>"
        return show(net.last(50, has=args[1]))

    def status(args):
        src = v["source"]()
        out = [f"scene: {src.name}", src.status()]
        if hasattr(src, "bus"):
            progs, groups = src.bus()
            out.append(progs)
            for head, rows in groups:
                out += [head] + [f"  {a:<28} {b:>10}  {c}" for a, b, c in rows]
        return out

    def switch(name):
        def changed(value):
            if value not in ("0", "1"):
                raise ValueError(f'"{name}" is 0 or 1')
            if bool(st[name]) != (value == "1"):
                v["toggle"](name)
        return changed

    sh.command("reset", "Viewer: the scene from its start (F5).", lambda a: v["key"](KEY_F5) or "reset")
    sh.command("scene", "Viewer: list the collection's scenes, or go to one: scene [next|prev|<number>|<name>].",
               pick("scene", lambda: [x.name for x in v["cols"][st["col"]][1]], lambda: st["cur"], set_scene),
               lambda: ["next", "prev"] + [x.name for x in v["cols"][st["col"]][1]])
    sh.command("collection", "Viewer: list the collections, or go to one: collection [next|prev|<number>|<name>].",
               pick("collection", lambda: [n for n, _ in v["cols"]], lambda: st["col"], set_collection),
               lambda: ["next", "prev"] + [n for n, _ in v["cols"]])
    sh.command("camera", "Viewer: the next camera (F10), or one by name: camera [body|head|headcam|fixed|free].", camera,
               lambda: ["body", "head", "headcam", "fixed", "free"])
    sh.command("knock", "Viewer: knock the robot over (Cmd+K K).", lambda a: st.__setitem__("knock", True) or "knock")
    logs = lambda: [t for t in TABS if t != "blackbox"]
    sh.command("tab", "Viewer: list the bus panel's tabs, or show one: tab [name].", tab, lambda: list(TABS))
    sh.command("tail", "Print the newest lines of a tab's log: tail <tab> [lines].", tail, logs)
    sh.command("grep", "Print the newest 50 lines of a tab's log that contain a text: grep <tab> <text>.", grep, logs)
    sh.command("status", "The scene showing, its status, and its link's values.", status)
    for name, text in (("mute", "The board's speaker is not played."), ("cam_keep", "Persist Camera: the view is kept across launches.")):
        sh.variable(name, int(bool(st[name])), f"Viewer: {text} 0 or 1.", switch(name))


class LinkLog(PacketLog):
    """The firmware bus tab's content: the log of the link that tab shows (its journal: the last lines, and
    link.logged, how many there have been). take() adds the lines not yet taken; nothing here reads by itself."""
    SOURCE, WAITING, UNIT = "link log", "no log lines yet", "lines"
    LABEL, JOIN = 4, True

    def __init__(self, link):
        super().__init__()
        self.link, self.taken = link, 0

    def take(self):
        new = self.link.logged - self.taken
        if new > 0:
            lines = list(self.link.journal)[-new:]          # fewer than `new` if more came than the journal keeps
            self.taken = self.link.logged
            self.add([r for ln in lines for r in link_rows(ln)])


class TextLog(PacketLog):
    """A tab that follows a text file of x5emu's run directory, read-only: from the file's last part when the viewer
    starts (not a whole run's output), then line by line, and from the beginning when the file is started again.
    Each row keeps the number of the file's line it shows (loglines.py: the n-th line ending in a line feed; the
    pieces a carriage return cuts a line into are rows of the same number), for the copy button's reference."""
    FILE, ROWS = "", staticmethod(lambda line: [])
    UNIT = "lines"
    LABEL, JOIN = 4, True       # a line's label is its time and who wrote it; lines that share it are one group
    FIRST = 200000          # bytes of the file read at the start

    def __init__(self, run=None):
        super().__init__()
        self.path, self.at = os.path.join(run or run_dir(), self.FILE), None
        self.nums = collections.deque(maxlen=self.CAP)       # the file line of each row in self.rows
        self.line = 0                                        # line feeds before self.at
        self.in_view = []                                    # the file lines of the rows view() last gave

    def poll(self):
        try:
            sz = os.path.getsize(self.path)
        except OSError:
            return
        first = self.at is None
        if first or self.at > sz:                # first read, or the file was started again (a board restart)
            self.at = max(0, sz - self.FIRST) if first else 0
            self.line = 0
            if self.at:
                with open(self.path, "rb") as f:     # the lines before the part read: counted once, not shown
                    left = self.at
                    while left:
                        b = f.read(min(left, 1 << 20))
                        if not b:
                            break
                        self.line, left = self.line + b.count(b"\n"), left - len(b)
        try:
            with open(self.path, "rb") as f:
                f.seek(self.at)
                data = f.read()
        except OSError:
            return
        cut = max(data.rfind(b"\n"), data.rfind(b"\r")) + 1      # whole lines only: the rest waits for next time
        segs = data[:cut].split(b"\n")          # the last: the start of a line not ended yet, up to a carriage return
        start, self.at = self.at, self.at + cut
        rows, nums = [], []
        for i, seg in enumerate(segs):
            ended = i < len(segs) - 1
            if not ended and not seg:
                break
            num = self.line + 1                  # a line's pieces read before its line feed keep its number
            self.line += ended
            if first and start and i == 0:
                continue                         # the read began inside a line
            for part in loglines.parts(seg):
                got = self.ROWS(part)
                rows += got
                nums += [num] * len(got)
        self.add(rows, nums)

    def add(self, got, nums=()):
        super().add(got, lambda: self.nums.extend(nums))

    def viewed(self, start, end):
        self.in_view = list(itertools.islice(self.nums, start, end))


class ConsoleLog(TextLog):
    """The console tab: the board's serial console (uart0: the kernel's and the robot's programs' log)."""
    SOURCE, WAITING = "uart0", "waiting for x5emu's run/uart0.log (the board's serial console)"
    FILE, ROWS = "uart0.log", staticmethod(console_rows)


class EmulatorLog(TextLog):
    """The emulator tab: QEMU's own output, with its stall reports and what the device models say they leave out."""
    SOURCE, WAITING = "qemu.out", "waiting for x5emu's run/qemu.out (the emulator's own output)"
    FILE, ROWS = "qemu.out", staticmethod(emulator_rows)


FAULT = re.compile(r"md_hmsd::router: (ASSERT|CLEAR) ([\w:]+)\((.*?)\)(?: inst=(\S+))? sev=(\w+)\s*$")


def fault_event(line):
    """A line of the board's serial console that is the fault manager (md_hmsd) raising or clearing a fault ->
    (time, raised, key, name, instance, description, severity); None for any other line. time: the kernel's, seconds
    since boot. key: what a later CLEAR of the same fault matches, the name with its instance (a fault such as
    pnc_motor_offline is raised per motor). severity: the ASSERT's own word (Fatal, Error, Warn...); a CLEAR's is Info."""
    line = clean(line)
    m = FAULT.search(line)
    if not m:
        return None
    t = re.match(r"^\[\s*(\d+\.\d+)\]", line)
    what, name, desc, inst, sev = m.groups()
    return (f"{float(t.group(1)):.3f}" if t else "", what == "ASSERT", name + (f" {inst}" if inst else ""),
            name, inst or "", desc, sev)


class FaultLog(TextLog):
    """The faults tab: what the robot's fault manager (md_hmsd) raised and cleared, read from the board's serial
    console, and above the rows the faults raised and not cleared since: the ones active now. Each row: the time,
    the severity (or "clear"), the fault with its instance, and the firmware's own description."""
    SOURCE, WAITING = "md_hmsd", "waiting for x5emu's run/uart0.log (the fault manager's lines on the serial console)"
    FILE, UNIT = "uart0.log", "events"
    FIRST = 4000000         # faults are few among the console's lines: read far enough back to know which are active
    JOIN = False            # every event is its own row with its own time and severity, even two in one millisecond

    def __init__(self, run=None):
        super().__init__(run)
        self.active = {}                         # key -> severity, in the order raised
        self.ROWS = self.rows_of

    def rows_of(self, line, wide=None):
        e = fault_event(line)
        if e is None:
            return []
        t, raised, key, name, inst, desc, sev = e
        if raised:
            self.active[key] = sev
        else:
            self.active.pop(key, None)
        parts = wrap(f"{key}  {desc}", wide or text_wide())
        rows = [(t if i == 0 else "", "", "", (sev if raised else "clear") if i == 0 else "", part) for i, part in enumerate(parts)]
        return rows[:1] + [More(r) for r in rows[1:]]

    def poll(self):
        try:
            if self.at is not None and os.path.getsize(self.path) < self.at:
                self.active.clear()              # the console was started again: a board restart, nothing is active
        except OSError:
            pass
        super().poll()

    def view(self, n):
        rows, status = super().view(n)
        if rows or self.active:
            names = ", ".join(f"{k} ({v})" for k, v in list(self.active.items()))
            status = f"{len(self.active)} active" + (f": {names}" if names else "") + f"   |   {status}"
        return rows, status


def as_text(v):
    """A base64 string that is a fixed-size text field (text, then zero bytes to the field's size) -> the text; else None.
    The blackbox decoder writes such fields as base64. Only a string that decodes to printable text padded with zero
    bytes is taken, so an ordinary string that happens to be valid base64 stays as it is."""
    if not isinstance(v, str) or len(v) < 4 or len(v) % 4:
        return None
    try:
        b = base64.b64decode(v, validate=True)
    except ValueError:
        return None
    text = b.rstrip(b"\0")
    if len(text) == len(b) or not all(32 <= c < 127 for c in text):
        return None
    return text.decode("ascii")


def short(v, limit=10):
    """A decoded value in few characters: floats to four figures, text fields as text, long lists and byte strings cut."""
    if isinstance(v, bool):
        return "1" if v else "0"
    if isinstance(v, float):
        return f"{v:.4g}"
    if isinstance(v, str):
        t = as_text(v)
        return repr(t) if t is not None else (v if len(v) <= 24 else v[:23] + "…")
    if isinstance(v, list):
        return "[" + " ".join(short(x) for x in v[:limit]) + (f" …+{len(v) - limit}" if len(v) > limit else "") + "]"
    if isinstance(v, dict):
        return "{" + " ".join(f"{k}={short(x)}" for k, x in v.items()) + "}"
    return str(v)


def message_line(msg):
    """A decoded blackbox message on one line: field=value pairs. The {"data": ...} wrapper of protobuf topics is
    dropped, and so are the message's own timestamps (the row has the time)."""
    if isinstance(msg, dict) and list(msg) == ["data"] and isinstance(msg["data"], dict):
        msg = msg["data"]
    if not isinstance(msg, dict):
        return short(msg)
    return " ".join(f"{k}={short(v)}" for k, v in msg.items() if not k.endswith("timestamp_ns") and k != "timestamp")


def message_lines(obj, wide):
    """A decoded blackbox message in full, for the rows under an opened one: [(depth, text)]. Its schema, then every
    field on a line of its own, text fields as text; a nested object or list of objects is a line for its key and its
    fields one level deeper. Long lines are wrapped; the further pieces are a level below their line."""
    out = [(1, f"schema {obj['schema']}")] if "schema" in obj else []

    def walk(v, name, depth):
        if isinstance(v, dict):
            out.append((depth, f"{name}:"))
            for k, x in v.items():
                walk(x, k, depth + 1)
        elif isinstance(v, list) and any(isinstance(x, (dict, list)) for x in v):
            out.append((depth, f"{name}: {len(v)} items"))
            for i, x in enumerate(v):
                walk(x, f"[{i}]", depth + 1)
        else:
            t = as_text(v)
            out.append((depth, f"{name}: {repr(t) if t is not None else json.dumps(v, ensure_ascii=False) if isinstance(v, (list, str)) else short(v)}"))
    if "error" in obj:
        out += [(1, f"not decoded: {obj['error']}"), (1, f"hex: {obj.get('hex', '')}")]
    body = obj.get("msg")
    if isinstance(body, dict):
        for k, x in body.items():
            walk(x, k, 1)
    elif body is not None:
        walk(body, "msg", 1)
    rows = []
    for depth, line in out:
        pad = "  " * (depth - 1)
        parts = wrap(line, max(8, wide - len(pad)))
        rows += [(depth, pad + parts[0])] + [(depth + 1, pad + "  " + part) for part in wrap("".join(parts[1:]), max(8, wide - len(pad) - 2)) if part]
    return rows


def parents(depths):
    """For rows with these depths, each row's parent: the nearest row before it that is less deep (None at the top)."""
    out, stack = [], []          # stack: indices of the rows that enclose the current one
    for i, d in enumerate(depths):
        while stack and depths[stack[-1]] >= d:
            stack.pop()
        out.append(stack[-1] if stack else None)
        stack.append(i)
    return out


class BlackboxLog:
    """The blackbox tab: the robot's own flight recorder for a boot, as decoded messages. Read-only, from the newest
    x5emu run/blackbox/sortie_NNNN.ndjson (one JSON object a line: t, the robot's clock in seconds; topic; schema;
    msg, or error and hex). It is a finished recording of an earlier boot, not a live feed.

    A recording is tens of thousands of messages, most of them a handful of high-rate topics, so:
      a click on the TOPIC heading lists the topics with their counts; a click on one shows only its messages;
      a click on a row's topic does the same for that topic (again: all topics);
      a click on a row's message opens it: every field on rows of its own, under it (again: closed).
    An opened message can be long. While its rows scroll, the top row carries the message's time and topic (as the
    console tab's top row carries its group's time and source), and the keys that enclose the rows at the top stay
    above them, one row a level, as the headings of the oracle project's tree do; a level leaves when the last of
    its rows has gone by.
    Only each line's time, topic and place in the file are kept; a line is decoded when it is shown."""
    SOURCE, WAITING = "blackbox", "waiting for x5emu's run/blackbox/sortie_NNNN.ndjson (a decoded blackbox recording)"
    HEAD = re.compile(rb'^\{"t":\s*([-0-9.eE+]+),\s*"topic":\s*"([^"]*)"')
    TOPIC_X = 290                   # where the message column begins in the panel (points)
    WIDE = property(lambda self: hud.chars(self.TOPIC_X - hud.PANEL_PAD))     # characters of it that fit

    def __init__(self, run=None):
        self.dir = os.path.join(run or run_dir(), "blackbox")
        self.lock = threading.Lock()
        self.path, self.stamp = None, None
        self.all, self.shown = [], []          # every message as (t, topic, offset, length); the ones the filter lets through
        self.counts, self.first = collections.Counter(), {}      # per topic: how many, and its first message
        self.topic, self.listing = None, False                   # the topic shown alone; whether the list of topics is up
        self.open, self.detail, self.up = None, [], []           # the opened message (an index into shown), its rows, their parents
        self.top, self.kept = 0, 0             # first row in view (an opened message's rows count); the place the list was opened from
        self.on_rows = []                      # what each row in view is: ("msg", index into shown), ("topic", name or None), or None
        self.n = 16                            # rows the view was last asked for
        self.cache = {}

    rows = property(lambda self: range(self.total()))      # as PacketLog.rows, for its length
    following = property(lambda self: self.listing or self.top >= self.total() - self.n,
                         doc="Whether the view is at the recording's last rows.")

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()

    def use(self):
        self.used = time.monotonic()

    def _run(self):
        while True:
            if time.monotonic() - getattr(self, "used", -1e9) < 3.5:     # only while its tab is showing
                try:
                    self.poll()
                except Exception as e:
                    print(f"blackbox: {type(e).__name__}: {e}", flush=True)
                time.sleep(3)
            else:
                time.sleep(0.25)

    def poll(self):
        """Index the newest recording if it is new or has changed."""
        files = sorted(glob.glob(os.path.join(self.dir, "sortie_*.ndjson")))
        if not files:
            return
        path = files[-1]
        st = os.stat(path)
        if (path, st.st_size, st.st_mtime) == self.stamp:
            return
        index, counts, first, at = [], collections.Counter(), {}, 0
        with open(path, "rb") as f:
            for line in f:
                m = self.HEAD.match(line)
                if m:
                    topic = m.group(2).decode("utf-8", "replace")
                    index.append((float(m.group(1)), topic, at, len(line)))
                    counts[topic] += 1
                    first.setdefault(topic, index[-1])
                at += len(line)
        with self.lock:
            self.path, self.stamp, self.all, self.counts, self.first = path, (path, st.st_size, st.st_mtime), index, counts, first
            self.topic, self.listing, self.open, self.detail, self.up = None, False, None, [], []
            self.shown, self.cache = index, {}
            self.top = len(index)          # a recording opens at its end, as the live tabs open at the newest row (view() places it)

    def load(self, entry):
        """The message at an index entry, decoded. The last few hundred are kept: the view asks for the same rows
        on every redraw."""
        key = (self.path, entry[2])
        if key not in self.cache:
            with open(self.path, "rb") as f:
                f.seek(entry[2])
                obj = json.loads(f.read(entry[3]))
            if len(self.cache) >= 300:
                self.cache.clear()
            self.cache[key] = obj
        return self.cache[key]

    def topics(self):
        return sorted(self.counts)

    def total(self):
        return 1 + len(self.counts) if self.listing else len(self.shown) + len(self.detail)

    def scroll(self, rows):
        """Positive towards earlier messages, as the other tabs."""
        with self.lock:
            self.top = max(0, min(self.total() - 1, self.top - rows))

    def only(self, topic, t, row=0):
        """Show `topic` alone (None: all topics), with the message at time t on the row-th row."""
        self.topic, self.listing = topic, False
        self.shown = [e for e in self.all if e[1] == topic] if topic else self.all
        self.open, self.detail, self.up = None, [], []
        self.top = max(0, bisect.bisect_left(self.shown, (t,)) - row)

    def click_head(self, x):
        """A click on the column headings: on TOPIC, the list of topics goes up (or away again)."""
        with self.lock:
            if not self.all or x >= self.TOPIC_X:
                return
            if self.listing:
                self.listing, self.top = False, self.kept
            else:
                self.listing, self.kept, self.top = True, self.top, 0

    def click(self, row, x):
        """A click on the row-th row in view, x points from the panel's left. In the list of topics: that topic alone.
        On a message row: on its topic -> only that topic (or all again); on its message -> open it (or close it)."""
        with self.lock:
            if not 0 <= row < len(self.on_rows) or self.on_rows[row] is None:
                return
            kind, i = self.on_rows[row]
            if kind == "topic":
                at = self.shown[min(self.kept, len(self.shown) - 1)][0] if self.shown else 0.      # near where the list was opened from
                self.only(i, at)
                return
            t = self.shown[i][0]
            if x < self.TOPIC_X:
                self.only(None if self.topic else self.shown[i][1], t, row)      # the clicked message stays under the pointer
            elif self.open == i:
                self.open, self.detail, self.up, self.top = None, [], [], min(self.top, i)
            else:
                before = len(self.detail) if self.open is not None and self.open < i else 0
                try:
                    detail = message_lines(self.load(self.shown[i]), self.WIDE)
                except (OSError, ValueError) as e:
                    detail = [(1, f"could not read this message: {e}")]
                self.open, self.detail, self.up = i, detail, parents([d for d, _ in detail])
                self.top = max(0, self.top - before)

    def held(self, v, slot):
        """The row to draw on the slot-th row of the view where row v would be: v itself, or the key above it that
        belongs on that slot (the outermost key that encloses it on the first row, the next one in on the second, ...).
        Rows outside an opened message are never held."""
        d = len(self.detail)
        if self.open is None or not self.open < v <= self.open + d:
            return v
        k = v - self.open - 1                    # v as an index into the opened message's rows
        chain = []
        while k is not None:                     # the row and the keys that enclose it, innermost first
            chain.append(k)
            k = self.up[k]
        chain.reverse()                          # outermost first: chain[j] has depth j + 1
        return self.open + 1 + chain[slot] if slot < len(chain) - 1 else v

    def view(self, n):
        with self.lock:
            if not self.all:
                return [], self.WAITING
            name = os.path.basename(self.path).replace(".ndjson", "")
            self.n = n
            self.top = max(0, min(self.top, max(0, self.total() - n)))
            rows, self.on_rows = [], []
            if self.listing:
                listed = [(None, len(self.all), "all topics", "")] + [
                    (t, self.counts[t], t, self.load(self.first[t]).get("schema", "")) for t in self.topics()]
                for topic, count, label, schema in listed[self.top:self.top + n]:
                    mark = "● " if topic == self.topic else "  "
                    rows.append((str(count), "", "", mark + label, schema if len(schema) <= self.WIDE else "…" + schema[-(self.WIDE - 1):]))
                    self.on_rows.append(("topic", topic))
                return rows, f"{name}   {len(self.counts)} topics   click one for its messages"
            d = len(self.detail)
            for slot, v in enumerate(range(self.top, min(self.top + n, self.total()))):
                v = self.held(v, slot)
                if self.open is not None and self.open < v <= self.open + d:
                    t, topic = self.shown[self.open][:2]         # the top row says whose rows these are
                    label = (f"{t:.3f}", "", "", topic if len(topic) <= 40 else "…" + topic[-39:]) if slot == 0 else ("", "", "", "")
                    rows.append(label + (self.detail[v - self.open - 1][1],))
                    self.on_rows.append(None)
                    continue
                i = v - d if self.open is not None and v > self.open else v
                t, topic, _, _ = e = self.shown[i]
                try:
                    obj = self.load(e)
                    text = message_line(obj["msg"]) if "msg" in obj else f"not decoded: {obj.get('error', '?')}"
                except (OSError, ValueError) as err:
                    text = f"could not read this message: {err}"
                mark = "▾ " if i == self.open else ""
                rows.append((f"{t:.3f}", "", "", topic if len(topic) <= 40 else "…" + topic[-39:], mark + (text if len(text) <= self.WIDE - 2 else text[:self.WIDE - 3] + "…")))
                self.on_rows.append(("msg", i))
            which = f"{self.topic} ({len(self.shown)})" if self.topic else f"{len(self.all)} messages, {len(self.counts)} topics"
            return rows, f"{name}   {which}"


class A350Log(PacketLog):
    """The monitor tab: every frame the emulator's camera-board model carries between the X5 and the A350,
    read from its monitor socket (x5emu lab/a350dev.py, run/a350mon.sock; any number of viewers may attach and are
    only written to). Stream: [u32 BE length][u8 kind][payload]. kind 0 / 1: an Ethernet frame from / to the X5 (the
    RNDIS link, 192.168.123.x). kind 2, 3 / 4, 5: a bus fragment on md_usb channel 0, 1 from / to the X5."""
    SOURCE, WAITING = "A350 link", "waiting for x5emu's run/a350mon.sock (the camera-board model's monitor socket)"
    MAX = 1 << 24

    def __init__(self, run=None):
        super().__init__()
        self.path, self.sock = os.path.join(run or run_dir(), "a350mon.sock"), None
        self.buf, self.link = bytearray(), netdecode.AppLink()

    def poll(self):
        """Attach, then read for as long as the tab is showing and the model is there. The socket is let go when
        the tab is left: the model sends every frame it carries, and reading them is work the viewer only does for
        a tab that is looked at."""
        if not hasattr(socket, "AF_UNIX"):
            return
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            s.connect(self.path)
        except OSError:
            s.close()
            return
        self.buf, self.link = bytearray(), netdecode.AppLink()       # a new stream: nothing carries over
        s.settimeout(0.25)
        try:
            while self.awake():
                try:
                    data = s.recv(1 << 16)
                except socket.timeout:
                    continue
                if not data or not self.feed(data):
                    return
        finally:
            s.close()

    def catch_up(self):
        if not getattr(self, "reading", threading.Lock()).locked():      # its own thread is in poll() while the tab shows
            super().catch_up()

    def feed(self, data):
        """Bytes from the socket -> rows. False if the stream is not what it should be (the caller reattaches)."""
        self.buf += data
        got = []
        while len(self.buf) >= 5:
            n, kind = struct.unpack_from(">IB", self.buf)
            if n > self.MAX or kind > 5:
                self.add(got)
                return False
            if len(self.buf) < 5 + n:
                break
            payload = bytes(self.buf[5:5 + n])
            del self.buf[:5 + n]
            now = time.time()
            t = f"{time.strftime('%H:%M:%S', time.localtime(now))}.{int(now * 1000) % 1000:03d}"
            dirn = "RX" if kind in (0, 2, 3) else "TX"              # RX: from the X5, as in the other tabs
            got += _rows(t, dirn, n, netdecode.ethernet(payload, self.link, dirn) if kind < 2 else netdecode.xchip(payload))
        self.add(got)
        return True


class Cost:
    """Where the viewer's own thread spends a frame: seconds summed under a name, printed as ms a frame every 10 s
    ("cost: ..."). The viewer shares the Mac with the emulator, whose board must be answered in real time; this is
    how its share is read without a profiler."""
    t, n, at, mark = collections.defaultdict(float), 0, 0., 0.

    @classmethod
    def start(cls):
        cls.mark = time.perf_counter()

    @classmethod
    def took(cls, name):
        now = time.perf_counter()
        cls.t[name] += now - cls.mark
        cls.mark = now

    @classmethod
    def frame(cls, now):
        cls.n += 1
        if now >= cls.at:
            if cls.at:
                print("cost: " + ", ".join(f"{k} {v / cls.n * 1e3:.1f}" for k, v in cls.t.items())
                      + f" ms a frame over {cls.n} frames", flush=True)
            cls.t.clear()
            cls.n, cls.at = 0, now + 10.


class Overlay:
    """The normal view's UI layer: HUD, head-camera inset, history chart, scene tabs.
    Uses only the stock viewer's overlay API."""
    INSET_W, INSET_H = 480, 360

    def __init__(self, sim):
        self.sim = sim
        # The bus panel's tabs: 0 the firmware bus (its content, the link's log, is made when a scene with a link shows), 1 monitor, 2 wifi, 3 console, 4 emulator, 5 blackbox, 6 faults (self.nets: tab -> its PacketLog).
        # chose(i) is told of a click.
        self.bus_tab, self.nets, self.chose, self.scrolled = 0, {}, None, 0.
        self.sel, self.anchor, self.copied = {}, None, 0.   # selected file lines per text tab (first, last); drag start; when copied
        self.rows_next, self.rows_for, self.rows_made = 0., None, ([], "")
        # Offscreen context before the viewer exists: creating it afterwards hangs under mjpython.
        self.inset = mujoco.Renderer(sim.m, self.INSET_H, self.INSET_W)
        self.speed = collections.deque(maxlen=STRIP)
        self.yaw = collections.deque(maxlen=STRIP)
        self.next_ui = 0.
        self.last_action, self.last_action_t = None, -1e9
        self.seen = self.cam = None
        self.glass = hud.Glass()
        import AppKit
        self.dots = 1.0 if RENDER_SCALE < 1 else AppKit.NSScreen.mainScreen().backingScaleFactor()

    def reset(self):
        self.speed.clear(); self.yaw.clear()
        self.last_action = None

    def action(self, code):
        self.last_action, self.last_action_t = ACTION_NAMES.get(code, f"CODE {code}"), time.monotonic()

    def chase(self, v, base):
        v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        v.cam.trackbodyid = base
        v.cam.distance, v.cam.elevation = 1.1, -18
        v.cam.azimuth = math.degrees(heading(self.sim.d))

    def draw(self, v, cols, col, cur, src, ch, vx, wz, tilt_pitch):
        now = time.monotonic()
        if now < self.next_ui:
            return
        self.next_ui = now + 1 / 30
        sim, d = self.sim, self.sim.d
        hdg = heading(d)
        spd = d.qvel[0] * math.cos(hdg) + d.qvel[1] * math.sin(hdg)
        self.speed.append(spd)
        self.yaw.append(d.qvel[5])
        if tilt_pitch is not None:  # the live twin sets the head camera itself (measured pitch and roll)
            sim.set_tilt(tilt_pitch)
        seen = getattr(src, "picture", None)
        if seen is None:            # a scene that does not render the head camera itself
            # Ten pictures a second, not one a frame: rendering it was 14.5 ms of every frame (measured, Cost), a
            # third of a core taken from the emulator. The firmware takes it at CAMERA_HZ (5).
            if now >= getattr(self, "inset_next", 0.) or self.seen is None:
                self.inset_next = now + 0.1
                self.inset.update_scene(d, camera=sim.cam)
                seen = self.inset.render()
            else:
                seen = self.seen
        Cost.took("hud:head-camera render")
        if hasattr(src, "camera"):  # the firmware gets the head camera's picture
            src.camera(seen)
        Cost.took("hud:picture to firmware")
        if seen is not self.seen:   # (the bench renders the head camera once, for the video; that picture is shown)
            self.seen, self.cam = seen, hud.Picture(seen, self.INSET_W / 2, self.INSET_H / 2)
        act = self.last_action if self.last_action and now - self.last_action_t < 2 else ""
        k = self.dots
        key = (src.name, col, cur)
        if now < getattr(self, "panels_next", 0.) and getattr(self, "panels_for", None) == key:
            card, note, tabs, chart = self.panels       # made ten times a second: 6.4 ms of every frame (measured)
        else:
            card = hud.table(src.name, cols[col][0], [
                [("throttle", "ch0", f"{ch[0]}"), ("yaw", "ch1", f"{ch[1]}"), ("head pan", "ch2", f"{ch[2]}"),
                 ("head tilt", "ch3", f"{ch[3] & 0x3F}"), ("action", "ch4", f"{ch[4]}  {act}".strip()), ("mode", "ch5", f"{ch[5]}")],
                [("cmd speed", "", f"{vx:+.2f} m/s"), ("cmd turn", "", f"{wz:+.2f} rad/s")],
                [("speed", "", f"{spd:+.2f} m/s"), ("yaw rate", "", f"{d.qvel[5]:+.2f} rad/s"),
                 ("heading", "", f"{math.degrees(hdg):+.0f}°"), ("height", "", f"{d.qpos[2]:.3f} m"),
                 ("head yaw", "", "waiting for centre" if sim.head.q is None
                  else f"{math.degrees(d.qpos[sim.jq['head_yaw_joint']]):+.0f}°")]], k)
            note = hud.note(src.status(), k)
            tabs = hud.tabs([("F8 F9", "collection", [n for n, _ in cols], col),
                             ("F6 F7", "scene", [x.name for x in cols[col][1]], cur)], k)
            near = lambda xs: [round(x, 2) + 0. for x in xs]      # to less than a dot of the chart, so a still Beni draws once
            chart = hud.chart([("speed", "m/s", near(self.speed), hud.GREEN), ("yaw rate", "rad/s", near(self.yaw), hud.AMBER)], STRIP / 30, 3., k)
            self.panels, self.panels_next, self.panels_for = (card, note, tabs, chart), now + 0.1, key
        Cost.took("hud:card, tabs, chart")
        edge = 8
        low = edge + tabs.h + edge          # the chart and the camera picture sit above the tabs
        # state card top left, status top middle, tabs along the bottom, chart bottom left, head camera bottom right
        regions = []
        items = {
            "card": (card, lambda W, H, w, h: (edge, H - h - edge)),
            "note": (note, lambda W, H, w, h: ((W - w) / 2, H - h - edge)),
            "tabs": (tabs, lambda W, H, w, h: (edge, edge)),
            "chart": (chart, lambda W, H, w, h: (edge, low)),
            "camera": (self.cam, lambda W, H, w, h: (W - w - edge, low)),
        }
        if hasattr(src, "bus"):     # the firmware collection: its bus, top right, under the status line
            progs, groups = src.bus()
            link = getattr(src, "link", None)
            if link is None:
                self.nets.pop(0, None)
            elif getattr(self.nets.get(0), "link", None) is not link:       # this scene's link: its log is tab 0's content
                self.nets[0] = LinkLog(link)
            names = ["firmware bus", "monitor", "wifi", "console", "emulator", "blackbox", "faults"]
            names = [n + ("" if self.nets.get(i) is None or self.nets[i].following else "*") for i, n in enumerate(names)]     # * : scrolled away from the newest
            tab = self.bus_tab if self.bus_tab in self.nets else 0
            net = self.nets.get(tab)
            if net is not None and hasattr(net, "use"):
                net.use()                    # the one tab showing: only its source is read
            # The list is made again five times a second (or at once after a click or a scroll), not on each of the
            # HUD's thirty frames: making and drawing it is work on the sim's own thread.
            if net is not None and (now >= self.rows_next or self.rows_for != (tab, id(net))):
                if tab == 0:
                    net.take()
                self.rows_next, self.rows_for = now + 0.2, (tab, id(net))
                self.rows_made = net.view(hud.BUS_ROWS if tab == 0 else hud.NET_ROWS)
            if tab == 0:                     # the firmware bus: its values, then its log
                rows, status = self.rows_made if net is not None else ([], "")
                panel = hud.bus(names, 0, progs, groups, rows, status, k)
                if 0 in self.nets:
                    regions.append(("bus", panel.body, "scroll", self.scroll))
            else:
                rows, status = self.rows_made
                if self.bus_tab == 5:        # blackbox: a time, the topic, the message
                    heads = ("COUNT" if net.listing else "TIME", "", "", "TOPIC \u25be", "SCHEMA" if net.listing else "MESSAGE")
                    panel = hud.netlog(names, self.bus_tab, status, rows, k, heads, (66, 66, 66, net.TOPIC_X - hud.PANEL_PAD))
                elif self.bus_tab >= 3:      # console, emulator, faults: a time, who or what kind, the line
                    heads = ("TIME", "", "", {3: "FROM", 6: "SEV"}.get(self.bus_tab, "KIND"), "FAULT" if self.bus_tab == 6 else "LINE")
                    a, b = self.sel.get(self.bus_tab, (0, -1))
                    marked = tuple(i for i, n in enumerate(getattr(net, "in_view", ())) if a <= n <= b)
                    panel = hud.netlog(names, self.bus_tab, status, rows, k, heads, hud.TEXT_AT, marked,
                                       "copied" if now - self.copied < 1.5 else "copy selected" if marked or b >= a else "copy view")
                else:
                    panel = hud.netlog(names, self.bus_tab, status, rows, k)
                if hasattr(net, "click"):    # a tab whose rows and headings take clicks (\u25be marks the heading that does)
                    regions.append(("bus", panel.body, "point", lambda x, y, net=net: self.clicked(net, x, y)))
                    regions.append(("bus", panel.head, "point", lambda x, y, net=net: self.clicked(net, x, None)))
                regions.append(("bus", panel.body, "scroll", self.scroll))
                if isinstance(net, TextLog):     # rows that can be selected, and the copy button
                    regions.append(("bus", panel.body, "drag", lambda kind, x, y, net=net: self.select(net, kind, y)))
                    if panel.copy_rect:
                        regions.append(("bus", panel.copy_rect, "click", lambda net=net: self.copy(net)))
            items["bus"] = (panel, lambda W, H, w, h: (W - w - edge, H - h - edge - note.h - edge))
            regions += [("bus", r, "click", lambda i=i: self.pick(i)) for i, r in enumerate(panel.tab_rects)]
        Cost.took("hud:bus panel")
        self.glass.show(items, regions)
        Cost.took("hud:glass")

    def pick(self, i):
        """Main thread: a tab of the bus panel was clicked. Another tab: it comes up where it was left. The tab already
        showing: its list goes to the newest row and follows from there."""
        if i == self.bus_tab and i in self.nets:
            self.nets[i].scroll(-len(self.nets[i].rows))
        self.bus_tab, self.next_ui, self.scrolled, self.rows_next = i, 0., 0., 0.
        if self.chose:
            self.chose(i)

    def clicked(self, net, x, y):
        """Main thread: a click on the rows of a tab that takes them (the blackbox)."""
        if y is None:                       # the column headings
            net.click_head(x)
        else:
            net.click(int(y // 14), x)      # a row is 14 points
        self.next_ui = self.rows_next = 0.

    def select(self, net, kind, y):
        """Main thread: a press and drag over a text tab's rows selects the file lines they show. A press and release
        on the one line already selected lets the selection go."""
        rows = net.in_view
        if not rows:
            return
        line = rows[max(0, min(len(rows) - 1, int(y // 14)))]     # a row is 14 points; past the edges: the end row
        tab = self.bus_tab
        if kind == "down":
            self.anchor = line
            self.dropped = self.sel.get(tab) == (line, line)
            self.sel[tab] = (line, line)
        elif self.anchor is not None:
            self.sel[tab] = (min(self.anchor, line), max(self.anchor, line))
            if kind == "up":
                if self.dropped and self.sel[tab] == (line, line):
                    self.sel.pop(tab)
                self.anchor = None
        self.next_ui = self.rows_next = 0.

    def copy(self, net):
        """Main thread: the copy button. On the clipboard goes a reference to the lines (the selected ones, or else the
        ones in view), not the lines: tools/sim/loglines.py prints them (see AGENTS.md)."""
        a, b = self.sel.get(self.bus_tab, (0, -1))
        with net.lock:
            nums = sorted({n for n in net.nums if a <= n <= b}) if b >= a else sorted(set(net.in_view))
        text = loglines.reference(net.FILE, nums)
        if not text:
            return
        import AppKit
        pb = AppKit.NSPasteboard.generalPasteboard()
        pb.clearContents()
        pb.setString_forType_(text, AppKit.NSPasteboardTypeString)
        self.copied, self.next_ui = time.monotonic(), 0.
        print(f"copied: {text}", flush=True)

    def scroll(self, points):
        """Main thread: a scroll over a packet tab, in points, up positive (towards older packets)."""
        self.scrolled += points / 14          # a row is 14 points
        rows = int(self.scrolled)
        if rows:
            self.scrolled -= rows
            self.nets[self.bus_tab].scroll(rows)
            self.next_ui = self.rows_next = 0.


PREFS = os.path.expanduser("~/Library/Application Support/beni_view/prefs.json")   # the Beni menu's toggles
X5EMU = os.environ.get("BENI_X5EMU", os.path.expanduser("~/Developer/beni-re/x5emu"))
_app_stand = [None]


def app_stand(hold=20.):
    """The app's stand request, as the phone sends it: the control word with islock 0, over the robot's own Wi-Fi
    (x5emu lab/applink.py --stand: lab/wlan_sta.py joins the X5's AP, the paired identity run/identity.json opens the
    MD-TS session). Nothing in the sim moves the robot: the firmware stands it, or does not. One at a time; the
    tool's lines go to this log. Returns what was started."""
    import subprocess, threading
    p = _app_stand[0]
    if p is not None and p.poll() is None:
        return "stand: the app link is already open"
    tool = os.path.join(X5EMU, "lab", "applink.py")
    if not os.path.exists(tool):
        return f"stand: {tool} not found (BENI_X5EMU)"
    p = subprocess.Popen(["python3", "-u", tool, "--stand", "--hold", str(hold)], cwd=X5EMU,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    _app_stand[0] = p

    def relay():
        for line in p.stdout:
            print("[applink] " + line.rstrip(), flush=True)
        print(f"[applink] exited {p.wait()}", flush=True)
    threading.Thread(target=relay, daemon=True).start()
    return "stand: app stand request over Wi-Fi (applink --stand)"


def load_prefs():
    import json
    try:
        with open(PREFS) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def window_frame(f):
    """A saved window frame [x, y, width, height] (screen points, AppKit's bottom-left origin) if it is one that can
    be put back, else None: four finite numbers and a window big enough to get hold of."""
    import math
    if not isinstance(f, (list, tuple)) or len(f) != 4:
        return None
    if not all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in f):
        return None
    return [float(x) for x in f] if f[2] >= 200 and f[3] >= 150 else None


PLACE = {"frame": None, "hooked": False, "behind": None, "until": 0., "placed": False}
LAUNCH_S = 6.       # seconds from launch in which the viewer's window is kept from coming to the front by itself


def front_window_of(pid):
    """The number of an application's frontmost ordinary window on the screen, or None."""
    import Quartz
    for w in Quartz.CGWindowListCopyWindowInfo(Quartz.kCGWindowListOptionOnScreenOnly | Quartz.kCGWindowListExcludeDesktopElements, 0) or []:
        if w.get("kCGWindowOwnerPID") == pid and w.get("kCGWindowLayer") == 0:
            return w.get("kCGWindowNumber")
    return None


def open_window_at(frame, behind=None):
    """How the viewer's window first comes onto the screen. MuJoCo's viewer makes its window (a GLFWWindow) at a
    size of its own, shows it in front and makes its application the active one.
      frame (x, y, w, h in screen points, or None): the window is given this frame as it is first ordered onto the
        screen, so it is never seen at the other size and then moved.
      behind (the application that has the keyboard at launch, or None): the window is put behind that
        application's front window instead of in front of everything, and for the first LAUNCH_S seconds the viewer
        does not make itself the active application. The user's click on the window brings it forward as usual."""
    import AppKit, objc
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


def save_prefs(p):
    import json
    os.makedirs(os.path.dirname(PREFS), exist_ok=True)
    with open(PREFS + ".new", "w") as f:
        json.dump(p, f)
    os.replace(PREFS + ".new", PREFS)


class Poke:
    """A hand on the robot: Option + press on a part of it takes hold of that part at that point, dragging pulls
    the point after the pointer, letting go lets go. The pull is a force on the body in the running physics (a
    spring from the point held to where the pointer has taken it: MuJoCo's own perturbation, mjv_movePerturb and
    mjv_applyPerturbForce), so the robot is pushed, not placed, and its controller reacts to it as to a real push.
    Dragging moves the point in the plane facing the camera; with Shift, over the floor.
    `pert` is the viewer's own perturbation object, so the viewer draws the pull."""

    def __init__(self, m):
        self.scn = mujoco.MjvScene(m, 2000)      # the scene as the camera sees it, to find what is under the pointer
        self.body, self.last = 0, None

    def down(self, m, d, opt, cam, pert, x, y, aspect):
        """Take hold of what is under the pointer (x, y: 0..1 from the window's left and bottom). The body held, or
        0 if the pointer is on nothing that moves."""
        mujoco.mjv_updateScene(m, d, opt, None, cam, mujoco.mjtCatBit.mjCAT_ALL, self.scn)
        point, geom, flex, skin = np.zeros(3), np.zeros(1, np.int32), np.zeros(1, np.int32), np.zeros(1, np.int32)
        body = mujoco.mjv_select(m, d, opt, aspect, x, y, self.scn, point, geom, flex, skin)
        if body <= 0:                            # nothing, or the world itself (the floor)
            self.body = 0
            return 0
        pert.select, pert.flexselect, pert.skinselect = body, -1, -1
        pert.localpos[:] = d.xmat[body].reshape(3, 3).T @ (point - d.xpos[body])      # the point held, in the body's frame
        pert.active = mujoco.mjtPertBit.mjPERT_TRANSLATE
        mujoco.mjv_initPerturb(m, d, self.scn, pert)
        self.body, self.last = body, (x, y)
        return body

    def move(self, m, d, pert, x, y, aspect, flat):
        if not self.body:
            return
        dx, dy = (x - self.last[0]) * aspect, -(y - self.last[1])       # in window heights, down positive, as MuJoCo takes it
        self.last = (x, y)
        mujoco.mjv_movePerturb(m, d, mujoco.mjtMouse.mjMOUSE_MOVE_H if flat else mujoco.mjtMouse.mjMOUSE_MOVE_V, dx, dy, self.scn, pert)

    def force(self, m, d, pert):
        """The pull for this moment, written into d.xfrc_applied for the body held; returned as its six numbers
        (force, torque) for a physics that runs elsewhere. None when nothing is held."""
        if not self.body:
            return None
        d.xfrc_applied[self.body] = 0.
        mujoco.mjv_applyPerturbForce(m, d, pert)
        return d.xfrc_applied[self.body].tolist()

    def up(self, d, pert):
        """Let go. The body that was held (its force is cleared), or 0."""
        body, self.body = self.body, 0
        if body:
            d.xfrc_applied[body] = 0.
            pert.active = 0
        return body


class FollowCamera:
    """The viewer's cameras. F10 goes through CYCLE one at a time:
      body          MuJoCo's tracking camera on Beni, turned with Beni's heading. Mouse orbit/zoom are kept as an
                    offset on top of the heading, so they keep following.
      head          the same, turned with the head (body heading + head yaw).
      head camera   through the head's own camera.
      fixed         stays where it is in the room: the view as it was when F10 reached it, no longer following.
    A two-finger click and drag on the trackpad (a right-button drag, which pans) leaves the cycle for a free camera:
    the view comes loose from Beni where it is and the drag moves it. F10 from the free camera starts the cycle again
    at its first camera, so the order is always the same.
    Align (MuJoCo resets to a free camera at the model center) brings back the default body follow."""
    CYCLE = ("body", "head", "head camera", "fixed")

    def __init__(self, v, m, base, d, distance=1.1, elevation=-18., head_q=None, pov_cam=None):
        self.v, self.m, self.base = v, m, base
        self.distance, self.elevation = distance, elevation
        self.head_q = head_q          # qpos index of the head yaw joint
        self.pov_cam = pov_cam        # camera id to look through (head_cam)
        self.head = False             # follow the head (body heading + head yaw) instead of the body
        self.mode = "body"            # one of CYCLE, or "free"
        self.h = self.ref(d)
        self.reset()

    def ref(self, d):
        h = math.degrees(heading(d))
        if self.head and self.head_q is not None:
            h += math.degrees(d.qpos[self.head_q])
        return h

    def cameras(self):
        """The cycle for this model: without a head joint or a head camera those two are left out."""
        return [k for k in self.CYCLE if not (k == "head" and self.head_q is None) and not (k == "head camera" and self.pov_cam is None)]

    def cycle(self, d):
        """F10: the next camera of the cycle; from the free camera, the first. Returns its name."""
        order = self.cameras()
        self.set(order[0] if self.mode not in order else order[(order.index(self.mode) + 1) % len(order)], d)
        return self.mode

    def loose(self, d):
        """The view as it is, no longer tied to Beni: a free camera looking at where the followed point is now."""
        c = self.v.cam
        if c.type != mujoco.mjtCamera.mjCAMERA_FREE:
            c.lookat[:] = d.subtree_com[self.base]       # what the tracking camera looks at
            c.type = mujoco.mjtCamera.mjCAMERA_FREE

    def free(self, d):
        """A two-finger drag began: the free camera, from the view as it is."""
        self.loose(d)
        self.mode = "free"

    def set(self, mode, d):
        c = self.v.cam
        if mode == "fixed":
            self.loose(d)
        elif mode == "head camera":
            c.type, c.fixedcamid = mujoco.mjtCamera.mjCAMERA_FIXED, self.pov_cam
        elif mode == "head" and self.mode == "body" and c.type == mujoco.mjtCamera.mjCAMERA_TRACKING:
            old = self.h                                   # body -> head keeps the view angle (the offset absorbs
            self.head = True                               # the change of reference)
            new = self.ref(d)
            self.h = old + ((new - old + 180) % 360 - 180)
            self.offset -= self.h - old
        else:                                              # body, or head from anywhere else: the default view of it
            self.head = mode == "head"
            self.h = self.ref(d)
            self.reset()
        self.mode = mode

    def reset(self):
        c = self.v.cam
        c.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        c.trackbodyid = self.base
        c.distance, c.elevation = self.distance, self.elevation
        self.offset = 0.
        c.azimuth = self.set_az = self.h

    def update(self, d):
        c = self.v.cam
        h = self.ref(d)
        self.h += (h - self.h + 180) % 360 - 180  # unwrapped: a spin never flips direction
        if self.mode in ("fixed", "free"):
            return      # these stay where they are (and where the mouse puts them)
        if c.type == mujoco.mjtCamera.mjCAMERA_FREE and np.allclose(c.lookat, self.m.stat.center):
            self.head, self.mode = False, "body"
            self.h = h
            self.reset()  # Align
            return
        if c.type != mujoco.mjtCamera.mjCAMERA_TRACKING:
            return
        self.offset += c.azimuth - self.set_az  # whatever the mouse did since our last frame
        c.azimuth = self.set_az = self.h + self.offset


class CutAway:
    """With no-clip on (x5emu run/noclip) the robot goes through walls and is lost behind them. So the walls are cut
    away as The Sims cuts them: whatever of the scene stands between the camera and the robot is drawn cut down to a
    low stub on the floor, so the room behind it is open to the eye and its line stays, and is drawn whole again
    when it no longer stands in the way. Found with rays from the camera to the robot (its base, and points beside
    and above it), each followed through everything it meets on the way. Only the picture changes: the viewer's
    model, not the board link's.

    An upright box or cylinder is cut down (its height along its own z axis, which stands up). Anything else in the
    way (a tilted piece, a mesh, a ball) cannot be cut by its size: it is drawn faint."""
    STUB = 0.08          # m: what is left standing of a wall cut away
    FAINT = 0.12         # how solid a thing that cannot be cut down is drawn

    def __init__(self, m, base):
        self.m, self.base, self.was, self.next = m, base, {}, 0.
        self.robot = m.body_rootid[base]
        self.on = os.path.exists(os.path.join(run_dir(), "noclip"))

    def update(self, v, d):
        now = time.monotonic()
        if not self.on or now < self.next:
            return
        self.next = now + 0.1
        m, c = self.m, v.cam
        if c.type == mujoco.mjtCamera.mjCAMERA_FIXED:
            return                               # a camera on the robot looks out of it, not at it
        az, el = math.radians(c.azimuth), math.radians(c.elevation)
        fwd = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
        look = d.subtree_com[c.trackbodyid] if c.type == mujoco.mjtCamera.mjCAMERA_TRACKING else np.array(c.lookat)
        eye = np.array(look) - c.distance * fwd
        # the things cut away are put back whole for the search, or a wall already cut would not be met again
        for g, (size, pos, rgba, mat) in self.was.items():
            m.geom_size[g], m.geom_pos[g] = size, pos
        if self.was:
            mujoco.mj_kinematics(m, d)
        hide, geom = set(), np.zeros(1, np.int32)
        for off in ((0, 0, .1), (0, 0, .3), (.15, 0, .1), (-.15, 0, .1), (0, .15, .1), (0, -.15, .1)):
            target = d.xpos[self.base] + np.array(off)
            way = target - eye
            far = float(np.linalg.norm(way))
            if far < 1e-6:
                continue
            way, at, gone = way / far, eye.copy(), 0.
            for _ in range(12):                  # through one thing after another, up to the robot
                dist = mujoco.mj_ray(m, d, at, way, None, 1, self.robot, geom)
                if dist < 0 or gone + dist >= far - 0.02:
                    break
                g = int(geom[0])
                if m.body_rootid[m.geom_bodyid[g]] == self.robot:
                    break                        # the robot itself: the way to it is clear from here
                if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_PLANE:
                    hide.add(g)
                gone += dist + 0.01
                at = eye + way * gone
        for g in set(self.was) - hide:           # no longer in the way: whole again, as it was
            size, pos, rgba, mat = self.was.pop(g)
            m.geom_size[g], m.geom_pos[g], m.geom_rgba[g], m.geom_matid[g] = size, pos, rgba, mat
        for g in hide:
            if g not in self.was:
                self.was[g] = (m.geom_size[g].copy(), m.geom_pos[g].copy(), m.geom_rgba[g].copy(), int(m.geom_matid[g]))
            size, pos, rgba, mat = self.was[g]
            t, up = m.geom_type[g], d.geom_xmat[g].reshape(3, 3)[2, 2]
            k = 2 if t == mujoco.mjtGeom.mjGEOM_BOX else 1 if t == mujoco.mjtGeom.mjGEOM_CYLINDER else None
            if k is not None and up > 0.99 and size[k] > self.STUB / 2:
                # cut down: its foot stays where it stands, STUB of it is left (the height is along its own z)
                new, at = size.copy(), pos.copy()
                new[k] = self.STUB / 2
                at[2] = pos[2] - size[k] + self.STUB / 2
                m.geom_size[g], m.geom_pos[g] = new, at
            elif k is None or up <= 0.99:
                faint = (m.mat_rgba[mat] if mat >= 0 else rgba).copy()
                faint[3] = self.FAINT
                m.geom_rgba[g], m.geom_matid[g] = faint, -1
        if hide or self.was:
            mujoco.mj_kinematics(m, d)


def twin_scenes(sim, a):
    """Live collection: watch the real Beni, or drive it with the arrow keys (one link, one keyboard). With
    --bench, first: this sim's own Beni as the robot behind UCP, with the stack's estimate drawn over it."""
    from twin import TwinServer
    m, srv, kb = sim.m, TwinServer(), KeyboardSource()
    bench = []
    if a.bench:
        from bench_view import BenchSource
        bench = [BenchSource(sim, STEP, a, srv)]
    return bench + [TwinSource(m, STEP, kb, server=srv), TwinSource(m, STEP, kb, server=srv, drive=True)]


def run(a, ui):
    """ui=True: the normal view (Overlay, panels folded; Tab / Shift+Tab bring them back).
    ui=False: the debugger view, MuJoCo's stock viewer with its panels.
    Run under mjpython on macOS. F6 / F7 previous / next scene, F8 / F9 previous / next collection."""
    from mujoco import viewer as mjviewer
    use_scene(a)
    sim = Sim(a)
    m, d = sim.m, sim.d
    if a.hfov:
        m.cam_fovy[sim.cam] = math.degrees(2 * math.atan(math.tan(math.radians(a.hfov) / 2) * a.height / a.width))
    boxes, box_geoms = find_boxes(m)
    ego = [("ego", [EgoSource(sim, a.beni_firmware)])] if a.beni_firmware else []
    # "firmware": the robot's own firmware runs Beni (beni_firmware.py); every other collection is the sim's own
    fw = [("firmware", [FirmwareSource(sim, KeyboardSource())])] if a.beni_firmware else []
    # "board": the x5emu QEMU board's own firmware runs Beni through its serial lines (board_robot.py)
    fw += [("board", [BoardSource(sim, KeyboardSource())])]
    cols = ego + fw + [("manual", [KeyboardSource()])] + capture_collections(a.traces) + [("scripted", [BoxTour(boxes)]),
                                                                                ("live", twin_scenes(sim, a)),
                                                                                ("posture", [PostureSource(True), PostureSource(False)])]
    st = dict(col=next((i for i, c in enumerate(cols) if c[0] == a.start), 0), cur=0, pending=True, toggle_head=False, toggle_arm=False,
              ego_key=None, knock=False)
    # The Beni menu's toggles, kept across launches: mute (the board's speaker), cam_keep (Persist Camera: the view
    # the user set, cam_pose, is kept as it changes and put back at the next launch; the camera itself works as
    # always).
    prefs = load_prefs()
    pose = prefs.get("cam_pose")
    st.update(mute=bool(prefs.get("mute")), cam_keep=bool(prefs.get("cam_keep")),
              cam_pose=pose if isinstance(pose, dict) and "type" in pose else None, items={},
              window=window_frame(prefs.get("window")), bus_tab=prefs.get("bus_tab") if prefs.get("bus_tab") in (1, 2, 3, 4, 5, 6) else 0)

    def keep():
        save_prefs({k: st[k] for k in ("mute", "cam_keep", "cam_pose", "window", "bus_tab")})

    def keep_window():
        """Main thread, once the viewer's window exists: put it where it was when the sim last ran, and from then on
        keep its position and size whenever the user moves or resizes it."""
        import AppKit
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
            if window_frame(cur) and cur != st["window"]:
                st["window"] = cur
                keep()
        nc = AppKit.NSNotificationCenter.defaultCenter()
        q = AppKit.NSOperationQueue.mainQueue()
        st["window_obs"] = [nc.addObserverForName_object_queue_usingBlock_(n, win, q, moved) for n in
                            (AppKit.NSWindowDidMoveNotification, AppKit.NSWindowDidEndLiveResizeNotification,
                             AppKit.NSWindowDidResizeNotification)]
        moved(None)                     # and where it is now, so a window never touched is kept too

    def show_toggles():                  # main thread: the menu's check marks follow the toggles
        for k, it in st["items"].items():
            it.setState_(1 if st[k] else 0)

    def toggle(k):
        """One of the menu's toggles flipped, from the menu (main thread) or from F11 (the viewer's thread)."""
        import AppKit, board_robot
        st[k] = not st[k]
        if k == "mute":
            board_robot.set_mute(st[k])
        keep()
        print(f"{k}: {'on' if st[k] else 'off'}", flush=True)
        AppKit.NSOperationQueue.mainQueue().addOperationWithBlock_(show_toggles)

    def add_menu():
        """A "Beni" menu in the application's menu bar: Mute, Persist Camera, and Stand (the app's request over Wi-Fi)."""
        import AppKit
        global _MenuTarget
        try:
            _MenuTarget
        except NameError:
            class _MenuTarget(AppKit.NSObject):
                def toggle_(self, sender):
                    self.flip(str(sender.representedObject()))

                def stand_(self, sender):
                    print(app_stand(), flush=True)
        tgt = _MenuTarget.alloc().init()
        tgt.flip = toggle
        st["menu_target"] = tgt          # a menu item does not keep its target alive
        app = AppKit.NSApplication.sharedApplication()
        bar = app.mainMenu()
        if bar is None:
            bar = AppKit.NSMenu.alloc().init()
            app.setMainMenu_(bar)
        top = AppKit.NSMenuItem.alloc().initWithTitle_action_keyEquivalent_("Beni", None, "")
        menu = AppKit.NSMenu.alloc().initWithTitle_("Beni")
        menu.setAutoenablesItems_(False)
        for k, title in (("mute", "Mute"), ("cam_keep", "Persist Camera")):
            it = AppKit.NSMenuItem.alloc().initWithTitle_action_keyEquivalent_(title, "toggle:", "")
            it.setTarget_(tgt)
            it.setRepresentedObject_(k)
            menu.addItem_(it)
            st["items"][k] = it
        menu.addItem_(AppKit.NSMenuItem.separatorItem())
        it = AppKit.NSMenuItem.alloc().initWithTitle_action_keyEquivalent_("Stand (app, over Wi-Fi)", "stand:", "")
        it.setTarget_(tgt)
        menu.addItem_(it)
        top.setSubmenu_(menu)
        bar.addItem_(top)
        show_toggles()
    overlay = Overlay(sim) if ui else None
    if ui:      # the bus panel's other tabs, both read-only: monitor (the camera-board model's monitor socket), wifi (its log)
        overlay.nets = {1: A350Log(), 2: WifiLog(), 3: ConsoleLog(), 4: EmulatorLog(), 5: BlackboxLog(), 6: FaultLog()}
        for net in overlay.nets.values():
            net.start()
        overlay.bus_tab = st["bus_tab"]

        def chose(i):                        # main thread: a tab was clicked; remembered for the next launch
            st["bus_tab"] = i
            keep()
        overlay.chose = chose
        overlay.glass.on_pan = lambda: st.__setitem__("free_cam", True)     # main thread; taken in the sim loop
        st["pokes"] = collections.deque()    # Option + press / drag / release on the robot (main thread), taken in the sim loop
        overlay.glass.on_poke = lambda *e: st["pokes"].append(e)

    console = devconsole.Window(typing=lambda on: TYPING.__setitem__(0, on))      # Ctrl+~

    def posture():                       # sit / stand
        names = [c[0] for c in cols]
        if cols[st["col"]][0] != "posture":
            st["col"], st["cur"] = names.index("posture"), 0
        else:
            st["cur"] = 1 - st["cur"]
        st["pending"] = True

    # Letter shortcuts are chords, as in VS Code: Cmd+K, then the letter. The keys are taken from the application's
    # event queue before the viewer's window gets them, so the viewer acts only on a letter that completes a chord:
    #   Cmd+K          waits for a letter (the viewer never sees it)
    #   then Esc       stops waiting (the viewer never sees it)
    #   then a letter  X sits / stands, K knocks Beni over; any other letter goes to the viewer as that letter alone
    #   a letter with no Cmd+K before it does nothing
    # At launch the window comes to the front while the user may be typing elsewhere. The keys are taken before the
    # window exists; every key is dropped (quiet) until the user comes to the window: a click in it, or its
    # application becoming active again after the keyboard was handed back to the application that had it.
    chord = dict(armed=False, passed=set(), quiet=True)

    def chord_key(ev):
        import AppKit
        # Ctrl+~ (the key under Esc, with Control): the developer console, shown or put away.
        if ev.type() == AppKit.NSEventTypeKeyDown and ev.keyCode() == 50 and ev.modifierFlags() & AppKit.NSEventModifierFlagControl:
            if not ev.isARepeat():
                console.toggle()
            return None
        if console.win is not None and ev.window() == console.win:
            return ev                    # typed in the console: every key is the console's
        if ev.type() == AppKit.NSEventTypeLeftMouseDown:
            chord["quiet"] = False
            return ev
        if chord["quiet"]:
            return None
        held = ev.modifierFlags() & (AppKit.NSEventModifierFlagCommand | AppKit.NSEventModifierFlagControl | AppKit.NSEventModifierFlagOption)
        c = (ev.charactersIgnoringModifiers() or "").lower()
        letter = len(c) == 1 and "a" <= c <= "z"
        if ev.type() == AppKit.NSEventTypeKeyUp:     # the viewer gets the release of a press it got, and no other letter's
            if not letter:
                return ev
            passed = ev.keyCode() in chord["passed"]
            chord["passed"].discard(ev.keyCode())
            return ev if passed else None
        if letter and ev.isARepeat():
            return None
        if letter and c == "k" and held == AppKit.NSEventModifierFlagCommand:
            chord["armed"] = True
            return None
        if chord["armed"] and ev.keyCode() == 53:    # Esc
            chord["armed"] = False
            return None
        if not letter:
            return ev
        armed, chord["armed"] = chord["armed"], False
        # The letter counts with Cmd still down from the Cmd+K (Cmd+K+E in one go) as well as with it let go:
        # dropping it while Cmd was down made the chord work or not by how fast Cmd came up.
        if not armed or held & ~AppKit.NSEventModifierFlagCommand:
            return None
        if c == "x":
            posture()
            return None
        if c == "k":                                     # Cmd+K K: knock Beni over
            st["knock"] = True
            return None
        if isinstance(cols[st["col"]][1][st["cur"]], FirmwareSource):
            if c == "e":
                st["fw_ego"] = True      # the app's Ego switch, sent to the firmware in the sim loop
            return None
        in_ego = isinstance(cols[st["col"]][1][st["cur"]], EgoSource)
        if c == "e" and not in_ego and "ego" in [x[0] for x in cols]:
            # Cmd+K E from any other collection: Ego mode on (the ego collection, Ego switched on)
            st["col"], st["cur"], st["pending"] = [x[0] for x in cols].index("ego"), 0, True
            st["ego_key"] = "+"
            return None
        if in_ego and (c in EgoSource.KEYS or c == "e"):
            st["ego_key"] = c        # taken in the sim loop: E switches Ego off and on, the others ask for a motion
            return None
        chord["passed"].add(ev.keyCode())            # the viewer gets this one press
        return ev

    def take_keys():
        import AppKit
        st["monitor"] = AppKit.NSEvent.addLocalMonitorForEventsMatchingMask_handler_(
            AppKit.NSEventMaskKeyDown | AppKit.NSEventMaskKeyUp | AppKit.NSEventMaskLeftMouseDown, chord_key)

    def hand_back():
        """Give the keyboard back to the application that had it when the viewer was launched."""
        import AppKit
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

    def key(k):
        n = len(cols[st["col"]][1])
        if k == KEY_F5:                       # the scene from its start: the robot put back, the scene played again
            st["reset"] = True
            return
        if k == KEY_F6:
            st["cur"] = (st["cur"] - 1) % n
        elif k == KEY_F7:
            st["cur"] = (st["cur"] + 1) % n
        elif k == KEY_F10:
            st["toggle_head"] = True
            return
        elif k == KEY_F12:
            st["toggle_arm"] = True
            return
        elif k in (KEY_F8, KEY_F9):
            st["col"] = (st["col"] + (1 if k == KEY_F9 else -1)) % len(cols)
            st["cur"] = 0
        else:
            return
        st["pending"] = True

    import AppKit
    import objc
    st["front"] = AppKit.NSWorkspace.sharedWorkspace().frontmostApplication()   # who has the keyboard now
    with objc.autorelease_pool():       # queued before the window exists: no key reaches the viewer untaken
        AppKit.NSOperationQueue.mainQueue().addOperationWithBlock_(take_keys)
    # the window comes up where it was left, and behind the application the user is in, not in front of it first
    mine = AppKit.NSRunningApplication.currentApplication().processIdentifier()
    open_window_at(st["window"], st["front"] if st["front"] is not None and st["front"].processIdentifier() != mine else None)
    v = mjviewer.launch_passive(m, d, key_callback=key, show_left_ui=not ui, show_right_ui=not ui)
    # Event monitors belong to the main thread. The pool lets go of this thread's hold on the queued block now:
    # left in the thread's own pool it is released as the thread exits, after Python has shut down (a crash on quit).
    with objc.autorelease_pool():
        AppKit.NSOperationQueue.mainQueue().addOperationWithBlock_(hand_back)
        AppKit.NSOperationQueue.mainQueue().addOperationWithBlock_(add_menu)   # after the window: its menu bar exists
        AppKit.NSOperationQueue.mainQueue().addOperationWithBlock_(keep_window)
    base = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    # Both views: follow camera; the mouse orbit is kept as an offset on top of Beni's heading.
    cut = CutAway(m, base)
    follow = FollowCamera(v, m, base, d, distance=1.2 if ui else 1.1, elevation=-20. if ui else -18.,
                          head_q=sim.jq.get("head_yaw_joint"), pov_cam=sim.cam)
    if a.camera:
        v.cam.type, v.cam.fixedcamid = mujoco.mjtCamera.mjCAMERA_FIXED, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, a.camera)
    print("F5 reset scene, F6/F7 scene, F8/F9 collection, F10 camera body/head/head-cam/fixed (two-finger drag: free camera), live scene: F7 drive / F6 watch", flush=True)
    import board_robot
    board_robot.set_mute(st["mute"])
    robot_commands(console, board_robot)
    viewer_commands(console, dict(st=st, toggle=toggle, key=key, cols=cols, overlay=overlay,
                                  source=lambda: cols[st["col"]][1][st["cur"]]))
    FREE, FIXED = mujoco.mjtCamera.mjCAMERA_FREE, mujoco.mjtCamera.mjCAMERA_FIXED
    cam = dict(restored=False, saved=0.)

    def view():
        """The view as the user set it: which camera, and what the mouse did to it."""
        c = v.cam
        if c.type == FIXED:
            return {"type": "fixed", "id": int(c.fixedcamid)}
        if c.type == FREE:
            return {"type": "free", "mode": "fixed" if follow.mode == "fixed" else "free",
                    "azimuth": round(float(c.azimuth), 1), "elevation": round(float(c.elevation), 1),
                    "distance": round(float(c.distance), 3), "lookat": [round(float(x), 3) for x in c.lookat]}
        return {"type": "follow", "head": bool(follow.head), "offset": round(float(follow.offset), 1),
                "elevation": round(float(c.elevation), 1), "distance": round(float(c.distance), 3)}

    def camera(d, now):
        """The follow camera for this frame (under the viewer's lock). With Persist Camera on, the kept view is put
        back once at launch, and the view is kept whenever it has changed (at most once a second)."""
        c = v.cam
        p = st["cam_pose"]
        if not cam["restored"]:
            cam["restored"] = True
            if st["cam_keep"] and p:
                if p["type"] == "fixed":
                    c.type, c.fixedcamid = FIXED, p["id"]
                    follow.mode = "head camera"
                elif p["type"] == "free":
                    c.type = FREE
                    follow.mode = "fixed" if p.get("mode") == "fixed" else "free"
                    c.azimuth, c.elevation, c.distance = p["azimuth"], p["elevation"], p["distance"]
                    c.lookat[:] = p["lookat"]
                else:
                    follow.head = p["head"] and follow.head_q is not None
                    follow.mode = "head" if follow.head else "body"
                    follow.h = follow.ref(d)
                    follow.reset()
                    c.elevation, c.distance, follow.offset = p["elevation"], p["distance"], p["offset"]
                    c.azimuth = follow.set_az = follow.h + follow.offset
        follow.update(d)
        cut.update(v, d)
        if st["cam_keep"] and now - cam["saved"] >= 1.:
            cur = view()
            if cur != p:
                st["cam_pose"], cam["saved"] = cur, now
                keep()

    poke = Poke(m)
    n = lambda x: max(-1., min(1., (x - 1000) / 999))
    last_ch4, last_ch5, src, ch, vx, wz = 32, None, None, list(NEUTRAL), 0., 0.
    acc, last, label_next = 0., time.monotonic(), 0.
    while v.is_running():
        # Cocoa objects made on this thread (the panels' strings, colours, paths, images) are autoreleased; this
        # thread has no run loop to drain them, so each loop drains its own (without it they piled up, ~200 MB/s).
        with objc.autorelease_pool():
            now = time.monotonic()
            if st["toggle_head"]:
                st["toggle_head"] = False
                with v.lock():
                    on = follow.cycle(d)
                print(f"camera: {on}", flush=True)
            mode = st.pop("cam_set", None)                               # the console's camera <name>
            if mode:
                with v.lock():
                    follow.free(d) if mode == "free" else follow.set(mode, d)
                print(f"camera: {follow.mode}", flush=True)
            while st.get("pokes"):                                       # Option + drag: a hand on the robot
                kind, px, py, aspect, shift = st["pokes"].popleft()
                with v.lock():
                    if kind == "down":
                        if poke.down(m, d, v.opt, v.cam, v.perturb, px, py, aspect):
                            print(f"poke: holding {m.body(poke.body).name}", flush=True)
                    elif kind == "move":
                        poke.move(m, d, v.perturb, px, py, aspect, shift)
                    else:
                        board_robot.push(poke.up(d, v.perturb), None)
            if poke.body:
                with v.lock():
                    board_robot.push(poke.body, poke.force(m, d, v.perturb))     # the board's body is stepped in the link's process
            if st.pop("free_cam", False) and follow.mode != "free":      # a two-finger drag began
                with v.lock():
                    follow.free(d)
                print("camera: free (F10: back to the cameras)", flush=True)
            if st["toggle_arm"]:
                st["toggle_arm"] = False
                if isinstance(src, TwinSource):
                    with v.lock():
                        on = src.set_armed(not src.armed)
                    print("ARMED: arrow keys drive the real Beni" if on else "disarmed", flush=True)
            if st["knock"]:
                st["knock"] = False
                if on_board(src):
                    print("knock: not in the board scene (the sim does not move the board's body)", flush=True)
                else:
                    with v.lock():
                        sim.knock()
            if st.pop("fw_ego", False) and isinstance(src, FirmwareSource) and not on_board(src):
                src.ego(not src.ego_switch)
            if st["ego_key"] and isinstance(src, EgoSource):
                c, st["ego_key"] = st["ego_key"], None
                with v.lock():
                    if c in ("e", "+"):
                        src.ego.switch(True if c == "+" else not src.ego.enabled)
                        print(f"ego switch {'on' if src.ego.enabled else 'off'}", flush=True)
                    elif not src.ego.request(EgoSource.KEYS[c], "asked"):
                        print(f"ego: {EgoSource.KEYS[c]} not played ({'Ego is not active' if not src.ego.active else 'a higher priority motion is playing'})", flush=True)
            acc += now - last  # real time, all of it: the sim keeps the real robot's clock
            last = now
            if st.get("reset"):
                st["reset"] = False
                with v.lock():
                    TwinSource.hide(m, d)
                    v.user_scn.ngeom = 0
                    if hasattr(src, "reset_scene"):
                        src.reset_scene(sim)
                    else:
                        sim.reset()
                        mujoco.mj_forward(m, d)
                        src.start(sim)
                last_ch4, acc = 32, 0.
                if overlay:
                    overlay.reset()
                print(f"reset: {cols[st['col']][0]} / {src.name}", flush=True)
            if st["pending"]:
                st["pending"] = False
                with v.lock():
                    new = cols[st["col"]][1][st["cur"]]
                    # a change of scene or collection is the same robot going on: nothing is reset
                    src = new
                    show_boxes(m, box_geoms, isinstance(src, BoxTour))
                    TwinSource.hide(m, d)
                    v.user_scn.ngeom = 0
                    src.start(sim)
                last_ch4, acc = 32, 0.
                if overlay:
                    overlay.reset()   # the camera keeps the user's view
                print(f"{cols[st['col']][0]} / {src.name}", flush=True)
            Cost.start()
            with v.lock():
                while acc >= STEP:
                    acc -= STEP
                    if src.done() and isinstance(src, CaptureSource) and st["cur"] + 1 < len(cols[st["col"]][1]):
                        st["cur"] += 1  # scenes in a collection play through; the robot keeps its state
                        src = cols[st["col"]][1][st["cur"]]
                        src.start(sim)
                        print(f"{cols[st['col']][0]} / {src.name}", flush=True)
                    ch = src.sticks(sim) if not src.done() else NEUTRAL
                    code = (ch[4] >> 6) if ch[4] & 32 else 0
                    if ch[4] != last_ch4 and code:
                        print(f"  ch4 {ACTION_NAMES.get(code, code)}", flush=True)
                        if overlay:
                            overlay.action(code)
                        if code == 1 and not on_board(src):     # on the board the jump goes out on the remote
                            sim.jump()
                    last_ch4 = ch[4]
                    if len(ch) > 5 and ch[5] != last_ch5 and ch[5] in (554, 816) and not on_board(src):
                        sim.head.q = 0.0      # the real robot's posture command (sit 554 / stand 816) centres its head
                    last_ch5 = ch[5] if len(ch) > 5 else last_ch5
                    vx, wz = src.speeds(ch, n, a) if hasattr(src, "speeds") else (n(ch[0]) * a.vx_max, -n(ch[1]) * a.wz_max)
                    head_rate = -n(ch[2])
                    if isinstance(src, EgoSource):    # Ego acts at rest and gives way to the sticks
                        vx, wz, head_rate = src.ego.tick(vx, wz, head_rate, STEP)
                    if isinstance(src, FirmwareSource):   # the firmware's own controller moves the body (board: the board's)
                        src.drive(ch, STEP)
                    else:
                        sim.step(vx, wz, sim.head.step(head_rate, STEP))
            Cost.took("step")
            if isinstance(src, TwinSource):
                src.draw(v, m, d)
            if overlay:
                with v.lock():
                    camera(d, now)
                overlay.draw(v, cols, st["col"], st["cur"], src, ch, vx, wz,
                             None if isinstance(src, TwinSource) else (((ch[3] & 0x3F) - 31) / 31) * a.tilt_max)
            else:
                # Stock view: follow camera; corner label names collection, scene and time.
                with v.lock():
                    camera(d, now)
                if now >= label_next:
                    label_next = now + 0.25
                    v.set_texts((mujoco.mjtFontScale.mjFONTSCALE_100, mujoco.mjtGridPos.mjGRID_BOTTOMRIGHT,
                                 f"{cols[st['col']][0]}  /  {src.name}", src.status()))
            Cost.took("hud")
            v.sync()  # one render per loop; the physics above catches up to wall time
            Cost.took("sync")
            Cost.frame(now)
            # One loop per 1/30 s, and the wait is spent holding the viewer's lock: its render loop takes that lock for
            # every frame, so it draws one frame per loop here and no more. Left to itself it draws a frame for every
            # refresh of the display (120 a second on this one), and drawing the frames is what the window costs.
            with v.lock():
                time.sleep(max(0.001, 1 / 30 - (time.monotonic() - now)))


def on_board(src):
    """The board scene: the x5emu board's firmware is the robot's controller. The sim runs no policy of its own and
    moves nothing of the body there: no sim.step, jump, knock or head centring; it shows the board link's body."""
    return isinstance(src, BoardSource)


def not_niced(start):
    """Refuse to start the board scene at a lowered priority.

    The board link's threads ask for priority 47 to answer md_control within its 1.25 ms period; a nice value
    comes off that. zsh lowers its background jobs by 5 (BG_NICE), so `mjpython beni_view.py ... &` typed into
    zsh ran them at 42: replies landed late whenever another app was busy, md_control lost a quarter of them and
    dropped every motor (MotorOffline) about two minutes after standing. 2026-12-10, twice. A process cannot
    raise itself back, so it says so and stops. Launch with tools/sim/launch.sh board from /bin/sh, e.g.
      /bin/sh -c 'nohup tools/sim/launch.sh board >> sim.log 2>&1 &'"""
    nice = os.getpriority(os.PRIO_PROCESS, 0)
    if start == "board" and nice > 0:
        sys.exit(f"beni_view: started at nice {nice}; the board link would answer the firmware late and the motors "
                 "drop offline. Launch it un-niced: /bin/sh -c 'nohup tools/sim/launch.sh board >> sim.log 2>&1 &'")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--open-beni", required=True)
    ap.add_argument("--policy")
    ap.add_argument("--beni-firmware", help="Beni's own firmware, its /md partition extracted (fw/0300/mondo_fs): its policies and joint, motor, head and jump figures")
    ap.add_argument("--traces", required=True, help="directory of topic_trace.py *.sticks.csv")
    ap.add_argument("--vx-max", type=float, default=1.5, help="m/s at full stick")
    ap.add_argument("--wz-max", type=float, default=1.8, help="rad/s at full stick")
    ap.add_argument("--pan-max", type=float, default=math.radians(168), help="head yaw rad at ch2 = 1 (left); measured by head-sweep flow")
    ap.add_argument("--tilt-max", type=float, default=math.radians(45))
    ap.add_argument("--dev", action="store_true", help="debugger view: MuJoCo's stock viewer and panels (default: normal view)")
    ap.add_argument("--start", default="ego", help="collection to open on (ego, manual, live, scripted, ...; ego needs --beni-firmware)")
    ap.add_argument("--camera", help="open looking through this model camera (e.g. head_cam)")
    ap.add_argument("--bench", action="store_true", help="the live collection opens on Bench Beni: this sim's Beni is the robot behind UCP (bench_view.py)")
    ap.add_argument("--ucp-port", type=int, default=19007)
    ap.add_argument("--scene", help="python file with room(xml, plan, seated, clutter) -> xml: the scene Beni is put in")
    ap.add_argument("--seated", action="store_true", help="--scene: the person sits on a chair")
    ap.add_argument("--clutter", action="store_true", help="--scene: things standing and lying about the floor")
    ap.add_argument("--room", help="map file from soundboard/mapper/mapper.py --map: the room is built from it")
    ap.add_argument("--robot-sticks", action="store_true", help="--bench: throttle and yaw sticks act as on the real Beni (beni_sim.ROBOT_STICKS)")
    ap.add_argument("--truth-port", type=int, help="--bench: serve the sim's true state as JSON on this port (for tests)")
    ap.add_argument("--hfov", type=float, help="head camera's horizontal field of view, degrees (default: the model's 80)")
    ap.add_argument("--encoder", choices=["vt", "x265"], default="vt")
    ap.add_argument("--width", type=int, default=960)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--render-scale", type=float, default=0.5, help="main view render scale; below 1 renders at 1x instead of Retina 2x (default 0.5)")
    a = ap.parse_args()
    global RENDER_SCALE
    RENDER_SCALE = a.render_scale
    not_niced(a.start)
    run(a, ui=not a.dev)


if __name__ == "__main__":
    main()
