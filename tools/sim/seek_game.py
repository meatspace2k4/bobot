"""Hide-and-seek, the scene's own part: no program is run beside the scene for it.

The game is the board's (md_function_v2's treasure hunt, changed by x5emu lab/game_patch.py). It takes its coin's
place, a place to look at and the way to the coin from /tmp/coin on the board, drives the robot along that way itself,
turns its heading onto the place to look at when it is at the coin, and then ENDS ITSELF: round and game mode, by the
game's own way out. Its coin is never taken. It is started as any game is: the remote's game key held, then the app's
start request.

The coin is before the cutout's picture (seek.Seek.coin) and the place to look at is the cutout. The game is the
robot's ride there; once it has ended, the stock firmware's person pipeline, which a game halts, runs again.

While the scene runs, this watches the firmware's game line ([COIN_DIAG], ten a second while a game runs) and its
[GameCore] lines through the board's console (x5emu con.py), and writes /tmp/coin anew AT EVERY LOOK, from the
firmware's newest pose line and the robot's true pose at that line's own time. The firmware steers by its own
position, which comes away from the true one as the robot drives (seen: 2 m in 21 m); given anew at every look, the
way never rests on that position for longer than one look, and nothing here measures how far it has come away.
The game is not ended from here, except when the robot is stuck (the remote's game key held, x5emu run/remote.sock).
When the game's lines stop, where the robot truly stands is said: at the coin with its heading on the cutout, or not."""
import base64
import math
import os
import re
import socket
import struct
import subprocess
import threading
import time

N = r"([-+]?[\d.]+)"
DIAG = re.compile(rf"(\d\d:\d\d:\d\d\.\d+)[^\n]*?距离={N}m 方位={N}deg \| 金币@\({N},{N}\) 机器人@\({N},{N}\) yaw={N}deg"
                  rf"[^\n]*?得分=(\d+)[^\n]*?存活={N}s")
START = re.compile(r"(\d\d:\d\d:\d\d\.\d+)[^\n]*?\[GameCore\] preview -> preparing \(event=Start")
LOG = "/blackbox/log/sortie_latest/system/usr/message"
POINTS = 60          # the most way points the game's code reads (x5emu lab/game/hook.c)
EVERY = 1.           # s between two looks at the game
NEAR = 0.5           # m from the coin, at most: at the coin
FACING = 8.          # degrees the heading is off the cutout, at most: on the cutout
LOOKS = 3            # looks in a row without a new game line: the game's lines have stopped
HOLD = 2.5           # s the remote's game key is held to end the game of a robot that is stuck
K_GAME = 0x80
BEGUN = 20.          # s after the start a [COIN_DIAG] line must have come
STALLED = 6.         # s without coming nearer the coin along the way: stuck, once
STUCK = 3            # such in a row: the game is ended, failed


def parse(out):
    """The newest [COIN_DIAG] line in `out`: dict of time (the board's, as written), distance, bearing, coin (x, y),
    robot (x, y), yaw (deg), score, alive (s the coin has lived). None if there is none."""
    m = None
    for m in DIAG.finditer(out):
        pass
    if m is None:
        return None
    v = [float(x) for x in m.groups()[1:8]]
    return {"time": m.group(1), "distance": v[0], "bearing": v[1], "coin": (v[2], v[3]), "robot": (v[4], v[5]),
            "yaw": v[6], "score": int(m.group(9)), "alive": float(m.group(10))}


def way_file(coin, look, points):
    """The shell line that puts a way in /tmp/coin as the game reads it: the coin's x, y, the x, y of the place to
    look at, then every point of the way (its last one the coin), float32 little-endian; written beside it and put in
    place in one step. One line short enough for a console (the whole file is 496 bytes at most)."""
    points = list(points)[-POINTS:]
    data = struct.pack("<ffff", *coin, *look) + b"".join(struct.pack("<ff", *p) for p in points)
    return f"echo {base64.b64encode(data).decode()} | base64 -d > /tmp/coin.new && mv -f /tmp/coin.new /tmp/coin"


class Game:
    """state: "idle" (no game), "starting" (the app's start seen, no game line yet), "playing" (the way is given at
    every look), "over" (failed: nothing more until the game's lines stop)."""

    def __init__(self, seek, x5emu, note=print, board=None, remote=None, clock=time.time, wait=time.sleep, run=True):
        self.seek, self.x5emu, self.note = seek, x5emu, note
        self.board, self.remote = board or self.console, remote or self.hand
        self.clock, self.wait = clock, wait
        self.state, self.last, self.start, self.quiet = "idle", None, False, 0
        if run:
            threading.Thread(target=self.run, daemon=True).start()

    def console(self, cmd, seconds=20):
        """A command on the board's console (x5emu con.py): its output, console noise and all. '' if it failed."""
        try:
            r = subprocess.run(["python3", "con.py", cmd, str(seconds)], cwd=self.x5emu, capture_output=True,
                               timeout=seconds + 30)
            return r.stdout.decode("utf-8", "replace")
        except (OSError, subprocess.SubprocessError):
            return ""

    def hand(self, text):
        """A hand on the remote: a datagram to the sim's remote (x5emu run/remote.sock, board_robot.py)."""
        s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            s.sendto(text.encode(), os.path.join(self.x5emu, "run", "remote.sock"))
        finally:
            s.close()

    def look(self):
        """(the game's newest line, parsed, or None; the robot's true pose at that line's own time, its pose now
        without a line; the time, as written, of the newest start of a game in the log, or None)."""
        out = self.board(f"tail -c 200000 {LOG} | grep -a 'COIN_DIAG' | tail -1; "
                         f"tail -c 200000 {LOG} | grep -a 'GameCore. preview -> preparing' | tail -1")
        g = parse(out)
        at = self.seek.pose_at(g["time"]) if g else self.seek.pose()
        start = None
        for start in START.finditer(out):
            pass
        return g, at, start.group(1) if start else None

    def give(self, g, at):
        """The way from the robot to the coin, to the game, with the cutout as the place to look at. g: the game's
        line, at: the robot's true pose at that line's time. False if there is no way to give."""
        f = g["robot"][0], g["robot"][1], math.radians(g["yaw"])
        pts = self.seek.route(*f, at)
        if pts is None:
            return False
        look = self.seek.in_firmware(*f, at)
        self.board(way_file(pts[-1], look, pts))
        self.given += 1
        if self.given == 1:
            self.note(f"[seek] the way is given: {len(pts)} way points, the coin at ({pts[-1][0]:.2f}, {pts[-1][1]:.2f}) "
                      f"and the cutout at ({look[0]:.2f}, {look[1]:.2f}) in the firmware's frame; given anew at every look")
        return True

    def end(self):
        """The game is ended from outside: the remote's game key held HOLD s, then /tmp/coin removed."""
        self.remote(f"press {K_GAME:#x} {HOLD}")
        self.wait(HOLD)
        self.board("rm -f /tmp/coin /tmp/coin.new")

    def step(self):
        """One look at the game, and what follows from it."""
        g, at, start = self.look()
        now = self.clock()
        fresh = g is not None and self.last is not None and g["time"] != self.last["time"]
        self.last = g or self.last
        new = self.start is not False and start is not None and start != self.start
        self.start = start if start is not None or self.start is False else self.start
        self.quiet = 0 if fresh else self.quiet + 1

        if self.state == "idle":
            if fresh:
                self.begin(g, at, now)
            elif new:
                self.state, self.asked = "starting", now
        elif self.state == "starting":
            if fresh:
                self.begin(g, at, now)
            elif now - self.asked > BEGUN:
                said = self.board(f"tail -c 3000000 {LOG} | grep -a -e 'GameCore\\]' -e 'CoinEating\\]' | tail -6 | cut -c1-300")
                said = [line for line in said.splitlines() if "[GameCore]" in line or "[CoinEating]" in line]
                self.note(f"[seek] FAILED: the game did not start: no [COIN_DIAG] line within {BEGUN:.0f} s of the "
                          f"start. Nothing is given. The firmware's game lines:\n" + "\n".join(said))
                self.state = "idle"
        elif self.state == "playing":
            if self.quiet >= LOOKS:
                self.ended()
            elif fresh:
                self.play(g, at, now)
        elif self.state == "over":
            if self.quiet >= LOOKS:
                self.state = "idle"

    def begin(self, g, at, now):
        """A game runs: it is given the way."""
        self.state, self.given = "playing", 0
        self.best, self.since, self.stuck = None, now, 0
        if not self.give(g, at):
            self.state = "over"                          # no place to stand before the cutout (seek.Seek.coin)

    def play(self, g, at, now):
        """A look at a running game: the way anew; and whether the robot is stuck."""
        self.give(g, at)
        d, a = self.seek.arrived()
        if d <= NEAR:
            return                                       # at the coin: the game turns it onto the cutout and ends
        left = self.seek.along()[1]
        if self.best is None or left < self.best - 0.15:
            self.best, self.since, self.stuck = left, now, 0
        elif now - self.since > STALLED:
            self.stuck += 1
            self.since = now
            if self.stuck >= STUCK:
                self.note(f"[seek] FAILED: stuck at ({at[0]:.2f}, {at[1]:.2f})")
                self.end()
                self.state = "over"
            else:
                self.note(f"[seek] the robot has not come nearer the coin for {STALLED:.0f} s")

    def ended(self):
        """The game's lines have stopped: /tmp/coin is removed, and where the robot truly stands is said."""
        self.board("rm -f /tmp/coin /tmp/coin.new")
        d, a = self.seek.arrived()
        if d <= NEAR and abs(a) <= FACING:
            self.note(f"[seek] the game has ended: the robot stands {d:.2f} m from the coin, its heading "
                      f"{abs(a):.0f} degrees off the cutout")
        else:
            self.note(f"[seek] the game ended before the coin: the robot is {d:.2f} m from it, its heading "
                      f"{abs(a):.0f} degrees off the cutout")
        self.state = "idle"

    def run(self):
        while True:
            self.wait(EVERY)
            if self.seek.floor is None:
                continue
            try:
                self.step()
            except (ValueError, IndexError, OSError) as e:
                self.note(f"[seek] {type(e).__name__}: {e}")
