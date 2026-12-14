"""Hide-and-seek, the scene's own part: no program is run beside the scene for it.

The game is the board's (md_function_v2's treasure hunt, changed by x5emu lab/game_patch.py: it takes its coin's
place and the way to it from /tmp/coin on the board and drives the robot along that way itself). It is started as
any game is: the remote's game key held (the viewer's console: `game 2000`), then started from the app or the remote.

While the scene runs, this watches the firmware's own game line ([COIN_DIAG], ten a second while a game runs) through
the board's console (x5emu con.py). When a game has begun, or the robot has stopped short of the cutout, it asks the
scene (seek.Seek.route) for the way from the robot to the cutout in the firmware's frame and writes it to /tmp/coin.
The cutout stays where the scene put it."""
import re
import struct
import subprocess
import threading
import time

N = r"([-+]?[\d.]+)"
DIAG = re.compile(rf"(\d\d:\d\d:\d\d\.\d+)[^\n]*?距离={N}m 方位={N}deg \| 金币@\({N},{N}\) 机器人@\({N},{N}\) yaw={N}deg"
                  rf"[^\n]*?得分=(\d+)[^\n]*?存活={N}s")
LOG = "/blackbox/log/sortie_latest/system/usr/message"
POINTS = 60          # the most way points the game's code reads (x5emu lab/game/hook.c)
EVERY = 3.           # s between two looks at the game
NEW = 8.             # s a coin has lived at most to count as just placed
STALLED = 6.         # s without coming nearer the cutout: the way is given again, from where the robot is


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


def way_file(points):
    """The shell lines that put a way in /tmp/coin as the game reads it: the coin's x, y (the way's last point), then
    every point, float32 little-endian; written beside it and put in place in one step. Short lines: they go through
    a console."""
    points = list(points)[-POINTS:]
    data = struct.pack("<ff", *points[-1]) + b"".join(struct.pack("<ff", *p) for p in points)
    lines = []
    for k in range(0, len(data), 160):
        esc = "".join("\\x%02x" % c for c in data[k:k + 160])
        lines.append(f"printf '{esc}' {'>' if k == 0 else '>>'} /tmp/coin.new")
    lines[-1] += " && mv -f /tmp/coin.new /tmp/coin"
    return lines


def due(g, last, given, since_nearer, now):
    """Whether the way is to be given now. g: the game's line (parse); last: the line of the look before, or None;
    given: when the way was last given (0: not in this game); since_nearer: when the robot last came nearer the
    cutout. A game runs while its lines' times change."""
    if g is None or last is None or g["time"] == last["time"]:
        return False                                     # no game, or its first look: the next one tells
    if not given:
        return True
    if g["alive"] < NEW and now - given > NEW + EVERY:   # a coin placed since: a new round, or the next coin
        return True
    return now - since_nearer > STALLED and now - given > STALLED


class Game:
    def __init__(self, seek, x5emu, note=print, board=None):
        self.seek, self.x5emu, self.note = seek, x5emu, note
        self.board = board or self.console
        threading.Thread(target=self.run, daemon=True).start()

    def console(self, cmd, seconds=20):
        """A command on the board's console (x5emu con.py): its output, console noise and all. '' if it failed."""
        try:
            r = subprocess.run(["python3", "con.py", cmd, str(seconds)], cwd=self.x5emu, capture_output=True,
                               timeout=seconds + 30)
            return r.stdout.decode("utf-8", "replace")
        except (OSError, subprocess.SubprocessError):
            return ""

    def give(self, g):
        pts = self.seek.route(g["robot"][0], g["robot"][1], g["yaw"] * 3.14159265 / 180)
        for line in way_file(pts):
            self.board(line)
        self.note(f"[seek] a game runs on the board: it is given the way to the cutout, {len(pts)} points, its coin at "
                  f"({pts[-1][0]:.2f}, {pts[-1][1]:.2f}) in its own frame (it has the robot at ({g['robot'][0]:.2f}, "
                  f"{g['robot'][1]:.2f}), heading {g['yaw']:.0f} deg)")

    def run(self):
        last, given, best, since, quiet = None, 0., None, time.time(), 0
        while True:
            time.sleep(EVERY)
            if self.seek.floor is None:
                continue
            g = parse(self.board(f"tail -c 200000 {LOG} | grep -a 'COIN_DIAG' | tail -1"))
            now = time.time()
            running = g is not None and last is not None and g["time"] != last["time"]
            if running:
                quiet = 0
                straight = float(self.seek.way().split()[2])
                if best is None or straight < best - 0.15:
                    best, since = straight, now
                if due(g, last, given, since, now):
                    try:
                        self.give(g)
                    except (ValueError, IndexError, OSError) as e:
                        self.note(f"[seek] the way was not given: {type(e).__name__}: {e}")
                    given, best, since = now, None, now
                elif g["score"] != last["score"]:
                    self.note(f"[seek] the firmware took its coin at the cutout: score {g['score']}; the robot is "
                              f"{straight:.2f} m from the cutout")
            else:
                quiet += 1
                if quiet == 4 and given:                 # the game is over: the next one is given its way anew
                    given = 0.
                    self.board("rm -f /tmp/coin /tmp/coin.new")
                    self.note("[seek] the game on the board has ended")
            last = g or last
