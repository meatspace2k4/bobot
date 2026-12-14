#!/usr/bin/env python3
"""A model of the player of the robot's coin game (the firmware's treasure hunt), in the board scene: the phone app
in a person's hands. The game itself runs on the board, all of it. This program is what the firmware expects at the
other end while it runs:

  * the app, open and connected for the whole game. The firmware gives the game's controls to whoever started it
    ("本局操控权归属 Phone") and stops the robot with RcLost 200 ms after that app's control words end, so the session
    is held from before the game starts until it is over;
  * the remote's game key held 2 s, which takes the robot into game selection (treasure hunt comes first);
  * the app's start request for the selected game (cmd/game/control_req, gameType 16, action 1);
  * the sticks, worked by what the player hears.

The app link is x5emu's own (lab/applink.py and the freewheel SDK): this program adds no protocol of its own.
The remote's key goes through the sim's remote, x5emu run/remote.sock (board_robot.py).

What the player hears: the robot's own speaker, as a person beside it does. The firmware plays the game's guide
beeps there; the board link reports the speaker's level in 10 ms pieces to x5emu run/heard.sock (board_robot.py
heard()). Read from the firmware's own log of a game ([COIN_DIAG]): the beeps are louder the better the robot points
at the coin (音量 0.20 at aim 0.38, 0.59 at aim 0.83) and closer together the nearer it is (间隔 252 ms at 2.0 m,
456 ms at 3.6 m). So the player turns a step at a time towards the louder side, drives forward while the beeps get
closer together, and aims again. It sees nothing: when driving forward stops bringing the beeps closer together it
takes that for something in the way, backs off and goes round.

    python3 tools/sim/coin_player.py [--seconds 300]
"""
import argparse
import collections
import os
import socket
import sys
import threading
import time

X5EMU = os.environ.get("BENI_X5EMU", os.path.expanduser("~/Developer/beni-re/x5emu"))
sys.path.insert(0, os.path.join(X5EMU, "lab"))
K_GAME = 0x80
TREASURE_HUNT, START = 16, 1


def say(msg):
    print(f"{time.strftime('%H:%M:%S')} {msg}", flush=True)


def remote(text):
    s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    s.sendto(text.encode(), os.path.join(X5EMU, "run", "remote.sock"))
    s.close()


def listen(c, heard):
    """Count what the robot publishes to the app, by topic, and keep the game's own messages."""
    from freewheel.zenoh import ALL_TAGS, iter_frames
    from freewheel.zenoh_pico import Put, ZenohPicoDecoder
    dec, prev = ZenohPicoDecoder(), c._user_on_message

    def on(channel, payload):
        if prev is not None:
            prev(channel, payload)
        if not payload or payload[0] not in ALL_TAGS:
            return
        try:
            for fr in iter_frames(bytes(payload)):
                if fr.is_data:
                    for m in dec.decode_batch(fr.payload):
                        if isinstance(m, Put):
                            heard[m.keyexpr] += 1
        except Exception:                    # a frame this reader cannot parse is not its business
            pass
    c._user_on_message = on


class Ears:
    """The speaker's level as it arrives at run/heard.sock: (time, level) every 10 ms while something plays."""
    QUIET = 0.002            # under this a piece is silence between beeps (the stream is exact zeros when silent)

    def __init__(self):
        path = os.path.join(X5EMU, "run", "heard.sock")
        if os.path.exists(path):
            os.unlink(path)
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.s.bind(path)
        self.got, self.lock = collections.deque(maxlen=3000), threading.Lock()
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            try:
                w = self.s.recv(4096).split()
                end, piece, levels = float(w[0]), float(w[1]), [float(v) for v in w[2:]]
                with self.lock:
                    for i, v in enumerate(levels):
                        self.got.append((end - (len(levels) - 1 - i) * piece, v))
            except (ValueError, IndexError, OSError):
                pass

    def listen(self, seconds):
        """Listen for `seconds`: (loudness, gap). loudness: the loudest piece of each beep, averaged; gap: the time
        from one beep's start to the next, averaged (s). (0, 0) when fewer than two beeps were heard."""
        t0 = time.time()
        time.sleep(seconds)
        with self.lock:
            got = [(t, v) for t, v in self.got if t >= t0]
        beeps, on = [], False                    # [start time, loudest piece]
        for t, v in got:
            if v > self.QUIET:
                if not on:
                    beeps.append([t, v])
                beeps[-1][1] = max(beeps[-1][1], v)
            on = v > self.QUIET
        if len(beeps) < 2:
            return 0., 0.
        gaps = [b[0] - a[0] for a, b in zip(beeps, beeps[1:])]
        return sum(b[1] for b in beeps) / len(beeps), sum(gaps) / len(gaps)


def request(c, applink, topic, timeout=3., **fields):
    """One app request and its reply, built by the firmware's own rules (applink.fw_encode), as applink --send does."""
    from freewheel import cmd_proto
    canon = cmd_proto.canonical_topic(topic)
    applink._reply_topic(canon)              # applink keeps the SDK's own reply rule on first use: before it is replaced
    build, rsp = cmd_proto.build_cmd, cmd_proto.response_topic
    cmd_proto.build_cmd = lambda t, seq=0, **kw: applink.fw_encode(cmd_proto.canonical_topic(t), seq, fields)
    cmd_proto.response_topic = lambda t: applink._reply_topic(cmd_proto.canonical_topic(t))
    try:
        r = c.request(canon, timeout=timeout, match_any_seq=True)
    finally:
        cmd_proto.build_cmd, cmd_proto.response_topic = build, rsp
    return None if r is None else r.get("data")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=300., help="how long to play (a game is 300 s)")
    ap.add_argument("--body", action="store_true", help="aim by turning the body, not the head")
    ap.add_argument("--gamepad", action="store_true",
                    help="a person plays, with a game controller (DualSense and others) through the app's own gamepad "
                         "mapping (gamepad.py); the program still holds the app's session and starts the game")
    a = ap.parse_args()
    import applink
    args = argparse.Namespace(host="127.0.0.1", port=29007, sdk=applink.DEFAULT_SDK, timeout=3.0, verbose=False,
                              identity=os.path.join(X5EMU, "run", "identity.json"), stand=True, height=0.11,
                              forward=0., turn=0., speed=1, hold=0.)
    leave = applink.station()                # the app's phone joins the robot's Wi-Fi, and stays
    heard = collections.Counter()
    c = None
    try:
        # The session. Without the robot's security session the robot ignores every word and request of this app
        # (it stays folded and no game starts), and the robot does not open one for a few seconds after an earlier
        # app has left: so it is opened again until it is there.
        for attempt in range(8):
            c = applink._client(args)
            applink._connect(c, args)        # with the word that asks the robot to stand
            if c._mdts is not None:
                break
            say("the robot did not open the app's security session; connecting again")
            applink._close(c)
            c = None
            time.sleep(6)
        if c is None:
            sys.exit("no security session with the robot: nothing was played")
        applink._defragment(c)
        listen(c, heard)
        ears = Ears()
        say("app connected; standing asked")
        for _ in range(100):                 # until the robot says it stands (its scheduler status, is_locked 0)
            if c.posture.get("locked") == 0:
                break
            time.sleep(0.2)
        say("robot standing" if c.posture.get("locked") == 0 else "the robot has not reported standing")
        time.sleep(4)
        for attempt in range(4):
            say("remote: game key held 2 s (game selection)")
            remote(f"press {K_GAME:#x} 2.0")
            time.sleep(5)
            r = request(c, applink, "cmd/game/control_req", version=1, gameType=TREASURE_HUNT, action=START)
            say(f"app: start treasure hunt -> {r}")
            if r is None:
                # Seen: the firmware took the request and started the game ([game_control_rsp] ret=0) while no reply
                # reached the app; the game key held again then ENDED that game ([GameCore] running -> inactive,
                # event=Exit). So with no reply the key is not pressed again.
                say("no reply to the start request reached the app; the game key is not pressed again")
                break
            if r.get("retCode") == 0:
                break
        else:
            sys.exit("the robot did not start the game")
        time.sleep(6)                        # the robot turns its circle and counts in
        end = time.time() + a.seconds
        if a.gamepad:
            import gamepad
            from freewheel.control import height_m_to_field
            pad, told = gamepad.Gamepad(note=say), False
            while time.time() < end:
                pad.pump(0.02)                   # the control word goes out 50 times a second
                if not pad.apply(c.state, height_m_to_field) and not told:
                    told = True
                    say("no game controller connected: switch it on (PS button); the robot waits")
            c.state.ch0 = c.state.ch1 = c.state.ch2 = c.state.ch3 = 0.
            say("time is up")
            return

        def sticks(forward, turn, seconds):
            c.state.ch0, c.state.ch1 = forward, turn
            time.sleep(seconds)
            c.state.ch0 = c.state.ch1 = 0.

        def head(turn, seconds):
            """The right stick: the head turns at a rate while it is held (the word's channel 2), the body stays."""
            c.state.ch2 = turn
            time.sleep(seconds)
            c.state.ch2 = 0.

        def start_game():
            for attempt in range(4):
                say("remote: game key held 2 s (game selection)")
                remote(f"press {K_GAME:#x} 2.0")
                time.sleep(5)
                r = request(c, applink, "cmd/game/control_req", version=1, gameType=TREASURE_HUNT, action=START)
                say(f"app: start treasure hunt -> {r}")
                if r and r.get("retCode") == 0:
                    time.sleep(6)
                    return True
            return False

        # The ears turn with the head. Whether the guide sound follows the head or the body is found by listening:
        # the head is turned first; if six steps of it change nothing that is heard, the body is turned instead.
        by_head, flat = not a.body, 0
        side, stuck, offset = 1, 0, 0        # offset: head steps away from straight ahead, + left (by this player's count)
        loud, gap = ears.listen(1.6)
        say(f"hear: loudness {loud:.3f}, beeps {gap * 1000:.0f} ms apart; aiming with the {'head' if by_head else 'body'}")
        silent = 0
        while time.time() < end:
            if c.posture.get("locked") == 1:     # the robot is folded: the game was ended under the player
                say("the robot is folded: the game has ended early (see the robot's faults). Standing and starting again")
                c.state.islock = True
                time.sleep(0.6)
                c.state.islock = False
                for _ in range(60):
                    if c.posture.get("locked") == 0:
                        break
                    time.sleep(0.2)
                time.sleep(3)
                if not start_game():
                    say("the robot did not start the game again")
                    break
                side, stuck, offset, silent = 1, 0, 0, 0
                loud, gap = ears.listen(1.6)
                continue
            turn = (lambda sd: head(0.5 * sd, 0.3)) if by_head else (lambda sd: sticks(0., 0.5 * sd, 0.35))
            if not loud:                     # silence: the coin is behind (the beeps fade out facing away). Turn to find it
                silent += 1
                if by_head and silent > 6:   # the head has gone as far as it goes: bring the body round under it
                    sticks(0., 0.5 * side, 1.0)
                    silent = 0
                else:
                    turn(side)
                    offset += side
                loud, gap = ears.listen(1.4)
                say(f"silent, {'head' if by_head else 'body'} turned {'left' if side > 0 else 'right'}: loudness {loud:.3f}")
                continue
            silent = 0
            # aim: a step to one side; louder, go on that way; quieter, come back and try the other side once
            for attempt in range(8):
                turn(side)
                offset += side
                new, gap2 = ears.listen(1.3)
                say(f"{'head' if by_head else 'body'} turned {'left' if side > 0 else 'right'} (now {offset:+d} steps): "
                    f"loudness {loud:.3f} -> {new:.3f}")
                flat = flat + 1 if new and abs(new - loud) < loud * 0.04 else 0
                if by_head and flat >= 6:
                    say("six head steps changed nothing that is heard: the guide sound follows the body. Aiming with the body")
                    head(-0.5 * (1 if offset > 0 else -1), 0.3 * abs(offset))      # the head back to straight ahead
                    by_head, offset, flat = False, 0, 0
                    break
                if new > loud * 1.04:
                    loud = new
                    continue
                if new and new < loud * 0.96:
                    side = -side
                    turn(side)               # back to where it was louder
                    offset += side
                    if attempt == 0:
                        continue             # the first step was the wrong way: try the other side
                break
            if by_head and offset:
                # the head now points at the coin, `offset` steps off the body's line: the body is brought round by as
                # much while the head is brought back, so both face it
                say(f"coin heard {abs(offset)} head steps to the {'left' if offset > 0 else 'right'}: turning the body under the head")
                n, sd = abs(offset), (1 if offset > 0 else -1)
                c.state.ch1, c.state.ch2 = 0.5 * sd, -0.5 * sd
                time.sleep(0.3 * n)
                c.state.ch1 = c.state.ch2 = 0.
                offset = 0
            # approach: forward while the beeps come closer together
            sticks(0.5, 0., 1.6)
            loud, new_gap = ears.listen(1.3)
            say(f"forward: beeps {gap * 1000:.0f} -> {new_gap * 1000:.0f} ms apart, loudness {loud:.3f}")
            stuck = stuck + 1 if gap and new_gap and new_gap > gap * 0.98 else 0
            gap = new_gap or gap
            if stuck >= 2:                   # two legs and no nearer: something is in the way
                say("no nearer after two legs: backing off and going round")
                sticks(-0.5, 0., 1.2)
                sticks(0., 0.5 * side, 1.0)
                sticks(0.5, 0., 1.8)
                stuck = 0
                loud, gap = ears.listen(1.3)
        c.state.ch0 = c.state.ch1 = 0.
        say("time is up")
    finally:
        if c is not None:
            applink._close(c)
        leave()


if __name__ == "__main__":
    main()
