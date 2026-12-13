"""The robot's ears in the board scene: what its microphone array hears, for x5emu's microphone socket (run/pdm.sock).

The sim makes no sound of its own. The game's sounds are the robot's: md_audio plays them on the board's I2S0 line
(run/i2s0.sock, 48 kHz, 2 channels, 32-bit slots). Here each of them is placed in the scene, at the coin it belongs
to, and reaches the three microphones from there: later and weaker with distance, and a few samples apart between
the microphones, which is what md_audio's sound-source localisation (SRP-PHAT over the pairs) reads a direction from.
With no coin placed the sound is at the robot's own speaker.

The microphones are md_audio's (md_audio_processing_config.json, "ssl"): three, 43 mm apart, on capture channels
0, 2 and 4 of six, at [0.0215, 0.012413], [-0.0215, 0.012413] and [0, -0.024826] m. ASSUMED, not read from the
firmware: the array's x is the head's right and its y the head's front; samples are signed 32-bit.

Wire format (x5emu hw/arm/x5_lz110.c, x5_pdm): frames of 8 channels, signed 32-bit little-endian, 48 kHz.
"""
import math
import os
import socket
import threading
import time

import numpy as np

RATE = 48000
BLOCK = 960                      # frames a block: 20 ms, one capture period
MICS = ((0.0215, 0.012413118), (-0.0215, 0.012413118), (0.0, -0.024826236))    # array x, y (m)
CHANNELS = (0, 2, 4)             # the capture channels the microphones are on
SOUND = 343.0                    # m/s, md_audio's own figure
MIC_UP = 0.30                    # m: the microphones above the base body's origin (top of the head)
SPEAKER = (0.05, 0.0, 0.15)      # m, in the body's frame: where the robot's own speaker is
NEAR = 0.15                      # m: no source is nearer than this to a microphone (its level stops rising)
REACH = 0.25                     # m: a coin the robot comes this near is taken
KEEP = RATE * 2                  # samples of the robot's playback kept


def coins_from_env():
    """BENI_COINS="x,y;x,y": where the coins are placed in the scene (m, world). None placed if unset."""
    out = []
    for part in os.environ.get("BENI_COINS", "").split(";"):
        try:
            x, y = (float(v) for v in part.split(","))
            out.append((x, y, 0.05))
        except ValueError:
            pass
    return out


class Ears:
    """Feeds x5emu's microphone socket from the robot's own playback. heard(bytes) takes the I2S0 stream; pose() gives
    the base's position, its heading and the head's yaw."""

    def __init__(self, path, pose, note=print, coins=None):
        self.path, self.pose, self.note = path, pose, note
        self.coins = list(coins_from_env() if coins is None else coins)
        self.lock = threading.Lock()
        self.played = np.zeros(KEEP, np.float32)      # the playback's last samples, mono, newest last
        self.count = 0                                # samples of playback taken so far
        self.rest = b""

    def place(self, coins):
        with self.lock:
            self.coins = [(float(x), float(y), 0.05) for x, y in coins]

    def heard(self, b):
        """The board's I2S0 bytes as they arrive: stereo, 32-bit slots."""
        b = self.rest + b
        n = len(b) // 8 * 8
        self.rest = b[n:]
        if not n:
            return
        mono = np.frombuffer(b[:n], "<i4").reshape(-1, 2).mean(axis=1).astype(np.float32) / 2147483648.0
        with self.lock:
            k = len(mono)
            if k >= KEEP:
                self.played[:] = mono[-KEEP:]
            else:
                self.played[:-k] = self.played[k:]
                self.played[-k:] = mono
            self.count += k

    def source(self, at):
        """Where the sound is now: the nearest coin still placed, else the robot's speaker. A coin reached is taken."""
        x, y, z, heading, _ = at
        with self.lock:
            for c in list(self.coins):
                if math.hypot(c[0] - x, c[1] - y) < REACH:
                    self.coins.remove(c)
                    self.note(f"[ears] coin at ({c[0]:.2f}, {c[1]:.2f}) reached; {len(self.coins)} left")
            if self.coins:
                return min(self.coins, key=lambda c: math.hypot(c[0] - x, c[1] - y))
        ch, sh = math.cos(heading), math.sin(heading)
        return (x + ch * SPEAKER[0] - sh * SPEAKER[1], y + sh * SPEAKER[0] + ch * SPEAKER[1], z + SPEAKER[2])

    def block(self, at, end):
        """One block for the three microphones, (BLOCK, 3) float: the playback up to sample `end`, from the source."""
        x, y, z, heading, head = at
        src = self.source(at)
        yaw = heading + head
        cy, sy = math.cos(yaw), math.sin(yaw)
        out = np.zeros((BLOCK, 3), np.float32)
        with self.lock:
            played, count = self.played.copy(), self.count
        t = np.arange(end - BLOCK, end, dtype=np.float64)
        for i, (ax, ay) in enumerate(MICS):
            # array x: the head's right, array y: the head's front (see the module's note)
            mx = x + cy * ay + sy * ax
            my = y + sy * ay - cy * ax
            d = max(NEAR, math.dist((mx, my, z + MIC_UP), src))
            pos = t - d / SOUND * RATE - (count - KEEP)       # where each output sample is in `played`
            ok = (pos >= 0) & (pos < KEEP - 1)
            lo = np.clip(pos.astype(np.int64), 0, KEEP - 2)
            frac = (pos - lo).astype(np.float32)
            out[:, i] = np.where(ok, played[lo] * (1 - frac) + played[lo + 1] * frac, 0.) * (NEAR / d)
        return out

    def run(self):
        said = False
        while True:
            try:
                s = socket.socket(socket.AF_UNIX)
                s.connect(self.path)
            except OSError:
                time.sleep(2)
                continue
            if not said:
                said = True
                self.note(f"[ears] feeding the microphones at {self.path}; coins placed: {self.coins or 'none'}")
            frames = np.zeros((BLOCK, 8), "<i4")
            due = time.monotonic()
            try:
                while True:
                    due += BLOCK / RATE
                    time.sleep(max(0., due - time.monotonic()))
                    with self.lock:
                        end = self.count - BLOCK          # a block behind the newest playback: it has all arrived
                    mics = self.block(self.pose(), end)
                    for i, ch in enumerate(CHANNELS):
                        frames[:, ch] = np.clip(mics[:, i], -1., 1.) * 2147483647.0
                    s.sendall(frames.tobytes())
            except OSError:
                pass
            s.close()
