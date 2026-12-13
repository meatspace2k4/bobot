"""What the board's microphones deliver, for the viewer's graph.

x5emu's board model sends each capture block of its first microphone stream to run/mics.sock exactly as its DMA
writes it into the board's memory (x5_lz110.c x5_mic_heard): 48 kHz, 2 channels (microphones 0 and 1), signed 32-bit
little-endian, silence included when nothing feeds the microphones. This keeps the last SPAN seconds of microphone 0
as COLUMNS (lowest, highest) pairs, full scale = 1, newest last. Nothing is drawn of anything but those samples.
"""
import collections
import threading
import time

import numpy as np

import boardsock

SPAN, COLUMNS, RATE = 3., 260, 48000
PER = int(RATE * SPAN / COLUMNS)        # samples in one column


class Heard:
    def __init__(self, path):
        self.path = path
        self.columns = collections.deque(maxlen=COLUMNS)     # (lowest, highest) of PER samples
        self.connected, self.blocks = False, 0
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        while True:
            try:
                c = boardsock.stream(self.path)
            except OSError:
                time.sleep(2)
                continue
            self.connected, rest, part = True, b"", np.empty(0, np.float32)
            try:
                while True:
                    b = c.recv(65536)
                    if not b:
                        break
                    b = rest + b
                    n = len(b) // 8 * 8
                    rest = b[n:]
                    part = np.concatenate([part, np.frombuffer(b[:n], "<i4")[0::2] / np.float32(2 ** 31)])
                    k = len(part) // PER
                    if k:
                        cut = part[:k * PER].reshape(k, PER)
                        self.columns.extend(zip(cut.min(1).round(4).tolist(), cut.max(1).round(4).tolist()))
                        part = part[k * PER:]
                    self.blocks += 1
            except OSError:
                pass
            c.close()
            self.connected = False
            self.columns.clear()

    def view(self):
        """(columns, connected): the (lowest, highest) pairs to draw, oldest first."""
        return tuple(self.columns), self.connected
