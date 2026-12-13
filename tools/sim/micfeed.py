#!/usr/bin/env python3
"""This Mac's own microphone as what the robot hears, in the board scene.

The board's microphone array is x5emu's run/pdm.sock (hw/arm/x5_lz110.c, x5_pdm): frames of 8 channels, signed 32-bit
little-endian, 48 kHz; md_audio's three microphones are capture channels 0, 2 and 4 (md_audio_processing_config.json,
"ssl"; see ears.py). Here the Mac's built-in microphone is put on all three, the same sample at the same moment and
the same level: a sound in the middle of the head, at no direction from it.

The microphone is read with SoX (`sox -t coreaudio NAME`), which makes it 48 kHz mono 32-bit whatever the device
runs at. The program that starts this (Terminal) needs macOS's permission to use the microphone; without it SoX
delivers silence or nothing, and that is said here once.

  python3 tools/sim/micfeed.py [--device "MacBook Pro Microphone"] [--x5emu ~/Developer/beni-re/x5emu]
"""
import argparse
import os
import shutil
import subprocess
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import boardsock

RATE, BLOCK = 48000, 480          # 10 ms a block: what the robot hears is this much behind the microphone, and SoX's own buffer
CHANNELS = (0, 2, 4)              # md_audio's three microphones among the 8 channels of a frame
# How far the Mac's samples are turned down for the board. 0: the emulator now shifts each 32-bit sample to the
# 24-bit right-justified word the PDM controller delivers (the X5 driver packs S24_3LE from a word's low three bytes).
# The -24 dB used before was measured against the unshifted words, which md_audio read 256 times too loud and wrapped
# (its CLIPPING 1.2-2.4 % and raw_rms 0.57 for speech at -20 dBFS). The PDM PGA's dB scale (md_audio sets code 31)
# is in the controller's hardware and is not applied here.
GAIN_DB = 0.


def at_board_priority():
    """This thread at the fixed priority the board's own threads run at (47, as x5emu and the sim's link set theirs).
    At the default priority, on a Mac whose cores the emulator and the sim fill, this program and SoX were let run
    late: SoX dropped captured samples (998 "buffer overrun" in 6 minutes) and the emulator, finding no samples
    waiting, gave the board silence instead (md_audio: raw_rms=0.000000 silence_ms=504 in the middle of a song, the
    music gate closed and the beat lost). Called in this process and, before exec, in SoX's."""
    import ctypes
    lib = ctypes.CDLL("/usr/lib/libSystem.B.dylib")

    class Param(ctypes.Structure):
        _fields_ = [("sched_priority", ctypes.c_int), ("opaque", ctypes.c_char * 4)]
    lib.pthread_self.restype = ctypes.c_void_p
    lib.pthread_setschedparam(ctypes.c_void_p(lib.pthread_self()), 2, ctypes.byref(Param(47)))


def log(msg):
    print(f"{time.strftime('%H:%M:%S')} {msg}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", default="MacBook Pro Microphone", help="the CoreAudio input's name")
    ap.add_argument("--x5emu", default=os.environ.get("BENI_X5EMU") or os.path.expanduser("~/Developer/beni-re/x5emu"))
    a = ap.parse_args()
    sox = shutil.which("sox") or "/opt/homebrew/bin/sox"
    path = os.path.join(a.x5emu, "run", "pdm.sock")
    at_board_priority()
    while True:
        try:
            s = boardsock.stream(path)
        except OSError:
            time.sleep(2)
            continue
        mic = subprocess.Popen([sox, "-q", "--buffer", "8192", "-t", "coreaudio", a.device,
                                "-t", "raw", "-e", "signed", "-b", "32", "-c", "1", "-r", str(RATE), "-"],
                               stdout=subprocess.PIPE, bufsize=0, preexec_fn=at_board_priority)
        log(f"[mic] '{a.device}' to the robot's three microphones at {path}, the same on each (the middle of its head)")
        frames = np.zeros((BLOCK, 8), "<i4")
        GAIN = 10 ** (GAIN_DB / 20)
        n, peak, told = 0, 0, time.monotonic()
        # 40 ms of silence first: the emulator fills each of its capture streams from what has arrived, a 20 ms block
        # at a time and each stream at its own moment. A stream that finds less than a block pads it with silence and
        # is from then on later than the others, which the board reads as a direction. With this much waiting no
        # stream finds less than a block.
        s.sendall(np.zeros((RATE // 25, 8), "<i4").tobytes())
        try:
            while True:
                b = b""
                while len(b) < BLOCK * 4:
                    d = mic.stdout.read(BLOCK * 4 - len(b))
                    if not d:
                        raise EOFError
                    b += d
                x = (np.frombuffer(b, "<i4") * GAIN).astype("<i4")
                for ch in CHANNELS:
                    frames[:, ch] = x
                s.sendall(frames.tobytes())
                n += BLOCK
                peak = max(peak, int(np.abs(x.astype(np.int64)).max()))
                if time.monotonic() - told >= 10:
                    db = 20 * np.log10(peak / 2147483648.0) if peak else float("-inf")
                    log(f"[mic] {n / RATE:.0f} s sent; loudest in the last 10 s {db:.0f} dBFS"
                        + ("  (silence: has Terminal the microphone permission?)" if peak == 0 else ""))
                    peak, told = 0, time.monotonic()
        except EOFError:
            log(f"[mic] SoX stopped giving samples (exit {mic.poll()}): no device of that name, or no permission")
        except OSError:
            log("[mic] the board's microphone socket is gone; trying again")
        mic.kill()
        s.close()
        time.sleep(2)


if __name__ == "__main__":
    main()
