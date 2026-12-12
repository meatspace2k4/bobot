"""The robot's UWB module (ttyS7, image uwb_robot.bin) and the remote's pairing, as far as the board sees them.
Read from the firmware (x5emu scratch notes uwb_pairing.md, uwb_v0_frames.md; module addresses M:, remote 0701 R:):

  pair key     the remote's stick MCU (0702) reports its pair key in bit 0 of P1 of its reports while it is held; the
               remote's UWB chip times the hold and after 5 s enters pairing for 30 s (R:0x1F200, R:0x1F4D4). A remote
               that is already bound re-enters pairing too; its normal session (the 0x33 stream) stops meanwhile.
  START_PAIR   V0 0x35 from md_sys (battery button held 5 s): idle -> `3C 01` at once and a 30 s window; already
               pairing -> no reply (M:0x18024).
  selection    offers are kept and one chosen 10 offers or 2000 ms after the first, highest RSSI first; the remote then
               acknowledges and pairing is done. The window W in which both must be pairing is not determined beyond
               that; here: both in pairing, then 2 s.
  success      `48 addr(2) sid(2) dev 00 t(4)` then `3C 04` (M:0x1876C, M:0x1880A). addr is the remote's fixed short
               address, sid a fresh random 1..0xFFFE, dev the slot this addr already has, else the lowest free of
               {0, 1}, else the one paired longest ago; t echoes START_PAIR's u32.
  timeout      `3C 07` exactly 30 s after START_PAIR if nothing paired (M:0x185A8).
  stop         V0 0x3E -> `3C 06`.
  delete       V0 0x4A dev: the slot is released; a remote whose slot is released is no longer ranged (no 0x33).

LAB values (not knowable from the board): the remote's short address 0x0A01 (a real one is derived from its chip ID),
and its slot: dev 0 bound when the sim starts, as a remote paired on the factory line."""
import os
import random
import struct
import threading
import time

import v1core

PAIR_HOLD_S, PAIR_WINDOW_S, SELECT_S = 5.0, 30.0, 2.0
REMOTE_ADDR = 0x0A01


class UwbModule:
    def __init__(self, send, log):
        self.send, self.log = send, log
        self.lock = threading.Lock()
        self.bound = {0: (REMOTE_ADDR, 0)}                 # dev -> (addr, pair time)
        self.robot_until = None                             # robot side pairing window end (monotonic)
        self.start_t = 0                                    # START_PAIR's u32, echoed in 0x48
        self.key_down = None                                # pair key held since (monotonic), or None
        self.remote_until = None                            # the remote's own pairing window end
        self.both_since = None

    # --- the remote
    def remote_dev(self):
        """The remote's slot while it streams its reports, or None while it is pairing or not bound."""
        with self.lock:
            if self.remote_until is not None:
                return None
            for dev, (addr, _) in self.bound.items():
                if addr == REMOTE_ADDR:
                    return dev
            return None

    def key_bit(self):
        """P1 bit 0 of the remote's report: the pair key, while it is held."""
        return 0x100 if self.key_down is not None else 0

    def hold_key(self, seconds):
        """The remote's pair key pressed now and let go `seconds` later."""
        with self.lock:
            self.key_down = time.monotonic()
        self.log(f"remote: pair key pressed, held {seconds:.1f} s")
        threading.Timer(seconds, self._release).start()

    def _release(self):
        with self.lock:
            held = time.monotonic() - self.key_down if self.key_down is not None else 0.
            self.key_down = None
        self.log(f"remote: pair key let go after {held:.1f} s")

    # --- frames from md_sys
    def short(self, fr):
        """A V0 short frame from the board; True if it is the module's."""
        t, pl = fr[3], fr[4:-1]
        if t == 0x35:
            with self.lock:
                if self.robot_until is not None:
                    self.log("module: START_PAIR while pairing: no reply")
                    return True
                self.robot_until = time.monotonic() + PAIR_WINDOW_S
                self.start_t = struct.unpack_from("<I", pl)[0] if len(pl) >= 4 else 0
            self.log(f"module: START_PAIR t={self.start_t}: pairing for {PAIR_WINDOW_S:.0f} s")
            self.send(v1core.short_frame(0x3C, b"\x01"))
            return True
        if t == 0x3E:
            with self.lock:
                was = self.robot_until is not None
                self.robot_until = self.both_since = None
            if was:
                self.send(v1core.short_frame(0x3C, b"\x06"))
            self.log("module: stop pairing")
            return True
        if t == 0x4A and pl:
            with self.lock:
                gone = self.bound.pop(pl[0], None)
            self.log(f"module: PAIRING_DELETE dev {pl[0]}: {'released' if gone else 'not bound'}")
            return True
        return False

    def tick(self):
        now = time.monotonic()
        out = []
        with self.lock:
            if self.key_down is not None and now - self.key_down >= PAIR_HOLD_S and self.remote_until is None:
                self.remote_until = now + PAIR_WINDOW_S
                self.log(f"remote: pair key held {PAIR_HOLD_S:.0f} s: pairing for {PAIR_WINDOW_S:.0f} s")
            if self.remote_until is not None and now >= self.remote_until:
                self.remote_until = self.both_since = None
                self.log("remote: pairing timed out, back to its own session")
            if self.robot_until is not None and self.remote_until is not None:
                if self.both_since is None:
                    self.both_since = now
                elif now - self.both_since >= SELECT_S:
                    dev = next((d for d, (a, _) in self.bound.items() if a == REMOTE_ADDR), None)
                    if dev is None:
                        free = [d for d in (0, 1) if d not in self.bound]
                        dev = free[0] if free else min(self.bound, key=lambda d: self.bound[d][1])
                    self.bound[dev] = (REMOTE_ADDR, self.start_t)
                    sid = random.randint(1, 0xFFFE)
                    out.append(v1core.short_frame(0x48, struct.pack("<HHBBI", REMOTE_ADDR, sid, dev, 0, self.start_t)))
                    out.append(v1core.short_frame(0x3C, b"\x04"))
                    self.robot_until = self.remote_until = self.both_since = None
                    self.log(f"module: paired remote 0x{REMOTE_ADDR:04X} sid {sid} as dev {dev}")
            if self.robot_until is not None and now >= self.robot_until:
                self.robot_until = self.both_since = None
                out.append(v1core.short_frame(0x3C, b"\x07"))
                self.log("module: pairing timed out")
        for f in out:
            self.send(f)
