"""The PMU's battery button, as its firmware handles it (lz110_0500_V26.10.26.01, read with Ghidra; addresses below
are that image's). The PMU samples the button (PB4, active low) with the MultiButton library and tells the X5 about
two gestures over its V1 line, cmdSet 0x05 / cmdId 0x40, payload `key_id u8 = 0, event u8, tick u32, hold_time u16`:

  0x21 single click   about 305 ms after a short press is let go, if no second press came        hold_time 0
  0x27 long press     twice in one hold, both while the button is still down:
                        hold_time 2000 once 1200 ms have passed since the long press began (about 1.7 s after the press)
                        hold_time 5000 once 4200 ms have passed (about 4.7 s)        (handler 0xa320, sender 0xbab0)

2000 and 5000 are constants the firmware sends, not measured times. A double click sends nothing (0xa28c only logs).
On the X5, md_netmanager approves a waiting Bluetooth pairing on hold_time 2000 and opens its reconnect window on 5000.

Timing, in button-task samples of 5 ticks (0x7536; a tick is taken as 1 ms): a level counts after 3 samples in a row
(15 ms); the long press begins 101 samples (505 ms) after the press; a click is decided 61 samples (305 ms) after
the release.

What the PMU does itself with the same gestures, as far as it changes what is sent:
  - letting go of a short press while the robot is on puts the LEDs in "button prepare" (0xa440). The next press
    then starts a power-off instead (0xa3e8): held 1300 ms it powers the robot off, let go sooner it is cancelled,
    and that press sends no 0x27 frames. No timeout that ends "button prepare" was found in the image; it is kept
    here until that next press. NOT VERIFIED on hardware.
  - the power-off itself (CMD#0507 to the X5, then the power latch released) is not carried out by this model:
    power_off() is called and the caller says so.
The robot-off behaviours (battery level on a click, power-on on a hold) are not modelled: the sim's robot is on.

Frames leave exactly as the PMU builds them (0x9864): f4 0, from 0x0500 to 0x0300, header flags 8, a u16 sequence
counter that starts at 1 and counts every frame the PMU originates, no retry. tick is the PMU's FreeRTOS tick count."""
import struct

import v1proto

SAMPLE_MS = 5
DEBOUNCE, LONG, SHORT = 3, 100, 60            # samples; the library compares with ">", so 101 and 61 samples
HOLD_2000_MS, HOLD_5000_MS, POWER_OFF_MS = 1200, 4200, 1300
PMU, X5 = 0x0500, 0x0300
EV_CLICK, EV_LONG = 0x21, 0x27


def key_frame(event, tick, hold_time, seq):
    return v1proto.build(0x05, 0x40, struct.pack("<BBIH", 0, event, tick & 0xFFFFFFFF, hold_time),
                         f4=0, a=PMU, b=X5, seq=seq & 0xFFFF, hflags=8)


class PmuButton:
    """set(pressed) is the pin; advance(now_ms) runs the button task up to PMU time now_ms. send(frame bytes) is the
    V1 line to the X5; power_off() is the PMU deciding to power the robot off."""

    def __init__(self, send, power_off=lambda: None):
        self.send, self.power_off = send, power_off
        self.t = 0                       # PMU ticks (ms) the task has run to
        self.raw = False                 # the pin
        self.level, self.deb = False, 0  # the debounced level, and samples in a row that differ from it
        self.state, self.ticks, self.repeat = 0, 0, 0
        self.seq = 1
        self.prep = False                # LEDs in "button prepare": the next press is a power-off press
        self.off_press, self.off_at, self.off_done = False, 0, False
        self.long_at, self.sent = 0, set()

    def set(self, pressed):
        self.raw = bool(pressed)

    def advance(self, now_ms):
        while self.t + SAMPLE_MS <= now_ms:
            self.t += SAMPLE_MS
            self._sample()

    def _frame(self, event, hold_time):
        self.send(key_frame(event, self.t, hold_time, self.seq))
        self.seq = (self.seq + 1) & 0xFFFF

    # MultiButton's handler, one call per sample (button_handler in multi_button.c)
    def _sample(self):
        if self.state:
            self.ticks += 1
        if self.raw != self.level:
            self.deb += 1
            if self.deb >= DEBOUNCE:
                self.level, self.deb = self.raw, 0
        else:
            self.deb = 0
        s, down = self.state, self.level
        if s == 0:
            if down:
                self._down()
                self.ticks, self.repeat, self.state = 0, 1, 1
        elif s == 1:
            if not down:
                self._up(short=True)
                self.ticks, self.state = 0, 2
            elif self.ticks > LONG:
                self.long_at, self.state = self.t, 5
        elif s == 2:
            if down:
                self._down()
                self.repeat, self.ticks, self.state = self.repeat + 1, 0, 3
            elif self.ticks > SHORT:
                if self.repeat == 1:
                    self._frame(EV_CLICK, 0)          # single click (0xbe84); a double click sends nothing
                self.state = 0
        elif s == 3:
            if not down:
                self._up(short=True)
                if self.ticks < SHORT:
                    self.ticks, self.state = 0, 2
                else:
                    self.state = 0
            elif self.ticks > SHORT:
                self.state = 1
        elif s == 5:
            if down:
                self._hold()
            else:
                self._up(short=False)
                self.state = 0
        if self.off_press and down and not self.off_done and self.t - self.off_at >= POWER_OFF_MS:
            self.off_done = True
            self.power_off()

    def _down(self):
        self.off_press, self.off_at, self.off_done = self.prep, self.t, False
        self.prep = False
        self.sent = set()

    def _up(self, short):
        if self.off_press:               # a power-off press let go: cancelled if it had not got there
            self.off_press = False
        elif short:
            self.prep = True

    def _hold(self):
        if self.off_press:
            return
        held = self.t - self.long_at
        for after, hold_time in ((HOLD_2000_MS, 2000), (HOLD_5000_MS, 5000)):
            if held > after and hold_time not in self.sent:
                self.sent.add(hold_time)
                self._frame(EV_LONG, hold_time)
