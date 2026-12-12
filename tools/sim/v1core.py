#!/usr/bin/env python3
"""LAB: the LZ110 peripheral models without a transport. One V1Port per serial line takes the bytes the board's
programs write and returns the bytes the modules answer. Used by lab/v1dev.py (QEMU board, run/uartN.sock) and by
the bobot sim's firmware mode (tools/sim/fw/body.py, ptys in the robot root).

Port map = /md/etc/md_upgrade_config.LZ110.toml (the board's own config):
  ttyS6 PMU 0x0500            ttyS7 RC_UWB 0x07x1 / RC_MCU 0x07x2 (x = 0..3)
  ttyS2 / ttyS3 ESC 0x0200 hip, 0x0201 knee, 0x0202 wheel (right / left)     ttyS4 ESC gimbal 0x023F
Versions = the firmware each module carries in the vendor packages 26.10.28.04 and 26.11.19.01 (identical for all
of these), i.e. what a real robot on either release reports. Hardware/loader fields are unknown on the robot.

V1 version reply payload, 30 B: md_upgrade rejects shorter replies to cmd 0x01 ('Insufficient data', 0x2ec348).
  [0] ret_code  [1] protocol minor:4|major:4  [2..17] hardware_version char[16]  [18..21] loader a.b.c.d
  [22..25] firmware a.b.c.d  [26..29] (ESC app handler 0x4d64: [26] 0x01, rest 0).

ESC set-2 (V1 cmd_set 2), from the ESC app (esc_firmware.md, 'Set-2 commands'):
  0x22 memory read   req [0..3] addr u32, [4] len 1..60   reply [0] 0 + len bytes; [0] 1 on a bad len
  0x23 memory write  req [0..3] addr, [4] len 1..60, [5..] data   reply [0] 0 / 1
  0x31 enable        req [0] 0 -> motor state 3 (off); nonzero -> clear clearable faults (flags &= 0xFE03), state 1
                     (on). reply [0] 0 accepted, 1 refused (fault latched)
  0x34 identity      empty req; reply 21 B = [0] 0 + 20 bytes of the identity/calibration block (content unknown)
Memory: the ESC image (linked at 0x3000) and its RAM (0x20000000..0x20002408). RAM starts as all zero bytes, which is
not what a running part holds, so reads of never-written RAM are logged as ZERO-FILL, as is anything outside both.

Short frames (md_control's motor loop, ESC FUN_7122) share the motor lines with V1. demux() tells them apart by
their checksums: a V1 frame has a CRC-8 header and a CRC-16 tail; a short frame ends in a CRC-8 over all prior
bytes. Short frames are returned to the caller, which owns the motor (the physics)."""
import os, struct, sys, threading, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import v1proto, v1dfu

if os.environ.get("V1_PKG_DIR"):
    v1dfu.PKG_DIRS = [os.environ["V1_PKG_DIR"]]

ESC = (26, 9, 12, 77); PMU = (26, 10, 26, 1); RC = (26, 10, 19, 52)
DEVICES = {
    6: {0x0500: ("PMU", PMU)},
    7: {0x0700 + (k << 4) + t: (("RC_UWB" if t == 1 else "RC_MCU") + f"_07{k}{t}", RC) for k in range(4) for t in (1, 2)},
    2: {0x0200: ("ESC_RightHip", ESC), 0x0201: ("ESC_RightKnee", ESC), 0x0202: ("ESC_RightWheel", ESC)},
    3: {0x0200: ("ESC_LeftHip", ESC), 0x0201: ("ESC_LeftKnee", ESC), 0x0202: ("ESC_LeftWheel", ESC)},
    4: {0x023F: ("ESC_Gimbal", ESC)},
}
ESC_IMAGE_AT, ESC_RAM_AT, ESC_RAM_SIZE = 0x3000, 0x20000000, 0x2408


def default_log(msg):
    print(f"{time.strftime('%H:%M:%S')} {msg}", flush=True)


def ver4(v): return bytes(v)   # md_upgrade prints these 4 bytes in wire order: a.b.c.d = bytes a,b,c,d


def version_payload(name, fw, log):
    hw = f"LAB-{name}"[:16].encode().ljust(16, b"\0")
    loader = v1dfu.zero_fill(log, f"{name} 0x01 version: loader version (real value unknown)", 4)
    return bytes([0, 0x10]) + hw + loader + ver4(fw) + bytes([1, 0, 0, 0])


# PMU I2C passthrough to the battery pack (SBS gauge, dev_addr 0x16), used by md_upgrade's battery_auth.
# 0x28 I2C_LOCK, payload u32 LE watchdog ms; reply status 0 = locked.
# 0x27 I2C transfer: [dev_addr][read_flags][wlen][rlen][wdata...] (read_flags: repeated-START vs split, md_upgrade
# 0x3da074); reply [status][read_len][rdata...] (md_upgrade: 'I2C_XFER response claims read_len='). 0x29 I2C_UNLOCK.
# Battery register 0x47 = firmware version, LE u16. 0x0019 = BatteryOS V00.00.00.19, the image in both releases.
BATTERY_REGS = {0x47: (0x0019).to_bytes(2, "little")}


def i2c_xfer(pl, battery, log):
    dev, _, wlen, rlen = pl[0], pl[1], pl[2], pl[3]
    w = pl[4:4 + wlen]
    data = None
    if dev == 0x16 and w:
        # A transfer that writes more than the command byte and reads nothing back is a write to that command:
        # the OTA and seal commands, and md_sys's activation write (battery_activation.c: 0x74, count 0x20, the SN and
        # the activation time), which was dropped here as a zero-length read while only the OTA commands were listed.
        if wlen > 1 and (rlen == 0 or w[0] in (0x44, 0x90, 0x91, 0x92, 0x93, 0x95)):
            body = w[2:2 + w[1]] if w[1] == wlen - 2 else w[1:]   # SMBus block [cmd][count][data], or raw
            if not battery.write(w[0], body):
                v1dfu.zero_fill(log, f"battery SBS write cmd 0x{w[0]:02X} {body.hex()} (not modelled, ignored)", 0)
        else:
            data = battery.read(w[0], rlen)
            if data is None: data = BATTERY_REGS.get(w[0])
            if data is None: data = v1dfu.zero_fill(log, f"battery SBS reg 0x{w[0]:02X} read (not modelled)", rlen)
    if data is None and rlen:
        data = v1dfu.zero_fill(log, f"PMU I2C read dev 0x{dev:02X} wdata {w.hex() or '-'} (no device model)", rlen)
    data = data or b""
    if len(data) < rlen:
        v1dfu.zero_fill(log, f"PMU I2C read dev 0x{dev:02X} padded {len(data)}->{rlen} B", rlen - len(data))
    return bytes([0, rlen]) + data[:rlen].ljust(rlen, b"\x00")


def find_image(host_id):
    """The module's application image from the vendor package (v1dfu.PKG_DIRS), or None."""
    import glob
    for d in v1dfu.PKG_DIRS:
        hits = sorted(glob.glob(os.path.join(d, f"lz110_{host_id:04X}_V*")))
        if hits:
            return open(hits[-1], "rb").read()
    return None


class Esc:
    """One motor controller's V1 cmd_set 2 side and the state its short-frame side shows.
    enabled: LAB assumption, a powered ESC drives its motor until told 0x31 off (the sim's motors ran before 0x31 was
    modelled, and whether md_control sends 0x31 at start is not yet seen)."""

    def __init__(self, name, host_id, log):
        self.name, self.host_id, self.log = name, host_id, log
        self.image = find_image(host_id)
        if self.image is None:
            log(f"{name}: no package image for 0x{host_id:04X}; set-2 memory reads of the image are ZERO-FILL")
        self.ram = bytearray(ESC_RAM_SIZE)
        self.ram_set = bytearray(ESC_RAM_SIZE)          # 1 where the host has written the byte
        self.enabled, self.faults = True, 0

    def read(self, addr, n):
        out = bytearray()
        for a in range(addr, addr + n):
            if self.image and ESC_IMAGE_AT <= a < ESC_IMAGE_AT + len(self.image):
                out.append(self.image[a - ESC_IMAGE_AT])
            elif ESC_RAM_AT <= a < ESC_RAM_AT + ESC_RAM_SIZE:
                if not self.ram_set[a - ESC_RAM_AT]:
                    v1dfu.zero_fill(self.log, f"{self.name} set-2 0x22 read of RAM not written by the host", 1)
                out.append(self.ram[a - ESC_RAM_AT])
            else:
                out += v1dfu.zero_fill(self.log, f"{self.name} set-2 0x22 read outside image and RAM (0x{a:08X}...)", 1)
        return bytes(out)

    def write(self, addr, data):
        for i, b in enumerate(data):
            a = addr + i
            if ESC_RAM_AT <= a < ESC_RAM_AT + ESC_RAM_SIZE:
                self.ram[a - ESC_RAM_AT] = b; self.ram_set[a - ESC_RAM_AT] = 1
            else:
                self.log(f"{self.name}: set-2 0x23 write to 0x{a:08X} outside RAM, not kept (image/peripheral)")
                break

    def on_set2(self, cmd_id, pl):
        if cmd_id == 0x22:
            if len(pl) < 5 or not 1 <= pl[4] <= 60: return b"\x01"
            addr, n = struct.unpack_from("<I", pl)[0], pl[4]
            return b"\x00" + self.read(addr, n)
        if cmd_id == 0x23:
            if len(pl) < 5 or not 1 <= pl[4] <= 60 or len(pl) < 5 + pl[4]: return b"\x01"
            self.write(struct.unpack_from("<I", pl)[0], pl[5:5 + pl[4]])
            return b"\x00"
        if cmd_id == 0x31:
            on = bool(pl[:1] and pl[0])
            if on:
                self.faults &= 0xFE03
                if self.faults: return b"\x01"
            if self.enabled != on:
                self.log(f"{self.name}: 0x31 motor {'on (state 1)' if on else 'off (state 3)'}")
            self.enabled = on
            return b"\x00"
        if cmd_id == 0x34:
            return b"\x00" + v1dfu.zero_fill(self.log, f"{self.name} set-2 0x34 identity/calibration block (content unknown)", 20)
        return None


class RcMcu:
    """The remote's stick MCU (RC_MCU, image lz110_0702; addresses are in that image, load base 0x08002000): how it
    turns its two stick ADC channels into the report's percent values, and its V1 stick calibration (0x0B/0x03).

    Sticks: a 12-bit conversion per axis every 50 ms. value = 0 within 120 counts of the record's centre, else linear
    to 100 at the record's end; the report carries -value (0x080024A4, 0x08004A20). The record is min/centre/max per
    axis; with none stored it is 200/2048/3896 (0x080042BC).
    LAB assumption, the only one here: the stick hardware. The sim's stick position p (-100..100, what the report
    carried before this model) is taken as an ideal stick whose ADC reading is 2048 - p * 18.48, i.e. one that
    reaches exactly the default record's ends.

    Calibration (state machine at 0x08004F1E): START -> code 0, centre phase: 5 filtered samples to settle, 5
    averaged, pass when each axis moved <= 200 counts and its average is within 200 of the record's centre, else it
    samples again; 30 s limit (code 0x80). Extremes phase: each axis must be held at both ends, an end counting
    once it is more than 600 counts from the centre and samples within 80 of the furthest seen, 10 samples each;
    30 s limit (code 0x81). Then the record is checked (each side more than 120 counts from the centre, else 0x82)
    and saved (code 3). Progress goes out as V1 0x0B/0x04 [status, percent]: 0 at start, rising to 90 through the
    extremes phase, 95 at its pass, 100 when saved; a failure is [1, last percent]. The last frame of a run is
    sent four times, 100 ms apart. The remote never replies to 0x0B/0x03 itself."""
    DEFAULT = [200, 2048, 3896, 200, 2048, 3896]
    PROGRESS = {0: 0, 1: 0, 2: 90, 3: 100, 0x80: 0, 0x81: 90, 0x82: 90, 0x83: 100}

    def __init__(self, name, log, path):
        self.name, self.log, self.path = name, log, path
        self.lock = threading.Lock()
        self.rec = list(self.DEFAULT)
        try:                                              # the record page in the MCU's flash
            r = struct.unpack("<6H", open(path, "rb").read(12))
            if self.sane(r): self.rec = list(r)
        except (OSError, struct.error):
            pass
        self.state, self.last_sent, self.terminal, self.resend, self.resend_t = 0, None, None, 0, 0
        self.codes, self.out, self.t_cycle, self.value = [], [], None, (0, 0)

    @staticmethod
    def sane(r):                                          # 0x08002438
        return all(r[i] < r[i + 1] < r[i + 2] and r[i + 1] - r[i] > 120 and r[i + 2] - r[i + 1] > 120 for i in (0, 3))

    @staticmethod
    def cal(raw, lo, c, hi):
        d = raw - c
        if abs(d) <= 120: return 0
        span = (hi - c if d > 0 else c - lo) - 120
        if span <= 0: return 0
        v = min(100, (abs(d) - 120) * 100 // span)
        return v if d > 0 else -v

    def begin(self, now):                                 # cal_begin 0x08003108
        self.state, self.t_phase, self.f, self.n = 1, now, None, 0
        self.acc = [[0, 4095, 0], [0, 4095, 0]]           # per axis: sum, min, max

    def fail(self, code):                                 # cal_fail 0x08002570
        self.codes.append(code); self.state = 0

    def command(self, action, now):
        """0x0B/0x03 payload[0]: 1 start, 2 stop."""
        with self.lock:
            if action == 1:
                if self.state == 3: return
                self.last_sent, self.terminal, self.resend = None, None, 0
                self.begin(now); self.codes.append(0)
                self.log(f"{self.name} stick calibration started: centre phase (sticks released)")
            elif action == 2:
                if self.state in (1, 2):
                    self.fail(0x81); self.log(f"{self.name} stick calibration stopped")
                elif self.state == 0 and self.terminal:
                    self.resend, self.resend_t = 3, now - 100

    def send(self, status, progress):
        self.out.append(bytes([status, progress])); self.last_sent = progress

    def tick(self, now, p0, p1):
        """now in ms; p0, p1 the sticks' positions. -> (report ch0, report ch1, [0x0B/0x04 payloads to send])."""
        with self.lock:
            if self.t_cycle is None or now - self.t_cycle > 49:
                self.t_cycle = now
                raw = [max(0, min(4095, int(round(2048 - p * 18.48)))) for p in (p0, p1)]
                self.value = tuple(-self.cal(raw[i], *self.rec[3 * i:3 * i + 3]) for i in (0, 1))
                if self.state == 1: self.centre(now, raw)
                elif self.state == 2: self.extremes(now, raw)
            if self.state == 3:                           # save, 0x080052B6
                if not self.sane(self.new):
                    self.fail(0x82)
                else:
                    try:
                        os.makedirs(os.path.dirname(self.path), exist_ok=True)
                        with open(self.path, "wb") as f: f.write(struct.pack("<6H", *self.new))
                        self.rec = list(self.new); self.codes.append(3); self.state = 0
                        self.log(f"{self.name} stick calibration saved: min/centre/max {self.new[:3]} and {self.new[3:]}")
                    except OSError:
                        self.fail(0x83)
            for code in self.codes:                       # result-code queue drain, 0x08004E04
                pr = self.PROGRESS[code]
                pr = max(pr, self.last_sent or 0) if code < 0x80 else (self.last_sent if self.last_sent is not None else pr)
                self.send(code >> 7, pr)
                if code >= 0x80 or pr >= 100:
                    self.terminal, self.resend, self.resend_t = self.out[-1], 3, now
                    if code >= 0x80: self.log(f"{self.name} stick calibration failed (code 0x{code:02X})")
            self.codes = []
            if self.resend and now - self.resend_t >= 100:
                self.out.append(self.terminal); self.resend -= 1; self.resend_t = now
            out, self.out = self.out, []
            return self.value[0], self.value[1], out

    def centre(self, now, raw):                           # state 1, 0x08004F30
        if now - self.t_phase > 30000: return self.fail(0x80)
        self.f = list(raw) if self.f is None else [(3 * self.f[i] + raw[i] + 2) >> 2 for i in (0, 1)]
        self.n += 1
        if self.n > 5:
            for i in (0, 1):
                a = self.acc[i]; a[0] += self.f[i]; a[1] = min(a[1], self.f[i]); a[2] = max(a[2], self.f[i])
        if self.n < 10: return
        avg = [self.acc[i][0] // 5 for i in (0, 1)]
        if all(self.acc[i][2] - self.acc[i][1] <= 200 and abs(avg[i] - self.rec[3 * i + 1]) <= 200 for i in (0, 1)):
            self.c = avg; self.state, self.t_phase = 2, now       # enter_extremes 0x080025B4
            self.tr = [[4095, 0, 0], [0, 0, 0], [4095, 0, 0], [0, 0, 0]]   # ch0 low, ch0 high, ch1 low, ch1 high: extreme, n, sum
            self.log(f"{self.name} stick calibration: centre {avg}, extremes phase (hold each stick at both ends)")
        else:
            t = self.t_phase; self.begin(now); self.t_phase = t    # sample again; the 30 s limit keeps running

    def extremes(self, now, raw):                         # state 2, 0x0800512C
        if now - self.t_phase > 30000: return self.fail(0x81)
        for i in (0, 1):
            lo, hi = self.tr[2 * i], self.tr[2 * i + 1]
            lo[0] = min(lo[0], raw[i]); hi[0] = max(hi[0], raw[i])
            if lo[1] < 10 and self.c[i] - lo[0] > 600 and raw[i] <= lo[0] + 80: lo[1] += 1; lo[2] += raw[i]
            if hi[1] < 10 and hi[0] >= self.c[i] + 600 and raw[i] >= hi[0] - 80: hi[1] += 1; hi[2] += raw[i]
        pr = 90 * sum(t[1] for t in self.tr) // 40
        if all(t[1] >= 10 for t in self.tr):
            self.codes.append(2)
            self.new = [self.tr[0][2] // 10, self.c[0], self.tr[1][2] // 10, self.tr[2][2] // 10, self.c[1], self.tr[3][2] // 10]
            self.state = 3
            self.send(0, 95)
        elif self.last_sent is None or pr > self.last_sent:
            self.send(0, pr)


class V1Port:
    """One serial line's modules. handle(frame) -> reply frame bytes or None, for one parsed V1 frame."""

    def __init__(self, port, devs=None, log=None, pkg=None, battery=None, fw_override=None, f4=0x01,
                 quiet=False, dfu_verbose=False):
        self.port, self.devs = port, devs if devs is not None else DEVICES[port]
        self.log = log or (lambda m: default_log(f"[ttyS{port}] {m}"))
        self.f4, self.quiet, self.dfu_verbose = f4, quiet, dfu_verbose
        self.battery = battery
        pkg = pkg if pkg is not None else {}
        fw_override = fw_override or {}
        # one per module, kept across reconnects (the part keeps its firmware)
        self.dfu = {h: (v1dfu.UwbDfuDevice if (h >> 8) == 0x07 and (h & 0xF) == 1 else v1dfu.DfuDevice)(
                        n, h, fw_override.get((port, h), fw), self.log, pkg) for h, (n, fw) in self.devs.items()}
        self.esc = {h: Esc(n, h, self.log) for h, (n, _) in self.devs.items() if (h >> 8) == 0x02}
        self.unhandled = {}
        self.remote = {}                      # remote host id -> its vibration level, calibration and vibration state
        self.mcu = {h: RcMcu(n, self.log, os.path.expanduser(f"~/.beni_sim/rc_cal_{h:04x}.bin"))
                    for h, (n, _) in self.devs.items() if port == 7 and (h >> 8) == 0x07 and (h & 0xF) == 1}
        self.rc_req = {}                      # remote host id -> (destination, seq) of the last 0x0B request to it
        self.uwb = {h: RcUwb(n, h, self.log) for h, (n, _) in self.devs.items()
                    if port == 7 and (h >> 8) == 0x07 and (h & 0xF) == 1}

    def rc_tick(self, now_ms, ch0, ch1):
        """One 20 ms report of the first remote: its sticks through its MCU. -> (ch0, ch1, [frames to send first])."""
        if not self.mcu: return ch0, ch1, []
        who = min(self.mcu)
        c0, c1, pls = self.mcu[who].tick(now_ms, ch0, ch1)
        dst, seq = self.rc_req.get(who, (0x0701, 0))
        # the 0x0B sender's header for a frame nobody asked for (0x08002AA8): source = the last request's destination
        # with its low nibble set to 1, destination 0x0600, that request's sequence number
        return c0, c1, [v1proto.build(0x0B, 0x04, pl, f4=0, a=(dst & 0xFFF0) | 1, b=0x0600, seq=seq, hflags=8) for pl in pls]

    def reply(self, f, cmd_set, pl):
        return v1proto.build(cmd_set, f["cmd_id"], pl, f4=self.f4, a=f["b"], b=f["a"], seq=f["seq"], hflags=f["hflags"])

    def handle(self, f):
        dst, cs, ci = f["b"], f["cmd_set"], f["cmd_id"]
        if cs == 0x00 and ci in (0x05, 0x1B, 0x1C) and dst in self.uwb:
            return self.reply(f, 0x00, self.uwb[dst].handle(ci, f["payload"]))
        if (cs, ci) == (0x00, 0x01) and dst in self.devs:
            name, fw = self.devs[dst][0], self.dfu[dst].fw
            rep = self.reply(f, 0x00, version_payload(name, fw, self.log))
            self.log(f"{name} 0x{dst:04X}: get-version seq={f['seq']} -> fw {'.'.join(map(str, fw))}  ({rep.hex(' ')})")
            return rep
        if cs == 0x00 and ci in (0x06, 0x07, 0x12, 0x13, 0x17) and dst in self.dfu:
            pl = self.dfu[dst].on_frame(ci, f["payload"])
            if pl is None: return None   # app resetting into its bootloader (or back): no reply
            if ci != 0x12 or self.dfu_verbose:
                self.log(f"{self.devs[dst][0]} DFU cmd 0x{ci:02X} pl={f['payload'][:48].hex()} -> {pl.hex()}")
            return self.reply(f, 0x00, pl)
        if cs == 0x02 and dst in self.esc:
            pl = self.esc[dst].on_set2(ci, f["payload"])
            if pl is not None:
                if ci not in (0x22, 0x23) or self.dfu_verbose:
                    self.log(f"{self.devs[dst][0]} set-2 0x{ci:02X} pl={f['payload'][:16].hex()} -> {pl[:24].hex()}")
                return self.reply(f, 0x02, pl)
        if self.port == 6 and dst == 0x0500 and cs == 0x00 and ci in (0x27, 0x28, 0x29) and self.battery is not None:
            pl = b"\x00" if ci != 0x27 else i2c_xfer(f["payload"], self.battery, self.log)
            self.log(f"PMU i2c cmd 0x{ci:02X} pl={f['payload'].hex()} -> {pl.hex()}")
            return self.reply(f, 0x00, pl)
        # The remote's own command set 0x0B, as md_sys's RC code sends and reads it (md_sys 0x4a7380/0x4a7250/0x4a6cc0/
        # 0x4a6f90/0x4a6e80 and its receive path): 01 get vibration level -> [level]; 02 set -> [level]; 03 stick
        # calibration [1 start | 2 stop], reply ignored by md_sys; 06 play [?, count, (intensity, duration u16) x count]
        # and 07 [enable], neither acknowledged. 0x07FF addresses every remote that is on.
        if cs == 0x0B and self.port == 7 and (dst in self.devs or dst == 0x07FF) and ((dst & 0xF) == 1 or dst == 0x07FF):
            who = dst if dst in self.devs else min(h for h in self.devs if (h & 0xF) == 1)
            rc = self.remote.setdefault(who, {"level": None, "calib": False, "enable": 1, "play": None})
            pl = f["payload"]
            self.rc_req[who] = (dst, f["seq"])
            if ci == 0x01:
                if rc["level"] is None:   # RC_MCU keeps the level in RAM only, 2 at every start, reported as 3
                    rc["level"] = 3       # (0x08002BA8, .data at file 0x3DE1)
                self.log(f"{self.devs[who][0]} vibration get seq={f['seq']} -> level {rc['level']}")
                return v1proto.build(0x0B, ci, bytes([rc["level"]]), f4=self.f4, a=who, b=f["a"], seq=f["seq"],
                                     hflags=f["hflags"])
            if ci == 0x02 and pl:
                if pl[0] in (1, 2, 3): rc["level"] = pl[0]        # the remote takes 1..3 and answers the level it holds
                elif rc["level"] is None: rc["level"] = 3
                pl = bytes([rc["level"]])
                self.log(f"{self.devs[who][0]} vibration set seq={f['seq']} level {pl[0]}")
                return v1proto.build(0x0B, ci, pl[:1], f4=self.f4, a=who, b=f["a"], seq=f["seq"], hflags=f["hflags"])
            if ci == 0x03 and pl:
                rc["calib"] = pl[0] == 1
                if who in self.mcu: self.mcu[who].command(pl[0], int(time.monotonic() * 1000))
                return None
            if ci == 0x06 and len(pl) >= 2:
                n = min(pl[1], 8)
                rc["play"] = [(pl[2 + 3 * i], pl[3 + 3 * i] | pl[4 + 3 * i] << 8) for i in range(n) if 4 + 3 * i < len(pl)]
                self.log(f"{self.devs[who][0]} vibrate: first byte {pl[0]}, steps (intensity %, ms) {rc['play']}")
                return None
            if ci == 0x07 and pl:
                rc["enable"] = pl[0]
                self.log(f"{self.devs[who][0]} vibration {'enabled' if pl[0] else 'disabled'}")
                return None
        key = (cs, ci, f["a"], dst)
        self.unhandled[key] = self.unhandled.get(key, 0) + 1
        if not self.quiet and self.unhandled[key] in (1, 10, 100, 1000):
            self.log(f"unhandled set=0x{cs:02X} id=0x{ci:02X} 0x{f['a']:04X}->0x{dst:04X} f4=0x{f['f4']:02X} "
                     f"pl={f['payload'].hex()} (seen {self.unhandled[key]}x)")
        return None


class RcUwb:
    """The remote's UWB chip (image lz110_0701) answering the robot locally: V1 cmdSet 0, handler 0x1D7CC
    (x5emu scratch rc_sn_time.md). READ_SN 0x05 reads NVM item 0x13 (17 B, NUL padded): `00 n SN`, `00 00` without
    one, `x 00` for a nonzero first byte. GET_TIME 0x1C / SET_TIME 0x1B work on NVM item 0x15, the activation time
    (u64 LE unix ms; absent on a fresh remote = 0). NVM survives power-off: here ~/.beni_sim/rc_nvm_<host>.json.
    LAB value: the SN, item 0x13, is written at the factory outside this firmware; "LABREMOTE0000001" stands in."""

    SN = b"LABREMOTE0000001"

    def __init__(self, name, host, log):
        import json
        self.name, self.host, self.log = name, host, log
        self.path = os.path.expanduser(f"~/.beni_sim/rc_nvm_{host:04x}.json")
        self.act = 0
        try:
            self.act = int(json.load(open(self.path)).get("act_time_ms", 0))
        except (OSError, ValueError):
            pass

    def save(self):
        import json
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        json.dump({"act_time_ms": self.act}, open(self.path, "w"))

    def handle(self, ci, pl):
        if ci == 0x05:
            if pl and pl[0]:
                return bytes([pl[0], 0])
            sn = self.SN[:17].split(b"\0")[0]
            self.log(f"{self.name} 0x{self.host:04X}: READ_SN -> {sn.decode()}")
            return bytes([0, len(sn)]) + sn
        if len(pl) <= 2 and ci == 0x1C or len(pl) < 5 and ci == 0x1B:
            return b"\x04"
        k = pl[1] | pl[2] << 8
        if pl[0] != 1:
            return b"\x01"
        unset = self.act in (0, 0xFFFFFFFFFFFFFFFF)
        if ci == 0x1C:
            if k == 3:
                return bytes([0, pl[0], 3, 0, 8, 8]) + struct.pack("<Q", self.act)
            if k == 1:
                return bytes([0, pl[0], 1, 0, 2, 1, 0 if unset else 1])
            return b"\x01"
        if k not in (1, 3, 4):
            return b"\x01"
        if k == 1:
            return b"\x05"
        if pl[3] != 8:
            return b"\x02"
        if len(pl) != 13 or pl[4] != 8:
            return b"\x04"
        v = struct.unpack_from("<Q", pl, 5)[0]
        if k == 4:                                    # reset: clears only a matching stored time
            if not unset and v == self.act:
                self.act = 0
                self.save()
            return b"\x00"
        if not unset:
            return b"\x07"
        if v in (0, 0xFFFFFFFFFFFFFFFF):
            return b"\x06"
        self.act = v
        self.save()
        self.log(f"{self.name} 0x{self.host:04X}: SET_TIME activation {v} ms stored")
        return b"\x00"


def short_ok(buf, n):
    return n >= 5 and len(buf) >= n and v1proto.crc8(buf[:n - 1]) == buf[n - 1] and not (buf[2] & 0xFC)


def demux(buf):
    """-> (kind, item, consumed): ('v1', frame dict, n), ('short', frame bytes, n), (None, None, n) to drop n bytes,
    or (None, None, 0) when more bytes are needed. A frame must pass all its checksums to count as that kind."""
    i = buf.find(0x55)
    if i < 0: return None, None, len(buf)
    if i: return None, None, i
    if len(buf) < 5: return None, None, 0
    n = buf[1] | ((buf[2] & 3) << 8)
    if len(buf) < max(n, 5): return None, None, 0
    if n >= 15:
        f, used = v1proto.parse(bytes(buf))
        if f is not None: return "v1", f, used
    if short_ok(buf, n): return "short", bytes(buf[:n]), n
    return None, None, 1


def short_frame(ftype, payload):
    """A short frame: [0] 0x55 [1..2] whole length (10 bits) [3] type [4..] payload [last] CRC-8 over all prior."""
    n = len(payload) + 5
    b = bytes([0x55, n & 0xFF, (n >> 8) & 3, ftype]) + payload
    return b + bytes([v1proto.crc8(b)])


if __name__ == "__main__":
    # self-test: both frame kinds on one line, version + set-2 answered, short frame passed through
    msgs = []
    p = V1Port(2, log=msgs.append)
    q = v1proto.build(0x00, 0x01, b"", a=0x0315, b=0x0201, seq=3)
    r = v1proto.build(0x02, 0x22, struct.pack("<IB", 0x3000, 8), a=0x0315, b=0x0200, seq=4)
    s = short_frame(0x03, struct.pack("<3h", 1, 2, 3))
    buf, kinds, replies = bytearray(b"\x00" + q + s + r), [], []
    while True:
        k, item, used = demux(buf)
        if used == 0: break
        del buf[:used]
        if k: kinds.append(k)
        if k == "v1": replies.append(p.handle(item))
    assert kinds == ["v1", "short", "v1"], kinds
    v, _ = v1proto.parse(replies[0]); m, _ = v1proto.parse(replies[1])
    assert len(v["payload"]) == 30 and v["payload"][22:26] == bytes(ESC), v
    assert m["cmd_set"] == 0x02 and m["payload"][0] == 0 and len(m["payload"]) == 9, m
    if p.esc[0x0200].image:
        assert m["payload"][1:] == p.esc[0x0200].image[:8]
    assert short_ok(s, len(s)) and len(s) == 11
    print("v1core self-test ok", "(ESC image found)" if p.esc[0x0200].image else "(no ESC image: package dir absent)")
