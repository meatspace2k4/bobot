"""LAB: device side of md_upgrade's V1 serial DFU (hal/v1_dfu), for the PMU / ESC / RC models in v1dev.py.

Command set, from md_upgrade 26.10.27.45 (factory /md). Requests are built by 0x40105c(.., cmd_set=0, cmd_id, payload);
responses are checked by cmd_set == 0 and cmd_id (frame struct +0x27 / +0x28) and a minimum payload length:
  0x07 DFU enter   req 42 B @0x3dbc70 (fields set in 0x3c8a1c): [0] 0xFF  [1..4] image size u32  [5..8] version u32
                   (from the file name)  [9] 0x04 (hash type)  [10..13] CRC-32 (IEEE, 0xEDB88320) of the image  [14..41] 0
                   resp >= 9 B @0x3d24b4: [0] status  [1..4] chunk_size u32 (0 -> host uses 512)  [5..8] resume_offset u32
  0x12 DFU write   req @0x3d25b8: [0..3] offset u32 LE  [4..5] len u16 LE  [6..] data
                   resp >= 5 B @0x3dc6d8: [0..3] next_offset u32, [4] status   (field placement read from 0x3dc7d0)
  0x13 DFU status  req empty @0x3dcb04;  resp >= 13 B @0x3d26b8: [0] return_code u8 (!= 0 -> failure)  [1] state u8
                   [2..5] received u32  [6..9] crc32 u32  [10..12] unused here. state (0x3c5c18): 0x00 idle, 0x0A receiving,
                   0x14 complete ('upgrade successful (N bytes, crc32=)'); anything else -> phase = state >> 3, rc = low bits
Enter status (0x3c8a1c): 0 success; 6 = busy, an existing session resumes at resume_offset; 1-5 and 7-9 are errors.
Enum name orders (md_upgrade Debug strings; do not map these to numbers):
  enter status: Success Unsupported Strategy SlotConflict VersionRejected SizeTooLarge NoSpace Busy
                HashTypeUnsupported HashMismatch ResourceLimit InternalError
  write status: Ok LengthInvalid OffsetMismatch OutOfOrder FlashError ParamError
  state:        Receiving Ready Committed Unknown
  return code:  Success ... FlashFail Timeout CrcFail MagicFail SizeMismatch StateError (positions unconfirmed)
Layouts decoded with Ghidra (headless, 12.1.2) from md_upgrade 26.10.27.45; not yet seen on a live run.
Flashed images are matched to the vendor package's module files by SHA-256; their bytes are not kept."""
import glob, hashlib, hmac, os, re, struct, zlib

PKG_DIRS = [os.path.expanduser("~/Developer/beni-re/beni-firmware/fw/x")]
ST_OK, ST_BUSY = 0, 6
W_OK, W_LEN, W_OFFSET = 0, 1, 2
S_IDLE, S_RECEIVING, S_COMMITTED = 0x00, 0x0A, 0x14
CHUNK = 512


_ZERO_SEEN = {}

def zero_fill(log, what, n):
    """Loud console line the first time each kind of placeholder-zero reply happens (a value the model does not
    know); repeats are only counted, and zero_fill_summary() prints the totals once, at exit."""
    c = _ZERO_SEEN[what] = _ZERO_SEEN.get(what, (0, log))[0] + 1, log
    if c[0] == 1:
        log(f"[1;97;41m ZERO-FILL [0m [1;31m{what}: {n} B of placeholder zeros (further repeats counted, totals at exit)[0m")
    return bytes(n)

def zero_fill_summary():
    if not _ZERO_SEEN: return
    log = next(iter(_ZERO_SEEN.values()))[1]
    log(f"[1;97;41m ZERO-FILL [0m summary, {len(_ZERO_SEEN)} kinds:")
    for what, (c, _) in sorted(_ZERO_SEEN.items(), key=lambda kv: -kv[1][0]):
        log(f"    {c:>9}  {what}")

import atexit, signal
atexit.register(zero_fill_summary)
if signal.getsignal(signal.SIGTERM) in (signal.SIG_DFL, None):
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(SystemExit(0)))


def index_package():
    """sha256 -> {host_id: version tuple}; several modules can ship the same image (the ESCs do)."""
    out = {}
    for d in PKG_DIRS:
        for p in glob.glob(os.path.join(d, "lz110_*_V*")):
            m = re.match(r"lz110_([0-9A-Fa-f]{4})_V(\d+)\.(\d+)\.(\d+)\.(\d+)_", os.path.basename(p))
            if m:
                out.setdefault(hashlib.sha256(open(p, "rb").read()).hexdigest(), {})[int(m.group(1), 16)] = tuple(map(int, m.group(2, 3, 4, 5)))
    return out


class Session:
    def __init__(self, req, chunk=CHUNK):
        self.req = req
        self.size = struct.unpack_from("<I", req, 1)[0] if len(req) >= 5 else 0
        self.version = tuple(req[5:9]) if len(req) >= 9 else ()
        self.crc = struct.unpack_from("<I", req, 10)[0] if len(req) >= 14 else None
        self.digest = req[10:14].hex()
        self.chunk = chunk
        self.buf = bytearray()
        self.state = S_RECEIVING
        self.ret = 0


class DfuDevice:
    """One DFU-capable module: application or bootloader mode. on_frame(cmd_id, payload) -> reply payload, or None
    for no reply. fw is updated on commit.
    Application side, from the ESC app (lz110_0200, linked at 0x3000, handler table 0x6fc8):
      0x06 and 0x07 share one handler (0x7c4c): stop motor PWM, write 0x400000A4, AIRCR = 0x05FA0004 (system reset),
      no reply. The bootloader then answers md_upgrade's retried enter. No RAM flag is passed.
      0x13 in the app: 13 B, [1] = 0x03, rest 0 (md_upgrade's fallback parse: phase 0, no DFU session).
      The app has no 0x12 handler.
    Bootloader side (not in the package, below 0x3000): modelled as answering 0x07/0x12/0x13; 0x06 resets to the app.
    LAB assumption: that bootloader behaviour and the instant reset are not taken from code."""
    def __init__(self, name, host_id, fw, log, pkg=None):
        self.name, self.host_id, self.fw, self.log = name, host_id, fw, log
        self.pkg = pkg if pkg is not None else {}
        self.sess = None
        self.mode = "app"

    def on_frame(self, cmd_id, pl):
        if self.mode == "app":
            if cmd_id in (0x06, 0x07):
                self.mode = "boot"
                self.log(f"{self.name}: app got 0x{cmd_id:02X} -> stop PWM, system reset into bootloader (no reply)")
                return None
            if cmd_id == 0x13: return bytes([0, 0x03]) + bytes(11)
            return None
        if cmd_id == 0x06:
            self.mode = "app"; self.sess = None
            self.log(f"{self.name}: bootloader got 0x06 -> reset into app, reports fw {'.'.join(map(str, self.fw))}")
            return None
        if cmd_id == 0x07: return self.enter(pl)
        if cmd_id == 0x12: return self.write(pl)
        if cmd_id == 0x13: return self.status()
        return None

    def enter(self, pl):
        if self.sess and self.sess.state == S_RECEIVING and self.sess.digest == pl[10:14].hex():
            st, off = ST_BUSY, len(self.sess.buf)
            self.log(f"{self.name}: DFU enter while receiving -> Busy, resume at {off}")
        else:
            self.sess = Session(pl)
            st, off = ST_OK, 0
            self.log(f"{self.name}: DFU enter size={self.sess.size} version={'.'.join(map(str, self.sess.version))} "
                     f"crc32=0x{self.sess.crc or 0:08X} (req {pl[:14].hex()})")
        return bytes([st]) + struct.pack("<II", self.sess.chunk, off)

    def write(self, pl):
        s = self.sess
        if s is None or len(pl) < 6:
            return struct.pack("<I", 0) + bytes([W_LEN])
        off, n = struct.unpack_from("<IH", pl)
        data = pl[6:6 + n]
        if len(data) != n:
            return struct.pack("<I", len(s.buf)) + bytes([W_LEN])
        if off != len(s.buf):
            return struct.pack("<I", len(s.buf)) + bytes([W_OFFSET])
        s.buf += data
        if s.size and len(s.buf) >= s.size and s.state == S_RECEIVING:
            self.commit()
        return struct.pack("<I", len(s.buf)) + bytes([W_OK])

    def commit(self):
        s = self.sess
        got = hashlib.sha256(bytes(s.buf)).hexdigest()
        hit = self.pkg.get(got, {}).get(self.host_id)
        s.got_crc = zlib.crc32(bytes(s.buf)) & 0xFFFFFFFF
        if s.crc is not None and s.got_crc != s.crc:
            s.ret = 1   # nonzero return_code = failure; which nonzero value a real part uses is unknown
            self.log(f"{self.name}: DFU image crc32 0x{s.got_crc:08X} != announced 0x{s.crc:08X}, not committed")
            return
        s.state = S_COMMITTED
        s.received = len(s.buf)
        if hit:
            self.fw = hit
        self.log(f"{self.name}: DFU committed {len(s.buf)} B sha256 {got[:16]}… "
                 f"{'= package ' + '.'.join(map(str, hit)) if hit else '(not this module in the package)'}; reports fw {'.'.join(map(str, self.fw))}")

    def status(self):
        s = self.sess
        if s is None:
            return zero_fill(self.log, f"{self.name} 0x13 status with no session (bootloader reply unknown)", 13)
        recv = len(s.buf) if s.state == S_RECEIVING else s.received
        crc = getattr(s, "got_crc", zlib.crc32(bytes(s.buf)) & 0xFFFFFFFF)
        tail = bytes(3) if self.mode == "uwb" else zero_fill(self.log, f"{self.name} 0x13 status bytes 10..12 (meaning unknown)", 3)
        return bytes([s.ret, s.state]) + struct.pack("<II", recv, crc) + tail



class UwbDfuDevice(DfuDevice):
    """RC UWB part (lz110_07x1, linked at 0x0, command switch ~0x17000): no bootloader handoff, the app runs DFU into
    the inactive A/B slot itself (slot A at 0x04004000, 0x30000 B erased on enter).
      0x07 enter: answered directly; chunk_size 0x55 (85 B, the reply stores 0x5500 over [0..3]); during a session
           it answers the current offset as resume_offset.
      0x12 write: [off u32][len u16][data] into the slot.
      0x13 status: CRC-32 over the received bytes vs the announced one; complete only when they match and all bytes
           are in. 13 B: [0] rc (1 on mismatch with data) [1] state via table {0:0x00, 1:0x0A, 2:0x0A, 3:0x14}
           [2..5] received [6..9] crc32 [10] running slot 'A'/'B' [11] target slot when complete else 0
           [12] target slot.  Bytes 10..12 are from Ghidra's stack-variable view; not confirmed by md_upgrade logs.
      0x06: 1 B reply 00, then reboot 500 ms later, switching slot when the image is complete (flag verified).
      0x17: [0]=1 aborts the session."""
    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.mode = "uwb"
        self.slot = "A"

    def on_frame(self, cmd_id, pl):
        if cmd_id == 0x07:
            r = self.enter(pl)
            self.sess.chunk = 0x55
            return r[:1] + struct.pack("<II", 0x55, struct.unpack_from("<I", r, 5)[0])
        if cmd_id == 0x12:
            s = self.sess
            if s and s.size and len(s.buf) + (struct.unpack_from("<H", pl, 4)[0] if len(pl) >= 6 else 0) >= s.size:
                # the UWB does not commit on the last write; status does it
                off, n = struct.unpack_from("<IH", pl)
                if off != len(s.buf) or len(pl) < 6 + n:
                    return super().write(pl)
                s.buf += pl[6:6 + n]
                return struct.pack("<I", len(s.buf)) + bytes([W_OK])
            return self.write(pl)
        if cmd_id == 0x13:
            s = self.sess
            if s and s.state == S_RECEIVING and s.size and len(s.buf) >= s.size:
                self.commit()
            r = self.status()
            tgt = "B" if self.slot == "A" else "A"
            done = bool(s and s.state == S_COMMITTED)
            return r[:10] + bytes([ord(self.slot), ord(tgt) if done else 0, ord(tgt)])
        if cmd_id == 0x06:
            if self.sess and self.sess.state == S_COMMITTED:
                self.slot = "B" if self.slot == "A" else "A"
                self.log(f"{self.name}: [OTA] switch to slot {self.slot}, REBOOT; reports fw {'.'.join(map(str, self.fw))}")
            else:
                self.log(f"{self.name}: [OTA] REBOOT (no slot switch)")
            self.sess = None
            return bytes(1)
        if cmd_id == 0x17:
            if pl[:1] == b"\x01":
                self.sess = None
                self.log(f"{self.name}: DFU session aborted (0x17)")
            return zero_fill(self.log, f"{self.name} 0x17 reply (length and content guessed)", 1)
        return None

# ---- Battery pack (NB401) OTA, md_upgrade tools/battery_auth upgrade flow @0x2a9bc0 -----------------------------------
# Before 0x90 (caller 0x2ac75c): PMU I2C_LOCK (V1 0x28); RSOC probe = read SBS 0x0D, 1 B (0x2ac4ac; no data -> 'battery
# unreachable'); then inside the OTA routine UnSeal = block write 0x44 (ManufacturerBlockAccess) data 72 36, i.e.
# 0x3672 (0x2abfc4). On failure md_upgrade issues a best-effort Seal through 0x44 as well.
# Carried as SMBus writes to dev 0x16 through the PMU's I2C passthrough (V1 cmd 0x27, see v1dev.i2c_xfer); each command
# is a block write [cmd][count][data] (or [cmd][data] with --no-smbus-block) built by 0x2ae344.
#   0x90 start    data 09 90 (const @0x682179)
#   0x91 prepare  data [crc16 LE][packets LE]  -- erase APP + boot info. crc16 = Modbus (init 0xFFFF, poly 0xA001)
#                 over the image padded with 0xFF to a multiple of 64; packets = padded/64 (<= 65535)
#   0x92 packet   data [index u16 LE][64 B][crc8 over the 64 B]  (CRC-8 poly 0x07 init 0, table @0x6829ca)
#   0x93 end      data e8 8e (const @0x6821a4) -- verify + jump to APP
#   0x94 result   plain read (no SMBus count byte): xfer wdata [94], rlen 2 (0x2aa844); md_upgrade expects 00 00
#   0x95 final    write 95 00 00, no read (0x2aaba4), sent after a good 0x94
# Register 0x47 (firmware version, LE u16) then reports the flashed image's version when it matches the package.

def crc16_modbus(b, c=0xFFFF):
    for x in b:
        c ^= x
        for _ in range(8): c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c

def crc8_07(b, c=0):
    for x in b:
        c ^= x
        for _ in range(8): c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


class BatteryOta:
    def __init__(self, version, log, pkg=None):
        self.version, self.log, self.pkg = version, log, pkg if pkg is not None else {}
        self.sealed, self.soc = True, 80   # LAB: state of charge reported on SBS 0x0D
        # 0x74 SN + activation block (battery_auth.md): 16-char ASCII SN, u64 activation time (all 0xFF = unactivated,
        # as a factory pack ships), 7 bytes the tool only carries through. The real pack's SN, opaque bytes and HMAC key
        # are not knowable from the X5 side: LAB values, announced once as ZERO-FILL-style placeholders.
        self.blk74 = b"LABBATTERY000001" + b"\xff" * 8 + bytes(7)
        self.key = b"\x0b" * 20
        self.digest = b""
        self.reset()

    def reset(self):
        self.started = False; self.crc = self.npk = None; self.pk = {}; self.result = b"\x00\x00"

    def write(self, cmd, data):
        """data = the command's payload (block count already stripped). Returns True if handled."""
        if cmd == 0x44:
            sub = struct.unpack_from("<H", data)[0] if len(data) >= 2 else None
            if sub == 0x3672:
                self.sealed = False
            elif sub == 0x0030:   # Seal, wire 30 00 (/md/bin/battery_auth help: 'Seal the chip (0x44<-0x3000)')
                self.sealed = True
            self.log(f"battery 0x44 ManufacturerBlockAccess {data.hex()} -> {'sealed' if self.sealed else 'unsealed'}")
        elif cmd == 0x90:
            self.reset(); self.started = data[:2] == b"\x09\x90"
            self.log(f"battery OTA start {data.hex()} -> {'ok' if self.started else 'bad magic'}"
                     f"{' (still sealed: real pack behaviour unknown, accepted)' if self.sealed else ''}")
        elif cmd == 0x91 and self.started and len(data) >= 4:
            self.crc, self.npk = struct.unpack_from("<HH", data); self.pk = {}
            self.log(f"battery OTA prepare: erase APP + boot info, crc16=0x{self.crc:04X} packets={self.npk}")
        elif cmd == 0x92 and self.npk is not None and len(data) >= 67:
            idx = struct.unpack_from("<H", data)[0]; body = data[2:66]
            if crc8_07(body) != data[66]:
                self.result = b"\x01\x00"; self.log(f"battery OTA packet {idx}: crc8 mismatch")
            else:
                self.pk[idx] = body
        elif cmd == 0x93 and self.npk is not None:
            img = b"".join(self.pk.get(i, b"") for i in range(self.npk))
            ok = data[:2] == b"\xe8\x8e" and len(self.pk) == self.npk and crc16_modbus(img) == self.crc
            self.result = b"\x00\x00" if ok else b"\x02\x00"
            if ok:
                hit = None   # match the padded image against the package's battery file(s)
                for p in glob.glob(os.path.join(PKG_DIRS[0], "lz110_0A00_V*")):
                    f = open(p, "rb").read()
                    if f + b"\xff" * (-len(f) % 64) == img:
                        hit = re.search(r"_V\d+\.\d+\.\d+\.([0-9A-Fa-f]+)_", os.path.basename(p)).group(1)
                if hit:
                    self.version = int(hit, 16)   # V00.00.00.19 -> 0x19 (hex, per the config comment)
                self.log(f"battery OTA end: {len(img)} B, crc16 ok, jump to APP; 0x47 now 0x{self.version:04X}"
                         f"{'' if hit else ' (image not in package)'}")
            else:
                self.log(f"battery OTA end: FAILED ({len(self.pk)}/{self.npk} packets, crc16 "
                         f"0x{crc16_modbus(img):04X} vs 0x{self.crc or 0:04X}, magic {data[:2].hex()})")
            self.started = False
        elif cmd == 0x95:
            self.log(f"battery OTA final {data.hex()}")
        elif cmd == 0x74 and len(data) >= 31:                  # write-sn / write|clear-activation (read-modify-write)
            self.blk74 = bytes(data[:31])
            self.log(f"battery 0x74 SN/activation <- sn={self.blk74[:16]!r} time={self.blk74[16:24].hex()}")
        elif cmd == 0x72 and len(data) >= 20:                  # HMAC key (unsealed only)
            if self.sealed:
                self.log("battery 0x72 key write while sealed: ignored")
            else:
                self.key = bytes(data[:20]); self.log("battery 0x72 HMAC key written")
        elif cmd == 0x2F:                                      # challenge: HMAC-SHA1(key, challenge) ready for read
            self.digest = hmac.new(self.key, bytes(data), hashlib.sha1).digest()
            self.log(f"battery 0x2F challenge {data.hex()} -> HMAC-SHA1 {self.digest.hex()}")
        else:
            return False
        return True

    def read(self, reg, n):
        if reg == 0x94: return self.result[:n].ljust(n, b"\0")
        if reg == 0x0D: return bytes([self.soc])[:n].ljust(n, b"\0")
        if reg == 0x47: return self.version.to_bytes(2, "little")[:n].ljust(n, b"\0")
        if reg == 0x74:                                        # SMBus block read: length byte 0x1F + 31 data bytes
            zero_fill(self.log, "battery 0x74: pack SN 'LABBATTERY000001' and 7 opaque bytes are LAB placeholders"
                      " (activation time all 0xFF = unactivated, as factory)", 0)
            return (b"\x1f" + self.blk74)[:n].ljust(n, b"\0")
        if reg == 0x2F:                                        # response block: length 0x14 + 20-byte digest
            if not self.digest:
                return zero_fill(self.log, "battery 0x2F read before any challenge", n)
            zero_fill(self.log, "battery HMAC key: the pack's real key is unknown, LAB key (RFC 2202 case 1) used", 0)
            return (b"\x14" + self.digest)[:n].ljust(n, b"\0")
        return None
