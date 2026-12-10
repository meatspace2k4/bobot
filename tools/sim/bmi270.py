"""Bosch BMI270 IMU on an SPI bus of the x5emu board: the chip as the board's SPI master sees it, with its
accelerometer and gyroscope fed from the sim body. The board's stock kernel driver (bmi270_spi, in the X5 kernel
Image) talks to it unchanged.

Board side (x5emu x5_lz110.c): the SPI bus N is the unix socket run/spiN.sock that the board listens on; this end
connects. Records from the board:
  'X' u16 n, n bytes   full duplex: n bytes are answered, clocked in during these n
  'T' u16 n, n bytes   transmit only: nothing is answered
  'R' u16 n            receive only: n bytes are answered
  'E'                  chip select released: the SPI transaction is over
The INT1 pin is a wire to a board GPIO input: run/gpio.sock records u32 controller base, u8 line, u8 level.

The chip, as its datasheet gives it (BMI270 DS, rev 1.x):
  SPI: first byte bit 7 = read, bits 6..0 the register. A read clocks one dummy byte, then data from that register
  on, the address incrementing (except at INIT_DATA 0x5E and FIFO_DATA 0x26). A write writes the following bytes
  from that register on, the same way. The interface is SPI from the first rising chip select on.
  CHIP_ID 0x00 = 0x24. INTERNAL_STATUS 0x21: 0x00 not initialised, 0x01 init OK after the config file is loaded
  (INIT_CTRL 0x59 <- 0, config burst into INIT_DATA 0x5E, INIT_CTRL <- 1). Data: ACC 0x0C..0x11, GYR 0x12..0x17
  (i16 LE x, y, z), SENSORTIME 0x18..0x1A (39.0625 us ticks), STATUS 0x03 (bit 7 drdy_acc, bit 6 drdy_gyr,
  bit 4 cmd_rdy), INT_STATUS_1 0x1D (bit 7 acc drdy, bit 6 gyr drdy; cleared on read), TEMPERATURE 0x22..0x23.
  ACC_RANGE 0x41: 0 2g .. 3 16g. GYR_RANGE 0x43: 0 2000 dps .. 4 125 dps. INT1_IO_CTRL 0x53 (bit 1 active high,
  bit 3 output enable), INT_LATCH 0x55, INT_MAP_DATA 0x58 (bit 2 drdy -> INT1), PWR_CTRL 0x7D (bit 2 acc, bit 1
  gyr), CMD 0x7E (0xB6 soft reset).

LAB assumption: the chip's axes are the model's IMU site axes (x forward, y left, z up). The real mounting
rotation is what md_control's /private/imu calibration files and its own frame conversion take out; not decoded."""
import math, socket, struct, threading, time

G = 9.80665
ACC_LSB_PER_G = {0: 16384, 1: 8192, 2: 4096, 3: 2048}
GYR_LSB_PER_DPS = {0: 16.4, 1: 32.8, 2: 65.6, 3: 131.2, 4: 262.4}
RESET = {0x00: 0x24, 0x40: 0xA8, 0x41: 0x02, 0x42: 0xA9, 0x43: 0x00, 0x7C: 0x03, 0x21: 0x00, 0x03: 0x10}
NOINC = (0x26, 0x5E)


class Bmi270:
    def __init__(self, name, log):
        self.name, self.log = name, log
        self.reg = bytearray(128)
        self.reset()
        self.acc, self.gyr = (0., 0., G), (0., 0., 0.)   # m/s^2 and rad/s in the chip's axes
        self.t0 = time.monotonic()
        self.init_bytes = 0
        self.lock = threading.Lock()
        self.seen_init = False

    def reset(self):
        self.reg[:] = bytes(128)
        for a, v in RESET.items():
            self.reg[a] = v
        self.init_bytes = 0

    # -- sample from the body --
    def sample(self, acc, gyr, t):
        """New acceleration (specific force, m/s^2) and rate (rad/s) at body time t (s): latch into the data registers."""
        with self.lock:
            self.acc, self.gyr = acc, gyr
            r = self.reg
            ar, gr = ACC_LSB_PER_G.get(r[0x41] & 3, 2048), GYR_LSB_PER_DPS.get(r[0x43] & 7, 16.4)
            on_acc, on_gyr = r[0x7D] & 4, r[0x7D] & 2
            if on_acc:
                for i, v in enumerate(acc):
                    struct.pack_into("<h", r, 0x0C + 2 * i, max(-32768, min(32767, round(v / G * ar))))
            if on_gyr:
                for i, v in enumerate(gyr):
                    struct.pack_into("<h", r, 0x12 + 2 * i, max(-32768, min(32767, round(math.degrees(v) * gr))))
            ticks = int(t / 39.0625e-6) & 0xFFFFFF
            r[0x18:0x1B] = ticks.to_bytes(3, "little")
            r[0x03] = (r[0x03] & 0x10) | (0x80 if on_acc else 0) | (0x40 if on_gyr else 0)
            r[0x1D] |= (0x80 if on_acc else 0) | (0x40 if on_gyr else 0)
            struct.pack_into("<h", r, 0x22, 0)   # 23 degC
            return bool(r[0x58] & 0x04) and bool(r[0x53] & 0x08) and bool(on_acc or on_gyr)

    def int1_active_high(self):
        return bool(self.reg[0x53] & 0x02)

    # -- SPI --
    def transfer(self, out, st):
        """Bytes clocked out by the master in this transaction (continuing from st), the bytes clocked in back."""
        with self.lock:
            back = bytearray(len(out))
            for i, b in enumerate(out):
                if st["n"] == 0:
                    st["read"], st["addr"] = bool(b & 0x80), b & 0x7F
                elif st["read"]:
                    if st["n"] >= 2:                            # byte 1 is the dummy byte
                        back[i] = self.read(st["addr"])
                        if st["addr"] not in NOINC:
                            st["addr"] = (st["addr"] + 1) & 0x7F
                else:
                    self.write(st["addr"], b)
                    if st["addr"] not in NOINC:
                        st["addr"] = (st["addr"] + 1) & 0x7F
                st["n"] += 1
            return bytes(back)

    def read(self, a):
        v = self.reg[a]
        if a == 0x1D:
            self.reg[0x1D] = 0                                  # INT_STATUS_1 clears on read
        if a in (0x1C, 0x1B):
            self.reg[a] = 0
        return v

    def write(self, a, v):
        r = self.reg
        if a == 0x7E:
            if v == 0xB6:
                self.log(f"[{self.name}] soft reset")
                self.reset()
            return
        if a == 0x5E:
            self.init_bytes += 1
            return
        if a == 0x59:
            r[a] = v
            if v == 0:
                self.init_bytes = 0
                r[0x21] = 0x00
            elif v == 1:
                r[0x21] = 0x01 if self.init_bytes else 0x02     # 0x02 init_err: no config file loaded
                if not self.seen_init:
                    self.seen_init = True
                    self.log(f"[{self.name}] config file loaded ({self.init_bytes} B), INTERNAL_STATUS 0x{r[0x21]:02X}")
            return
        if a in (0x00, 0x03, 0x21) or 0x0C <= a <= 0x1D:
            return                                               # read-only
        r[a] = v


class SpiDevice:
    """One chip on one board SPI bus, with its INT1 wire to a board GPIO pin."""

    def __init__(self, chip, x5emu, bus, gpio_base, gpio_line, log):
        self.chip, self.log = chip, log
        self.path = f"{x5emu}/run/spi{bus}.sock"
        self.gpio_path = f"{x5emu}/run/gpio.sock"
        self.pin = struct.pack("<IB", gpio_base, gpio_line)
        self.g = None
        threading.Thread(target=self.serve, daemon=True).start()

    def wire(self, level):
        g = self.g
        if g is None:
            try:
                g = socket.socket(socket.AF_UNIX)
                g.connect(self.gpio_path)
                self.g = g
            except OSError:
                return
        try:
            g.sendall(self.pin + bytes([1 if level else 0]))
        except OSError:
            self.g = None

    def data_ready(self):
        """A new sample: the INT1 pulse, if the chip is set to signal it."""
        hi = self.chip.int1_active_high()
        self.wire(hi)
        self.wire(not hi)

    def serve(self):
        said = False
        while True:
            try:
                s = socket.socket(socket.AF_UNIX)
                s.connect(self.path)
            except OSError:
                time.sleep(1)
                continue
            if not said:
                said = True
                self.log(f"[{self.chip.name}] on {self.path}")
            f = s.makefile("rb")
            st = {"n": 0}
            try:
                while True:
                    op = f.read(1)
                    if not op:
                        break
                    if op == b"E":
                        st = {"n": 0}
                        continue
                    n = struct.unpack("<H", f.read(2))[0]
                    if op in (b"X", b"T"):
                        back = self.chip.transfer(f.read(n), st)
                        if op == b"X":
                            s.sendall(back)
                    elif op == b"R":
                        s.sendall(self.chip.transfer(bytes(n), st))
            except OSError:
                pass
            s.close()
            time.sleep(1)
