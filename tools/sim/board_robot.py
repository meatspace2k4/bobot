"""Beni's body for the x5emu QEMU board: this process is the physical robot at the far end of the board's serial
lines, the way the real motor drivers, PMU and remote are. The board runs its stock firmware and does not know.

The board (x5emu, boot with LAB_UARTS=1) exposes its UARTs as run/uartN.sock. This process connects to:
  ttyS2 right leg ESC bus (hip node 0, knee node 1, wheel node 2), ttyS3 left leg bus, ttyS4 gimbal ESC (0x3F)
  ttyS6 PMU 0x0500, ttyS7 remote control (UWB / MCU)
Every line carries two framings (v1core.py demux, the sim's own copy): the ESCs' short frames from md_control's motor loop,
answered here from the MuJoCo body, and V1 frames (version, DFU, PMU I2C/battery, ESC set-2), answered by the x5emu
peripheral models in v1core.py (here, not x5emu's lab: the sim does not run another tree's code). This replaces lab/v1dev.py on those sockets; ports 6/7 behave exactly as it does.

Short frames, from the ESC firmware (x5emu esc_firmware.md) and md_control:
  0x03 in, 11 B: three i16 currents for nodes 0, 1, 2 -> joint torque = current * ratio / kt (pnc_config
       joint_motor_config). Node 0 answers with its 0x12 state; each next node hears the previous node's 0x12 on the
       shared bus as its poll and answers in turn (handler 0x8ab2), so one 0x03 gets the line's states in node order.
  0x12 in: a poll; node ([0] & 0x3F) + 1 answers.     0x02 in: control-mode targets; not modelled (logged).
  0x12 out, 29 B: [4] node | 0x40, [5..8] position (65536 counts a motor turn, from reset_pos), [9..10] speed
       (100 counts a motor turn a second), [11..12] current, [13..25] zero (ESC status bytes and ADC measurements,
       not yet named), [26..27] fault flags, [28] CRC-8 (the V1 table, seed 0x99; md_control's table is the same).
  ESC watchdog (FUN_7ff4): 500 control-loop ticks with no 0x03 -> mode 9 (hold) and fault bit 0; the next 0x03
  restores the mode and clears the bit. Loop rate not pinned: 1 kHz taken, i.e. 0.5 s. LAB assumption: hold = no
  torque. A reply always follows a 0x03, which clears the bit first, so the bit is never seen set in a reply.

Not over these lines, so not provided (the board sees them absent): the two BMI270 IMUs (spi6 head, spi0 body), the
cameras, the battery's analogue side. Physics: lockstep with md_control. Each 0x03 on the clock line (left leg)
advances the body by one control period (--dt, 1 kHz assumed), so the body moves in md_control's time however slowly
the emulated board runs; the ESC watchdog counts those ticks. Replies never wait on the viewer.

  .venv-sim/bin/mjpython tools/sim/board_robot.py --x5emu ~/Developer/beni-re/x5emu --pnc <pnc_config_p0.json>
  (--headless: no window, for tests)"""
import argparse, collections, json, math, os, re, socket, struct, sys, threading, time
from pathlib import Path

import mujoco
import numpy as np

import boardsock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
COUNTS, SPEED = 65536 / (2 * math.pi), 100 / (2 * math.pi)
LINES = {"right_serial": ("R1", "R2", "RW"), "left_serial": ("L1", "L2", "LW"), "gimbal_serial": ("head_yaw_joint",)}
CONFIG = {"L1": "joint_l1", "L2": "joint_l2", "LW": "joint_lw", "R1": "joint_r1", "R2": "joint_r2", "RW": "joint_rw",
          "head_yaw_joint": "joint_gimy"}
JOINTS = ("L1", "L2", "LW", "R1", "R2", "RW", "head_yaw_joint")
# ESC firmware, read from its decompilation (esc_decomp.c; x5emu esc_firmware.md):
#  - FUN_7ff4, called from the control-loop interrupt (FUN_8d04) in every motor state, counts loop ticks since the
#    last type 0x03 or 0x02 frame (FUN_86e6 clears the count) and trips at 500. The loop timer (0x40010600) is loaded
#    with 48000 from a 96 MHz core clock: 2 kHz, so 250 ms. (That the timer's zero divider field means /1 is the
#    chip's, not read from code.)
#  - The trip sets control mode 9 and fault bit 0. It does NOT switch the PWM off. Mode 9 (FUN_76c2 case 9) is
#    velocity damping with the current loop running: current target = (-speed * gain) >> 10, limited to +-limit,
#    gain 2460 and limit 2000 by default (tables 0x20001748 / 0x200017e0). speed is the state frame's speed field,
#    the target is on the scale of a 0x03 current. It is applied only while the motor is enabled (state 6).
#  - Nothing times out after that; the next 0x03 gives the mode back.
WATCHDOG = 500 / 2000.    # s
M9_GAIN, M9_LIMIT = 2460, 2000


def mode9_current(speed):
    """ESC control mode 9: the current target for a speed (both in the ESC's own units, see above)."""
    return max(-M9_LIMIT, min(M9_LIMIT, (-int(speed) * M9_GAIN) >> 10))


def watchdog_tripped(now, last):
    """True when an ESC whose last 0x03/0x02 came at `last` (None: none since power-on) has tripped by `now`."""
    return last is not None and now - last > WATCHDOG


def i16(v):
    if v != v:                   # no number from the physics for this step (see Body.counts): the field reads 0
        return 0
    return max(-32768, min(32767, int(round(v))))


def log(msg):
    print(f"{time.strftime('%H:%M:%S')} {msg}", flush=True)


class Body:
    """The MuJoCo robot: torques in, joint states out."""

    def __init__(self, sim, motor, pnc):
        import beni_sim
        self.m, self.d = sim.m, sim.d
        m = self.m
        self.jq = {n: m.jnt_qposadr[m.joint(n).id] for n in JOINTS}
        self.jv = {n: m.jnt_dofadr[m.joint(n).id] for n in JOINTS}
        self.ja = {n: next(a for a in range(m.nu) if m.actuator_trnid[a, 0] == m.joint(n).id) for n in JOINTS}
        self.lim = {n: beni_sim.MOTOR[n].get("sim_lim", beni_sim.MOTOR[n]["lim"]) for n in JOINTS}
        self.spring = {n: beni_sim.MOTOR[n]["spring"] for n in JOINTS if beni_sim.MOTOR[n].get("spring")}
        self.motor = motor
        # the head turns against the friction the firmware's own head controller is tuned for
        m.dof_frictionloss[self.jv["head_yaw_joint"]] = pnc["gimbal_pid"]["friction_coulomb"]
        # md_control homes each knee against its hard stop at 1.15 rad (reset_pos): the real leg folds that far.
        # The model's wheel and thigh shapes meet at 0.83 rad, so that pair does not collide here.
        for g in range(m.ngeom):
            name = m.body(m.geom_bodyid[g]).name
            if m.geom_contype[g] or m.geom_conaffinity[g]:
                if name in ("L1_Link", "R1_Link"):
                    m.geom_contype[g], m.geom_conaffinity[g] = 2, 1
                elif name in ("LW_Link", "RW_Link"):
                    m.geom_contype[g], m.geom_conaffinity[g] = 4, 5
        self.cmd = {n: 0. for n in JOINTS}          # torque asked of each joint, Nm
        self.damp = set()                           # joints whose ESC is in mode 9 (its watchdog tripped)
        self.lock = threading.Lock()                # held by physics while stepping, and by the viewer's sync
        self.snap = self.snapshot()
        self.steps, self.ticks = 0, 0

    def place(self, qpos, qvel):
        """Put the body in a state (the viewer's scene reset); the board's commands go on driving it from there."""
        with self.lock:
            self.d.qpos[:], self.d.qvel[:] = qpos, qvel
            self.d.ctrl[:] = 0
            mujoco.mj_forward(self.m, self.d)
            self.snap = self.snapshot()

    def snapshot(self):
        d = self.d
        return {n: (float(d.qpos[self.jq[n]]), float(d.qvel[self.jv[n]]), float(d.ctrl[self.ja[n]])) for n in JOINTS}

    def tick(self, dt, control=True):
        """Advance the body by dt s. control: this is md_control's command on the clock line (those are counted in
        ticks); otherwise the body going on by itself while that line is silent: a body does not stop because the
        board has. Its motors then do what their ESCs do by themselves (self.damp: joints whose ESC is in mode 9).
        dt is the time since md_control's last command on the clock line: the body runs in
        the board's time (the guest's clock is the host's), as the real robot's does in its controller's. Stepped
        by a fixed period per command (1 ms) it ran at md_control's loop rate over 1 kHz: at the board's 530 Hz,
        half speed, and the balance controller, tuned for the real plant, overdrove it and it fell on standing."""
        m, d = self.m, self.d
        self.due = getattr(self, "due", 0.) + dt
        steps = int(self.due / m.opt.timestep)
        self.due -= steps * m.opt.timestep
        with self.lock:
            for _ in range(steps):
                for n in JOINTS:
                    t = self.cmd[n]
                    if n in self.damp:                      # ESC mode 9, from the speed its state frame reports
                        c = self.motor[n]
                        t = mode9_current(i16(d.qvel[self.jv[n]] * c["ratio"] * SPEED)) * c["ratio"] / c["kt"]
                    if n in self.spring:
                        a = d.qpos[self.jq[n]] - 1.0
                        t += self.spring[n] * (.22 * math.sin(a) + .15 * math.sin(2 * a))
                    d.ctrl[self.ja[n]] = max(-self.lim[n], min(self.lim[n], t))
                mujoco.mj_step(m, d)
                self.steps += 1
            self.snap = self.snapshot()
            self.ticks += 1 if control else 0
            self.imu_sample()

    def imus(self, x5emu, log):
        """The board's two BMI270s are answered on the board (x5emu x5_lz110.c X5Bmi): the body only tells them how
        it moves. run/imu.sock (X5_IMU_SOCK) takes records of u8 imu (0 = spi0, the body; 1 = spi6, the head camera)
        and six f32 LE, specific force (m/s^2) and rate (rad/s), from the model's IMU sites; each is one sample (data
        ready on INT1). Sent without waiting: a board that is not reading drops the link, which is taken up again."""
        def adr(n):
            return self.m.sensor_adr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SENSOR, n)]
        self.imu = [(0, adr("imu_acc"), adr("imu_gyro")), (1, adr("head_imu_acc"), adr("head_imu_gyro"))]
        self.imu_path, self.imu_sock, self.imu_next, self.imu_log = os.path.join(x5emu, "run/imu.sock"), None, 0., log

    def imu_sample(self):
        if not getattr(self, "imu", None):
            return
        s = self.imu_sock
        if s is None:
            now = time.monotonic()
            if now < self.imu_next:
                return
            self.imu_next = now + 1.
            try:
                s = boardsock.stream(self.imu_path)
                s.setblocking(False)
                self.imu_sock, self.imu_out = s, b""
                self.imu_log(f"[imu] streaming body motion to {self.imu_path}")
            except OSError:
                return
        d = self.d.sensordata
        def chip(i, v):
            # the head camera's BMI270 sits rotated on the LZ110 P2 board: md_control maps its axes to the head's
            # with an X/Y swap and a Z flip ("LZ110_P2 gimbal IMU transform applied"), so the chip reports the head's
            # motion as (y, x, -z). Sent in the head's frame, the yaw rate reached md_control inverted and the gimbal's
            # IMU loop drove the head along its own turn, stop to stop at full current.
            # The body's BMI270 is mounted upside down about X: md_control's robot IMU matrix is diag(1, -1, -1).
            # Sent unrotated, md_control saw gravity and the pitch rate inverted and the legs fought the fall the
            # wrong way: it flailed and fell the moment it stood. (md_control main.cc, matrices at 0x5579a8 and
            # 0x5579d0; device0 = spi6 head camera, device1 = spi0 body.)
            if i == 1:
                return (v[1], v[0], -v[2])
            return (v[0], -v[1], -v[2])
        rec = b"".join(struct.pack("<B6f", i, *chip(i, d[a:a + 3]), *chip(i, d[g:g + 3])) for i, a, g in self.imu)
        now = time.monotonic()
        if now >= getattr(self, "die_next", 0.):     # the robot's temperatures (this Mac's), once a second
            self.die_next = now + 1.
            t = mac_temps()
            if "cpu" in t:
                rec += struct.pack("<B6f", 0x80, t.get("soc", t["cpu"]), t.get("nand", t["cpu"]), t["cpu"], 0, 0, 0)
            if "battery" in t:                       # the pack's SBS Temperature, 0.1 K (read by md_sys over the PMU)
                import v1core
                v1core.BATTERY_REGS[0x08] = int(round((t["battery"] + 273.15) * 10)).to_bytes(2, "little")
        # The board reads fixed 25-byte records. A non-blocking send can take part of what is offered: the rest is
        # kept and goes first next time, so a record is never cut. (The return value was ignored: one partial send
        # shifted every later record, the board dropped them all as unknown, and its IMUs froze on the last good
        # sample while the robot moved: md_control balanced on a still IMU and threw the robot about.) If the board
        # falls behind, whole old records are dropped, never part of one.
        old = getattr(self, "imu_out", b"")
        head = len(old) % 25                         # the tail of a record already part sent: it must go first
        out = old + rec
        if len(out) - head > 25 * 64:
            out = out[:head] + out[len(out) - 25 * 64:]
        try:
            n = s.send(out)
            self.imu_out = out[n:]
        except BlockingIOError:
            self.imu_out = out
        except OSError:
            s.close()
            self.imu_sock, self.imu_out = None, b""
            self.imu_log("[imu] board link closed")

    def run(self):
        m, d = self.m, self.d
        dt = m.opt.timestep
        nxt = time.monotonic()
        while True:
            with self.lock:
                for n in JOINTS:
                    t = self.cmd[n]
                    if n in self.spring:        # the knee's spring is part of the leg, not of the motor
                        a = d.qpos[self.jq[n]] - 1.0
                        t += self.spring[n] * (.22 * math.sin(a) + .15 * math.sin(2 * a))
                    d.ctrl[self.ja[n]] = max(-self.lim[n], min(self.lim[n], t))
                mujoco.mj_step(m, d)
                self.snap = self.snapshot()     # replaced whole: readers never see a half-written one
                self.steps += 1
                self.imu_sample()
            nxt += dt
            wait = nxt - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            elif wait < -.05:
                nxt = time.monotonic()

    def counts(self, n, q):
        """Joint n's position as the frame's signed 32-bit count.

        A position past the field's range wraps, as a 32-bit register does (ASSUMED of the ESC's counter; its
        firmware's handling of overflow has not been read). One the physics cannot give a number for (MuJoCo went
        unstable and has NaN for a step before it resets itself) repeats the last count: an encoder has no such
        reading. Before this, either case raised in the line's thread and the leg's ESCs went silent for good, so
        the robot could not stand again after the body was reset."""
        c = self.motor[n]
        last = self.__dict__.setdefault("last_counts", {})
        x = (q - c.get("reset_pos", 0.)) * c["ratio"] * COUNTS
        if x != x or x in (float("inf"), float("-inf")):
            return last.get(n, 0)
        v = (int(round(x)) + 0x80000000) % 0x100000000 - 0x80000000
        last[n] = v
        return v

    def state(self, n, ident, faults=0):
        """Type 0x12 state frame for joint n (ESC FUN_4a8c; field scales from md_control)."""
        import v1core
        c = self.motor[n]
        q, qd, tq = self.snap[n]
        f = bytearray(24)
        f[0] = ident | 1 << 6
        struct.pack_into("<i", f, 1, self.counts(n, q))
        struct.pack_into("<h", f, 5, i16(qd * c["ratio"] * SPEED))
        struct.pack_into("<h", f, 7, i16(tq * c["kt"] / c["ratio"]))
        struct.pack_into("<H", f, 22, faults)
        return v1core.short_frame(0x12, bytes(f))


def v1proto_parse(frame):
    import v1proto
    return v1proto.parse(frame)[0]


class Line:
    """One of the board's serial lines: its socket, its ESCs (if any) and its V1 modules."""

    def __init__(self, port, joints, body, x5, v1, pkg, battery):
        self.port, self.joints, self.body = port, joints, body
        self.path = os.path.join(x5, "run", f"uart{port}.sock")
        self.v1 = v1.V1Port(port, log=lambda m: log(f"[ttyS{port}] {m}"), pkg=pkg, battery=battery)
        self.esc = {}                                # joint -> v1core.Esc (enable, faults)
        for h, e in self.v1.esc.items():
            self.esc[joints[0] if h == 0x023F else joints[h & 0xF]] = e
        self.last03, self.n03, self.gap_max, self.held = None, 0, 0., False
        self.clock_t, self.clock_lock = None, threading.Lock()   # clock line: the time the body has been advanced to
        self.tick03 = None                            # body tick of this line's last 0x03 (lockstep watchdog)
        self.booted = None                            # clock line: called when the board comes back after a loss
        self.was_up = False
        self.clock, self.dt = False, 0.001            # set in main: the line whose 0x03 advances the body
        self.seen = set()
        self.sock, self.wlock = None, threading.Lock()
        self.button = None                            # the PMU's battery button (its line only)
        self.uwb = None                               # the robot's UWB module and the remote's pairing (ttyS7 only)
        if port == 7:
            import uwb_module
            self.uwb = uwb_module.UwbModule(self.send, lambda m: log(f"[ttyS7] {m}"))
        if port == 6:
            import pmu_button
            self.button = pmu_button.PmuButton(self.pmu_send, self.pmu_power_off)
            self.button_plan, self.button_lock = [], threading.Lock()     # [(PMU ms, pressed)] still to happen

    def send(self, b):
        s = self.sock
        if s is not None:
            try:
                with self.wlock:
                    s.sendall(b)
            except OSError:
                pass

    def ident(self, k):
        return 0x3F if self.joints[k] == "head_yaw_joint" else k

    def chain(self, start):
        return b"".join(self.body.state(j, self.ident(k), self.esc[j].faults if j in self.esc else 0)
                        for k, j in enumerate(self.joints) if k >= start)

    def short(self, fr):
        t, pl = fr[3], fr[4:-1]
        if self.uwb is not None and self.uwb.short(fr):
            return None
        if not self.joints:
            return self.note(fr, "short frame on a line with no motors")
        if t == 0x03 and len(fr) == 11:
            now = time.monotonic()
            if self.last03 is not None:
                self.gap_max = max(self.gap_max, now - self.last03)
            self.last03, self.n03 = now, self.n03 + 1
            if self.held:
                self.held = False
                self.body.damp.difference_update(self.joints)
                log(f"[ttyS{self.port}] 0x03 again: ESCs leave mode 9, fault bit 0 cleared")
            for e in self.esc.values():
                e.faults &= ~1
            cur = struct.unpack_from("<3h", pl)
            if self.n03 in (1, 10) or self.n03 % 200 == 0:
                log(f"[ttyS{self.port}] 0x03 #{self.n03} currents {cur}")
            for k, j in enumerate(self.joints):
                on = self.esc[j].enabled if j in self.esc else True
                c = self.body.motor[j]
                self.body.cmd[j] = cur[k] * c["ratio"] / c["kt"] if on else 0.
            if self.clock:
                # the body moves under this command before it is answered: the state md_control gets back is the
                # one its command produced, as an ESC answers after its control period
                with self.clock_lock:
                    prev, self.clock_t = self.clock_t, now
                    self.body.tick(min(now - prev, 0.1) if prev is not None else self.dt)
            self.tick03 = self.body.ticks
            return self.chain(0)
        if t == 0x12 and pl:
            k = (pl[0] & 0x3F) + 1
            return self.chain(k)[:29] if k < len(self.joints) else None
        if t == 0x02 and len(pl) >= 20:
            self.note(fr, "type 0x02 control-mode targets (ESC position/speed loops not modelled; currents kept)")
            self.last03 = time.monotonic()                   # FUN_86e6: a 0x02 clears the watchdog count as well
            return self.chain(0)
        return self.note(fr, "not handled")

    def note(self, fr, why):
        if (fr[3], why) not in self.seen:
            self.seen.add((fr[3], why))
            log(f"[ttyS{self.port}] short type 0x{fr[3]:02X} {why}: {fr.hex()}")
        return None

    def watchdog(self):
        """The ESCs' watchdog, in their own time (they have their own clock: it runs whatever the X5 is doing), and,
        on the clock line, the body going on in real time while md_control is not commanding it."""
        while True:
            time.sleep(0.005 if self.clock else 0.02)
            now = time.monotonic()
            if self.clock:
                with self.clock_lock:
                    if self.clock_t is None:
                        self.clock_t = now                   # before the board's first command
                    elif now - self.clock_t > 0.02:          # the clock line is silent: the body is not
                        self.body.tick(now - self.clock_t, control=False)
                        self.clock_t = now
            if self.joints and not self.held and watchdog_tripped(now, self.last03):
                self.held = True
                for j in self.joints:
                    self.body.cmd[j] = 0.
                    if self.esc[j].enabled if j in self.esc else True:
                        self.body.damp.add(j)                # enabled: mode 9 damps; not enabled: PWM off already
                for e in self.esc.values():
                    e.faults |= 1
                log(f"[ttyS{self.port}] no 0x03 for {WATCHDOG * 1000:.0f} ms: ESCs to mode 9 (velocity damping), fault bit 0")

    def pmu_send(self, frame):
        """A frame the PMU originates (its button reports): onto its V1 line, once, as the PMU sends it."""
        f = v1proto_parse(frame)
        log(f"[ttyS6] PMU key event 0x{f['payload'][1]:02X} hold_time {int.from_bytes(f['payload'][6:8], 'little')} seq {f['seq']}"
            + ("" if self.sock else "  (line not connected: lost, as on a board that is not listening)"))
        s = self.sock
        if s is not None:
            try:
                with self.wlock:
                    s.sendall(frame)
            except OSError:
                pass

    def pmu_power_off(self):
        log("[ttyS6] PMU: the button asked for a power-off (a press held 1.3 s after a click). NOT MODELLED: the "
            "PMU's shutdown request to the X5 (CMD#0507) and the power cut are not carried out; the board stays on")

    def hold_button(self, seconds):
        """The battery button pressed now and let go `seconds` later, in the PMU's own time."""
        with self.button_lock:
            now = self.button.t
            self.button_plan += [(now, True), (now + seconds * 1000., False)]
        log(f"[ttyS6] battery button: pressed, held {seconds * 1000:.0f} ms")

    def button_task(self):
        """The PMU's button task: the pin follows the plan, the state machine runs in real time (PMU ms = ms since
        this line's model started)."""
        t0 = time.monotonic()
        # A finger for programs: a datagram of the hold in milliseconds ("2500") to run/button.sock presses the
        # button, the same as the viewer's `battery` command. The pairing tools use it (x5emu lab/blepair.py --press).
        path = os.path.join(os.path.dirname(self.path), "button.sock")
        try:
            finger = boardsock.bound(path)
            finger.setblocking(False)
        except OSError:
            finger = None
        while True:
            now = (time.monotonic() - t0) * 1000.
            try:
                ms = float(finger.recv(64)) if finger else None
                if ms is not None and 0 < ms <= 20000:
                    self.hold_button(ms / 1000.)
            except (BlockingIOError, ValueError, OSError):
                pass
            while True:
                with self.button_lock:
                    due = self.button_plan[0] if self.button_plan and self.button_plan[0][0] <= now else None
                    if due:
                        self.button_plan.pop(0)
                if not due:
                    break
                self.button.advance(due[0])            # up to the moment the pin changes, then change it
                self.button.set(due[1])
            self.button.advance(now)
            time.sleep(0.005)

    def serve_once(self, s):
        """One connection to the board's line: commands in, answers out, until it closes."""
        import v1core
        buf = bytearray()
        while True:
            try:
                d = s.recv(65536)
            except OSError:
                d = b""
            if not d:
                break
            buf += d
            out, last03 = [], None
            while True:
                kind, f, used = v1core.demux(buf)
                if used == 0:
                    break
                del buf[:used]
                r = self.v1.handle(f) if kind == "v1" else self.short(f) if kind == "short" else None
                if kind == "short" and f[3] == 0x03:
                    # Two commands in one read: this thread was late for the first. Its ESCs' answer window
                    # (one control period) is over, and on the bus no answer to it exists any more. Sent
                    # anyway, two periods' states reached md_control at once: "Queue accumulation > 104
                    # (will drain all frames)", both thrown away, and enough of those in a row is
                    # pnc_motor_offline. The command itself is applied above; only the newest is answered.
                    if last03 is not None:
                        out[last03] = b""
                    last03 = len(out) if r else None
                if r:
                    out.append(r)
            if out:
                try:
                    with self.wlock:
                        s.sendall(b"".join(out))
                except OSError:
                    break

    def serve(self):
        import v1core
        if self.joints:
            # at the lines' priority: on the clock line it steps the body holding clock_lock and the body's lock, and
            # a reply to md_control waits for both. At the default priority the viewer's rendering preempted it there.
            threading.Thread(target=_interactive(self.watchdog), daemon=True).start()
        if self.button is not None:
            threading.Thread(target=self.button_task, daemon=True).start()
        while True:
            try:
                s = boardsock.stream(self.path)
            except OSError:
                time.sleep(1)
                continue
            s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 16)
            self.sock = s
            log(f"[ttyS{self.port}] connected: {', '.join(self.joints) or ', '.join(n for n, _ in self.v1.devs.values())}")
            if self.was_up and self.booted:
                self.booted()
            self.was_up = True
            self.serve_once(s)
            self.sock = None
            s.close()
            log(f"[ttyS{self.port}] disconnected")
            time.sleep(1)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--x5emu", default=str(Path.home() / "Developer/beni-re/x5emu"))
    ap.add_argument("--pnc", required=True, help="the board's own /md/etc/md_control/pnc_config_p0.json")
    ap.add_argument("--open-beni", default=str(HERE.parent.parent / "third_party/open-beni"))
    ap.add_argument("--ports", default="2,3,4,6,7")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--dt", type=float, default=0.001, help="md_control's control period, s (one body step per 0x03; 1 kHz assumed)")
    ap.add_argument("--clock", type=int, default=3, help="the line whose 0x03 advances the body (left leg)")
    a = ap.parse_args()
    import json, beni_sim
    import v1core, v1dfu
    pnc = json.load(open(a.pnc))
    motor = {n: pnc["joint_motor_config"][CONFIG[n]] for n in JOINTS}
    sim = beni_sim.Sim(argparse.Namespace(open_beni=a.open_beni, room=None, policy=None))
    sim.reset(sitting=True)                 # the robot powers on folded, its body on the floor
    mujoco.mj_forward(sim.m, sim.d)
    body = Body(sim, motor, pnc)
    pkg = v1dfu.index_package()
    battery = v1dfu.BatteryOta(0x19, lambda m: log(f"[ttyS6] {m}"), pkg)
    ports = {int(p) for p in a.ports.split(",")}
    by_port = {int(path.rsplit("ttyS", 1)[1]): joints for name, joints in LINES.items()
               for path in (pnc["serial_ports"][name],)}
    lines = [Line(p, by_port.get(p, ()), body, a.x5emu, v1core, pkg, battery if p == 6 else None) for p in sorted(ports)]
    for ln in lines:
        ln.dt, ln.clock = a.dt, ln.port == a.clock
    for ln in lines:
        threading.Thread(target=_interactive(ln.serve), daemon=True).start()
    log(f"board robot up: lines {', '.join(f'ttyS{ln.port}' for ln in lines)}; {len(pkg)} package images")

    def status():
        while True:
            time.sleep(5)
            q = body.snap
            parts = []
            for ln in lines:
                if ln.joints:
                    parts.append(f"ttyS{ln.port} {ln.n03 / 5:.0f}/s gap<={ln.gap_max * 1000:.0f}ms{' HOLD' if ln.held else ''}")
                    ln.n03, ln.gap_max = 0, 0.
            log(f"ticks {body.ticks} (sim {body.ticks * a.dt:.1f} s)  z {body.d.qpos[2]:.3f} m  " + "  ".join(f"{n} {q[n][0]:+.2f}" for n in JOINTS) + "  | " + "  ".join(parts))
    threading.Thread(target=status, daemon=True).start()

    if a.headless:
        while True:
            time.sleep(3600)
    from mujoco import viewer as mjviewer
    with mjviewer.launch_passive(body.m, body.d) as v:
        while v.is_running():
            with body.lock:
                v.sync()
            time.sleep(1 / 30)


if __name__ == "__main__":
    main()


# -- in the bobot viewer (beni_view.py, collection "board"): the same link shape as beni_firmware.FirmwareLink

def board_pnc(x5emu):
    """The board's own /md/etc/md_control/pnc_config_p0.json, read from its eMMC image (mondo_a), read-only."""
    import json, subprocess
    img = os.path.join(x5emu, "emmc.img")
    with open(img, "rb") as f:
        f.seek(512)
        h = f.read(92)
        lba, n, sz = struct.unpack_from("<QII", h, 72)
        f.seek(lba * 512)
        t = f.read(n * sz)
    start = next(struct.unpack_from("<Q", t, i * sz + 32)[0] for i in range(n)
                 if t[i * sz + 56:i * sz + 128].decode("utf-16le").rstrip("\0") == "mondo_a")
    if sys.platform == "win32":
        # Windows has no debugfs: the same file is read with the ext4 package (pip install ext4), read-only
        import ext4
        with open(img, "rb") as f:
            return json.loads(ext4.Volume(f, offset=start * 512).inode_at("/etc/md_control/pnc_config_p0.json").open().read())
    debugfs = next(p for p in ("/opt/homebrew/opt/e2fsprogs/sbin/debugfs", "/usr/local/opt/e2fsprogs/sbin/debugfs",
                               "debugfs") if p == "debugfs" or os.path.exists(p))
    out = subprocess.run([debugfs, "-c", "-R", "cat /etc/md_control/pnc_config_p0.json", f"{img}?offset={start * 512}"],
                         capture_output=True, check=True, env=dict(os.environ, DEBUGFS_PAGER="__none__")).stdout
    return json.loads(out)


LOCK_HOLD = 3.    # s: a long press (uwb_rc_handler.c FUN_0049ea90 key 3 evt 3: "Lock long press -> stand/enable" / "stow")

# The remote's keys, as bits of the `flags` rc_frame() takes: the report's payload[0] in the low byte, the low bits
# of payload[1] above it. md_sys reads them in uwb_rc_handler.c (FUN_0049ed60, build sha1 50bb3974):
#   JUMP   bits 0-2, a code (see JUMP_FIELD): acted on when it changes from 0.
#   SPEED  bits 3-4, the speed gear, a level 0..3, copied into the joystick word's speed bits (54-55).
#   LOCK   bit 5: held over 999 ms is the long press (stand/enable, or stow); let go sooner is the short press
#          (pause / emergency stop, resume; ignored while the chassis is stowed).
#   CAMERA bit 6, GAME bit 7: keys 0 and 1 of md_sys's key engine, which works out its own press, release and long
#          press events from how long the bit stays set. What the robot does with them is not read here.
#   MIDK   payload[1] bit 2, the stick's centre button: its press is an in-place jump as well.
K_JUMP, K_SPEED, K_LOCK, K_CAMERA, K_GAME, K_MIDK = 0x07, 0x18, 0x20, 0x40, 0x80, 0x400


class RemoteKeys:
    """What the viewer asks the remote model to do beyond its live sticks: keys held for a time, the speed gear, and
    sticks held for a time. report() gives one 20 ms report's sticks and flags."""

    def __init__(self):
        self.lock = threading.Lock()
        self.presses, self.level, self.stick = [], 0, None     # [(bits, until)]; SPEED bits; (ch0, ch1, until)

    def press(self, bits, seconds, now):
        with self.lock:
            self.presses.append((bits & 0x1FFF, now + seconds))

    def set(self, mask, value):
        with self.lock:
            self.level = (self.level & ~mask) | (value & mask)

    def move(self, ch0, ch1, seconds, now):
        with self.lock:
            self.stick = (ch0, ch1, now + seconds)

    def stop(self):
        with self.lock:
            self.stick = None

    def report(self, rc, now):
        """rc: the viewer's live (ch0, ch1, flags). A held stick replaces the live one; held keys are added to the
        flags, a held jump code taking the place of the live one (two codes or-ed would be a third)."""
        ch0, ch1, flags = rc
        with self.lock:
            self.presses = [p for p in self.presses if p[1] > now]
            if self.stick and self.stick[2] <= now:
                self.stick = None
            if self.stick:
                ch0, ch1 = self.stick[:2]
            flags |= self.level
            for bits, _ in self.presses:
                if bits & K_JUMP:
                    flags &= ~K_JUMP
                flags |= bits
        return ch0, ch1, flags


KEYS = RemoteKeys()       # the board link process's remote


MUTED = False     # the viewer's Mute toggle: the board's speaker output is not played

# LAB: how much the board's speaker output is turned down before the Mac plays it. What arrives on I2S0 is what the
# firmware sends to its AW88166 amplifier, at full digital scale (its startup sound peaks at 0 dBFS with 6% of its
# samples pinned there): on the robot the amplifier's volume and limiter and a 1 W speaker come after it, and the
# emulator models that amplifier as registers only. This is a fixed turn-down in their place, not the amplifier's
# own figure. $BENI_SPEAKER_DB sets another (0 plays the samples as they are).
SPEAKER_DB = -18.


def speaker_command(play, db=None):
    """The sox command that plays the I2S0 stream (48 kHz, stereo, 32-bit signed, raw, on its standard input)."""
    if db is None:
        try:
            db = float(os.environ.get("BENI_SPEAKER_DB", SPEAKER_DB))
        except ValueError:
            db = SPEAKER_DB
    db = min(0., db)                              # never louder than what the board sends
    # sox's `play` on the Mac; on Windows sox itself, with its Windows sound output named as the destination
    out = ["-t", "waveaudio", "default"] if sys.platform == "win32" else []
    return [play, "-q", "-t", "raw", "-r", "48000", "-e", "signed", "-b", "32", "-c", "2", "-"] + out + ([] if db == 0 else ["vol", f"{db:g}dB"])


def set_mute(on):
    global MUTED
    MUTED = bool(on)
    for link in _links:                       # the speaker is played in the board link's own process
        link.send(("mute", MUTED))


def remote(*message):
    """Viewer side: tell the remote model in each board link's process. ("press", bits, seconds), ("level", mask,
    value), ("move", ch0, ch1, seconds) or ("stop",). Returns how many links were told (0: no board to tell)."""
    for link in _links:                       # the remote is served in the board link's own process
        link.send(message)
    return len(_links)


def battery_button(seconds):
    """Viewer side: press the robot's battery button (on its PMU) and let go `seconds` later. Returns how many board
    links were told. What a press means is the PMU firmware's and the X5's: see pmu_button.py."""
    for link in _links:                       # the PMU is served in the board link's own process
        link.send(("battery", float(seconds)))
    return len(_links)


RC_EVERY, RC_STALE = 0.1, 0.5   # s: the viewer resends its sticks this often; older than RC_STALE in the link, they are let go
PUSH_HOLD = 0.3       # s a push lasts in the link's process without being sent again (the viewer sends it every frame)


def push(body, xfrc):
    """Viewer side: an outside force on one of the robot's bodies, for the physics in each board link's process.
    body: its id in the model; xfrc: MuJoCo's six numbers (force, then torque, world frame), or None to let go.
    A push not repeated within PUSH_HOLD is dropped there, so a viewer that stops never leaves the robot pushed."""
    if body:
        for link in _links:
            link.send(("push", int(body), None if xfrc is None else [float(x) for x in xfrc]))


class Push:
    """The link process's side of push(): the force now on a body of its physics."""

    def __init__(self, d):
        self.d, self.body, self.until = d, 0, 0.

    def set(self, body, xfrc, now):
        if self.body and self.body != body:
            self.d.xfrc_applied[self.body] = 0.
        self.body = body if xfrc is not None else 0
        self.d.xfrc_applied[body] = xfrc if xfrc is not None else 0.
        self.until = now + PUSH_HOLD

    def tick(self, now):
        if self.body and now >= self.until:      # not repeated: let go
            self.d.xfrc_applied[self.body] = 0.
            self.body = 0


def press_lock():
    remote("press", K_LOCK, LOCK_HOLD)
    log(f"[ttyS7] remote: lock held {LOCK_HOLD:.0f} s (long press: stand/enable or stow)")


# The remote's jump field (the report's flags, bits 0-2), as md_sys reads it (uwb_rc_handler.c FUN_0049ed60, build
# sha1 50bb3974): a code, not a button. 0 idle; 1 the in-place jump (jump_cmd = 1, log "[MOTION_JUMP] 触发原地跳");
# 2..5 a flip, flip_cmd = code - 1 (1 front, 2 back, 3 left, 4 right: Beni-SDK docs/protocol-reference.md,
# /cmd/rc/joystick bits 51-53); 6, 7 refused ("jump_mode 越界"). md_sys acts on the change from 0 to a code, in that
# one report, and publishes it on /cmd/rc/joystick_uwb; holding the code does nothing more, and the field has to go
# back to 0 before the next one. It checks nothing about the robot: whether it then jumps is md_function_v2's decision.
# Keys: the viewer's action code (its ch4 >> 6: 1 jump, 2 flip forward, 4 back, 6 left, 8 right).
JUMP_FIELD = {1: 1, 2: 2, 4: 3, 6: 4, 8: 5}


def jump_field(ch4):
    """The remote's jump field for the viewer's action channel (ch4: bit 5 set while an action is asked, its code
    above it). 0 when there is none, or one the remote has no code for."""
    return JUMP_FIELD.get(ch4 >> 6, 0) if ch4 & 32 else 0


def rc_frame(ch0, ch1, flags=0, dev=0):
    """The remote's joystick report as md_sys reads it on ttyS7 (uwb_serial_handler.c, V0 cmd 0x33 -> uwb_rc_handler.c
    FUN_0049ed60): [0x55][len][0x00][0x33] payload CRC-8 (the V1 table, seed 0x99) over everything before it.
    payload[0] flags: jump bits 0-2, speed bits 3-4, lock bit 5, camera bit 6, game bit 7; [1] dev << 5 (| chg bit 1,
    midk bit 2); [2] battery percent; [3] ch0, [4] ch1, signed percent (-100..100); [5..9] the remote's IMU (0 here); then the UWB
    range fields, 0. md_sys needs more than 0x17 bytes after the header. `flags`: payload[0] in its low byte, the low
    five bits of payload[1] above it (see K_JUMP ... K_MIDK)."""
    import v1proto
    # payload[2] is the remote's battery level. Its stick MCU (image lz110_0702) reports 100 for its first 3 s and
    # then 25/50/75/100 from the cell voltage (100 above 3945 mV); a 0 was never a value it sends.
    # LAB assumption: a full cell, not charging (payload[1] bit 1 clear).
    pl = bytes([flags & 0xFF, (dev & 7) << 5 | (flags >> 8) & 0x1F, 100, ch0 & 0xFF, ch1 & 0xFF]) + bytes(0x18 - 5)
    b = bytes([0x55, 4 + len(pl) + 1, 0x00, 0x33]) + pl
    return b + bytes([v1proto.crc8(b)])


_mac = {"t": {}}


def mac_temps():
    """This Mac's temperature sensors, degC, as the robot's (the board reads them as its own): mac/soc_temp (IOHID,
    no root), built on first use. Grouped as the robot uses them:
      cpu     hottest SoC CPU die ("PMU tdie*")       -> PVT TS channel 2, the thermal-cpu zone
      soc     hottest SoC package/device ("PMU tdev*")  -> PVT TS channel 0, the thermal-ddr zone (no DRAM sensor on the Mac)
      nand    the SSD controller ("NAND CH0 temp")     -> PVT TS channel 1 (no zone on the robot)
      battery the gas gauge ("gas gauge battery")       -> the battery pack's SBS Temperature (0x08) on the PMU's I2C
    Empty until the first reading."""
    if "proc" not in _mac and sys.platform != "darwin":
        # NOT PORTED: the reader below is for a Mac's sensors (IOHID). On another machine the board gets no
        # temperatures from here and reads what its own model holds; said once, not hidden.
        _mac["proc"] = None
        log(f"temperatures: no sensor reader for {sys.platform}; the board is sent none (mac/soc_temp is macOS only)")
    if "proc" not in _mac:
        import subprocess
        here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mac")
        exe = os.path.join(here, "soc_temp")
        if not os.path.exists(exe):
            subprocess.run(["clang", "-O2", "-framework", "IOKit", "-framework", "CoreFoundation",
                            os.path.join(here, "soc_temp.c"), "-o", exe], check=False, capture_output=True)
        try:
            _mac["proc"] = subprocess.Popen([exe], stdout=subprocess.PIPE, text=True)
        except OSError:
            _mac["proc"] = None
        def read(p):
            cur = {}
            for line in p.stdout:
                if not line.strip():
                    g = {}
                    for name, k in (("tdie", "cpu"), ("tdev", "soc"), ("NAND", "nand"), ("gas gauge battery", "battery")):
                        v = [t for n, t in cur.items() if name in n]
                        if v:
                            g[k] = max(v)
                    _mac["t"], cur = g, {}
                    continue
                n, _, t = line.rstrip("\n").rpartition("\t")
                try:
                    cur[n] = max(cur.get(n, -1e9), float(t))
                except ValueError:
                    pass
        if _mac["proc"]:
            threading.Thread(target=read, args=(_mac["proc"],), daemon=True).start()
    return _mac["t"]



EYE_FRAME = 14 * 32      # md_sys / test_led_ctrl on SPI5: 14 LEDs x 32 bits, one SPI byte per bit (x5emu eye_leds.md)


def eye_colors(frame):
    """One 448-byte SPI5 frame -> 14 (r, g, b) for the eyes. Per LED, bytes are G, R, B, W, MSB first; 0xFC is a 1 and
    0xC0 a 0 (threshold 0xE0). W is the LED's white die: added to all three channels."""
    out = []
    for i in range(14):
        v = [0, 0, 0, 0]
        for j in range(4):
            x = 0
            for b in frame[32 * i + 8 * j:32 * i + 8 * j + 8]:
                x = x << 1 | (b >= 0xE0)
            v[j] = x
        g, r, b, w = v
        out.append((min(255, r + w), min(255, g + w), min(255, b + w)))
    return out


def no_clip(m):
    """The scene with nothing solid to the robot but the floor: walls, furniture and loose things no longer touch it.
    The loose things still rest on the floor (they touch planes only). Returns how many geoms were let go."""
    robot = m.body_rootid[m.jnt_bodyid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "head_yaw_joint")]]
    bit, n = 1 << 20, 0
    for g in range(m.ngeom):
        name = (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").lower()
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE or "floor" in name or "ground" in name:
            m.geom_conaffinity[g] |= bit                 # the floor also takes the things let go below
        elif m.body_rootid[m.geom_bodyid[g]] != robot:
            if m.geom_contype[g] or m.geom_conaffinity[g]:
                n += 1
            m.geom_contype[g], m.geom_conaffinity[g] = bit, 0
    return n


class HeadCamera:
    """The robot's head camera, as the camera board (A350) sends it to the X5: /data/camera/framedata on the md_usb
    bus, 15 pictures a second, NV12, 960 x 720. The pictures are rendered here from the body this process steps, and
    given to the emulator's bus end (x5emu x5_usbsock.c, run/a350bus.sock, op 1 SEND), which cuts them into the
    bus's fragments. Not in the viewer: its window draws when and as fast as the Mac lets it, at a lower priority,
    and stops when it is covered.

    A message is a 258-byte header and the picture. Decoded (x5emu a350_stub.md has the evidence):
      0   "MRF1", u16 1, u16 1, u16 2, u16 NOT DECODED
      12  u32 which of the sender's 8 buffers (0..7), 16 u16 NOT DECODED, 24 u16 80: length of the block below
      26  "CFM1", u16 1, u16 80: the camera's record for this picture, read by md_pose_estimate ("tracking_data"):
          +8 u32 seq; +12 u32 delay_us; +16 u64 source_pts_ns; +24 nine floats H (identity); +60 two floats, the
          picture's size (960, 720); +68 float scale; +72 u16 width, u16 height; +76 u8 clock (3: the boards' common
          time, the only one md_pose_estimate takes); +77 u8 bit 0: the time is reliable; +78 u16 its uncertainty, us
      106 152 bytes NOT DECODED (the buffer's description: sizes 1036800 at 170 and 218, 23 at 226, 9 + buffer
          number at 122), sent as sampled.
    The time: 5 times a second the X5 pulses a wire to the camera board (gpio347, its soc-sync driver) and says on
    the bus what its common time was at that pulse (/time/pps/epoch: u64 at 16, ns). The camera board times the
    wire; here the emulator does (clock() below), which gives the X5's time on this Mac's clock. A picture's time
    is the Mac's clock when the body was read, less that offset. md_pose_estimate takes a picture's time only if
    its uncertainty, with the X5's own, is at most 300 us (libmuml.so, the 300000 at 0x2caab0); otherwise it uses
    the time the picture arrived."""
    W, H, HZ, TOPIC, PPS = 960, 720, 15, b"/data/camera/framedata", b"/time/pps/epoch"

    def __init__(self, m, body, x5emu, render=True):
        """render: the pictures are rendered here, from the body (run). Otherwise they are made elsewhere (the PC's
        graphics card, PictureGate) and handed to give()."""
        self.m, self.body, self.bus = m, body, os.path.join(x5emu, "run", "a350bus.sock")
        self.sent, self.seq, self.c, self.told, self.lock, self.retry = 0, 0, None, 0., threading.Lock(), 0.
        try:
            self.header = bytearray.fromhex(json.load(open(os.path.join(x5emu, "lab", "a350_stub_data.json")))["frame_header"])
        except (OSError, KeyError, ValueError) as e:
            self.header = None
            log(f"head camera: no frame header sample ({e}): no pictures are sent to the board")
            return
        self.offsets, self.offset, self.spread = collections.deque(maxlen=25), None, 0
        self.sent, self.seq, self.c, self.told, self.lock, self.retry = 0, 0, None, 0., threading.Lock(), 0.
        threading.Thread(target=self.clock, daemon=True).start()
        if render:
            threading.Thread(target=self.run, daemon=True).start()

    def _recvn(self, c, n):
        b = bytearray()
        while len(b) < n:
            got = c.recv(n - len(b))
            if not got:
                raise EOFError
            b += got
        return bytes(b)

    def clock(self):
        """The X5's common time against this Mac's clock, as the camera board gets it: from the X5's sync pulse. The
        emulator's bus end gives this Mac's time at each rising edge of that wire (op 6), and the X5 then says on the
        bus (/time/pps/epoch) what its own time was at the pulse. Offset: the middle of the last 25 pairs; its
        uncertainty: half of what lies between their 10th and 90th hundredths."""
        while True:
            try:
                c = boardsock.stream(self.bus)
                c.sendall(struct.pack("<IBB", 2 + len(self.PPS), 3, 3) + self.PPS)
                edge = None                              # this Mac's time at the last pulse, not yet paired
                while True:
                    n, kind = struct.unpack("<IB", self._recvn(c, 5))
                    f = self._recvn(c, n - 1)
                    if kind == 6:
                        edge = struct.unpack_from("<Q", f, 4)[0]
                        continue
                    f = f[4:]
                    if kind != 2 or len(f) < 22 or edge is None:
                        continue
                    tl = struct.unpack_from("<H", f, 16)[0]
                    if f[22:22 + tl] != self.PPS or len(f) < 22 + tl + 40:
                        continue
                    pulse, clock = struct.unpack_from("<Q", f, 22 + tl + 16)[0], struct.unpack_from("<I", f, 22 + tl + 32)[0]
                    if clock != 3 or not 0 <= time.time_ns() - edge < 150_000_000:
                        edge = None                      # not the X5's common time, or not this pulse's message
                        continue
                    self.offsets.append(edge - pulse)
                    edge = None
                    if len(self.offsets) >= 5:
                        o = sorted(self.offsets)
                        self.spread = (o[len(o) * 9 // 10] - o[len(o) // 10]) // 2
                        self.offset = o[len(o) // 2]
            except (OSError, EOFError, struct.error):
                pass
            self.offset = None
            self.offsets.clear()
            time.sleep(0.5)

    def run(self):
        m, W, H = self.m, self.W, self.H
        m.vis.global_.offwidth, m.vis.global_.offheight = max(m.vis.global_.offwidth, W), max(m.vis.global_.offheight, H)
        try:
            cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "head_cam")
            r, d = mujoco.Renderer(m, H, W), mujoco.MjData(m)
        except Exception as e:
            log(f"head camera: cannot render here ({e}): no pictures are sent to the board")
            return
        due = time.monotonic()
        while True:
            due += 1 / self.HZ
            wait = due - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            elif wait < -0.5:
                due = time.monotonic()
            taken = time.time_ns()
            with self.body.lock:
                d.qpos[:] = self.body.d.qpos
                if m.nmocap:
                    d.mocap_pos[:], d.mocap_quat[:] = self.body.d.mocap_pos, self.body.d.mocap_quat
            mujoco.mj_kinematics(m, d)
            mujoco.mj_camlight(m, d)
            r.update_scene(d, camera=cam)
            self.give(r.render(), taken)

    def give(self, rgb, taken):
        """One picture (rgb, H x W x 3) of the body as it was at `taken` (this machine's clock, ns), to the board."""
        import cv2
        W, H, h = self.W, self.H, self.header
        if h is None:
            return
        topic = struct.pack("<H", len(self.TOPIC)) + self.TOPIC
        with self.lock:
            try:
                if self.c is None:
                    if time.monotonic() < self.retry:        # the socket was not there a moment ago: this picture is let go
                        return
                    self.retry = time.monotonic() + 0.5
                    self.c = boardsock.stream(self.bus)
                    log(f"head camera: {W} x {H} NV12, {self.HZ} a second, to the board's bus end")
                i420 = cv2.cvtColor(rgb, cv2.COLOR_RGB2YUV_I420)
                pic = np.empty(W * H * 3 // 2, np.uint8)
                pic[:W * H] = i420[:H].reshape(-1)
                q = W * H // 4
                pic[W * H::2], pic[W * H + 1::2] = i420[H:].reshape(-1)[:q], i420[H:].reshape(-1)[q:]
                offset, seq = self.offset, self.seq
                struct.pack_into("<I", h, 12, seq % 8)
                h[122] = 9 + seq % 8
                struct.pack_into("<II", h, 34, seq, min(0xffffffff, max(0, (time.time_ns() - taken) // 1000)))
                struct.pack_into("<Q", h, 42, taken - offset if offset is not None else 0)
                struct.pack_into("<HHBBH", h, 98, W, H, 3 if offset is not None else 0, 1 if offset is not None else 0,
                                 min(65534, max(1, -(-self.spread // 1000))))
                self.seq += 1
                self.c.sendall(struct.pack("<IB", 1 + len(topic) + len(h) + pic.size, 1) + topic + h)
                self.c.sendall(pic)
                self.sent += 1
                if time.monotonic() - self.told >= 60:
                    self.told = time.monotonic()
                    log(f"head camera: {self.sent} pictures sent; last was {(time.time_ns() - taken) / 1e6:.1f} ms old; board time "
                        + ("not heard yet (pictures go untimed)" if offset is None else
                           f"is this Mac's less {offset / 1e9:.6f} s (spread {self.spread / 1e3:.0f} us)"))
            except OSError:
                if self.c is not None:
                    self.c.close()
                    log("head camera: the board's bus end is gone; trying again")
                self.c = None


class StereoPair:
    """The body's two front cameras, as pictures, for the emulator's camera input (its ISP model's output planes).

    On the robot the X5 has a stereo pair at the front of the body; md_camera gives their pictures to md_pnl
    (/data/percept/image_l, image_r), whose network on the BPU makes the disparity the firmware's depth comes from.
    In the emulator those two pictures were one flat value. Here they are what the sim's cameras see: the model's
    camera "depth_front" is the left one, the right one is the same camera BASELINE to its right. Both are rendered
    grey, W x H, HZ a second, and sent to the emulator on run/stereo.sock as
    [u32 length][u8 1][u16 width][u16 height][u64 this machine's clock, ns, when the body was read]
    [width x height bytes, left, row by row from the top][the same, right].
    Pictures only: what is computed from them is the board's.
    ASSUMED, not read from the board: a pinhole camera with the field of view the model gives "depth_front" (the
    rectified one, fx 255 px at 640 wide), not the real lens and its distortion, which the board's calibration
    (camchain) describes and md_pnl's rectifier undoes; and BASELINE from md_pnl's log line "bl: 0.0601m"."""
    W, H, HZ, BASELINE = 640, 480, 30, 0.0601

    def __init__(self, m, body, x5emu, render=True, depth_only=False):
        """render: as HeadCamera's. depth_only: no pictures, only the left eye's distances (give_depth), DEPTH_HZ a
        second."""
        self.m, self.body, self.path, self.sent = m, body, os.path.join(x5emu, "run", "stereo.sock"), 0
        self.c, self.told, self.lock, self.retry = None, 0., threading.Lock(), 0.
        if render:
            threading.Thread(target=self.run_depth if depth_only else self.run, daemon=True).start()

    DEPTH_HZ = 10

    def run_depth(self):
        m = self.m
        cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "depth_front")
        if cam < 0:
            raise RuntimeError("stereo pair: the model has no camera 'depth_front'")
        r, d = mujoco.Renderer(m, self.DH, self.DW), mujoco.MjData(m)
        r.enable_depth_rendering()
        said = False
        while True:
            time.sleep(1 / self.DEPTH_HZ)
            taken = time.time_ns()
            with self.body.lock:
                d.qpos[:] = self.body.d.qpos
                if m.nmocap:
                    d.mocap_pos[:], d.mocap_quat[:] = self.body.d.mocap_pos, self.body.d.mocap_quat
            mujoco.mj_kinematics(m, d)
            mujoco.mj_camlight(m, d)
            r.update_scene(d, camera=cam)
            with self.lock:
                if self.c is None and time.monotonic() >= self.retry:
                    self.retry = time.monotonic() + 0.5
                    try:
                        self.c = boardsock.stream(self.path)
                    except OSError:
                        self.c = None
            self.give_depth(r.render().astype(np.float32), taken)
            if self.c is not None and not said:
                said = True
                log(f"stereo pair: no pictures; the left eye's distances, {self.DW} x {self.DH}, {self.DEPTH_HZ} a "
                    "second, to the emulator")

    def run(self):
        import cv2
        m, W, H = self.m, self.W, self.H
        cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "depth_front")
        if cam < 0:
            raise RuntimeError("stereo pair: the model has no camera 'depth_front'")
        r, d = mujoco.Renderer(m, H, W), mujoco.MjData(m)
        due = time.monotonic()
        while True:
            due += 1 / self.HZ
            wait = due - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            elif wait < -0.5:
                due = time.monotonic()
            taken = time.time_ns()
            with self.body.lock:
                d.qpos[:] = self.body.d.qpos
                if m.nmocap:
                    d.mocap_pos[:], d.mocap_quat[:] = self.body.d.mocap_pos, self.body.d.mocap_quat
            mujoco.mj_kinematics(m, d)
            mujoco.mj_camlight(m, d)
            r.update_scene(d, camera=cam)
            left = cv2.cvtColor(r.render(), cv2.COLOR_RGB2GRAY)
            r.enable_depth_rendering()
            depth = self.small(r.render())
            r.disable_depth_rendering()
            d.cam_xpos[cam] += d.cam_xmat[cam].reshape(3, 3)[:, 0] * self.BASELINE     # the right eye: to its right
            r.update_scene(d, camera=cam)
            self.give(left, cv2.cvtColor(r.render(), cv2.COLOR_RGB2GRAY), taken)
            self.give_depth(depth, taken)

    DW, DH = 160, 120        # the board's disparity network gives 160 x 120 (md_pnl: "in=640x480, out=160x120")

    @classmethod
    def small(cls, depth):
        """The left eye's rendered distances (H x W, m) at the network's output size: the nearest of each 4 x 4."""
        return depth.reshape(cls.DH, cls.H // cls.DH, cls.DW, cls.W // cls.DW).min(axis=(1, 3)).astype(np.float32)

    def give_depth(self, depth, taken):
        """The left eye's distances (DH x DW float32, m along the camera's axis) of the body as it was at `taken`, to
        the emulator, on the pictures' connection: [u32 length][u8 2][u16 width][u16 height][u64 ns][float32 each].
        The board's disparity network runs on the BPU, which the emulator does not interpret; the emulator fills that
        network's output from these distances (x5_lz110.c, "Executing the tasks")."""
        with self.lock:
            if self.c is None:
                return
            try:
                self.c.sendall(struct.pack("<IBHHQ", 13 + 4 * self.DW * self.DH, 2, self.DW, self.DH, taken)
                               + np.ascontiguousarray(depth, "<f4").tobytes())
            except OSError:
                self.c.close()
                self.c = None

    def give(self, left, right, taken):
        """One pair (grey, H x W each) of the body as it was at `taken` (this machine's clock, ns), to the emulator."""
        W, H = self.W, self.H
        with self.lock:
            try:
                if self.c is None:
                    if time.monotonic() < self.retry:        # the socket was not there a moment ago: this pair is let go
                        return
                    self.retry = time.monotonic() + 0.5
                    self.c = boardsock.stream(self.path)
                    log(f"stereo pair: {W} x {H} grey, {self.HZ} a second, to the emulator's camera input")
                self.c.sendall(struct.pack("<IBHHQ", 13 + 2 * W * H, 1, W, H, taken) + left.tobytes() + right.tobytes())
                self.sent += 1
                if time.monotonic() - self.told >= 60:
                    self.told = time.monotonic()
                    log(f"stereo pair: {self.sent} pairs sent; last was {(time.time_ns() - taken) / 1e6:.1f} ms old")
            except OSError:
                if self.c is not None:
                    self.c.close()
                    log("stereo pair: the emulator's camera input socket is gone; trying again")
                self.c = None


class Joints:
    """The body behind the board's motor controllers, when those are beside the board and not in this process
    (x5emu lab/robot/devices.py, which has the record formats): the motors' torques come in, the joints' states go back.
    Nothing the board waits for is here. The clock line's command moves the body on by its dt, as it did when the
    line was served here; while no command comes the body goes on in real time by itself."""
    TO_BODY, FROM_BODY = struct.Struct("<BBd7dB"), struct.Struct("<BI21d")

    def __init__(self, body, x5emu, booted):
        self.body, self.path, self.booted = body, os.path.join(x5emu, "run", "joints.sock"), booted
        self.c, self.wlock, self.clock_t, self.clock_lock = None, threading.Lock(), None, threading.Lock()
        self.ahead = 0.                              # s the body has gone on by itself, not yet told of by the board
        threading.Thread(target=_interactive(self.run), daemon=True).start()
        threading.Thread(target=_interactive(self.alone), daemon=True).start()

    def give(self):
        c, b = self.c, self.body
        if c is None:
            return
        snap = b.snap
        try:
            with self.wlock:
                c.sendall(self.FROM_BODY.pack(2, b.ticks & 0xffffffff, *[x for n in JOINTS for x in snap[n]]))
        except OSError:
            pass

    def run(self):
        b, size = self.body, self.TO_BODY.size
        while True:
            try:
                c = boardsock.stream(self.path)
            except OSError:
                time.sleep(1)
                continue
            self.c = c
            log("joints: attached to the board's motor controllers")
            self.give()                              # where the joints are now: the controllers' first readings
            buf = bytearray()
            while True:
                try:
                    d = c.recv(65536)
                except OSError:
                    d = b""
                if not d:
                    break
                buf += d
                while buf:
                    if buf[0] == 3:
                        del buf[:1]
                        self.booted()
                        continue
                    if len(buf) < size:
                        break
                    r = self.TO_BODY.unpack_from(buf)
                    del buf[:size]
                    for i, n in enumerate(JOINTS):
                        b.cmd[n] = r[3 + i]
                    b.damp = {n for i, n in enumerate(JOINTS) if r[10] >> i & 1}
                    if r[1]:
                        # r[2] is all the board's time since its last record. What the body already moved through
                        # by itself while that record was on its way (alone) is not moved through a second time.
                        with self.clock_lock:
                            self.clock_t = time.monotonic()
                            took = min(self.ahead, r[2])
                            self.ahead -= took
                            if r[2] - took > 0:
                                b.tick(min(r[2] - took, 0.1))    # never more than 0.1 s of physics for one record
                        self.give()
            self.c = None
            c.close()
            log("joints: the board's motor controllers are gone; trying again")
            time.sleep(1)

    def alone(self):
        """No command for 20 ms: the body is not stopped because the board has; it goes on in real time."""
        while True:
            time.sleep(0.005)
            now = time.monotonic()
            moved = False
            with self.clock_lock:
                if self.clock_t is None:
                    self.clock_t = now
                elif now - self.clock_t > 0.02:
                    self.body.tick(min(now - self.clock_t, 0.1), control=False)
                    self.ahead = min(self.ahead + now - self.clock_t, 0.1)
                    self.clock_t = now
                    moved = True
            if moved:
                self.give()


class Hands:
    """A person's hands on the robot's remote and battery button, when those are beside the board (x5emu
    lab/robot/devices.py, which lists the words): each is said as a datagram to the device's socket."""

    def __init__(self, x5emu):
        self.run, self.socks = os.path.join(x5emu, "run"), {}

    def say(self, name, text):
        path = os.path.join(self.run, name)
        try:
            if name not in self.socks:
                self.socks[name] = boardsock.datagram(path)
            port = boardsock.port(path)              # the devices are on the board's machine, as its sockets are
            self.socks[name].sendto(text.encode(), path if port is None else (os.environ.get("X5_HOST") or "127.0.0.1", port))
        except OSError:
            pass                                     # the device is not there: a hand on nothing


class LocalLink:
    """The board's motor lines, PMU and remote, served from this process; body = the robot's state for the viewer.
    Run in a process of its own by BoardLink."""

    def __init__(self, model, start, x5emu=None, dt=0.001, clock=3, pictures_here=True):
        import collections, beni_sim
        x5emu = x5emu or os.environ.get("BENI_X5EMU", str(Path.home() / "Developer/beni-re/x5emu"))
        import v1core, v1dfu
        pnc = board_pnc(x5emu)
        motor = {n: pnc["joint_motor_config"][CONFIG[n]] for n in JOINTS}
        m = mujoco.MjModel.from_binary_path(str(model))
        if os.path.exists(os.path.join(x5emu, "run", "noclip")):
            log(f"NO-CLIP (run/noclip is there): the robot passes through {no_clip(m)} things of the scene; only the "
                "floor holds it. For testing; remove the file for a solid scene.")
        d = mujoco.MjData(m)
        d.qpos[:], d.qvel[:] = start["qpos"], start["qvel"]
        mujoco.mj_forward(m, d)
        self.b = Body(type("S", (), {"m": m, "d": d})(), motor, pnc)
        self.b.imus(x5emu, log)
        self.fresh, self.fresh_lock = [], threading.Lock()      # log lines not yet sent to the viewer
        self.latest, self.seen, self.sent, self.sent_n, self.rate = {}, {}, {}, {}, {}
        self.programs = ("x5emu board: md_control and the stock firmware",)
        self.ready, self.down, self.busy, self.body = False, None, False, None
        pkg = v1dfu.index_package()
        battery = v1dfu.BatteryOta(0x19, lambda s: self.note(f"[ttyS6] {s}"), pkg)
        by_port = {int(pnc["serial_ports"][k].rsplit("ttyS", 1)[1]): j for k, j in LINES.items()}
        # BENI_JOINTS=1: the robot's own devices (motor controllers, PMU, UWB module, remote) are not here but beside
        # the board (x5emu lab/robot/devices.py). This process is then only the body behind the motors (Joints) and a
        # person's hands on the remote and the battery button (Hands); none of the board's lines is opened from here.
        behind = os.environ.get("BENI_JOINTS") == "1"
        self.lines = [] if behind else [Line(p, by_port.get(p, ()), self.b, x5emu, v1core, pkg, battery if p == 6 else None)
                                        for p in (2, 3, 4, 6, 7)]
        self.hands = None
        if behind:
            self.joints = Joints(self.b, x5emu, lambda: self.set_down(start))
            self.hands = Hands(x5emu)
        # The lines share this interpreter with the publisher, the eye and speaker streams and the pipe to the
        # viewer. CPython lets a running thread keep the interpreter for 5 ms before a waiting one may take it: four
        # control periods (1.25 ms) during which a line could not answer. 100 us bounds that wait under a period.
        sys.setswitchinterval(1e-4)
        for ln in self.lines:
            ln.dt, ln.clock = dt, ln.port == clock
            if ln.clock:
                ln.booted = lambda: self.set_down(start)
            ln.v1.log = lambda s, p=ln.port: self.note(f"[ttyS{p}] {s}")
            threading.Thread(target=_interactive(ln.serve), daemon=True).start()
        threading.Thread(target=_interactive(self._publish), daemon=True).start()
        self.rc = (0, 0, 0)          # the remote's sticks (ch0, ch1 percent) and flags, from the viewer's keyboard
        self.rc_at = 0.              # when the viewer last sent them (it sends them at least every RC_EVERY s)
        # the remote's 20 ms reports: md_sys raises RcLost when they stop, so at the lines' priority as well
        if not behind:
            threading.Thread(target=_interactive(self._remote), daemon=True).start()
        self.eyes = None             # the latest 14 (r, g, b) from SPI5, when the board offers run/spi5.sock
        threading.Thread(target=self._eyes, args=(os.path.join(x5emu, "run/spi5.sock"),), daemon=True).start()
        self.run = os.path.join(x5emu, "run")
        # pictures_here: rendered in this process. Otherwise made on another machine's graphics card and handed in
        # (PictureGate, started by host()).
        self.model_file = str(model)
        self.camera = HeadCamera(m, self.b, x5emu, render=pictures_here)
        self.seek = None
        if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "cutout") >= 0:     # the backrooms: hide-and-seek (seek.py)
            import seek
            self.seek = seek.Seek(self, x5emu, note=log)
        # The stereo pair is off unless BENI_STEREO=1 asks for it by name: it needs the emulator's stereo.sock, and
        # 60 renders a second in this process have never been measured against the motor lines.
        # Without it only the left eye's distances go (10 small renders a second): the firmware's depth comes from them.
        self.stereo = StereoPair(m, self.b, x5emu, render=pictures_here,
                                 depth_only=pictures_here and os.environ.get("BENI_STEREO") != "1")
        threading.Thread(target=self._speaker, args=(os.path.join(x5emu, "run/i2s0.sock"),), daemon=True).start()

    def set_down(self, start):
        """The board has been off and is booting again: the robot is set down where it starts, sitting upright, as
        someone puts a robot down before switching it on. A body left where it fell (on its side, grav_z 0.37) made
        the next stand's homing run against the floor and time out (JointResetTimeout)."""
        self.b.place(start["qpos"], start["qvel"])
        log("board: back after a loss; the robot is set down at its start pose")

    def _eyes(self, path):
        """The eye LED chain on SPI5 (eye_leds.md): one chip-select transaction is one frame. Board records:
        'X'/'T' u16 n + n bytes (MOSI), 'R' u16 n, 'E' = chip select released. The chain has no MISO: the board
        reads 0 itself and never asks this end, so nothing is ever sent back (a send here would block once the socket
        buffer fills, stop this reader, and the board drops the link as not keeping up)."""
        import socket
        said = False
        while True:
            try:
                c = boardsock.stream(path)
            except OSError:
                time.sleep(2)
                continue
            self.note("[spi5] connected: eye LEDs")
            # Records are parsed from large reads: one recv per burst, not three tiny reads per record, so the
            # reader takes the interpreter lock briefly and never falls behind the board while the scene renders.
            buf = bytearray()
            frame = bytearray()
            try:
                while True:
                    d = c.recv(1 << 20)
                    if not d:
                        break
                    buf += d
                    i, last = 0, None
                    while i < len(buf):
                        op = buf[i]
                        if op == 0x45:                   # 'E'
                            if len(frame) >= EYE_FRAME:
                                last = bytes(frame[-EYE_FRAME:])
                            frame.clear()
                            i += 1
                            continue
                        if i + 3 > len(buf):
                            break
                        n = buf[i + 1] | buf[i + 2] << 8
                        if op in (0x58, 0x54):           # 'X', 'T'
                            if i + 3 + n > len(buf):
                                break
                            frame += buf[i + 3:i + 3 + n]
                            i += 3 + n
                        else:                            # 'R'
                            i += 3
                    del buf[:i]
                    if last is not None:
                        self.eyes = eye_colors(last)
                        self.eye_raw = last
                        if os.environ.get("BENI_EYE_RAW"):
                            with open(os.environ["BENI_EYE_RAW"], "a") as fr:
                                fr.write(f"{time.time():.3f} {len(frame)} {last.hex()}\n")
                        if not said:
                            said = True
                            self.note(f"[spi5] first eye frame ({len(last)} B): {self.eyes}")
            except OSError:
                pass
            c.close()
            self.note("[spi5] disconnected")

    muted = False     # Mute (viewer menu): the line is still read, its samples are not played

    def _speaker(self, path):
        """The board's I2S0 transmit line (x5emu X5_I2S_SOCK): md_audio's playback, 48 kHz stereo 32-bit slots, raw,
        to the Mac's speaker through sox, turned down by SPEAKER_DB (see there). Played as it arrives: nothing here
        decodes or buffers it."""
        import shutil, subprocess
        play = shutil.which("sox" if sys.platform == "win32" else "play")
        if not play:
            self.note("[i2s0] no sox on this machine: board audio not played, and nothing hears the speaker")
            return
        while True:
            try:
                c = boardsock.stream(path)
            except OSError:
                time.sleep(2)
                continue
            self.note("[i2s0] connected: speaker")
            p = subprocess.Popen(speaker_command(play), stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)
            try:
                while True:
                    b = c.recv(65536)
                    if not b:
                        break
                    self.heard(b)
                    if not self.muted:
                        p.stdin.write(b)
                        p.stdin.flush()
            except (OSError, BrokenPipeError):
                pass
            c.close()
            try:
                p.stdin.close()
            except OSError:
                pass
            p.terminate()
            self.note("[i2s0] disconnected")

    def heard(self, b):
        """What the robot's speaker is playing, for a player to listen to as a person in the room would: its level
        (root mean square, 0..1) in pieces of 10 ms, as datagrams "END_TIME PIECE_SECONDS LEVEL LEVEL ..." to
        run/heard.sock, if someone listens there. Nothing waits on the listener."""
        import numpy as np
        self._tail = getattr(self, "_tail", b"") + b
        piece = 480 * 8                            # 10 ms: 480 frames of two 32-bit slots
        n = len(self._tail) // piece
        if not n:
            return
        x = np.frombuffer(self._tail[:n * piece], "<i4").astype(np.float32) / 2147483648.0
        self._tail = self._tail[n * piece:]
        levels = np.sqrt((x.reshape(n, -1) ** 2).mean(axis=1))
        try:
            path, now = os.path.join(self.run, "heard.sock"), time.time()
            if not hasattr(self, "_heard"):
                self._heard = boardsock.datagram(path)
                self._heard.setblocking(False)
            for i in range(0, n, 100):             # a datagram holds a second at most
                part = levels[i:i + 100]
                end = now - (n - i - len(part)) * 0.01
                self._heard.sendto((f"{end:.3f} 0.01 " + " ".join(f"{v:.4f}" for v in part)).encode(), boardsock.address(path))
        except OSError:
            pass

    def _remote(self):
        """The paired remote (RC dev 0) on ttyS7: a joystick report every 20 ms, as the real one streams."""
        line = next(ln for ln in self.lines if ln.port == 7)
        said = False
        # A finger on the remote's pair key: a datagram of the hold in milliseconds ("6000") to run/rcpair.sock.
        # Pairing itself also needs the robot's side: its battery button held 5 s (run/button.sock "5500").
        path = os.path.join(os.path.dirname(line.path), "rcpair.sock")
        try:
            finger = boardsock.bound(path)
            finger.setblocking(False)
        except OSError:
            finger = None
        # A hand on the remote from outside the viewer: datagrams to run/remote.sock, the remote model's own verbs:
        # "press BITS SECONDS" (keys: K_GAME 0x80, K_LOCK 0x20, ...), "move CH0 CH1 SECONDS" (sticks, -100..100),
        # "stop". The same calls the viewer's console makes.
        try:
            hand = boardsock.bound(os.path.join(os.path.dirname(line.path), "remote.sock"))
            hand.setblocking(False)
        except OSError:
            hand = None
        due = time.monotonic()
        while True:
            try:
                while hand:
                    w = hand.recv(128).decode().split()
                    if w[:1] == ["press"]:
                        KEYS.press(int(w[1], 0), float(w[2]), time.monotonic())
                    elif w[:1] == ["move"]:
                        KEYS.move(int(w[1]), int(w[2]), float(w[3]), time.monotonic())
                    elif w[:1] == ["stop"]:
                        KEYS.stop()
            except (BlockingIOError, ValueError, IndexError, OSError):
                pass
            # every 20 ms on a fixed schedule: a late report does not push the next ones later (sleep(0.02) after the
            # work drifted, and a report delayed once stayed delayed); after a stall the schedule starts again from now
            due += 0.02
            wait = due - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            elif wait < -0.1:
                due = time.monotonic()
            try:
                ms = float(finger.recv(64)) if finger else None
                if ms is not None and 0 < ms <= 60000:
                    line.uwb.hold_key(ms / 1000.)
            except (BlockingIOError, ValueError, OSError):
                pass
            if line.sock is None:
                continue
            line.uwb.tick()
            dev = line.uwb.remote_dev()                # None: pairing, or no slot on the robot: no reports
            if dev is None:
                continue
            now = time.monotonic()
            # the viewer's sticks, while it keeps sending them: a viewer that has stopped (frozen, busy, gone) is a
            # hand off the remote, the sticks back at centre, not the last keys it held driving on
            rc = self.rc if now - self.rc_at < RC_STALE else (0, 0, 0)
            ch0, ch1, flags = KEYS.report(rc, now)
            ch0, ch1, frames = line.v1.rc_tick(int(time.monotonic() * 1000), ch0, ch1)   # the sticks through the remote's MCU
            for fr in frames:
                line.send(fr)
            line.send(rc_frame(ch0, ch1, flags | line.uwb.key_bit(), dev=dev))
            if not said:
                said = True
                self.note("[ttyS7] remote: joystick reports (V0 0x33) every 20 ms")

    def note(self, s):
        log(s)
        with self.fresh_lock:
            self.fresh.append(s)

    def _publish(self):
        while True:
            time.sleep(1 / 60)
            if self.b.ticks:
                self.ready = True
            with self.b.lock:
                self.body = {"q": self.b.d.qpos.tolist(), "v": self.b.d.qvel.tolist(),
                             "tq": [round(self.b.cmd[n], 4) for n in JOINTS]}
                if self.seek is not None and self.seek.moved is not None:
                    self.body["cutout"] = list(self.seek.moved)   # hide-and-seek: the viewer's own scene follows
    # the bus is the board's own: the sim reaches it only through the hardware lines
    def pub(self, topic, fields):
        pass

    def frame(self, w, h, nv12):
        pass

    def get(self, topic):
        return None

    def rates(self):
        return {("in", f"ttyS{ln.port} 0x03"): ln.n03 for ln in self.lines if ln.joints}

    def close(self):
        pass


_links = []


def _interactive(fn):
    """fn, run on a thread at macOS's user-interactive class (the class of QEMU's vCPUs). A motor line's reply is
    due within md_control's control period (1.25 ms at 800 Hz); at the default class macOS parks the thread on an
    efficiency core or behind other work, and the reply lands a period late (md_control: Queue accumulation, SLOW
    read, and over 100 ms of that MotorOffline)."""
    def run(*a):
        if sys.platform == "darwin":
            import ctypes
            lib = ctypes.CDLL("/usr/lib/libSystem.B.dylib")
            lib.pthread_set_qos_class_self_np(0x21, 0)  # QOS_CLASS_USER_INTERACTIVE
            # The class is accepted and not applied in the link's process (not the foreground app): its threads ran
            # at the default priority, 31. Set the priority the class would give (47) directly, as x5emu does.
            class _Param(ctypes.Structure):
                _fields_ = [("sched_priority", ctypes.c_int), ("opaque", ctypes.c_char * 4)]
            lib.pthread_self.restype = ctypes.c_void_p
            # SCHED_RR (2): a fixed priority. Time-shared (SCHED_OTHER) a thread that keeps running is lowered step by
            # step and ends up waiting behind the Mac's drawing threads; the emulator's threads are fixed the same way.
            lib.pthread_setschedparam(ctypes.c_void_p(lib.pthread_self()), 2, ctypes.byref(_Param(47)))
        elif sys.platform == "win32":
            # Windows: the process in the high class and the thread at its highest step, with the scheduler's own
            # boosts off, so the priority stays where it is put (the fixed priority above). A failure is an error:
            # a link at ordinary priority answers md_control late and that must not pass unseen.
            import ctypes
            k = ctypes.WinDLL("kernel32", use_last_error=True)
            k.GetCurrentProcess.restype = k.GetCurrentThread.restype = ctypes.c_void_p
            k.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_uint]
            k.SetThreadPriority.argtypes = [ctypes.c_void_p, ctypes.c_int]
            k.SetThreadPriorityBoost.argtypes = [ctypes.c_void_p, ctypes.c_int]
            if not (k.SetPriorityClass(k.GetCurrentProcess(), 0x80)            # HIGH_PRIORITY_CLASS
                    and k.SetThreadPriority(k.GetCurrentThread(), 2)           # THREAD_PRIORITY_HIGHEST
                    and k.SetThreadPriorityBoost(k.GetCurrentThread(), 1)):
                raise ctypes.WinError(ctypes.get_last_error())
        return fn(*a)
    return run


WIRE_RUN = 1 << 20      # bytes mlocked in one call
WIRE_SLICE, WIRE_PAUSE = 0.002, 0.005   # s the memory walk works at most before it gives way, and for how long (see _wire)
_IN_USE = bytes(1 if b & 0x21 else 0 for b in range(256))
_TOUCHED = re.compile(b"\x01+")


def wire_memory(between=None):
    """Wire (mlock) every page this process has touched; returns the bytes wired. macOS only (0 elsewhere).
    between: called after each piece of the walk (at most CHUNK pages), so the walk can give way to the motor lines.

    The link's process answers md_control within 1.25 ms. On a Mac short of memory macOS compressed it like any
    other process: 96 MB of its 107 MB were in the compressor (2026-12-11, 1.2 GB compressed and 0.9 GB
    decompressed every 5 s across the Mac), a reply that touched such a page waited for it, md_control lost a
    quarter of the replies and dropped every motor (MotorOffline), five times in four minutes. macOS has no
    mlockall, so this walks the address space (mach_vm_region) and locks what is in core or paged out (mincore),
    leaving untouched pages of sparse allocations alone: x5emu does the same for the emulator (x5_lz110.c,
    x5_wire_thread). Called every 30 s by _wire, for memory touched since."""
    if sys.platform != "darwin":
        return 0
    import ctypes, mmap
    lib = ctypes.CDLL("/usr/lib/libSystem.B.dylib", use_errno=True)
    task = ctypes.c_uint.in_dll(lib, "mach_task_self_")
    lib.mincore.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_char_p]
    lib.mlock.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
    pg, CHUNK = mmap.PAGESIZE, 256       # pages a piece: a mincore and the mlocks it leads to
    vec = ctypes.create_string_buffer(CHUNK)
    addr, size, done = ctypes.c_uint64(0), ctypes.c_uint64(0), 0
    info, count, obj = (ctypes.c_int * 9)(), ctypes.c_uint(9), ctypes.c_uint(0)
    while True:
        count.value = 9                                              # VM_REGION_BASIC_INFO_COUNT_64
        if lib.mach_vm_region(task, ctypes.byref(addr), ctypes.byref(size), 9, info, ctypes.byref(count), ctypes.byref(obj)):
            break
        a, sz = addr.value, size.value
        if info[0] & 1:                                              # VM_PROT_READ (info[0]: the region's protection)
            for off in range(0, sz, CHUNK * pg):
                n = min(sz - off, CHUNK * pg)
                if lib.mincore(a + off, n, vec) < 0:
                    continue
                # runs of pages in core or paged out (MINCORE_INCORE 0x01 | MINCORE_PAGED_OUT 0x20), found in C: the
                # address space is hundreds of GB of reservations, almost all of it untouched
                for r in _TOUCHED.finditer(vec.raw[:n // pg].translate(_IN_USE)):
                    # at most 1 MB a call: a first mlock of 4 MB took 15 ms (measured), faulting its pages in
                    for s0 in range(r.start(), r.end(), WIRE_RUN // pg):
                        ln = min(r.end() - s0, WIRE_RUN // pg) * pg
                        if lib.mlock(a + off + s0 * pg, ln) == 0:
                            done += ln
                        if between:
                            between()
                if between:
                    between()
        addr.value = a + sz
    return done


def _wire():
    first = True
    while True:
        t0, busy, pieces = time.monotonic(), [0.], [0]
        last = [t0]

        def between():
            # The walk in pieces with a pause after each: done in one go it took 0.7-2.6 s of this process (measured
            # 2026-12-12), and the two passes of 2.4 and 2.6 s lined up with md_control's motor loss bursts of 11-16%.
            now = time.monotonic()
            if now - last[0] < WIRE_SLICE:      # untouched reservations cost next to nothing: carry on
                return
            busy[0] += now - last[0]
            pieces[0] += 1
            time.sleep(WIRE_PAUSE)
            last[0] = time.monotonic()
        n = wire_memory(between)
        busy[0] += time.monotonic() - last[0]
        # each pass's start, length and work, to set beside md_control's robot_control/loss bursts
        log(f"board link: wire pass {time.monotonic() - t0:.3f} s ({busy[0]:.3f} s working, {pieces[0]} pieces), "
            f"{n / 1e6:.0f} MB wired" + (" (kept out of the compressor and swap)" if first else ""))
        first = False
        time.sleep(30)       # a pass takes 0.7 s of this process's time (measured); what it touches later is little


def _every_thread_first():
    """Every Python thread of the link's process at the link's priority, from its start. One interpreter lock is
    shared by them all: a thread left at the default priority (the speaker's, the eyes', the loop that reports to
    the viewer) takes that lock for a moment, the Mac's busier threads (the viewer's drawing, at 46 and 47) keep it
    off the processor, and while it waits it still holds the lock: every motor line and the remote stand still behind
    it. That is a busy window on the Mac reaching the board (no motor replies for over 100 ms: MotorOffline; no
    remote reports for 200 ms: RcLost). With no thread below the others, none can be kept off while it holds it."""
    first = _interactive(lambda: None)
    plain = threading.Thread.run

    def run(self):
        first()
        plain(self)
    threading.Thread.run = run
    first()


def _serve(model, start, x5emu, clock, conn):
    """The board link's own process: the motor lines, the body's physics and the IMU stream answer md_control here,
    where nothing waits on the viewer. In the viewer's process the lines shared its interpreter lock with the
    rendering and the HUD panels: replies were held up, md_control saw every motor go silent at once (MotorOffline,
    100 ms with no answer) and the body was stepped in lumps."""
    _every_thread_first()                  # before any thread of this process is started
    L = LocalLink(model, start, x5emu, clock=clock)
    # Wired memory is for a process the board waits on within 1.25 ms. As the body only (BENI_JOINTS=1) this one
    # answers none of the board's lines, and its 0.7 to 0.95 GB stay the Mac's to compress or page out.
    if os.environ.get("BENI_JOINTS") != "1":
        threading.Thread(target=_wire, daemon=True).start()
    _attend(L, conn)


LINK_PORT, PICTURE_PORT = 51170, 51171      # TCP, on the machine that draws (the PC): see host()


def link_key(x5emu):
    """The secret the two machines show each other on those ports: x5emu run/link.key, made here the first time and
    kept; the drawing machine has a copy of the file (BENI_LINK_KEY names it there)."""
    path = os.path.join(x5emu, "run", "link.key")
    if not os.path.exists(path):
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(fd, "wb") as f:
            f.write(os.urandom(32).hex().encode())
    with open(path, "rb") as f:
        return f.read()


def at_once(conn):
    """Make a multiprocessing connection over TCP send each message when it is written. Left as it comes, the system
    holds a small write back until the one before it is acknowledged (Nagle), and a Connection writes a message as
    a length and then its bytes: measured between the two machines, 2 pictures a second arrived where 30 were sent
    for, each 5 s after its state."""
    s = socket.socket(fileno=conn.fileno()) if sys.platform == "win32" else socket.fromfd(conn.fileno(), socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    if sys.platform == "win32":
        s.detach()                       # the handle is the connection's own: not closed here
    else:
        s.close()                        # a duplicate of it: the option is the socket's, and stays
    return conn


def _call(address, key, what):
    """Connect to the drawing machine's port, trying again every second until it answers."""
    from multiprocessing.connection import Client
    from multiprocessing import AuthenticationError
    told = False
    while True:
        try:
            return at_once(Client(address, authkey=key))
        except AuthenticationError:
            raise RuntimeError(f"{what} at {address[0]}:{address[1]}: it does not have this link's key (run/link.key)")
        except OSError as e:
            if not told:
                log(f"{what}: nothing answers at {address[0]}:{address[1]} yet ({e}); trying every second")
                told = True
            time.sleep(1)


def host(model, start, x5emu, drawer, clock=3):
    """The board link by itself, with no viewer of its own: the machine the board runs on keeps the motor lines, the
    body's physics, the IMU stream and the remote (everything the board waits for inside its 1.25 ms period), and
    another machine, `drawer`, does the drawing. This link connects to two TCP ports on that machine, directly over
    the local network (an ssh forward in between was a bottleneck), and connects again whenever one goes away:
      LINK_PORT     its viewer (BoardLink with BENI_BOARD_LINK=listen): the same messages a viewer's own link
                    process exchanges with it (_attend).
      PICTURE_PORT  its picture maker (board_pictures.py): PictureGate.
    The body is this process's; a viewer or picture maker that is slow, late or gone costs pictures, not the board."""
    _every_thread_first()
    key = link_key(x5emu)
    L = LocalLink(model, start, x5emu, clock=clock, pictures_here=False)
    # Wired memory is for a process the board waits on within 1.25 ms. As the body only (BENI_JOINTS=1) this one
    # answers none of the board's lines, and its 0.7 to 0.95 GB stay the Mac's to compress or page out.
    if os.environ.get("BENI_JOINTS") != "1":
        threading.Thread(target=_wire, daemon=True).start()
    PictureGate(L, key, drawer)
    log(f"board link: by itself; its viewer and picture maker are on {drawer} (ports {LINK_PORT}, {PICTURE_PORT})")
    while True:
        conn = _call((drawer, LINK_PORT), key, "viewer")
        log("board link: the viewer is attached")
        try:
            conn.send({"model": model_mark(L.b.m)})
            _attend(L, conn)
        except (OSError, EOFError, ValueError):
            pass
        conn.close()
        log("board link: the viewer has left; the link goes on")
        time.sleep(1)


def model_mark(m):
    """What two copies of the scene's model must agree in to be the same model for the link and a viewer."""
    return (int(m.nq), int(m.nv), int(m.nbody), int(m.ngeom), int(m.nmocap), int(m.ncam))


def _attend(L, conn):
    """Serve one viewer on `conn` until it leaves: its sticks, keys, pushes and placements in, the body's state, the
    lines' figures and the log out."""
    eyes = None
    pushed = Push(L.b.d)                   # a hand on the robot, from the viewer (Option + drag)
    box = Outbox(conn)                     # what goes to the viewer: sent by a thread of its own (see Outbox)
    while True:
        pushed.tick(time.monotonic())
        try:
            waiting = conn.poll()
        except (OSError, EOFError):
            return
        while waiting:
            try:
                m = conn.recv()
            except (OSError, EOFError):
                return
            if m[0] == "place":
                L.b.place(m[1], m[2])
            elif L.hands is not None and m[0] in ("rc", "press", "level", "move", "stop", "battery"):
                h = L.hands
                if m[0] == "rc":
                    h.say("remote.sock", "sticks %d %d %d" % tuple(m[1]))
                elif m[0] == "press":
                    h.say("remote.sock", "press %d %s" % (m[1], m[2]))
                elif m[0] == "level":
                    h.say("remote.sock", "level %d %d" % (m[1], m[2]))
                elif m[0] == "move":
                    h.say("remote.sock", "move %d %d %s" % (m[1], m[2], m[3]))
                elif m[0] == "stop":
                    h.say("remote.sock", "stop")
                else:
                    h.say("button.sock", "%d" % round(m[1] * 1000))
            elif m[0] == "rc":
                L.rc, L.rc_at = m[1], time.monotonic()
            elif m[0] == "press":
                KEYS.press(m[1], m[2], time.monotonic())
            elif m[0] == "level":
                KEYS.set(m[1], m[2])
            elif m[0] == "move":
                KEYS.move(m[1], m[2], m[3], time.monotonic())
            elif m[0] == "stop":
                KEYS.stop()
            elif m[0] == "push":
                pushed.set(m[1], m[2], time.monotonic())
            elif m[0] == "mute":
                L.muted = m[1]
            elif m[0] == "battery":
                for ln in L.lines:
                    if ln.button is not None:
                        ln.hold_button(m[1])
            elif m[0] == "app_stand":
                _app_stand(L, m[1])
            elif m[0] == "close":
                return
            try:
                waiting = conn.poll()
            except (OSError, EOFError):
                return
        time.sleep(1 / 60)
        with L.fresh_lock:
            fresh, L.fresh = L.fresh, []
        out = {"body": L.body, "ready": L.ready, "ticks": L.b.ticks, "log": fresh,
               "lines": [(ln.port, tuple(ln.joints), ln.held, ln.n03, ln.gap_max, ln.dt,
                          [n for n, _ in ln.v1.devs.values()]) for ln in L.lines]}
        if L.eyes is not eyes:
            eyes = out["eyes"] = L.eyes
        if not box.put(out):
            return


_stand_tool = [None]


def _app_stand(L, hold):
    """The viewer's Stand, asked from another machine: the app's stand request is made here, where the board and
    its Wi-Fi are (x5emu lab/applink.py --stand, as beni_view.app_stand runs it beside a local board). One at a time;
    the tool's lines go to the link's log, which the viewer shows."""
    import subprocess
    p = _stand_tool[0]
    if p is not None and p.poll() is None:
        L.note("[applink] stand: the app link is already open")
        return
    x5emu = os.path.dirname(L.run)
    p = _stand_tool[0] = subprocess.Popen(["python3", "-u", os.path.join(x5emu, "lab", "applink.py"), "--stand", "--hold", str(hold)],
                                          cwd=x5emu, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    L.note("[applink] stand: app stand request over Wi-Fi (applink --stand)")

    def relay():
        for line in p.stdout:
            L.note("[applink] " + line.rstrip())
        L.note(f"[applink] exited {p.wait()}")
    threading.Thread(target=relay, daemon=True).start()


class PictureGate:
    """The board link's end of the pictures made on another machine (host()). It connects to the picture maker
    (board_pictures.py, on the PC's graphics card) at PICTURE_PORT, which is given, once, the scene's model as this link has it (the
    .mjb file's bytes), then the body's state STATE_HZ times a second: ("state", this machine's clock in ns, qpos,
    mocap positions, mocap quaternions). It answers with pictures of states it was sent, each with that state's own
    time: ("head", ns, JPEG of the 960 x 720 picture) and ("stereo", ns, JPEG left, JPEG right, grey 640 x 480).
    They are decoded here and given to the board as the cameras' pictures, with the time the body was in that state,
    however late they arrive. A state the maker never pictures is a picture the board does not get; nothing here
    makes one up. JPEG: about 33 MB/s of raw pictures would not fit the Wi-Fi between the two machines."""
    STATE_HZ = 30

    def __init__(self, L, key, drawer):
        self.L, self.key, self.drawer = L, key, drawer
        threading.Thread(target=self.serve, daemon=True).start()

    def serve(self):
        import cv2
        L = self.L
        while True:
            conn = _call((self.drawer, PICTURE_PORT), self.key, "picture maker")
            log("pictures: the picture maker is attached; the board's pictures come from it")
            gone = threading.Event()
            try:
                with open(L.model_file, "rb") as f:
                    conn.send(("model", f.read()))
                threading.Thread(target=self.states, args=(conn, gone), daemon=True).start()
                got, size, t0 = collections.Counter(), 0, time.monotonic()
                while True:
                    m = conn.recv()
                    if m[0] == "head":
                        L.camera.give(cv2.cvtColor(cv2.imdecode(np.frombuffer(m[2], np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB), m[1])
                        size += len(m[2])
                    elif m[0] == "stereo":
                        L.stereo.give(cv2.imdecode(np.frombuffer(m[2], np.uint8), cv2.IMREAD_GRAYSCALE),
                                      cv2.imdecode(np.frombuffer(m[3], np.uint8), cv2.IMREAD_GRAYSCALE), m[1])
                        size += len(m[2]) + len(m[3])
                        if len(m) > 4:
                            L.stereo.give_depth(np.frombuffer(m[4], np.float32).reshape(StereoPair.DH, StereoPair.DW), m[1])
                    got[m[0]] += 1
                    if time.monotonic() - t0 >= 60:
                        dt = time.monotonic() - t0
                        log(f"pictures: in the last {dt:.0f} s, head {got['head'] / dt:.1f} a second, stereo pairs "
                            f"{got['stereo'] / dt:.1f} a second, {size / dt / 1e6:.2f} MB/s as JPEG; last one "
                            f"{(time.time_ns() - m[1]) / 1e6:.0f} ms after its state")
                        got, size, t0 = collections.Counter(), 0, time.monotonic()
            except (OSError, EOFError):
                pass
            gone.set()
            conn.close()
            log("pictures: the picture maker has left; the board gets no pictures until it is back")
            time.sleep(1)

    def states(self, conn, gone):
        L, due = self.L, time.monotonic()
        while not gone.is_set():
            due += 1 / self.STATE_HZ
            wait = due - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            elif wait < -0.5:
                due = time.monotonic()
            with L.b.lock:
                state = ("state", time.time_ns(), L.b.d.qpos.tobytes(), L.b.d.mocap_pos.tobytes(), L.b.d.mocap_quat.tobytes())
            try:
                conn.send(state)
            except (OSError, EOFError, ValueError):
                return


class Outbox:
    """The link process's messages to the viewer, sent by a thread of their own. A viewer that stops reading (frozen,
    busy, in full screen) fills the pipe, and a send blocks until it reads again. Sent from _serve's loop, that held
    the loop: pushes were not let go and nothing from the viewer was taken in. Here the loop only leaves the newest
    state; log lines wait (the last LOG_KEEP of them) for the viewer to read again."""
    LOG_KEEP = 4000

    def __init__(self, conn):
        self.conn, self.lock, self.ready = conn, threading.Lock(), threading.Event()
        self.msg, self.log, self.eyes, self.closed = None, [], None, False
        threading.Thread(target=self._send, daemon=True).start()

    def put(self, out):
        """False once the viewer has gone (the pipe is closed)."""
        with self.lock:
            self.log = (self.log + out.pop("log"))[-self.LOG_KEEP:]
            if "eyes" in out:
                self.eyes = out.pop("eyes")
            self.msg = out
        self.ready.set()
        return not self.closed

    def _send(self):
        while True:
            self.ready.wait()
            self.ready.clear()
            with self.lock:
                out, self.msg = self.msg, None
                if out is None:
                    continue
                out["log"], self.log = self.log, []
                if self.eyes is not None:
                    out["eyes"], self.eyes = self.eyes, None
            try:
                self.conn.send(out)
            except (BrokenPipeError, EOFError, OSError):
                self.closed = True
                return


class BoardLink:
    """The viewer's handle on the board link, which runs in a process of its own (_serve): the same attributes the
    viewer reads (body, ready, lines, log, eyes, b.ticks), sticks, F5 and F11 sent to it."""

    def __init__(self, model, start, x5emu=None, dt=0.001, clock=3):
        import collections, multiprocessing as mp, types
        self.down = None
        if os.environ.get("BENI_BOARD_LINK") == "listen":
            # The link runs by itself on the board's machine (host()) and connects to this viewer on LINK_PORT,
            # showing the key in the file BENI_LINK_KEY names. The body is the link's own: `start` is not sent, and
            # the two models must be the same scene. Until it has connected the viewer shows no robot state.
            from multiprocessing.connection import Listener
            with open(os.environ["BENI_LINK_KEY"], "rb") as f:
                door = Listener(("0.0.0.0", LINK_PORT), authkey=f.read())
            self._conn, self._door, self._mine = None, door, model_mark(mujoco.MjModel.from_binary_path(str(model)))
            self.proc = None
        else:
            ctx = mp.get_context("spawn")
            # the venv's python, not the mjpython app (on Windows the venv keeps it in Scripts)
            ctx.set_executable(str(Path(sys.prefix) / ("Scripts/python.exe" if sys.platform == "win32" else "bin/python3")))
            self._conn, child = ctx.Pipe()
            self.proc = ctx.Process(target=_serve, args=(str(model), start, x5emu, clock, child), daemon=True)
            self.proc.start()
        self.programs = ("x5emu board: md_control and the stock firmware",)
        self.ready, self.busy, self.body, self.eyes = False, False, None, None
        self.lines, self._rc, self._lock, self._rc_sent = [], (0, 0, 0), threading.Lock(), 0.
        # The link's log, for the viewer's bus panel: the last lines, and how many there have been in all (so a
        # reader knows which of them it has not taken yet).
        self.journal, self.logged = collections.deque(maxlen=4000), 0
        link = self

        class _Body:
            ticks = 0

            def place(self, qpos, qvel):
                link.send(("place", list(map(float, qpos)), list(map(float, qvel))))
        self.b = _Body()
        self._ns = ns = types.SimpleNamespace
        self.lines = [ns(port=p, joints=(), held=False, n03=0, gap_max=0., dt=dt, v1=ns(devs={})) for p in (2, 3, 4, 6, 7)]
        _links.append(self)
        if MUTED:                                 # Mute was on before this link existed
            self.send(("mute", True))
        threading.Thread(target=self._pull, daemon=True).start()

    def send(self, m):
        try:
            with self._lock:
                if self._conn is not None:
                    self._conn.send(m)
        except (OSError, ValueError):
            pass

    @property
    def rc(self):
        return self._rc

    @rc.setter
    def rc(self, v):
        now = time.monotonic()
        if v != self._rc or now - self._rc_sent >= RC_EVERY:      # again every RC_EVERY s: the link knows the viewer is there
            self._rc, self._rc_sent = v, now
            self.send(("rc", v))

    def _pull(self):
        ns = self._ns
        while True:
            if self.proc is None and self._conn is None:           # the link is on the board's machine: wait for it
                try:
                    conn = at_once(self._door.accept())
                    theirs = tuple(conn.recv()["model"])
                except (OSError, EOFError) as e:
                    print(f"board link: a caller did not get in ({type(e).__name__}: {e})", flush=True)
                    continue
                if theirs != self._mine:
                    self.down = f"the board link's scene model {theirs} is not this viewer's {self._mine}"
                    print("board link: " + self.down, flush=True)
                    conn.close()
                    return
                with self._lock:
                    self._conn = conn
                self.down = None
                print("board link: attached from the board's machine", flush=True)
                if MUTED:
                    self.send(("mute", True))
            try:
                m = self._conn.recv()
            except (EOFError, OSError):
                if self.proc is None:                              # it will connect again
                    with self._lock:
                        self._conn = None
                    self.ready = False
                    print("board link: the board's machine has gone; waiting for it", flush=True)
                    continue
                self.down = "board link process ended"
                return
            self.body, self.ready, self.b.ticks = m["body"], m["ready"], m["ticks"]
            self.journal.extend(m["log"])
            self.logged += len(m["log"])
            self.lines = [ns(port=p, joints=j, held=h, n03=n, gap_max=g, dt=dt,
                             v1=ns(devs={i: (d, None) for i, d in enumerate(devs)}))
                          for p, j, h, n, g, dt, devs in m["lines"]]
            if "eyes" in m:
                self.eyes = m["eyes"]

    def pub(self, topic, fields):
        pass

    def frame(self, w, h, nv12):
        pass

    def get(self, topic):
        return None

    def rates(self):
        return {("in", f"ttyS{ln.port} 0x03"): ln.n03 for ln in self.lines if ln.joints}

    def close(self):
        self.send(("close",))
