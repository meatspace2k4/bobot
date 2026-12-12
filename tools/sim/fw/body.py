"""The MuJoCo body as the hardware md_control drives (runs in the VM, beside the firmware).

md_control is the robot's own controller. It reaches the robot through three serial lines to the motor drivers and
two BMI270 IMUs behind the kernel's IIO interface. Here those are the simulated body:
  /dev/ttyS3 left leg (ids 0 hip, 1 knee, 2 wheel), /dev/ttyS2 right leg, /dev/ttyS4 head (id 63): pseudo-terminals
  /dev/iio:device0 head IMU, /dev/iio:device1 body IMU: fifos, with the sysfs files md_control configures them by
The frame layouts are md_control's own (firmware 0300), read from its code and checked against what it reports on
/status/control/status:
  command, 11 bytes   55 0b 00 03, three int16 motor currents (ids 0..2), crc8
  state, 29 bytes     55 1d 00 12, id | mode << 6, int32 position (65536 counts a motor turn), int16 speed
                      (100 counts a motor turn a second), int16 current, ..., crc8
  torque at the joint = current * ratio / kt, with ratio and kt per joint from pnc_config's joint_motor_config
  IMU record, 24 bytes  int16 accel xyz (16 g full scale), int16 gyro xyz (2000 deg/s), int16 temp, int64 ns

The short frames are also the ESC firmware's own (x5emu esc_firmware.md, 'Short frames', FUN_7122): each ESC on a
leg bus is node 0, 1 or 2 and the gimbal's is addressed as 0x3F. A type 0x03 command carries all three currents and
node 0 answers it; type 0x12 with [0] & 0x3F = k is answered by node k + 1, and as every ESC hears the shared bus,
node 0's state frame is node 1's poll and node 1's is node 2's (one command, three states); type 0x02 sets mode 8
(legs) / 3 (wheel) targets. State frame bytes 26..27 are the motor's fault flags.

The same lines carry V1 frames (CRC-16 tail): md_upgrade's version query and DFU, and the ESCs' cmd_set 2 (memory
read/write, 0x31 motor on/off, 0x34 identity). Those, and the PMU on /dev/ttyS6 and the remote control on /dev/ttyS7,
are answered by the x5emu peripheral models (v1proto.py, v1dfu.py, v1core.py, copied beside this file).
"""
import json, math, os, pty, select, struct, subprocess, threading, time, tty

import mujoco
import numpy as np

os.environ.setdefault("V1_PKG_DIR", "/opt/beni/pkg")     # the vendor package's module images (beni_firmware.py)
import v1core, v1dfu

ROOT = "/opt/beni/root"
CONTROL = ROOT + "/md/bin/md_control"
CRC8_AT, CRC8_INIT = 0x188b70, 0x99        # md_control's crc8 table and start value
LINES = {"left_serial": ("L1", "L2", "LW"), "right_serial": ("R1", "R2", "RW"), "gimbal_serial": ("head_yaw_joint",)}
CONFIG = {"L1": "joint_l1", "L2": "joint_l2", "LW": "joint_lw", "R1": "joint_r1", "R2": "joint_r2", "RW": "joint_rw",
          "head_yaw_joint": "joint_gimy"}
JOINTS = ("L1", "L2", "LW", "R1", "R2", "RW", "head_yaw_joint")
COUNTS, SPEED = 65536 / (2 * math.pi), 100 / (2 * math.pi)
ACCEL, GYRO = 16 * 9.80665 / 32768, math.radians(2000) / 32768
IMU_HZ, STATE_HZ = 800., 60.
V1_ONLY = {"pmu_serial": "/dev/ttyS6", "rc_serial": "/dev/ttyS7"}   # lines with no motors: V1 modules only


def i16(v):
    return max(-32768, min(32767, int(round(v))))


class Body:
    def __init__(self, model, start, emit):
        """model: the compiled MuJoCo model (.mjb). start: qpos, qvel, each joint's torque limit, the knee spring."""
        self.emit = emit
        self.m = mujoco.MjModel.from_binary_path(model)
        self.d = mujoco.MjData(self.m)
        self.d.qpos[:], self.d.qvel[:] = start["qpos"], start["qvel"]
        mujoco.mj_forward(self.m, self.d)
        m = self.m
        self.jq = {n: m.jnt_qposadr[m.joint(n).id] for n in JOINTS}
        self.jv = {n: m.jnt_dofadr[m.joint(n).id] for n in JOINTS}
        self.ja = {n: next(a for a in range(m.nu) if m.actuator_trnid[a, 0] == m.joint(n).id) for n in JOINTS}
        self.lim, self.spring = start["lim"], start["spring"]
        pnc = json.load(open(ROOT + "/md/etc/md_control/pnc_config_p0.json"))
        self.motor = {n: pnc["joint_motor_config"][CONFIG[n]] for n in JOINTS}
        self.ports = pnc["serial_ports"]
        # the head turns against the friction the firmware's own head controller is tuned for
        m.dof_frictionloss[self.jv["head_yaw_joint"]] = pnc["gimbal_pid"]["friction_coulomb"]
        table = open(CONTROL, "rb").read()[CRC8_AT:CRC8_AT + 256]
        self.crc = lambda b: self._crc(table, b)
        # md_control homes each knee against its hard stop at 1.15 rad (reset_pos, joint_motor_config): the real leg
        # folds that far. The model's wheel and thigh shapes meet at 0.83 rad, so that pair does not collide here.
        for g in range(m.ngeom):
            name = m.body(m.geom_bodyid[g]).name
            if m.geom_contype[g] or m.geom_conaffinity[g]:
                if name in ("L1_Link", "R1_Link"):
                    m.geom_contype[g], m.geom_conaffinity[g] = 2, 1
                elif name in ("LW_Link", "RW_Link"):
                    m.geom_contype[g], m.geom_conaffinity[g] = 4, 5
        self.lock = threading.Lock()
        self.cmd = {n: 0. for n in JOINTS}         # torque md_control asks of each joint, Nm
        self.sites = [m.sensor_objid[m.sensor(n).id] for n in ("head_imu_gyro", "imu_gyro")]   # iio device 0, 1
        self.vel = [np.zeros(3), np.zeros(3)]
        self.imu = [(0, 0, 0, 0, 0, 0)] * 2
        self.other = set()
        self.masters, self.v1, self.joint_esc = {}, {}, {}
        hw = lambda m: self.emit({"hw": m})
        pkg = v1dfu.index_package()
        battery = v1dfu.BatteryOta(0x19, lambda m: hw(f"[ttyS6] {m}"), pkg)
        lines = [(self.ports[port], joints) for port, joints in LINES.items()] + [(p, ()) for p in V1_ONLY.values()]
        for path, joints in lines:
            mfd, sfd = pty.openpty()
            tty.setraw(sfd)
            n = int(path.rsplit("ttyS", 1)[1])
            subprocess.run(["umount", ROOT + path], stderr=subprocess.DEVNULL)
            open(ROOT + path, "w").close()
            subprocess.run(["mount", "--bind", os.ttyname(sfd), ROOT + path], check=True)
            self.masters[mfd] = joints
            self.v1[mfd] = v1core.V1Port(n, log=lambda m, n=n: hw(f"[ttyS{n}] {m}"), pkg=pkg,
                                         battery=battery if n == 6 else None)
            for h, esc in self.v1[mfd].esc.items():          # host 0x0200 + node -> that node's joint
                self.joint_esc[joints[0] if h == 0x023F else joints[h & 0xF]] = esc
        hw(f"v1: {len(pkg)} package images; V1 modules on " + ", ".join(f"ttyS{p.port}" for p in self.v1.values()))
        self.fifos = [os.open(f"{ROOT}/dev/iio:device{i}", os.O_RDWR | os.O_NONBLOCK) for i in (0, 1)]

    @staticmethod
    def _crc(table, b):
        c = CRC8_INIT
        for x in b:
            c = table[x ^ c]
        return c

    def run(self):
        for f in (self.physics, self.serial, self.sensors, self.report):
            threading.Thread(target=f, daemon=True).start()

    # -- the body
    def physics(self):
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
                for i, s in enumerate(self.sites):
                    # what an IMU at the site measures: turn rate, and acceleration less gravity, in its own frame
                    R = d.site_xmat[s].reshape(3, 3)
                    v6 = np.zeros(6)
                    mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_SITE, s, v6, 0)
                    acc = (v6[3:] - self.vel[i]) / dt
                    self.vel[i] = v6[3:].copy()
                    f = R.T @ (acc + np.array([0., 0., 9.80665]))
                    w = R.T @ v6[:3]
                    if i == 1:      # body IMU: its y and z point the other way
                        self.imu[i] = (f[0], -f[1], -f[2], w[0], -w[1], -w[2])
                    else:           # head IMU: x and y swapped, z the other way
                        self.imu[i] = (f[1], f[0], -f[2], w[1], w[0], -w[2])
            nxt += dt
            wait = nxt - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            elif wait < -.05:
                nxt = time.monotonic()

    # -- the motor lines
    def state(self, n, ident):
        """Type 0x12 state frame for joint n (ESC FUN_4a8c). Byte 4 is node | 0x40: md_control's code reads it as
        id | mode << 6 with mode 1, and the sim has always sent it set; the ESC sets 0x40 in its motor state 6
        (not yet named), which is taken to be the driving state. Bytes 13..25 (ESC status bytes and ADC
        measurements, not yet named) stay zero. Bytes 26..27: fault flags."""
        c, d = self.motor[n], self.d
        q, qd = float(d.qpos[self.jq[n]]), float(d.qvel[self.jv[n]])
        tq = float(d.ctrl[self.ja[n]])
        f = bytearray(29)
        f[0:4] = b"\x55\x1d\x00\x12"
        f[4] = ident | 1 << 6
        struct.pack_into("<i", f, 5, int(round((q - c.get("reset_pos", 0.)) * c["ratio"] * COUNTS)))
        struct.pack_into("<h", f, 9, i16(qd * c["ratio"] * SPEED))
        struct.pack_into("<h", f, 11, i16(tq * c["kt"] / c["ratio"]))
        esc = self.joint_esc.get(n)
        struct.pack_into("<H", f, 26, esc.faults if esc else 0)
        f[28] = self.crc(f[:28])
        return bytes(f)

    def serial(self):
        buf = {fd: bytearray() for fd in self.masters}
        last = {}
        while True:
            for fd in select.select(list(self.masters), [], [], .05)[0]:
                buf[fd] += os.read(fd, 4096)
                joints, out = self.masters[fd], []
                while True:
                    kind, f, used = v1core.demux(buf[fd])
                    if used == 0:
                        break
                    del buf[fd][:used]
                    if kind == "v1":
                        r = self.v1[fd].handle(f)
                        if r:
                            out.append(r)
                    elif kind == "short":
                        r = self.short(joints, f)
                        if r:
                            out.append(r)
                            if f[3] == 0x03:
                                now = time.monotonic()
                                if now - last.get(fd, now) > .05:      # md_control takes a motor as offline after 100 ms
                                    self.emit({"hw": f"{joints[0]} line answered {1000 * (now - last[fd]):.0f} ms after the last"})
                                last[fd] = now
                if out:
                    os.write(fd, b"".join(out))

    def short(self, joints, frame):
        """One short frame on a motor line -> the reply, or None (ESC handlers 0x57d6, 0x60e6, 0x8ab2)."""
        t, pl = frame[3], frame[4:-1]
        node0 = joints[0]
        ident = lambda k: 0x3f if joints[k] == "head_yaw_joint" else k
        if not joints:
            self.unhandled(joints, frame)
            return None
        if t == 0x03 and len(frame) == 11:
            cur = struct.unpack_from("<3h", pl)
            with self.lock:
                for k, j in enumerate(joints):
                    esc = self.joint_esc.get(j)
                    on = esc is None or esc.enabled
                    self.cmd[j] = cur[k] * self.motor[j]["ratio"] / self.motor[j]["kt"] if on else 0.
                return self.chain(joints, ident)
        if t == 0x12 and pl:
            k = (pl[0] & 0x3F) + 1                            # the next ESC down the chain answers
            if k < len(joints):
                with self.lock:
                    return self.state(joints[k], ident(k))
            return None
        if t == 0x02 and len(pl) >= 20:
            # control mode 8 (legs: u32, i16, i16 targets) / 3 (wheel: i16): the ESC's position and speed loops are
            # not modelled; the currents last asked stay applied
            self.unhandled(joints, frame, "type 0x02 control-mode targets (ESC loops not modelled; currents kept)")
            with self.lock:
                return self.chain(joints, ident)
        self.unhandled(joints, frame)
        return None

    def chain(self, joints, ident):
        """Node 0's state, and the chain it starts: the bus is shared, so each ESC hears the one before it answer, and
        a 0x12 frame from node k is the poll node k + 1 answers (handler 0x8ab2). md_control sends no polls itself."""
        return b"".join(self.state(j, ident(k)) for k, j in enumerate(joints))

    def unhandled(self, joints, frame, why="frame not handled"):
        key = (joints[:1], frame[3], why)
        if key not in self.other:
            self.other.add(key)
            self.emit({"hw": f"{joints[0] if joints else 'V1-only'} line, short type 0x{frame[3]:02X} {why}: {frame.hex()}"})

    # -- the IMUs
    def sensors(self):
        nxt = time.monotonic()
        while True:
            now = time.monotonic_ns()
            for i, fd in enumerate(self.fifos):
                f = self.imu[i]
                r = bytearray(24)
                struct.pack_into("<6h", r, 0, *(i16(v / ACCEL) for v in f[:3]), *(i16(v / GYRO) for v in f[3:]))
                struct.pack_into("<q", r, 16, now)
                try:
                    os.write(fd, bytes(r))
                except OSError:      # nobody reading yet, or behind: the sample is dropped
                    pass
            nxt += 1. / IMU_HZ
            wait = nxt - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            elif wait < -.05:
                nxt = time.monotonic()

    # -- to the viewer
    def report(self):
        while True:
            with self.lock:
                q, v = self.d.qpos.tolist(), self.d.qvel.tolist()
                cmd = [round(self.cmd[n], 4) for n in JOINTS]
            self.emit({"body": {"q": q, "v": v, "tq": cmd}})
            time.sleep(1. / STATE_HZ)


def main():
    """Started by fwlink.py with the start state as one JSON line; reports as JSON lines."""
    import gc, sys
    out = threading.Lock()

    def emit(o):
        with out:
            sys.stdout.write(json.dumps(o) + "\n")
            sys.stdout.flush()
    start = json.loads(sys.stdin.readline())
    gc.disable()          # no collector pauses in the motor and IMU timing
    # md_control pins its real-time threads to CPUs 4 to 7 (thread_config); the hardware keeps off them
    os.sched_setaffinity(0, {1, 2, 3})
    try:
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(40))
    except OSError:
        pass
    Body(start["model"], start, emit).run()
    for _ in sys.stdin:   # until fwlink closes it
        pass


if __name__ == "__main__":
    main()
