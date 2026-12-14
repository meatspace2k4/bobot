"""Beni's own firmware driving the sim. The firmware's programs (md_function_v2: scheduler, Ego, motions) run in a
Linux VM on the robot's root filesystem; tools/sim/fw/fwlink.py there joins their bus to this process. The sim is
the robot's body: each step it reports its state on the firmware's topics and moves as the firmware's control
command says. Nothing of Ego is decided here.

VM: lima instance "eden", robot root at /opt/beni/root (see tools/sim/fw/setup.sh)."""
import collections, json, math, os, subprocess, sys, tempfile, threading, time
from pathlib import Path

import mujoco
import numpy as np

VM = os.environ.get("BENI_FW_VM", "eden")
FW_DIR = Path(__file__).resolve().parent / "fw"
# the peripheral models (ESC V1 + set-2, PMU, battery, RC, DFU) and the vendor package's module images they read
V1_LAB = Path(__file__).resolve().parent             # the sim's own copies (not x5emu's lab)
V1_PKG = Path(os.environ.get("BENI_V1_PKG", Path.home() / "Developer/beni-re/beni-firmware/fw/x"))
V1_MODULES = ("02", "05", "07")          # ESC, PMU, RC images (the 0x0800 image is 85 MB and not read by them)
EGO_PARAM = "md_function.camera.ego_enabled"


class FirmwareLink:
    """The firmware's bus, through fwlink.py in the VM: pub() a message, latest[topic] the last one it sent."""

    def __init__(self, model, start, programs=("md_sys", "md_hmsd", "md_control", "md_function_v2")):
        """model: the compiled MuJoCo model file. start: the body's state and motor figures (see fw/body.py)."""
        files = [(FW_DIR / f, f) for f in ("fwlink.py", "body.py", "layout.py", "setup.sh", "run.sh", "iio.sh", "teec.c")] + [(model, "model.mjb")]
        files += [(V1_LAB / f, f) for f in ("v1proto.py", "v1dfu.py", "v1core.py")]
        files += [(p, "pkg/" + p.name) for p in sorted(V1_PKG.glob("lz110_*_V*")) if p.name[6:8] in V1_MODULES]
        subprocess.run(["limactl", "shell", VM, "--", "sudo", "mkdir", "-p", "/opt/beni/pkg"], check=True)
        for src, f in files:
            subprocess.run(["limactl", "shell", VM, "--", "sudo", "tee", f"/opt/beni/{f}"],
                           stdin=open(src, "rb"), stdout=subprocess.DEVNULL, check=True)
        # in a network namespace of its own with only loopback: the firmware reaches no network
        self.p = subprocess.Popen(["limactl", "shell", VM, "--", "sudo", "unshare", "-n", "sh", "-c",
                                   'ip link set lo up; exec "$@"', "sh", "/opt/beni/venv/bin/python", "/opt/beni/fwlink.py",
                                   ",".join(programs)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.DEVNULL, text=True, bufsize=1)
        self.p.stdin.write(json.dumps({"body": dict(start, model="/opt/beni/model.mjb")}) + "\n")
        self.body = None                                 # the body's state in the VM: qpos, qvel, joint torques asked
        self.latest, self.seen, self.ready, self.lock = {}, {}, False, threading.Lock()
        self.down, self.busy = None, False               # why the link stopped, once it has; refused: the VM has a link
        self.programs = programs
        self.sent, self.sent_n = {}, {}                  # what the sim last published, and how many
        # The firmware's log, for the viewer's bus panel: the last lines, and how many there have been in all.
        self.journal, self.logged = collections.deque(maxlen=4000), 0
        self.rate, self._rate_t, self._rate_n = {}, time.monotonic(), {}
        self.log_want = ("Ego", "Motion]", "CameraMission", "Scheduler", "MoE", "ERROR", "E/", "/fsm]", "fault")
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.p.stdout:
            try:
                m = json.loads(line)
            except ValueError:
                continue
            if "topic" in m:
                with self.lock:
                    self.latest[m["topic"]] = m["f"]
                    self.seen[m["topic"]] = self.seen.get(m["topic"], 0) + 1
            elif "body" in m:
                self.body = m["body"]
            elif "hw" in m:
                print("hardware: " + m["hw"], flush=True)
            elif "log" in m:
                if any(w in m["log"] for w in self.log_want):
                    print("fw: " + m["log"], flush=True)
                    self.journal.append(m["log"].split("]", 1)[-1].strip())
                    self.logged += 1
            elif "ready" in m:
                self.ready = True
                print(f"firmware: {', '.join(m['ready'])} running in the VM", flush=True)
            elif "down" in m:
                self.down = m["down"]
            elif "busy" in m:
                self.down, self.busy = m["busy"], True
        # fwlink.py's end of the pipe closed: the firmware and the body are gone
        self.ready, self.body = False, None
        self.down = self.down or "the link to the VM closed"
        print("firmware stopped: " + self.down, flush=True)

    def pub(self, topic, fields):
        self.sent[topic] = fields
        self.sent_n[topic] = self.sent_n.get(topic, 0) + 1
        try:
            self.p.stdin.write(json.dumps({"pub": topic, "f": fields}) + "\n")
        except (BrokenPipeError, ValueError):
            pass

    def frame(self, w, h, nv12):
        self.sent["/data/main/image_stream"] = {"data.data.width": w, "data.data.height": h}
        self.sent_n["/data/main/image_stream"] = self.sent_n.get("/data/main/image_stream", 0) + 1
        try:
            self.p.stdin.write(json.dumps({"frame": {"w": w, "h": h, "nv12": nv12}}) + "\n")
        except (BrokenPipeError, ValueError):
            pass

    def get(self, topic):
        with self.lock:
            return self.latest.get(topic)

    def rates(self):
        """Messages a second per topic, both ways, over the last second or so."""
        now = time.monotonic()
        if now - self._rate_t >= 1.:
            with self.lock:
                n = {**{("in", k): v for k, v in self.seen.items()}, **{("out", k): v for k, v in self.sent_n.items()}}
            self.rate = {k: (v - self._rate_n.get(k, 0)) / (now - self._rate_t) for k, v in n.items()}
            self._rate_t, self._rate_n = now, n
        return self.rate

    def close(self):
        try:
            self.p.stdin.close()
            self.p.terminate()
        except Exception:
            pass


def euler(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1., min(1., 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class FirmwareSource:
    """Collection "firmware": the robot's firmware runs Beni. Its controller, md_control, drives the simulated body
    as its hardware (motor lines and IMUs, fw/body.py, in the VM); md_function_v2 commands it. The arrow keys are the
    controller's sticks, sent to the firmware; Cmd+K E is the app's Ego switch. The viewer shows the body."""
    name = "firmware"
    STICK_HZ = 50.

    def __init__(self, sim, keyboard):
        self.sim, self.kb, self.link = sim, keyboard, None
        self.t, self.next_stick = 0., 0.
        self.ego_switch, self.down = None, None
        self.seq = 0
        self.person = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "person")
        self.next_see, self.next_cam, self.unfold = 0., 0., None
        self.asked, self.tracked = None, None            # the firmware's last target choice, and the target it tracks

    def start(self, sim):
        self.kb.start(sim)
        if self.link is not None and self.link.down:     # a stopped link: started again
            self.link.close()
            self.link, self.unfold = None, None
        if self.link is None:
            import beni_sim
            model = Path(os.environ.get("TMPDIR", "/tmp")) / "beni_firmware_model.mjb"
            mujoco.mj_saveModel(sim.m, str(model), None)
            # the robot powers on folded, its body on the floor: the controller homes the legs from there and
            # stands. A standing body with its motors off would tip over first. Beni keeps its place and heading.
            x, y = float(sim.d.qpos[0]), float(sim.d.qpos[1])
            yaw = euler(sim.d.qpos[3:7])[2]
            sim.reset(sitting=True)
            sim.d.qpos[0], sim.d.qpos[1] = x, y
            sim.d.qpos[3:7] = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
            mujoco.mj_forward(sim.m, sim.d)
            joints = ("L1", "L2", "LW", "R1", "R2", "RW", "head_yaw_joint")
            start = {"qpos": sim.d.qpos.tolist(), "qvel": sim.d.qvel.tolist(),
                     "lim": {n: beni_sim.MOTOR[n].get("sim_lim", beni_sim.MOTOR[n]["lim"]) for n in joints},
                     "spring": {n: beni_sim.MOTOR[n]["spring"] for n in joints if beni_sim.MOTOR[n].get("spring")}}
            try:
                self.link = FirmwareLink(model, start)
                self.down = None
            except (subprocess.CalledProcessError, OSError) as e:
                self.down = f"the VM '{VM}' with the firmware is not reachable ({e.__class__.__name__})"
                print("firmware: " + self.down, flush=True)

    def sticks(self, sim):
        return self.kb.sticks(sim)

    def done(self):
        return False

    # -- sim -> firmware
    IMAGE = (1280, 720)       # the head camera's picture
    TARGET_HZ = 15.

    def see(self):
        """The person's box in the head camera's picture, as the robot's detector reports one: (centre x, centre y)
        as fractions of the picture, (width, height) in pixels. None when the camera does not see them."""
        if self.person < 0:
            return None
        sim, d, m = self.sim, self.sim.d, self.sim.m
        cam = sim.cam
        pos, R = d.cam_xpos[cam], d.cam_xmat[cam].reshape(3, 3)
        base = d.xpos[self.person]
        gid = np.array([-1], np.int32)
        seen = False
        for z in (0.5, 0.9, 1.2):                    # in sight: a ray from the camera reaches the person
            v = np.array([base[0], base[1], z]) - pos
            mujoco.mj_ray(m, d, pos, v / np.linalg.norm(v), None, 1, m.cam_bodyid[cam], gid)
            if gid[0] >= 0 and m.geom_bodyid[gid[0]] == self.person:
                seen = True
                break
        if not seen:
            return None
        f = .5 / math.tan(math.radians(m.cam_fovy[cam]) / 2)      # focal length, in picture heights
        W, H = self.IMAGE
        xs, ys = [], []
        for g in range(m.ngeom):                     # the box around the person's shapes, in the picture
            if m.geom_bodyid[g] != self.person:
                continue
            r = float(m.geom_rbound[g])
            for dx, dy, dz in ((-r, 0, 0), (r, 0, 0), (0, -r, 0), (0, r, 0), (0, 0, -r), (0, 0, r)):
                c = R.T @ (d.geom_xpos[g] + np.array([dx, dy, dz]) - pos)      # camera frame: x right, y up, looks down -z
                if c[2] > -.05:
                    continue
                xs.append(.5 + f * c[0] / -c[2] * H / W)
                ys.append(.5 - f * c[1] / -c[2])
        if not xs:
            return None
        x0, x1, y0, y1 = max(0., min(xs)), min(1., max(xs)), max(0., min(ys)), min(1., max(ys))
        if x1 <= x0 or y1 <= y0:
            return None
        return (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) * W, (y1 - y0) * H


    CAMERA_HZ = 5.

    def camera(self, picture):
        """The head camera's picture (rgb array), from the viewer, to the firmware as its camera frames."""
        if self.link is None or not self.link.ready or self.t < self.next_cam:
            return
        self.next_cam = self.t + 1. / self.CAMERA_HZ
        import base64, cv2
        h, w = picture.shape[0] & ~1, picture.shape[1] & ~1
        i420 = cv2.cvtColor(np.ascontiguousarray(picture[:h, :w, :3]), cv2.COLOR_RGB2YUV_I420)
        y, u, v = i420[:h].reshape(-1), i420[h:h + h // 4].reshape(-1), i420[h + h // 4:].reshape(-1)
        nv12 = np.concatenate([y, np.stack([u, v], 1).reshape(-1)]).tobytes()
        self.link.frame(w, h, base64.b64encode(nv12).decode())

    def targets(self):
        """What the robot's vision program (md_pose_estimate) sends from the camera, worked out here from the sim's
        head camera, because that program's models run only on the robot's chip: the person's box, their body
        points in the picture, where they are from the head, the body and the room, and the tracking state. The
        firmware's choice of a target is answered as that program answers it."""
        L = self.link
        ask = L.get("/cmd/tracking/ctrl_cmd")
        if ask and ask.get("header.seq_num") != self.asked:
            self.asked = ask.get("header.seq_num")
            self.tracked = int(ask.get("data.selected_id", 0)) if ask.get("data.start_tracking") else None
            L.pub("/cmd/tracking/ctrl_cmd_ack", {"header.seq_num": self.asked, "data.result": 0,
                                                 "data.selected_id": int(ask.get("data.selected_id", 0)),
                                                 "data.start_tracking": int(ask.get("data.start_tracking", 0))})
        if self.t < self.next_see:
            return
        self.next_see = self.t + 1. / self.TARGET_HZ
        box = self.see()
        on = self.tracked == 1
        if not box:
            L.pub("/data/tracking/target_data", {"data.target_count": 0})
            L.pub("/status/tracking/status", {"data.status": 2 if on else 0, "data.tracking_id": 1 if on else 255,
                                              "data.horizontal_dis": 65535, "data.horizontal_speed": 65535})
            return
        cx, cy, w, h = box
        W, H = self.IMAGE
        L.pub("/data/tracking/target_data", {"data.target_count": 1, "data.targets[0].id": 1,
                                             "data.targets[0].center_pos_x": cx, "data.targets[0].center_pos_y": cy,
                                             "data.targets[0].width": w / W, "data.targets[0].height": h / H,
                                             "data.targets[0].target_state": 1 if on else 0})
        sim, d, m = self.sim, self.sim.d, self.sim.m
        now = time.monotonic_ns()
        # the person's chest, from the room, the body and the head (x ahead, y left, z up)
        P = np.array([d.xpos[self.person][0], d.xpos[self.person][1], .9])
        base = m.body("base_link").id
        Rb, pb = d.xmat[base].reshape(3, 3), d.xpos[base]
        Rc, pc = d.cam_xmat[sim.cam].reshape(3, 3), d.cam_xpos[sim.cam]
        c = Rc.T @ (P - pc)                              # camera axes: x right, y up, looks down -z
        frames = {"/data/target/pose_worldframe": P, "/data/target/pose_bodyframe": Rb.T @ (P - pb),
                  "/data/target/pose_gimbalframe": np.array([-c[2], -c[0], c[1]])}
        for t, v in frames.items():
            f = {"data.pos_xyz[0]": float(v[0]), "data.pos_xyz[1]": float(v[1]), "data.pos_xyz[2]": float(v[2]),
                 "data.state": 1, "data.pose_sd": .05, "data.vel_sd": .05, "data.target_source": 1}
            if t.endswith("gimbalframe"):
                f["data.detection_timestamp_ns"] = now
            L.pub(t, f)
        rng = float(np.hypot(*(P - pb)[:2]))
        L.pub("/status/tracking/status", {"data.status": 1 if on else 0, "data.tracking_id": 1 if on else 255,
                                          "data.horizontal_dis": int(min(65534, rng * 100)), "data.horizontal_speed": 0})
        # seventeen body points (nose, eyes, ears, shoulders, elbows, wrists, hips, knees, ankles), each x, y in
        # pixels and a confidence, placed on the box as on a person facing the camera
        x0, y0 = cx * W - w / 2, cy * H - h / 2
        spots = [(.5, .08), (.44, .06), (.56, .06), (.38, .08), (.62, .08), (.25, .22), (.75, .22), (.18, .40), (.82, .40),
                 (.15, .56), (.85, .56), (.35, .58), (.65, .58), (.33, .78), (.67, .78), (.33, .98), (.67, .98)]
        fy = .5 * H / math.tan(math.radians(m.cam_fovy[sim.cam]) / 2)
        k = {"data.detection_timestamp_ns": now, "data.state": 1, "data.tracking_id": 1, "data.target_type": 0,
             "data.keypoint_count": 17, "data.bbox_xywh[0]": x0, "data.bbox_xywh[1]": y0, "data.bbox_xywh[2]": w,
             "data.bbox_xywh[3]": h, "data.image_width": W, "data.image_height": H, "data.intrinsics_fx": fy,
             "data.intrinsics_fy": fy, "data.intrinsics_cx": W / 2, "data.intrinsics_cy": H / 2}
        for n, (u, v) in enumerate(spots):
            k[f"data.keypoints[{3 * n}]"], k[f"data.keypoints[{3 * n + 1}]"], k[f"data.keypoints[{3 * n + 2}]"] = x0 + u * w, y0 + v * h, .9
        L.pub("/data/target/person_keypoints", k)

    def reset_scene(self, sim):
        """F5: the firmware is started again with the robot powered on folded at the origin."""
        if self.link is not None:
            self.link.close()
        self.link, self.unfold = None, None
        sim.reset()
        mujoco.mj_forward(sim.m, sim.d)
        self.start(sim)

    def drive(self, ch, dt):
        """One viewer step: the sticks and the camera's detections go to the firmware; the body the firmware's
        controller is driving is shown."""
        sim = self.sim
        if self.link is not None and self.link.down and not self.link.busy:
            # the firmware in the VM is gone (stopped, or replaced by another run on the same VM): start it again
            # from the body as shown, so the scene never sits still on a dead link
            print("firmware: stopped in the VM, starting it again", flush=True)
            self.link, self.unfold = None, None
            self.start(sim)
        if self.link is None or self.link.down:      # refused: another link has the VM; selecting the collection asks again
            return
        self.t += dt
        if self.t >= self.next_stick:
            # the controller's sticks, as the app sends them: six 11-bit words in one 64-bit field
            self.next_stick = self.t + 1. / self.STICK_HZ
            word = 0
            # the robot powers on folded, and the controller stands on the fold switch going from folded to
            # standing: the switch is held at folded until the firmware has been up for two seconds
            if self.link.ready and self.unfold is None:
                self.unfold = self.t + 2.
            ch = list(ch)
            if self.unfold is None or self.t < self.unfold:
                ch[5] = int(ch[5]) | 16
            for i, v in enumerate(ch[:6]):
                word |= (int(v) & 0x7FF) << (11 * i)
            self.link.pub("/cmd/rc/joystick", {"data.joystick": word & 0xFFFFFFFFFFFFFFFF})
        b = self.link.body
        if b:
            sim.d.qpos[:], sim.d.qvel[:] = b["q"], b["v"]
            if "cutout" in b:                    # hide-and-seek: the cutout has hidden at another place (seek.py)
                import backrooms_scene
                backrooms_scene.place(sim.m, sim.d, *b["cutout"])
            sim.head.q = float(sim.d.qpos[sim.jq["head_yaw_joint"]])
            sim.update_rig()
            mujoco.mj_forward(sim.m, sim.d)
        self.targets()
        if self.ego_switch is None:      # the switch as the firmware has it, before the key is first used
            st = self.link.get("/status/scheduler/status")
            if st and st.get("data.ego_active") is not None:
                self.ego_switch = bool(st.get("data.ego_active"))

    def ego(self, on):
        """The app's Ego switch: the app's parameter request, to the firmware."""
        self.ego_switch = bool(on)
        if self.link is None:
            return
        # md_function_v2 takes the switch as parameter 5 of group 1, and only the values 0 and 2: 0 is on
        self.seq += 1
        self.link.pub("/cmd/parameter/update_req", {"header.seq_num": self.seq, "data.mode_type": 1, "data.param_id": 5,
                                                    "data.param_value": 0. if on else 2.})
        print(f"app -> firmware: Ego switch {'on' if on else 'off'}", flush=True)

    # what each topic's line on the bus panel shows
    SHOW = {"/status/control/status": lambda f: f"state {f.get('data.actual_state')}  h {f.get('data.height', 0):.3f}  vx {f.get('data.velocity_x', 0):+.2f}  wz {f.get('data.yaw_rate', 0):+.2f}",
            "/data/robot/pose_worldframe": lambda f: f"x {f.get('data.pos_xyz[0]', 0):+.2f}  y {f.get('data.pos_xyz[1]', 0):+.2f}  z {f.get('data.pos_xyz[2]', 0):.2f}",
            "/data/tracking/target_data": lambda f: (f"person x {f.get('data.targets[0].center_pos_x', 0):.2f}  y {f.get('data.targets[0].center_pos_y', 0):.2f}  {f.get('data.targets[0].width', 0):.2f}x{f.get('data.targets[0].height', 0):.2f} of the picture" if f.get("data.target_count") else "nobody in view"),
            "/data/main/image_stream": lambda f: f"head camera {f.get('data.data.width')}x{f.get('data.data.height')}",
            "/cmd/rc/joystick": lambda f: f"ch0 {f.get('data.joystick', 0) & 0x7FF}  ch1 {f.get('data.joystick', 0) >> 11 & 0x7FF}  ch2 {f.get('data.joystick', 0) >> 22 & 0x7FF}",
            "/cmd/parameter/update_req": lambda f: f"mode {f.get('data.mode_type')}  id {f.get('data.param_id')}  value {f.get('data.param_value')}",
            "/cmd/control/ctrl_cmd": lambda f: f"vx {f.get('data.velocity_x', 0):+.2f}  wz {f.get('data.yaw_rate', 0):+.2f}  h {f.get('data.height', 0):.3f}  pitch {f.get('data.pitch_angle', 0):+.2f}  head {f.get('data.gimbal_yaw', 0):+.2f}",
            "/status/scheduler/status": lambda f: f"task {f.get('data.current_mode')}/{f.get('data.sub_mode')}  locked {f.get('data.is_locked')}  ego_active {f.get('data.ego_active')}"}

    def bus(self):
        """For the bus panel's values: (programs, [(heading, [(topic, rate, what)])]). Its log is self.link's journal."""
        if self.link is None:
            return "not running", [("", [(self.down or "", "", "")])]
        if self.link.down:
            return "firmware stopped", [("", [(self.link.down, "", "")])]
        L, r = self.link, self.link.rates()

        def rows(way, msgs):
            out = []
            for topic in sorted(msgs):
                f = msgs[topic]
                show = self.SHOW.get(topic)
                what = show(f) if show else "  ".join(f"{k.split('.')[-1]} {v}" for k, v in list(f.items())[:3] if not isinstance(v, str) or len(v) < 12)
                out.append((topic, f"{r.get((way, topic), 0.):.0f}/s", what[:46]))
            return out
        with L.lock:
            got = dict(L.latest)
        return (" + ".join(L.programs) + ("" if L.ready else "  (starting)"),
                [("SIM  ->  FIRMWARE", rows("out", dict(L.sent))), ("FIRMWARE  ->  SIM", rows("in", got))])

    def status(self):
        if self.link is None:
            return "FIRMWARE  not running: " + (self.down or "")
        if self.link.down:
            return "FIRMWARE  firmware stopped: " + self.link.down
        if not self.link.ready:
            return "FIRMWARE  starting in the VM"
        s = self.link.get("/status/scheduler/status")
        if not s:
            return "FIRMWARE  running, no scheduler status yet"
        return (f"FIRMWARE  task {s.get('data.current_mode')}/{s.get('data.sub_mode')}  "
                f"standing {'no' if s.get('data.is_locked') else 'yes'}  ego_active {s.get('data.ego_active')}"
                f"    Cmd+K E Ego switch")


class BoardSource(FirmwareSource):
    """Collection "board": the x5emu QEMU board's stock firmware runs Beni. The body is attached to the board's serial
    lines (run/uartN.sock: leg and gimbal ESC buses, PMU, remote) by board_robot.BoardLink, in lockstep with
    md_control's motor commands; this viewer shows it. The board's bus is its own: nothing is published to it."""
    name = "board"

    def start(self, sim):
        self.kb.start(sim)
        if self.link is None:
            import beni_sim, board_robot
            model = Path(tempfile.gettempdir()) / "beni_board_model.mjb"       # TMPDIR on the Mac, %TEMP% on Windows
            mujoco.mj_saveModel(sim.m, str(model), None)
            sim.reset(sitting=True)                  # the robot powers on folded, its body on the floor
            mujoco.mj_forward(sim.m, sim.d)
            self.link = board_robot.BoardLink(model, {"qpos": sim.d.qpos.tolist(), "qvel": sim.d.qvel.tolist()})
            # The board comes first on this Mac: the emulator's vCPUs and the board link (its own process, started
            # just above at this process's priority) must never wait for the viewer's drawing. From here the viewer
            # itself runs at a lower priority (nice 10), so a busy or stuttering window costs the picture, not the
            # robot's motor replies.
            if sys.platform == "win32":
                import ctypes
                k = ctypes.WinDLL("kernel32", use_last_error=True)
                k.GetCurrentProcess.restype = ctypes.c_void_p
                k.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_uint]
                if not k.SetPriorityClass(k.GetCurrentProcess(), 0x4000):      # BELOW_NORMAL_PRIORITY_CLASS
                    raise ctypes.WinError(ctypes.get_last_error())
            else:
                try:
                    if os.getpriority(os.PRIO_PROCESS, 0) < 10:
                        os.setpriority(os.PRIO_PROCESS, 0, 10)
                except OSError:
                    pass
            self.down = None

    def camera(self, picture):
        """Nothing: the board's camera pictures are rendered and sent by the board link's own process
        (board_robot.HeadCamera), not from the viewer's window."""

    def reset_scene(self, sim):
        """F5: the body is put back folded at the origin; the board keeps running (its firmware is not the scene)."""
        self.kb.start(sim)
        sim.reset(sitting=True)
        mujoco.mj_forward(sim.m, sim.d)
        if self.link is not None:
            self.link.b.place(sim.d.qpos, sim.d.qvel)

    def drive(self, ch, dt):
        """One viewer step on the board: the body the board link reports is shown, and the viewer's keys go out as the
        remote's sticks. Nothing of FirmwareSource.drive runs here: no fold switch, no stick topic, no detections
        worked out from the sim's camera; the board's own programs decide everything."""
        sim = self.sim
        if self.link is not None and self.link.down:
            print(f"board: {self.link.down}, attaching again", flush=True)
            self.link = None
            self.start(sim)
        if self.link is None:
            return
        b = self.link.body
        if b:
            sim.d.qpos[:], sim.d.qvel[:] = b["q"], b["v"]
            if "cutout" in b:                    # hide-and-seek: the cutout has hidden at another place (seek.py)
                import backrooms_scene
                backrooms_scene.place(sim.m, sim.d, *b["cutout"])
            sim.head.q = float(sim.d.qpos[sim.jq["head_yaw_joint"]])
            sim.update_rig()
            mujoco.mj_forward(sim.m, sim.d)
        if self.link is not None:
            import board_robot
            # A stick within DEAD percent of its centre is at rest: a resting stick read 2 % forward, the firmware
            # took it for a hand on the remote ("idle sequence interrupted: reason=control input") and Ego's idle
            # routine never ran.
            DEAD = 5
            pct = lambda v: (lambda p: 0 if abs(p) < DEAD else p)(max(-100, min(100, round((v - 1000) / 999 * 100))))
            # ch0 = turn (yaw stick), ch1 = forward (throttle); the flags carry the remote's jump field while the viewer
            # asks for an action (Space: a jump, for about ten of the remote's 20 ms reports, then 0 again)
            self.link.rc = (pct(ch[1]), pct(ch[0]), board_robot.jump_field(ch[4]))
        if self.link is not None and self.link.eyes is not None and self.link.eyes is not getattr(self, "_eyes", None):
            self._eyes = self.link.eyes
            self.sim.set_eyes(self._eyes)

    def bus(self):
        """The board's serial lines instead of bus topics: commands from md_control, states answered, holds."""
        if self.link is None:
            return "not running", [("", [(self.down or "", "", "")])]
        L = self.link
        rows = []
        for ln in L.lines:
            if ln.joints:
                what = f"{'HOLD (no 0x03 for 500 ticks)' if ln.held else 'driving'}  max gap {ln.gap_max * 1000:.0f} ms"
                rows.append((f"ttyS{ln.port} {'+'.join(ln.joints)}", f"{ln.n03} cmds", what))
            else:
                rows.append((f"ttyS{ln.port} {', '.join(sorted({n.split('_')[0] for n, _ in ln.v1.devs.values()}))}",
                             "", "V1 modules (x5emu v1core)"))
        b = L.b
        if L.lines:
            rows.append(("body ticks", f"{b.ticks}", f"{b.ticks * L.lines[0].dt:.1f} s of md_control time"))
        else:                                        # the lines' devices are beside the board (x5emu lab/robot/devices.py)
            rows.append(("body ticks", f"{b.ticks}", "motor controllers, PMU and remote are beside the board"))
        return (" + ".join(L.programs) + ("" if L.ready else "  (waiting for md_control)"),
                [("BOARD SERIAL LINES", rows)])

    def status(self):
        if self.link is None:
            return "BOARD  not attached: " + (self.down or "")
        if not self.link.ready:
            return "BOARD  attached to run/uart2,3,4,6,7.sock, waiting for md_control's motor commands"
        held = [f"ttyS{ln.port}" for ln in self.link.lines if ln.joints and ln.held]
        return f"BOARD  md_control driving, {self.link.b.ticks} control ticks" + (f"  hold: {' '.join(held)}" if held else "")
