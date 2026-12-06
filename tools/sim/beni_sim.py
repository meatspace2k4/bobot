#!/usr/bin/env python3
"""MuJoCo bench Beni: the open-beni trained policy behind a UCP endpoint.

Speaks the same UCP as the robot (ucp:sync/ack, 31 B stick frames in, H.265 video
fragments out), so beni_bridge.py --robot 127.0.0.1:19007 drives it unchanged.

Uses an open-beni checkout (MIT, github.com/Mondo-Robotics/open-beni) at runtime for
the model and policy. Nothing from it is vendored here.

Channel -> sim mapping (scales are bench parameters, NOT measured robot units):
  ch0 -> forward velocity command   (ch0-1000)/999 * --vx-max
  ch1 -> yaw-rate command           -(ch1-1000)/999 * --wz-max   (ch1=1 is left)
  ch2 -> head yaw joint target     -(ch2-1000)/999 * --pan-max (ch2 low = left) (overrides the policy's head action)
  ch3 low 6 bits -> camera pitch    (tilt-31)/31 * --tilt-max  (render only; no tilt joint in the model)
  ch4 code 1 -> jump; flip codes are logged only (the policy has no flips)
  ch5 -> posture: 554 / 562 sit (disabled), 816 / 801 / 546 stand; 554 and 816 centre the head

usage: beni_sim.py --open-beni ~/src/open-beni [--port 19007] [--no-video] [--view]
       --room maps/real.json   the room is the real one (map made by soundboard/mapper/mapper.py --map)
       --hfov 87.3             head camera's horizontal field of view
needs: pip install mujoco onnxruntime numpy; ffmpeg on PATH for video
"""
import argparse, math, os, socket, struct, subprocess, sys, threading, time
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import onnxruntime as ort

ACTION_JOINTS = ["L1", "R1", "L2", "R2", "LW", "RW", "head_yaw_joint"]
OBS_JOINTS = ["L1", "R1", "head_yaw_joint", "L2", "R2", "LW", "RW"]
DEFAULT_Q = {"L1": 0.3, "R1": 0.3, "L2": 0.5, "R2": 0.5, "LW": 0.0, "RW": 0.0,
             "head_yaw_joint": 0.0}
# Sitting (Beni's disabled state): legs fully folded, wheels up, no policy. Placed kinematically.
POLICY_LIMITS = {"L1": (-2.679, 6.998), "R1": (-2.679, 6.998), "L2": (-0.908, 1.216), "R2": (-0.908, 1.216)}
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "nav"))
from beni_head import HeadModel   # the real head: ch2 is a rate (shared with the real runners)

SIT_Q = {"L1": -2.679 + 0.01, "R1": -2.679 + 0.01, "L2": 1.21, "R2": 1.21}  # hips at their lower limit (thighs up
# and rotated forward over the top), knees folded; reached by the motors, not placed
LEG_SPEED, LEG_KV = 2.0, 0.5  # sit / stand-up: leg motor speed (rad/s) and velocity gain (Nm s/rad)
SCALE = {"L1": .25, "R1": .25, "L2": .25, "R2": .25, "LW": 20.0, "RW": 20.0, "head_yaw_joint": .5}
# open-beni python/beni_rl/beni_robot.py actuator config
MOTOR = {
    "L1": dict(kp=.5, kd=.02, lim=1.375, arm=.0001625, fl=.02),
    "R1": dict(kp=.5, kd=.02, lim=1.375, arm=.0001625, fl=.02),
    "L2": dict(kp=.5, kd=.02, lim=3.6, sim_lim=4.6, spring=1.0, arm=.0005375, fl=.02),
    "R2": dict(kp=.5, kd=.02, lim=3.6, sim_lim=4.6, spring=1.0, arm=.0005375, fl=.02),
    "LW": dict(kp=0., kd=.004, lim=.6, arm=0., fl=.005),
    "RW": dict(kp=0., kd=.004, lim=.6, arm=0., fl=.005),
    "head_yaw_joint": dict(kp=3., kd=.05, lim=.1, arm=0., fl=0.),
}
DT, DECIMATION, DELAY_SUBSTEPS, KNEE_DAMPING = .002, 5, 2, 1.2
JUMP_FRAMES, JUMP_HEIGHT = 41, .18
OFF_W, OFF_H = 1920, 1440
KEEP_HEAD_ROLL = False
ACTIONS = {1: "jump", 2: "flip_forward", 4: "flip_back", 6: "flip_left", 8: "flip_right"}


TWIN_W, TWIN_H, TWIN_MARKS = 320, 240, 16

# --robot-sticks: the real Beni's answer to the throttle and yaw sticks, in place of the linear bench scales.
# Under `dead` (fraction of full stick) it does not move; above, the speed rises by `gain` per unit of stick, and
# the robot's own filter brings the speed in with time constant `tau`.
#   forward  beni-daemon core.rs (measured on the robot for it): about 1 cm/s at 0.25 stick, about 20 cm/s at 0.465
#   turn     the real run of 2026-12-05, by the camera's own pose: 0.06 stick none, 0.18 stick 0.16 rad/s,
#            0.315 stick 0.48 rad/s
#   tau      core.rs: the robot's stick filter, alpha 0.025 at 50 Hz
# Provisional until the stick-step recording on the robot replaces them.
ROBOT_STICKS = dict(fwd_dead=0.24, fwd_gain=0.88, turn_dead=0.11, turn_gain=2.4, tau=0.8)


def room_from_map(wb, plan):
    """A room from a map file (soundboard/mapper/mapper.py --map, made by the real Beni's camera): one box per run
    of occupied map cells, as tall as the map records things (its `top`)."""
    import json
    m = json.loads(Path(plan).read_text())
    res, top, runs = m["res"], m["top"], []
    for iy, ix in sorted((iy, ix) for ix, iy, l in m["cells"] if l > 0):
        if runs and runs[-1][0] == iy and runs[-1][2] == ix - 1: runs[-1][2] = ix
        else: runs.append([iy, ix, ix])
    for k, (iy, a, b) in enumerate(runs):
        ET.SubElement(wb, "geom", name=f"real{k}", type="box", pos=f"{(a + b) / 2 * res} {iy * res} {top / 2}",
                      size=f"{(b - a + 1) * res / 2} {res / 2} {top / 2}", rgba=".85 .82 .76 1")


def build_xml(root_dir: Path, room=None) -> str:
    src = root_dir / "assets/beni_base"
    root = ET.parse(src / "mjcf/beni.xml").getroot()
    root.find("compiler").attrib.update(meshdir=str(src / "meshes"), texturedir=str(src / "textures"), autolimits="true")
    ET.SubElement(root, "option", timestep=str(DT), gravity="0 0 -9.81", integrator="implicitfast",
                  iterations="10", ls_iterations="20", ccd_iterations="50", cone="pyramidal")
    old = root.find("actuator")
    if old is not None:
        root.remove(old)
    act = ET.SubElement(root, "actuator")
    for j in root.iter("joint"):
        n = j.get("name")
        if n not in MOTOR:
            continue
        c = MOTOR[n]
        j.attrib.update(ref="0", actuatorfrclimited="false", armature=str(c["arm"]), frictionloss=str(c["fl"]), damping="0")
        j.attrib.pop("actuatorfrcrange", None)
        lim = c.get("sim_lim", c["lim"])
        ET.SubElement(act, "motor", name=n, joint=n, gear="1", ctrllimited="true", ctrlrange=f"{-lim} {lim}")
    for n in ("LW", "RW"):
        for g in root.find(f'.//body[@name="{n}_Link"]').findall("geom"):
            if g.get("contype", "1") != "0" or g.get("conaffinity", "1") != "0":
                g.set("name", n + "_collision")
                g.set("priority", "1")
    vis = root.find("visual")
    if vis is None:
        vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "global", offwidth=str(OFF_W), offheight=str(OFF_H))
    # Joint limits from the policy's own training states (open-beni assets/motions/recovery_*_states_*.npz):
    # wider than the MJCF ranges (L1 -2.53..6.89, L2 -0.79..1.13).
    for j, rng in POLICY_LIMITS.items():
        el = root.find(f'.//joint[@name="{j}"]')
        if el is not None:
            el.set("range", f"{rng[0]} {rng[1]}")
    # Sitting on the robot, the folded thighs sit flush with the base underside (the body rests flat); the model's
    # thigh boxes reach 7 mm lower at the policy's hip limit and tip the body. Trimmed by that 7 mm.
    for g in ("L1_collision", "R1_collision"):
        el = root.find(f'.//geom[@name="{g}"]')
        if el is not None:
            sz = el.get("size").split()
            el.set("size", f"{sz[0]} {sz[1]} {float(sz[2]) - 0.007:.3f}")
    # Body collision box: bottom extended by half an inch (12.7 mm); top unchanged.
    el = root.find('.//geom[@name="base_collision"]')
    if el is not None:
        sx, sy, sz_ = (float(v) for v in el.get("size").split())
        px, py, pz = (float(v) for v in el.get("pos").split())
        el.set("size", f"{sx} {sy} {sz_ + 0.00635:.5f}")
        el.set("pos", f"{px} {py} {pz - 0.00635:.5f}")
    head = root.find('.//body[@name="head"]')
    # The real head clears the folded thighs (hips at y +-0.048, thigh inner edge 0.053 m); the model's head
    # collision box is 0.12 m wide and does not. Narrowed to 0.10 m so the sit fold behaves like the robot.
    hc = head.find('geom[@name="head_collision"]')
    if hc is not None:
        sz = hc.get("size").split()
        hc.set("size", f"{sz[0]} 0.05 {sz[2]}")
    # The real head has no roll freedom; the model's ±0.05 rad roll joint rocks it loose.
    if not KEEP_HEAD_ROLL:
        head.remove(head.find('joint[@name="head_roll_joint"]'))
    # fovy 64.4 = 80 deg horizontal at 4:3, the real camera (measured 2026-11-13)
    ET.SubElement(head, "camera", name="head_cam", pos="0.06 0 0.05", xyaxes="0 -1 0 0 0 1", fovy="64.4")
    # Chase camera rig: a mocap body that Sim moves to Beni's position and heading every step
    # (yaw only, ground level), with a camera behind and above looking forward. Shows up in
    # MuJoCo's camera list as "chase", next to "head_cam".
    rig = ET.SubElement(root.find("worldbody"), "body", name="chase_rig", mocap="true")
    ET.SubElement(rig, "camera", name="chase", pos="-1.0 0 0.45", xyaxes="0 -1 0 0.259 0 0.966", fovy="60")
    asset = root.find("asset")
    ET.SubElement(asset, "texture", name="grid", type="2d", builtin="checker", rgb1=".35 .37 .4", rgb2=".25 .27 .3", width="512", height="512")
    ET.SubElement(asset, "material", name="grid", texture="grid", texrepeat="40 40", reflectance=".1")
    wb = root.find("worldbody")
    wb.insert(0, ET.Element("geom", name="floor", type="plane", size="20 20 .1", material="grid"))
    wb.insert(0, ET.Element("light", pos="0 0 4", dir="0 0 -1", directional="true"))
    if room:
        room_from_map(wb, room)       # the real room, from the map the real Beni made
    else:
        for i, (x, y, s) in enumerate([(3, 1.5, .1), (4, -2, .15), (-2, 2, .1), (-3, -1.5, .12), (1, 4, .2)]):
            wb.insert(0, ET.Element("geom", name=f"block{i}", type="box", pos=f"{x} {y} {s}", size=f"{s} {s} {s}", rgba=".8 .4 .2 1"))
    # Twin layer (tools/nav/twin.py -> beni_view live scene): the real camera image on a plane at the
    # estimated camera pose, and mapped objects as boxes. Mocap, no collision, parked below the floor.
    ET.SubElement(asset, "texture", name="twin_img", type="2d", builtin="flat", rgb1=".2 .2 .2",
                  width=str(TWIN_W), height=str(TWIN_H))
    ET.SubElement(asset, "material", name="twin_img", texture="twin_img", emission="1", rgba="1 1 1 1")
    cam = ET.SubElement(wb, "body", name="twin_cam", mocap="true", pos="0 0 -5")
    ET.SubElement(cam, "geom", name="twin_plane", type="box", size=".2 .15 .002", material="twin_img", group="3",
                  contype="0", conaffinity="0")
    for i in range(TWIN_MARKS):
        mk = ET.SubElement(wb, "body", name=f"twin_mark{i}", mocap="true", pos="0 0 -5")
        ET.SubElement(mk, "geom", name=f"twin_mark{i}", type="box", size=".1 .1 .1", rgba=".2 .8 1 .45",
                      contype="0", conaffinity="0")
    # The model's head collision box overlaps the folded legs when sitting; the real head never touches the legs
    # and turns freely, so head-leg contacts are excluded.
    contact = root.find("contact") if root.find("contact") is not None else ET.SubElement(root, "contact")
    for leg in ("L1_Link", "L2_Link", "LW_Link", "R1_Link", "R2_Link", "RW_Link"):
        ET.SubElement(contact, "exclude", body1="head", body2=leg)
    from viewer_ui import dress_scene
    dress_scene(root)
    return ET.tostring(root, encoding="unicode")


def use_scene(a):
    """--scene FILE: Beni is put in the scene that file's room(xml, plan, seated, clutter) builds."""
    if not getattr(a, "scene", None):
        return
    import importlib.util
    spec = importlib.util.spec_from_file_location("scene", a.scene)
    scene = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(scene)
    plain = build_xml
    globals()["build_xml"] = lambda root_dir, plan=None: scene.room(plain(root_dir), plan, seated=a.seated, clutter=a.clutter)


class RobotSticks:
    """Throttle and yaw sticks (-1..1) -> the speeds the real Beni takes for them (ROBOT_STICKS)."""

    def __init__(self):
        self.vx = self.wz = 0.

    def step(self, throttle, yaw, period):
        R = ROBOT_STICKS
        past = lambda s, dead, gain: math.copysign(max(0., abs(s) - dead) * gain, s)
        self.vx += (past(throttle, R["fwd_dead"], R["fwd_gain"]) - self.vx) * period / R["tau"]
        self.wz += (-past(yaw, R["turn_dead"], R["turn_gain"]) - self.wz) * period / R["tau"]
        return self.vx, self.wz


class Truth:
    """The sim's true state as JSON on a port, for tests: where Beni and its camera are, and what it touches."""

    def __init__(self, sim, port):
        import json
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        self.sim, self.state, self.touched = sim, {}, set()
        self.base = sim.m.body_rootid[mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "head")]
        truth = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *x): pass

            def do_GET(self):
                b = json.dumps(truth.state).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)
        threading.Thread(target=ThreadingHTTPServer(("127.0.0.1", port), Handler).serve_forever, daemon=True).start()

    def update(self, ch):
        sim, m, d, base, touching = self.sim, self.sim.m, self.sim.d, self.base, set()
        for i in range(d.ncon):
            g1, g2 = d.contact[i].geom1, d.contact[i].geom2
            r1, r2 = m.body_rootid[m.geom_bodyid[g1]], m.body_rootid[m.geom_bodyid[g2]]
            if (r1 == base) != (r2 == base):
                other = g2 if r1 == base else g1
                name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, other) or mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[other])
                if name != "floor": touching.add(name)
        self.touched |= touching
        w, x, y, z = d.qpos[3:7]
        R = d.cam_xmat[sim.cam].reshape(3, 3)
        self.state = dict(body=[float(d.qpos[0]), float(d.qpos[1])], yaw=math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
                          head=float(d.qpos[sim.jq["head_yaw_joint"]]), cam=[float(v) for v in d.cam_xpos[sim.cam]],
                          cam_yaw=math.atan2(-R[1, 2], -R[0, 2]), cam_pitch=math.asin(max(-1., min(1., -R[2, 2]))),
                          ch=list(ch), sitting=bool(sim.sit), touching=sorted(touching), touched=sorted(self.touched))


def spring(theta):
    a = theta - 1.0
    return .22 * math.sin(a) + .15 * math.sin(2 * a)


def torque(name, q, qd, action, damp=1.0):
    c = MOTOR[name]
    sc = SCALE.get(name, 0.)
    vel_target = action * sc if name in ("LW", "RW") else 0.
    raw = c["kp"] * (DEFAULT_Q[name] + action * sc - q) + c["kd"] * damp * (vel_target - qd)
    t = max(-c["lim"], min(c["lim"], raw))
    if c.get("spring"):
        t += spring(q) * c["spring"]
    tl = c.get("sim_lim", c["lim"])
    return max(-tl, min(tl, t))


class Channels:
    def __init__(self):
        self.lock = threading.Lock()
        self.ch = [1000, 1000, 1000, 2015, 32, 560]
        self.peer = None
        self.last_rx = 0.


class Sim:
    def __init__(self, a):
        self.a = a
        self.m = mujoco.MjModel.from_xml_string(build_xml(Path(a.open_beni).expanduser(), getattr(a, "room", None)))
        self.d = mujoco.MjData(self.m)
        self.jq, self.jv, self.ja = {}, {}, {}
        for n in DEFAULT_Q:
            jid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, n)
            self.jq[n], self.jv[n] = self.m.jnt_qposadr[jid], self.m.jnt_dofadr[jid]
            self.ja[n] = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
        self.sens = {n: self.m.sensor_adr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SENSOR, n)]
                     for n in ("imu_gyro", "imu_quat", "head_imu_gyro")}
        self.cam = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_CAMERA, "head_cam")
        self.chase_cam = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_CAMERA, "chase")
        self.rig = self.m.body_mocapid[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "chase_rig")]
        pol = Path(a.policy).expanduser() if a.policy else Path(a.open_beni).expanduser() / "assets/models/policy.onnx"
        self.head_override = True
        self.sit = False          # True: Beni's sitting / disabled state (no policy, legs folded)
        self._sat = False
        self._unfold = False
        self.head = HeadModel()   # ch2 -> head yaw target (rate)
        self.lean = {}            # joint -> radians its standing pose is moved by (a body pose held by the legs)
        so = ort.SessionOptions()
        so.intra_op_num_threads = so.inter_op_num_threads = 1   # a small net: worker threads only spin
        self.pol = ort.InferenceSession(str(pol), so, providers=["CPUExecutionProvider"])
        self.reset()

    def reset(self, sitting=False):
        """Start state. sitting=True starts Beni already sitting (legs folded, body on its base), for a real Beni
        that is sitting when the sim starts: no sit is run."""
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        d.qpos[0:3] = (0, 0, .048 if sitting else .14)
        d.qpos[3:7] = (1, 0, 0, 0)
        for n, v in DEFAULT_Q.items():
            d.qpos[self.jq[n]] = SIT_Q.get(n, v) if sitting else v
        self.sit = self._sat = sitting
        self._unfold = False
        self.head.q = 0.0
        self.h = np.zeros((1, 1, 512), np.float32)
        self.last = np.zeros(7, np.float32)
        self.delay = [np.zeros(7, np.float32) for _ in range(DELAY_SUBSTEPS)]
        self.vx = self.wz = 0.
        self.rest = None          # (x, y, heading) where Beni came to rest, held while the sticks are at rest
        self.jump_frame, self.jump_hold, self.jump_age = -1, None, 0
        self.update_rig()
        mujoco.mj_forward(m, d)

    def obs(self, gimbal_yaw):
        d, s = self.d, self.d.sensordata
        o = np.zeros(40, np.float32)
        o[0:3] = s[self.sens["imu_gyro"]:self.sens["imu_gyro"] + 3]
        w, x, y, z = s[self.sens["imu_quat"]:self.sens["imu_quat"] + 4]
        o[3:6] = (2 * (w * y - x * z), -2 * (y * z + w * x), -(1 - 2 * (x * x + y * y)))
        o[6:9] = (self.vx, 0., self.wz)
        for i, n in enumerate(OBS_JOINTS):
            if i < 5:
                o[9 + i] = d.qpos[self.jq[n]] - DEFAULT_Q[n]
            o[14 + i] = d.qvel[self.jv[n]]
        o[21:28] = self.last
        o[28:31] = (0., 0., .11)
        o[31:33] = (gimbal_yaw, 1.)
        o[33:36] = s[self.sens["head_imu_gyro"]:self.sens["head_imu_gyro"] + 3]
        if self.jump_frame >= 0:
            o[36:40] = (1., self.jump_frame / 40, JUMP_HEIGHT, 0.)
        return o

    def jump(self):
        self.jump_frame, self.jump_age = 0, 0
        self.jump_hold = self.vx

    def step(self, vx_cmd, wz_cmd, gimbal_yaw):
        d = self.d
        if self.jump_hold is not None:
            vx_cmd, wz_cmd = self.jump_hold, 0.
        # With the sticks at rest the real Beni stays where it is and keeps its heading. The policy only follows
        # speeds, and at zero speed it creeps (about 2 degrees and 1 cm a second): at rest it is given the
        # speeds that bring it back to where it stopped.
        w, x, y, z = d.qpos[3:7]
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        if abs(vx_cmd) < 1e-3 and abs(wz_cmd) < 1e-3 and not self.sit and not self._unfold:
            if self.rest is None:
                self.rest = (float(d.qpos[0]), float(d.qpos[1]), yaw)
            rx, ry, ryaw = self.rest
            off = (rx - d.qpos[0]) * math.cos(yaw) + (ry - d.qpos[1]) * math.sin(yaw)
            vx_cmd = max(-.2, min(.2, 1.5 * off))
            wz_cmd = max(-.5, min(.5, 2. * math.atan2(math.sin(ryaw - yaw), math.cos(ryaw - yaw))))
        else:
            self.rest = None
        self.vx += max(-.03, min(.03, vx_cmd - self.vx))
        self.wz += max(-.06, min(.06, wz_cmd - self.wz))
        if self.sit:
            self._sat = True
            self._unfold = False
        elif self._sat:
            self.leave_sit()
            self._unfold = True       # the leg motors unfold Beni; the policy takes over once the legs are under it
        # the policy takes over once the knees are back at the standing pose
        if self._unfold and all(abs(d.qpos[self.jq[n]] - DEFAULT_Q[n]) < 0.40 for n in ("L2", "R2")):
            self._unfold = False
        if self.sit or self._unfold:
            # sitting is Beni's disabled state: no policy (the legs are driven to the pose below)
            act = np.zeros(len(ACTION_JOINTS), np.float32)
        else:
            act, self.h = self.pol.run(None, {"obs": self.obs(gimbal_yaw or 0.)[None], "h_in": self.h})
            act = act[0].astype(np.float32)
        # The public policy has no reward on its gimbal input; head yaw follows ch2 directly.
        # gimbal_yaw None: the real head's position is unknown, so the sim head is not driven anywhere.
        head_free = gimbal_yaw is None
        if self.head_override and not head_free:
            act[6] = gimbal_yaw / SCALE["head_yaw_joint"]
        for _ in range(DECIMATION):
            self.delay.append(act)
            a = self.delay.pop(0)
            for i, n in enumerate(ACTION_JOINTS):
                # sit, stand-up and walking all drive the same motors (open-beni actuator model)
                if (self.sit or self._unfold) and n in SIT_Q:
                    # sit / stand-up: the leg motors are driven in rotation, turning at LEG_SPEED toward the pose
                    goal = SIT_Q[n] if self.sit else DEFAULT_Q[n]
                    w = max(-LEG_SPEED, min(LEG_SPEED, 10. * (goal - d.qpos[self.jq[n]])))
                    lim = MOTOR[n].get("sim_lim", MOTOR[n]["lim"])
                    d.ctrl[self.ja[n]] = max(-lim, min(lim, LEG_KV * (w - d.qvel[self.jv[n]])))
                    continue
                if (self.sit and n in ("LW", "RW")) or (head_free and n == "head_yaw_joint"):
                    d.ctrl[self.ja[n]] = 0.         # disabled: wheels unpowered; unknown head: not driven
                    continue
                damp = KNEE_DAMPING if n in ("L2", "R2") else 1.
                d.ctrl[self.ja[n]] = torque(n, d.qpos[self.jq[n]], d.qvel[self.jv[n]], a[i] + self.lean.get(n, 0.) / SCALE[n], damp)
            if "head_roll_joint" in self.ja:
                hr = "head_roll_joint"
                d.ctrl[self.ja[hr]] = torque(hr, d.qpos[self.jq[hr]], d.qvel[self.jv[hr]], 0.)
            mujoco.mj_step(self.m, d)
        self.last = act
        self.update_rig()
        mujoco.mj_forward(self.m, d)
        if self.jump_frame >= 0:
            self.jump_frame += 1
            if self.jump_frame >= JUMP_FRAMES:
                self.jump_frame = -1
        if self.jump_hold is not None:
            self.jump_age += 1
            if self.jump_age >= 120:
                self.jump_hold = None
        if not np.all(np.isfinite(d.qpos)) or d.qpos[2] < -1:
            print("sim diverged; reset", flush=True)
            self.reset()

    def leave_sit(self):
        """Hand back to the policy where Beni is: it stands up from the folded pose with its own motors
        (folded-leg states are in its recovery training). Only the policy's memory is cleared."""
        self.h = np.zeros((1, 1, 512), np.float32)
        self.last = np.zeros(7, np.float32)
        self.delay = [np.zeros(7, np.float32) for _ in range(DELAY_SUBSTEPS)]
        self.vx = self.wz = 0.
        self._sat = False

    def update_rig(self):
        d = self.d
        w, x, y, z = d.qpos[3:7]
        h = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        d.mocap_pos[self.rig] = (d.qpos[0], d.qpos[1], 0.)
        d.mocap_quat[self.rig] = (math.cos(h / 2), 0., 0., math.sin(h / 2))

    def set_tilt(self, pitch):
        f = np.array([math.cos(pitch), 0., math.sin(pitch)])
        xa, ya = np.array([0., -1., 0.]), np.array([-math.sin(pitch), 0., math.cos(pitch)])
        R = np.stack([xa, ya, -f], axis=1).flatten()
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, R)
        self.m.cam_quat[self.cam] = q


def ucp_rx(sock, chs, sim_reset):
    while True:
        try:
            p, addr = sock.recvfrom(4096)
        except OSError:
            return
        if p.startswith(b"ucp:sync"):
            with chs.lock:
                chs.peer = addr
            sock.sendto(b"ucp:ack", addr)
            print(f"{time.strftime('%H:%M:%S')} sync from {addr}", flush=True)
        elif len(p) == 31 and p[0] == 0x51 and p[1] == 0x10:
            v = int.from_bytes(p[12:21], "little")
            ch = [(v >> (11 * i)) & 0x7FF for i in range(6)]
            with chs.lock:
                chs.ch, chs.last_rx = ch, time.monotonic()


class Video:
    """Rendered head camera -> ffmpeg HEVC Annex-B -> UCP 0x07/0x05 fragments."""

    def __init__(self, a, sock, chs):
        self.sock, self.chs, self.seq = sock, chs, 0
        enc = ["-c:v", "hevc_videotoolbox", "-realtime", "1", "-b:v", "4M"] if a.encoder == "vt" else \
              ["-c:v", "libx265", "-preset", "ultrafast", "-tune", "zerolatency", "-x265-params", "log-level=error"]
        self.p = subprocess.Popen(
            ["ffmpeg", "-hide_banner", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{a.width}x{a.height}", "-r", str(a.fps), "-i", "-", *enc, "-pix_fmt", "yuv420p", "-g", str(a.fps),
             "-bsf:v", "hevc_mp4toannexb", "-f", "hevc", "-"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        threading.Thread(target=self.pump, daemon=True).start()

    def frame(self, rgb):
        try:
            self.p.stdin.write(rgb.tobytes())
        except BrokenPipeError:
            pass

    def send_nal(self, nal):
        with self.chs.lock:
            peer = self.chs.peer
        if not peer:
            return
        frags = [nal[i:i + 1460] for i in range(0, len(nal), 1460)]
        for j, f in enumerate(frags):
            typ = 0x05 if j == len(frags) - 1 else 0x07
            hdr = struct.pack("<BBHHHI", 0x51, typ, 0, self.seq & 0xFFFF, 12 + len(f), int(time.time() * 1e6) & 0xFFFFFFFF)
            try:
                self.sock.sendto(hdr + f, peer)
            except OSError:
                pass
            self.seq += 1

    def pump(self):
        buf = b""
        while True:
            chunk = self.p.stdout.read1(65536)
            if not chunk:
                return
            buf += chunk
            starts, i = [], 0
            while (i := buf.find(b"\x00\x00\x00\x01", i)) >= 0:
                starts.append(i)
                i += 4
            for s0, s1 in zip(starts, starts[1:]):
                self.send_nal(buf[s0:s1])
            if len(starts) > 1:
                buf = buf[starts[-1]:]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--open-beni", required=True, help="path to an open-beni checkout")
    ap.add_argument("--policy", help="override policy .onnx")
    ap.add_argument("--port", type=int, default=19007)
    ap.add_argument("--vx-max", type=float, default=1.5, help="m/s at full stick")
    ap.add_argument("--wz-max", type=float, default=1.8, help="rad/s at full stick")
    ap.add_argument("--pan-max", type=float, default=math.radians(168), help="head yaw rad at ch2=1 (left; ch2=1999 right), measured by head-sweep flow")
    ap.add_argument("--tilt-max", type=float, default=math.radians(45), help="camera pitch rad at tilt 62")
    ap.add_argument("--room", help="map file from soundboard/mapper/mapper.py --map: the room is built from it")
    ap.add_argument("--hfov", type=float, help="head camera's horizontal field of view, degrees (default: the model's 80)")
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--encoder", choices=["vt", "x265"], default="vt")
    ap.add_argument("--width", type=int, default=960)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--view", action="store_true", help="open the MuJoCo passive viewer (run with mjpython on macOS)")
    ap.add_argument("--scene", help="python file with room(xml, plan, seated, clutter) -> xml: the scene Beni is put in "
                    "(soundboard/sim/sim_robot.py: a furnished room with a person)")
    ap.add_argument("--seated", action="store_true", help="--scene: the person sits on a chair")
    ap.add_argument("--clutter", action="store_true", help="--scene: things standing and lying about the floor")
    ap.add_argument("--robot-sticks", action="store_true", help="throttle and yaw sticks act as on the real Beni (ROBOT_STICKS): a dead zone, then a slow run-in")
    ap.add_argument("--truth-port", type=int, help="serve the sim's true state as JSON on this port (for tests)")
    a = ap.parse_args()

    use_scene(a)
    sim = Sim(a)
    truth = Truth(sim, a.truth_port) if a.truth_port else None
    robot = RobotSticks() if a.robot_sticks else None
    if a.hfov:
        sim.m.cam_fovy[sim.cam] = math.degrees(2 * math.atan(math.tan(math.radians(a.hfov) / 2) * a.height / a.width))
    chs = Channels()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", a.port))
    threading.Thread(target=ucp_rx, args=(sock, chs, sim.reset), daemon=True).start()
    video = None if a.no_video else Video(a, sock, chs)
    renderer = None if a.no_video else mujoco.Renderer(sim.m, a.height, a.width)
    viewer = None
    if a.view:
        from viewer_ui import BeniViewer
        viewer = BeniViewer(sim, "BENCH BENI  live")
    print(f"bench Beni on udp 127.0.0.1:{a.port}", flush=True)

    period, render_every = DT * DECIMATION, max(1, round(1 / (a.fps * DT * DECIMATION)))
    last_ch4, last_ch5, k, t_next, t_log, zmax = 32, 560, 0, time.monotonic(), 0., 0.
    while True:
        with chs.lock:
            ch = list(chs.ch)
            stale = time.monotonic() - chs.last_rx > .5
        if stale:
            ch = [1000, 1000, 1000, 2015, 32, ch[5]]
        n = lambda v: max(-1., min(1., (v - 1000) / 999))
        vx, wz, yaw = n(ch[0]) * a.vx_max, -n(ch[1]) * a.wz_max, sim.head.step(-n(ch[2]), period)
        if robot:
            vx, wz = robot.step(n(ch[0]), n(ch[1]), period)
        code = (ch[4] >> 6) if ch[4] & 32 else 0
        if ch[4] != last_ch4 and code:
            name = ACTIONS.get(code, f"code{code}")
            print(f"{time.strftime('%H:%M:%S')} action {name}" + ("" if code == 1 else " (not in policy; logged only)"), flush=True)
            if code == 1:
                sim.jump()
            if viewer:
                viewer.action(code)
        last_ch4 = ch[4]
        # ch5 is the posture, as the app sends it: sit 554 then 562 held; stand 816, 801, then 546 held.
        # The posture command (554 / 816) centres the head.
        if ch[5] != last_ch5:
            if ch[5] in (554, 816):
                sim.head.q = 0.0
            if ch[5] in (554, 562):
                sim.sit = True
            elif ch[5] in (816, 801, 545, 546, 547):
                sim.sit = False
            last_ch5 = ch[5]
        if viewer and viewer.reset_requested:
            viewer.reset_requested = False
            sim.reset()
        if viewer and viewer.paused:
            viewer.update(ch, vx, wz, "stale" if stale else "pilot")
            time.sleep(period)
            t_next = time.monotonic()
            continue
        sim.step(vx, wz, yaw)
        zmax = max(zmax, float(sim.d.qpos[2]))
        if truth:
            truth.update(ch)
        if renderer and k % render_every == 0:
            sim.set_tilt((((ch[3] & 0x3F) - 31) / 31) * a.tilt_max)
            renderer.update_scene(sim.d, camera=sim.cam)
            video.frame(renderer.render())
        if viewer:
            if not viewer.running():
                break
            viewer.update(ch, vx, wz, "no pilot" if stale else "pilot", (((ch[3] & 0x3F) - 31) / 31) * a.tilt_max)
        now = time.monotonic()
        if now - t_log > 1:
            t_log = now
            spd = float(np.hypot(*sim.d.qvel[0:2]))
            w, x, y, z = sim.d.qpos[3:7]
            hdg = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
            cp = sim.d.cam_xpos[sim.cam]
            print(f"ch0={ch[0]} ch1={ch[1]} ch2={ch[2]} ch5={ch[5]} cmd vx={vx:+.2f} wz={wz:+.2f} | cam {cp[0]:+.3f} {cp[1]:+.3f} {cp[2]:.3f} speed {spd:.2f} m/s "
                  f"z {sim.d.qpos[2]:.3f} (max {zmax:.3f}) hdg {hdg:+.0f} head {sim.d.qpos[sim.jq['head_yaw_joint']]:+.2f} rad", flush=True)
            zmax = 0.
        k += 1
        t_next += period
        dt = t_next - time.monotonic()
        if dt > 0:
            time.sleep(dt)
        else:
            t_next = time.monotonic()


if __name__ == "__main__":
    main()
