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
       --beni-firmware ~/beni-firmware/fw/0300/mondo_fs
                               Beni's own firmware (its /md partition, extracted): its walking and standing policies
                               and its joint, motor, head and jump figures in place of open-beni's (see firmware())
needs: pip install mujoco onnxruntime numpy (and MNN for --beni-firmware); ffmpeg on PATH for video
"""
import argparse, json, math, os, socket, struct, subprocess, sys, threading, time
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
FLIP_HEIGHT = .11   # stance a flip policy starts from in the sim (see Sim.flip)
TYRE_FRICTION, TYRE_TIMECONST = 1.5, .04   # see build_xml
KNOCK, KNOCK_TILT = 2., math.cos(math.radians(80))   # Nm and the tilt it lets go at, Sim.knock
FALL_TILT, RECOVER_UP, RECOVER_HEIGHTS, RECOVER_RESET_S = math.cos(math.radians(45)), math.cos(math.radians(20)), (.11, .0), 1.   # see Sim.fell
# The offscreen picture every render context is given by the model, used by a Renderer made with plain
# mujoco.Renderer (the scenes' own cameras: soundboard's is 960x720). Each context allocates it whole, four samples
# a pixel, whatever size is then rendered: at 1920x1440 that was some 150 MB of graphics memory for each of the
# window, the HUD's inset and the scene's camera. A Renderer of another size is made with sized_renderer() below.
OFF_W, OFF_H = 960, 720


def sized_renderer(m, height, width):
    """A mujoco.Renderer whose context holds an offscreen picture of exactly the size it renders: the model's
    offscreen size is set to it while the context is made, then put back. Smaller than the model's default saves
    the memory; larger (a video at more than OFF_W x OFF_H) is allowed this way without raising it for everything."""
    g = m.vis.global_
    was = g.offwidth, g.offheight
    g.offwidth, g.offheight = width, height
    try:
        return mujoco.Renderer(m, height, width)
    finally:
        g.offwidth, g.offheight = was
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
HEAD_RANGE = None   # head yaw joint range (rad); None: the model's own


def firmware(root):
    """Figures from Beni's own firmware: `root` is its /md partition, extracted (fw/0300/mondo.img).
    etc/md_control/pnc_config_p0.json   joint ranges and motor torque limits, head yaw range, the switch between the
                                         walking and the standing policy
    etc/motion_config.json              the jump height the robot asks for
    etc/onnx/p0/<name>/policy.*         the policies (real_rl_loco is the walking actor md_control runs while its
                                         real_rl section is enabled, as it is in this firmware)"""
    etc = Path(root).expanduser() / "etc"
    pnc = json.load(open(etc / "md_control/pnc_config_p0.json"))
    jm = pnc["joint_motor_config"]
    walk = "real_rl_loco" if pnc["real_rl"]["enabled"] else "rnn_flat"
    pol = lambda n: next(p for p in (etc / "onnx/p0" / n / "policy.onnx", etc / "onnx/p0" / n / "policy.mnn") if p.exists())
    return dict(
        limits={j: (jm[f"joint_{j.lower()}"]["min_position"], jm[f"joint_{j.lower()}"]["max_position"]) for j in ("L1", "R1", "L2", "R2")},
        torque={j: jm[f"joint_{j.lower()}"]["max_output_torque"] for j in ("L1", "R1", "L2", "R2", "LW", "RW")},
        head=(jm["joint_gimy"]["min_position"], jm["joint_gimy"]["max_position"]),
        switch=pnc["standing_mode_switch"],
        jump_height=json.load(open(etc / "motion_config.json"))["jump_height_m"],
        walk=pol(walk), standing=pol("rnn_standing"), root=Path(root).expanduser())


def use_firmware(fw):
    """Put the firmware's figures in place of the open-beni ones (before the model is built)."""
    global JUMP_HEIGHT, HEAD_RANGE
    POLICY_LIMITS.update(fw["limits"])
    for j, t in fw["torque"].items():
        MOTOR[j]["lim"] = t
    # sitting: hips at their lower limit, knees at their upper one
    SIT_Q.update({j: fw["limits"][j][0] + 0.01 for j in ("L1", "R1")})
    SIT_Q.update({j: fw["limits"][j][1] - 0.005 for j in ("L2", "R2")})
    JUMP_HEIGHT, HEAD_RANGE = fw["jump_height"], fw["head"]


class Net:
    """A Beni policy: obs (1, 40) and memory (1, 1, 512) -> 7 actions and the next memory. .onnx through
    onnxruntime (open-beni's `actions`, or the firmware's real_rl actor, whose `action_mean` is its action);
    .mnn, the robot's own format, through MNN."""

    def __init__(self, path, ins=("obs", "h_in"), outs=("actions", "h_out")):
        self.path = Path(path)
        self.ins, self.mnn_outs = ins, outs
        if self.path.suffix == ".mnn":
            import MNN
            self.M, self.it = MNN, MNN.Interpreter(str(self.path))
            self.se = self.it.createSession()
        else:
            so = ort.SessionOptions()
            so.intra_op_num_threads = so.inter_op_num_threads = 1   # a small net: worker threads only spin
            self.s = ort.InferenceSession(str(self.path), so, providers=["CPUExecutionProvider"])
            outs = [o.name for o in self.s.get_outputs()]
            self.outs = ["action_mean" if "action_mean" in outs else "actions", "h_out"]

    def __call__(self, obs, h):
        if self.path.suffix != ".mnn":
            a, h = self.s.run(self.outs, {"obs": obs, "h_in": h})
            return a[0].astype(np.float32), h
        M, it, se = self.M, self.it, self.se
        for k, v in zip(self.ins, (obs, h)):
            t = it.getSessionInput(se, k)
            t.copyFrom(M.Tensor(t.getShape(), M.Halide_Type_Float, np.ascontiguousarray(v, np.float32), M.Tensor_DimensionType_Caffe))
        it.runSession(se)
        out = []
        for k in self.mnn_outs:
            t = it.getSessionOutput(se, k)
            host = M.Tensor(t.getShape(), M.Halide_Type_Float, np.zeros(t.getShape(), np.float32), M.Tensor_DimensionType_Caffe)
            t.copyToHostTensor(host)
            out.append(np.array(host.getData(), np.float32).reshape(t.getShape()))
        return out[0][0], out[1]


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


EYE_LEDS = 14


def _srgb(lin):
    """Linear light (0..1) -> sRGB-encoded value (IEC 61966-2-1)."""
    return 12.92 * lin if lin <= 0.0031308 else 1.055 * lin ** (1 / 2.4) - 0.055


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
                # Rubber tyres: more grip than the model's hard wheel (friction 1) and a softer, springier contact
                # (time constant 0.04 s for 0.02). With the hard wheel the tyres slip as Beni gets up off the
                # floor and it stays on its back: 7 retries over 12 knocks, the worst 10 s; with these none, 1.6 s.
                g.set("friction", f"{TYRE_FRICTION} 0.005 0.0001")
                g.set("solref", f"{TYRE_TIMECONST} 1")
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
    if HEAD_RANGE:
        root.find('.//joint[@name="head_yaw_joint"]').set("range", f"{HEAD_RANGE[0]} {HEAD_RANGE[1]}")
    # fovy 64.4 = 80 deg horizontal at 4:3, the real camera (measured 2026-11-13)
    ET.SubElement(head, "camera", name="head_cam", pos="0.06 0 0.05", xyaxes="0 -1 0 0 0 1", fovy="64.4")
    # Eyes: an RGB LED matrix behind a diffuser in each of the face's two round eye recesses (centres y +-0.0366,
    # z 0.036, radius ~17 mm, floor at x 0.0464, face at 0.0517). Fourteen LEDs, the firmware's frame width
    # (led_*.csv rows: 14 x RRGGBB): 0..6 in the left eye (+y), 7..13 in the right, wired as stock test_led_ctrl maps them (see below). Each LED has its own emissive material (eye_led<i>), coloured at runtime by Sim.set_eyes.
    asset = root.find("asset")
    for i in range(EYE_LEDS):
        ET.SubElement(asset, "material", name=f"eye_led{i}", rgba="0 0 0 1", emission="1", specular="0", shininess="0")
    ET.SubElement(asset, "material", name="eye_diffuser", rgba="1 1 1 0.3", emission="0", specular="0.3", shininess="0.6")
    for e, y in enumerate((0.0366, -0.0366)):
        # Wiring, from stock test_led_ctrl: its eye diagram is a 2-3-2 hex (0 1 / 2 3 4 / 5 6, 3 the centre; right eye
        # 7..13 alike); its table at 0x406d70 puts diagram LED i at chain position [6,5,2,3,4,1,0][i] (individual
        # mode, main @0x401c50). Its CSV sequence mode writes columns to chain positions unmapped, so frames are in chain
        # order: chain position k is drawn at diagram slot SLOT[k] (the table is its own inverse).
        SLOT = [6, 5, 2, 3, 4, 1, 0]
        hexpos = [(-.5, 1), (.5, 1), (-1, 0), (0, 0), (1, 0), (-.5, -1), (.5, -1)]   # diagram slots, seen from in front
        for k in range(7):
            col, row = hexpos[SLOT[k]]
            dy, dz = 0.0095 * col, 0.0082 * row          # facing the robot, its left (+y) is the viewer's right
            ET.SubElement(head, "geom", name=f"eye_led{e * 7 + k}", type="cylinder", size="0.0042 0.0004",
                          pos=f"0.0472 {y + dy:.4f} {0.036 + dz:.4f}", zaxis="1 0 0", material=f"eye_led{e * 7 + k}",
                          contype="0", conaffinity="0", group="1", density="0")
        ET.SubElement(head, "geom", name=f"eye_diffuser{e}", type="cylinder", size="0.0172 0.0006",
                      pos=f"0.0500 {y:.4f} 0.036", zaxis="1 0 0", material="eye_diffuser",
                      contype="0", conaffinity="0", group="1", density="0")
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
        self.fw = firmware(a.beni_firmware) if getattr(a, "beni_firmware", None) else None
        if self.fw:
            use_firmware(self.fw)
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
        if a.policy:
            pol = Path(a.policy).expanduser()
        elif self.fw:
            pol = self.fw["walk"]
        else:
            pol = Path(a.open_beni).expanduser() / "assets/models/policy.onnx"
        self.head_override = True
        self.sit = False          # True: Beni's sitting / disabled state (no policy, legs folded)
        self._sat = False
        self._unfold = False
        self.head = HeadModel()   # ch2 -> head yaw target (rate)
        self.lean = {}            # joint -> radians its standing pose is moved by (a body pose held by the legs)
        self.walk = Net(pol)
        # the policy's standing height command, 0.11 m: the firmware's own stand_height_m and the height_m of its
        # QA stand, moves and flips (md_function_v2_game_config.json, qa_config.json), and open-beni's training.
        # (0.16 m, used here before, is nearly the legs' full reach of 0.183 m.)
        self.stand_height = .11
        # The firmware's standing policy takes over at rest, as md_control switches (standing_mode_switch)
        self.stand = Net(self.fw["standing"]) if self.fw and self.fw["switch"]["enabled"] else None
        self.base_body = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        self.recover_net = Net(self.fw["root"] / "etc/onnx/p0/rnn_recover/policy.mnn") if self.fw else None
        # md_control's gate between the walking and the recover policy (etc/onnx/p0/moe): see Sim.gate_step
        moe = self.fw["root"] / "etc/onnx/p0/moe" if self.fw else None
        self.gate_net = Net(moe / "gate.mnn", ("obs", "h_gate_in"), ("gate_weights", "h_gate_out")) if moe and (moe / "gate.mnn").exists() else None
        self.gate_cfg = json.load(open(moe / "policy_property.json")) if self.gate_net else None
        self.wheel_geoms = {mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, n + "_collision") for n in ("LW", "RW")}
        self.reset()

    def set_eyes(self, colors):
        """The eyes' LEDs: colors is a list of up to EYE_LEDS (r, g, b) 0..255 (the firmware's frame order)."""
        m = self.m
        for i, c in enumerate(colors[:EYE_LEDS]):
            mid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_MATERIAL, f"eye_led{i}")
            # The frame's values are LED drive (PWM duty): light output is linear in them. The renderer's colours are
            # sRGB-encoded, so the drive level is encoded, as a camera sees the LED.
            m.mat_rgba[mid, :3] = [_srgb(v / 255.) for v in c]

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
        self.pose = (0., 0., self.stand_height)
        self.last = np.zeros(7, np.float32)
        self.delay = [np.zeros(7, np.float32) for _ in range(DELAY_SUBSTEPS)]
        self.vx = self.wz = 0.
        self.net, self.still = self.walk, 0.   # policy in use; seconds the sticks have been at rest
        self.rest = None          # (x, y, heading) where Beni came to rest, held while the sticks are at rest
        self.jump_frame, self.jump_hold, self.jump_age = -1, None, 0
        self.jump_h = JUMP_HEIGHT
        self.pose_goal = None     # a motion's body pose (pitch, roll, height); None: standing
        self.flip_state = None    # (net, phase frames, height, frame, memory) while a flip policy runs
        self.flip_cool = 0        # frames left of the flip cooldown, in which a fall is not detected
        self.recover = None       # Recovery state while the recover policy runs
        self.shove = None         # [frames left, torque] of a knock
        self.tilted = 0           # frames the body has been over FALL_TILT
        self.gate = dict(h=np.zeros((1, 1, 512), np.float32), ema=0., raw=0., n=0, thr=None)   # see gate_step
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
        o[28:31] = self.pose   # the policy's body pose command: pitch, roll (rad), height (m)
        o[31:33] = (gimbal_yaw, 1.)
        o[33:36] = s[self.sens["head_imu_gyro"]:self.sens["head_imu_gyro"] + 3]
        if self.jump_frame >= 0:
            o[36:40] = (1., self.jump_frame / 40, self.jump_h, 0.)
        return o

    def jump(self, height=None):
        self.jump_frame, self.jump_age = 0, 0
        self.jump_h = height or JUMP_HEIGHT
        self.jump_hold = self.vx

    # The firmware's flip policies (etc/onnx/p0/jump_*): same inputs as the walking one; obs[36:40] is
    # (1, frame / phase, height, 0) for `phase` frames. Phase and height from their policy_property.json where it
    # has them (left 104 / 0.45 m, right 133 / 0.35 m); front and back have none and take the left one's.
    # Each starts from a cleared memory; in the sim all four turn a full turn and land upright.
    # In the sim they turn over and land from a 0.11 m stance with 0.11 m as their pose input, and fail from the
    # flip motions' 8 cm crouch: a flip motion's wind-up is held at FLIP_HEIGHT or above (beni_motion.Player).
    FLIPS = {1: "jump_front", 2: "jump_back", 3: "jump_left", 4: "jump_right_big_wheel"}

    def flip(self, kind):
        if not self.fw or kind not in self.FLIPS or self.flip_state or self.sit:
            return False
        d = self.fw["root"] / "etc/onnx/p0" / self.FLIPS[kind]
        prop = d / "policy_property.json"
        p = json.loads(prop.read_text()) if prop.exists() else {}
        if not hasattr(self, "_flip_nets"):
            self._flip_nets = {}
        if kind not in self._flip_nets:
            self._flip_nets[kind] = Net(d / "policy.mnn")
        self.flip_state = [self._flip_nets[kind], p.get("jump_phase", 104), p.get("jump_height", .45), 0,
                           np.zeros((1, 1, 512), np.float32)]
        print(f"flip {self.FLIPS[kind]}", flush=True)
        return True

    def flipping(self):
        return self.flip_state is not None

    def recovering(self):
        return self.recover is not None

    def knock(self, direction=None):
        """Tip Beni over as a hand would: a KNOCK Nm twist on the body about a level axis, backwards, forwards or
        to a side of where it faces (random when not given), let go once the body is KNOCK_TILT over or after 1 s.
        Beni goes down where it stands: body under 1.5 m/s, no higher than standing, within 0.3 m. (A 25 Nm twist
        for 0.06 s, the first version, spun the 1.7 kg robot to 140-300 rad/s and threw it up to 2.7 m.)"""
        import random
        k = (direction if direction is not None else random.randrange(4)) % 4
        self.shove = [int(1. / DT), (math.pi / 2, -math.pi / 2, math.pi, 0.)[k]]
        print(f"knocked over ({('backwards', 'forwards', 'to the right', 'to the left')[k]})", flush=True)

    # md_control's recovery: its recover detector calls a sustained tilt a fall ("Fallen detected: pitch roll"),
    # unless a flip is under way or just over ("Recovery suppressed (flip cooldown)"); its FSM then runs the
    # rnn_recover policy, retries after a stall or a timeout ("stall during overtilt recovery, entering retry",
    # "timeout, entering retry"), and hands back to locomotion once the body is upright ("success! switching to
    # Locomotion"). The policy takes the walking policy's inputs without the head's (gimbal and head gyro): 35.
    # The switch to the recover policy and back is md_control's gate (gate_step); the detector below is what is left
    # for a firmware without the gate. Its figures are inside md_control, not in its config; the ones here
    # were set in this sim: a fall is 45 degrees of tilt for half a second; a try is given 4 s and is a stall
    # after 1.5 s without getting more upright; upright for half a second is success. Tries alternate the pose
    # height input between 0.16 and 0 m: on its back the sim's Beni gets up with one or the other. A retry starts
    # with the leg motors driven to the standing pose for RECOVER_RESET_S (md_control resets the motors before a
    # recovery): a failed try can leave the thighs swung back under the body, where the policy stays stuck.
    def support(self):
        """Force (N) the floor carries through the two wheels."""
        d, f, tot = self.d, np.zeros(6), 0.
        for i in range(d.ncon):
            c = d.contact[i]
            if c.geom1 in self.wheel_geoms or c.geom2 in self.wheel_geoms:
                mujoco.mj_contactForce(self.m, d, i, f)
                tot += f[0]
        return tot

    def gate_step(self, o):
        """md_control's gate (etc/onnx/p0/moe/gate.mnn, figures in its policy_property.json), every policy step:
        from the walking policy's inputs it gives the weight of the recover policy, 0 standing, 1 fallen (about
        0.5 already at 20 degrees of tilt). The weight is smoothed (alpha between ema_alpha_min and ema_alpha_max,
        larger the surer the gate is). The recover policy takes over once the smoothed weight has stayed over
        enter_recover_threshold for 20 frames, down to 5 as it nears enter_switch_full_confidence_threshold; while
        the body is within pitch_error_deg / roll_error_deg of its commanded pose and the wheels carry more than
        low_support_force_n, the threshold is pose_threshold for enter_confirm_frames instead. The walking policy
        takes over again after exit_switch_debounce_frames under the threshold. Returns True on a switch."""
        g, c = self.gate, self.gate_cfg
        w, g["h"] = self.gate_net(o[None], g["h"])
        g["raw"] = raw = float(min(1., max(0., w[1])))
        g["ema"] += (c["ema_alpha_min"] + (c["ema_alpha_max"] - c["ema_alpha_min"]) * abs(2 * raw - 1)) * (raw - g["ema"])
        thr, need = c["enter_recover_threshold"], None
        st = c["moe_state_threshold"]
        if st["enabled"] and not self.recover:
            qw, qx, qy, qz = self.d.qpos[3:7]
            pitch = math.asin(max(-1., min(1., 2 * (qw * qy - qz * qx))))
            roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
            if (abs(math.degrees(pitch - self.pose[0])) <= st["pitch_error_deg"] and abs(math.degrees(roll - self.pose[1])) <= st["roll_error_deg"]
                    and self.support() > st["low_support_force_n"]):
                thr, need = st["pose_threshold"], st["enter_confirm_frames"]
        if thr != g["thr"]:
            g["thr"], g["n"] = thr, 0
        if self.recover:
            g["n"] = g["n"] + 1 if g["ema"] < thr else 0
            return g["n"] >= c["exit_switch_debounce_frames"]
        if need is None:
            k = min(1., max(0., (g["ema"] - thr) / (c["enter_switch_full_confidence_threshold"] - thr)))
            need = c["enter_switch_debounce_frames"] + k * (c["enter_switch_debounce_min_frames"] - c["enter_switch_debounce_frames"])
        g["n"] = g["n"] + 1 if g["ema"] > thr else 0
        return g["n"] >= need

    def recovered(self):
        self.recover = None
        self.h = np.zeros((1, 1, 512), np.float32)
        self.net, self.still, self.rest = self.walk, 0., None
        self.pose = (0., 0., self.stand_height)

    def fell(self):
        self.recover = dict(net=self.recover_net, h=np.zeros((1, 1, 512), np.float32), tries=0, frame=0, best=-1., still=0, upright=0, reset=0)
        self.h = np.zeros((1, 1, 512), np.float32)
        self.flip_state = None
        self.jump_frame, self.jump_hold = -1, None
        print("fallen: recover", flush=True)

    def recover_step(self, gimbal_yaw):
        r = self.recover
        up = 1 - 2 * (self.d.qpos[4] ** 2 + self.d.qpos[5] ** 2)
        if r["reset"]:
            r["reset"] -= 1
            if self.gate_net:
                self.gate_step(self.obs(gimbal_yaw))
            return None                      # the leg motors are driven to the standing pose (see step)
        o = self.obs(gimbal_yaw)
        o0 = o.copy()
        o[6:9] = 0.
        o[28:31] = (0., 0., RECOVER_HEIGHTS[r["tries"] % len(RECOVER_HEIGHTS)])
        act, r["h"] = r["net"](np.concatenate([o[0:31], o[36:40]])[None], r["h"])
        r["frame"] += 1
        if up > r["best"] + .02:
            r["best"], r["still"] = up, 0
        else:
            r["still"] += 1
        r["upright"] = r["upright"] + 1 if up > RECOVER_UP else 0
        if self.gate_net:
            if self.gate_step(o0):
                print(f"gate: walking again after {r['tries'] + 1} tries (w {self.gate['ema']:.2f})", flush=True)
                self.gate["n"] = 0
                self.recovered()
                return act
        elif r["upright"] >= 50:
            print(f"recovered after {r['tries'] + 1} tries", flush=True)
            self.recovered()
            return act
        if r["still"] >= 150 or r["frame"] >= 400:
            r.update(h=np.zeros((1, 1, 512), np.float32), tries=r["tries"] + 1, frame=0, best=-1., still=0, reset=int(RECOVER_RESET_S / (DT * DECIMATION)))
            print(f"recover: retry {r['tries']}", flush=True)
        return act

    def step(self, vx_cmd, wz_cmd, gimbal_yaw):
        d = self.d
        if self.jump_hold is not None:
            vx_cmd, wz_cmd = self.jump_hold, 0.
        if self.flip_state or self.recover:
            vx_cmd, wz_cmd = 0., 0.
        if self.flip_cool:
            self.flip_cool -= 1
        if not (self.sit or self._unfold or self.flip_state or self.flip_cool or self.recover) and self.recover_net:
            self.tilted = self.tilted + 1 if 1 - 2 * (d.qpos[4] ** 2 + d.qpos[5] ** 2) < FALL_TILT else 0
            if self.gate_net and self.gate_step(self.obs(gimbal_yaw or 0.)):
                print(f"gate: recover (w {self.gate['ema']:.2f})", flush=True)
                self.gate["n"] = self.tilted = 0
                self.fell()
            elif self.tilted >= 50:
                self.tilted = 0
                self.fell()
        if self.stand:
            self.pick_net(abs(vx_cmd) < 1e-3 and abs(wz_cmd) < 1e-3)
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
        # the body pose command follows a motion's pose (or comes back to standing) at a limited rate
        goal = self.pose_goal or (0., 0., self.stand_height)
        self.pose = tuple(p + max(-r, min(r, g - p)) for p, g, r in zip(self.pose, goal, (.03, .03, .004)))
        reset_legs = False
        if self.recover and not (self.sit or self._unfold):
            act = self.recover_step(gimbal_yaw or 0.)
            if act is None:
                act, reset_legs = np.zeros(len(ACTION_JOINTS), np.float32), True
        elif self.flip_state and not (self.sit or self._unfold):
            net, phase, fh, f, fm = self.flip_state
            o = self.obs(gimbal_yaw or 0.)
            o[28:31] = (0., 0., FLIP_HEIGHT)
            o[36:40] = (1., f / phase, fh, 0.) if f < phase else 0.
            act, self.flip_state[4] = net(o[None], fm)
            self.flip_state[3] += 1
            if self.flip_state[3] >= phase + 100:     # a second after the flip the walking policy takes over again
                self.flip_state = None
                self.flip_cool = 100
                self.h = np.zeros((1, 1, 512), np.float32)
                self.net = self.walk
        elif self.sit or self._unfold:
            # sitting is Beni's disabled state: no policy (the legs are driven to the pose below)
            act = np.zeros(len(ACTION_JOINTS), np.float32)
        else:
            act, self.h = self.net(self.obs(gimbal_yaw or 0.)[None], self.h)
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
                if (self.sit or self._unfold or reset_legs) and n in SIT_Q:
                    # sit / stand-up / recovery reset: the leg motors are driven in rotation, turning at LEG_SPEED toward the pose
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
            if self.shove:
                R = d.xmat[self.base_body].reshape(3, 3)
                ang = math.atan2(R[1, 0], R[0, 0]) + self.shove[1]
                d.xfrc_applied[self.base_body, 3:6] = (KNOCK * math.cos(ang), KNOCK * math.sin(ang), 0.)
                self.shove[0] -= 1
                if self.shove[0] <= 0 or 1 - 2 * (d.qpos[4] ** 2 + d.qpos[5] ** 2) < KNOCK_TILT:
                    self.shove = None
                    d.xfrc_applied[self.base_body] = 0.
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
        if not np.all(np.isfinite(d.qpos)) or d.qpos[2] < -1 or d.warning.number.any():
            # MuJoCo's own warnings (QACC not finite or huge, contact overflow) are a blow-up under way: reset
            # before it shows as flying parts
            print("sim diverged (" + ", ".join(mujoco.mjtWarning(i).name for i in np.flatnonzero(d.warning.number)) + "); reset", flush=True)
            d.warning.number[:] = 0
            self.reset()

    def pick_net(self, at_rest):
        """Walking or standing policy, as md_control picks (standing_mode_switch): the standing one once the sticks
        are at rest and the body has slowed under vel_enter_threshold for enter_delay_s, or, still moving under
        force_vel_gate, after a delay between force_delay_min_s and force_delay_max_s that grows with the speed;
        the walking one as soon as a stick moves. The memory is carried across."""
        sw = self.fw["switch"]
        if not at_rest:
            self.net, self.still = self.walk, 0.
            return
        self.still += self.m.opt.timestep * DECIMATION
        v = float(np.hypot(self.d.qvel[0], self.d.qvel[1]))
        force = sw["force_delay_min_s"] + (sw["force_delay_max_s"] - sw["force_delay_min_s"]) * min(1., v / sw["force_vel_gate"])
        if (v < sw["vel_enter_threshold"] and self.still >= sw["enter_delay_s"]) or (v < sw["force_vel_gate"] and self.still >= force):
            self.net = self.stand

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
    ap.add_argument("--policy", help="policy file (.onnx, or the robot's .mnn) in place of open-beni's or the firmware's walking one")
    ap.add_argument("--beni-firmware", help="Beni's own firmware, its /md partition extracted (fw/0300/mondo_fs): its policies and joint, motor, head and jump figures")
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
    renderer = None if a.no_video else sized_renderer(sim.m, a.height, a.width)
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
