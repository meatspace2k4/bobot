#!/usr/bin/env python3
"""Simulated Beni behind the soundboard: the MuJoCo bench Beni (tools/sim/beni_sim.py, open-beni policy)
in a room with a person, answering the same HTTP calls the server makes to beni-daemon.

  ../.venv-sim/bin/python sim/sim_robot.py --open-beni ../third_party/open-beni --port 8767
  ... --room maps/real.json     the room is the real one, built from the map the real Beni's camera made

What is simulated and how:
  motion    /api/joystick/intent sticks -> the bench sim's velocity commands (its --vx-max / --wz-max scales)
  posture   /api/stand -> the sim's sit / stand (leg motors, then the policy)
  picture   the head camera, rendered at the field of view in mapper/camera.json, as /api/video/stream
  pose      /api/odom is the sim's true position and heading (no odometry error is modelled)
  pose      the pitch intent is carried out by the Beni model's legs: the hips take the pose at which Beni
            balances with the camera at that pitch (worked out from the model, see Robot.tilts). The policy
            does not follow its own pose commands (see POSE_GESTURES), so the gestures that are a pose
            command on the robot (nod, tilt_curious, crouch_shy) are refused
  gestures  shake_head and happy_wiggle: the daemon's curves on the head yaw joint and the turn command
  tilt      gimbal_imu euler in /api/state is the camera's true roll and pitch
  people    /api/vision/targets is the person's outline projected into the picture when a ray from the
            camera reaches them; Spotlight turns the head to them; horizontal_dis is the true distance
  obstacle  obstacle_cm is a ray along the body heading
  speaker   audio frames are counted (data.audio.frames_sent), not played
"""
import argparse, json, math, os, subprocess, sys, threading, time
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent / "tools" / "sim"))
import mujoco
import numpy as np
import beni_sim
from beni_sim import Sim, DT, DECIMATION

HFOV = math.radians(json.loads((HERE.parent / "mapper" / "camera.json").read_text())["hfov_deg"])
W, H, FPS = 960, 720, 10
TILT_MAX = math.radians(45)   # camera pitch at the pitch channel's end (the bench sim's --tilt-max)
# The policies in open-beni and BENI_PARKOUR are given the pose command but were trained with no reward for
# following it: a full +-0.1 rad pitch or roll command, or 0.10 / 0.12 m height, moves the body by under
# 0.5 degrees and 2 mm. So the gestures that are a pose command on the robot cannot be played here.
POSE_GESTURES = {"nod": "body pitch", "tilt_curious": "body roll", "crouch_shy": "body height"}
PERSON = (4.2, -1.8)  # where the person stands, metres
PERSON_SIZE = (0.25, 0.15, 1.70)   # half width, half depth, height: the outline the detector reports
RAYS = 45              # rays across the picture for reading() (one per 2 degrees)
ROOM_OF = {"kitchen": "kitchen", "sofa": "living_room", "table": "dining_room"}   # the sim's furniture -> Jev's kind of room
# the sim's things -> Jev's kinds of thing ahead (src/jev.js AHEAD); walls and the partition are "wall"
AHEAD_OF = {"person": "person", "sofa": "seating", "table": "table", "shelf": "cabinet", "kitchen_fridge": "appliance", "kitchen_cooker": "appliance",
            "kitchen_oven": "appliance", "kitchen_knob": "appliance", "kitchen_bin": "box", "kitchen": "cabinet"}
ROOM_NAMES = ("kitchen", "living_room", "bedroom", "bathroom", "dining_room", "office", "hallway")   # src/jev.js ROOMS


def rug_png():
    """A patterned rug as a picture file (MuJoCo's built-in textures are a checker, a gradient or flat)."""
    import tempfile, cv2
    rng = np.random.default_rng(7)
    img = np.empty((512, 768, 3), np.uint8)
    img[:] = (38, 44, 120)
    for _ in range(260):                      # motifs: small diamonds and bars in a few colours
        x, y = int(rng.integers(20, 748)), int(rng.integers(20, 492))
        col = [(200, 190, 170), (30, 30, 60), (60, 110, 170), (40, 90, 60)][int(rng.integers(4))]
        if rng.random() < 0.5:
            s = int(rng.integers(5, 14))
            cv2.fillConvexPoly(img, np.array([[x, y - s], [x + s, y], [x, y + s], [x - s, y]]), col)
        else:
            cv2.rectangle(img, (x, y), (x + int(rng.integers(8, 30)), y + 3), col, -1)
    cv2.rectangle(img, (8, 8), (759, 503), (200, 190, 170), 4)
    img = cv2.add(img, rng.integers(0, 18, img.shape, dtype=np.uint8))
    path = os.path.join(tempfile.gettempdir(), "beni_sim_rug.png")
    cv2.imwrite(path, img)
    return path


def room(xml, plan, seated=False, clutter=False):
    """The bench scene plus a room. With `plan` (a map file the mapper saved from the real Beni's camera): the real
    room, one box per run of occupied map cells, as tall as the map records things (its `top`). Without: an
    invented room, with walls, a partition that hides the person from the start, furniture, a person (standing,
    or `seated` on a chair). `clutter`: a rug, and things standing and lying about the floor."""
    root = ET.fromstring(xml)
    wb = root.find("worldbody")
    root.find('.//material[@name="grid"]').set("reflectance", "0")   # a matt floor: no mirror image of the room in it
    box = lambda name, pos, size, rgba: ET.SubElement(wb, "geom", name=name, type="box", pos=pos, size=size, rgba=rgba)
    wall = ".85 .82 .76 1"
    if plan:
        beni_sim.room_from_map(wb, plan)
        return ET.tostring(root, encoding="unicode")
    box("wall_n", "2 3.05 1.2", "3.6 .05 1.2", wall)
    box("wall_s", "2 -3.05 1.2", "3.6 .05 1.2", wall)
    box("wall_w", "-1.55 0 1.2", ".05 3 1.2", wall)
    box("wall_e", "5.55 0 1.2", ".05 3 1.2", wall)
    box("partition", "2.5 -1.5 1.2", ".05 1.5 1.2", ".70 .74 .78 1")
    box("sofa_seat", "0.8 2.45 .22", ".9 .45 .22", ".30 .42 .55 1")
    box("sofa_back", "0.8 2.85 .55", ".9 .08 .33", ".26 .37 .50 1")
    box("table_top", "0.3 -2.2 .72", ".6 .4 .02", ".55 .40 .28 1")
    for i, (dx, dy) in enumerate(((-.55, -.35), (.55, -.35), (-.55, .35), (.55, .35))):
        box(f"table_leg{i}", f"{0.3 + dx} {-2.2 + dy} .35", ".025 .025 .35", ".45 .32 .22 1")
    box("shelf", "5.2 1.8 .9", ".25 .6 .9", ".50 .38 .30 1")
    # the kitchen: behind the partition, along the south wall, with a fridge on the east wall
    white, steel, dark, glass = ".93 .93 .90 1", ".72 .74 .77 1", ".16 .16 .18 1", ".04 .05 .08 1"
    box("kitchen_counter", "4.5 -2.72 .45", ".95 .28 .45", white)
    box("kitchen_worktop", "4.2 -2.72 .92", "1.27 .31 .02", ".30 .24 .18 1")
    box("kitchen_plinth", "4.5 -2.437 .05", ".95 .004 .05", dark)
    box("kitchen_drawer_line", "4.5 -2.438 .74", ".95 .003 .004", dark)
    for i in range(5):                                   # four base units: the gaps between their doors
        box(f"kitchen_gap{i}", f"{3.55 + .475 * i} -2.438 .50", ".004 .003 .40", dark)
    for i in range(4):                                   # a bar handle on each door and each drawer
        box(f"kitchen_door_handle{i}", f"{3.7875 + .475 * i} -2.428 .66", ".09 .012 .008", steel)
        box(f"kitchen_drawer_handle{i}", f"{3.7875 + .475 * i} -2.428 .82", ".09 .012 .008", steel)
    box("kitchen_cooker", "3.25 -2.71 .45", ".30 .29 .45", steel)
    box("kitchen_oven_door", "3.25 -2.418 .36", ".25 .003 .22", glass)
    box("kitchen_oven_handle", "3.25 -2.405 .63", ".24 .012 .010", steel)
    box("kitchen_cooker_panel", "3.25 -2.418 .80", ".28 .003 .06", dark)
    for i in range(4):
        box(f"kitchen_knob{i}", f"{3.07 + .12 * i} -2.408 .80", ".02 .008 .02", steel)
    box("kitchen_hob", "3.25 -2.71 .945", ".28 .27 .005", glass)
    box("kitchen_pan", "3.15 -2.66 1.00", ".09 .09 .05", ".60 .12 .10 1")
    box("kitchen_tiles", "4.2 -2.996 1.19", "1.27 .004 .25", ".78 .88 .90 1")
    box("kitchen_sink_tap", "4.75 -2.86 1.06", ".012 .012 .12", steel)
    box("kitchen_sink_spout", "4.75 -2.78 1.17", ".012 .08 .012", steel)
    box("kitchen_sink", "4.75 -2.66 .943", ".25 .18 .003", steel)
    box("kitchen_microwave", "5.15 -2.78 1.08", ".24 .17 .14", dark)
    box("kitchen_microwave_door", "5.10 -2.608 1.08", ".16 .003 .11", glass)
    box("kitchen_kettle", "3.85 -2.78 1.03", ".06 .06 .09", steel)
    box("kitchen_cupboards", "4.2 -2.86 1.75", "1.27 .14 .30", white)
    for i in range(6):
        box(f"kitchen_cupboard_gap{i}", f"{2.93 + .508 * i} -2.718 1.75", ".004 .003 .30", dark)
    for i in range(5):
        box(f"kitchen_cupboard_handle{i}", f"{3.184 + .508 * i} -2.708 1.50", ".008 .012 .05", steel)
    box("kitchen_fridge", "5.22 -1.1 .9", ".28 .30 .9", steel)
    box("kitchen_fridge_split", "4.938 -1.1 1.15", ".003 .30 .005", dark)
    box("kitchen_fridge_handle_low", "4.925 -0.85 .80", ".012 .010 .22", dark)
    box("kitchen_fridge_handle_top", "4.925 -0.85 1.45", ".012 .010 .18", dark)
    box("kitchen_bin", "4.75 -0.55 .30", ".16 .16 .30", ".20 .45 .30 1")
    box("kitchen_bin_lid", "4.75 -0.55 .61", ".17 .17 .012", dark)
    if clutter:
        asset = root.find("asset")
        ET.SubElement(asset, "texture", name="rug", type="2d", file=rug_png())
        ET.SubElement(asset, "material", name="rug", texture="rug")
        ET.SubElement(wb, "geom", name="rug", type="box", pos="1.2 0.3 .002", size="1.2 .8 .002", material="rug", contype="0", conaffinity="0")
        wood, black = ".72 .55 .34 1", ".08 .08 .09 1"
        # a guitar on a stand
        box("clutter_guitar_body", "1.7 1.25 .28", ".05 .17 .22", wood)
        box("clutter_guitar_neck", "1.7 1.25 .82", ".015 .03 .33", ".35 .22 .12 1")
        box("clutter_guitar_stand", "1.7 1.25 .03", ".16 .16 .03", black)
        # a floor lamp, a spool used as a table, a cardboard box, shoes, a cable lying across the floor
        box("clutter_lamp_base", "3.3 1.3 .015", ".14 .14 .015", black)
        box("clutter_lamp_pole", "3.3 1.3 .75", ".012 .012 .75", black)
        box("clutter_lamp_shade", "3.3 1.3 1.6", ".16 .16 .12", ".95 .90 .70 1")
        ET.SubElement(wb, "geom", name="clutter_spool", type="cylinder", pos="3.7 -0.7 .33", size=".28 .33", rgba=".62 .50 .36 1")
        box("clutter_box", "0.7 1.4 .16", ".20 .15 .16", ".70 .58 .40 1")
        box("clutter_shoe0", "1.0 -0.9 .04", ".13 .05 .04", ".85 .85 .82 1")
        box("clutter_shoe1", "1.12 -1.05 .04", ".13 .05 .04", ".85 .85 .82 1")
        box("clutter_cable", "0.4 0.75 .008", ".5 .008 .008", black)
    p = ET.SubElement(wb, "body", name="person", pos=f"{PERSON[0]} {PERSON[1]} 0")
    part = lambda **kw: ET.SubElement(p, "geom", **kw)
    if seated:
        # on a chair, facing -x: thighs level, lower legs down in front, the body upright against the chair back
        for s in (-1, 1):
            part(type="capsule", fromto=f"-.38 {s * .09} .08 -.38 {s * .09} .46", size=".06", rgba=".20 .24 .38 1")
            part(type="capsule", fromto=f"-.38 {s * .09} .50 .02 {s * .09} .50", size=".07", rgba=".20 .24 .38 1")
            part(type="capsule", fromto=f"0 {s * .22} .62 -.22 {s * .20} .60", size=".045", rgba=".75 .28 .25 1")
            part(type="box", pos=f"-.44 {s * .09} .04", size=".12 .05 .04", rgba=".15 .15 .15 1")
        part(type="capsule", fromto="0 0 .62 0 0 1.00", size=".15", rgba=".78 .30 .27 1")
        part(type="sphere", pos="0 0 1.21", size=".11", rgba=".86 .68 .56 1")
        chair = ".30 .22 .16 1"
        part(name="chair_seat", type="box", pos=".02 0 .40", size=".22 .22 .02", rgba=chair)
        part(name="chair_back", type="box", pos=".22 0 .72", size=".02 .22 .32", rgba=chair)
        for i, (dx, dy) in enumerate(((-.18, -.2), (-.18, .2), (.22, -.2), (.22, .2))):
            part(name=f"chair_leg{i}", type="box", pos=f"{.02 + dx} {dy} .19", size=".02 .02 .19", rgba=chair)
    else:
        for s in (-1, 1):
            part(type="capsule", fromto=f"0 {s * .09} .08 0 {s * .09} .85", size=".07", rgba=".20 .24 .38 1")
            part(type="capsule", fromto=f"0 {s * .22} .85 0 {s * .20} 1.38", size=".045", rgba=".75 .28 .25 1")
            part(type="box", pos=f".04 {s * .09} .04", size=".12 .05 .04", rgba=".15 .15 .15 1")
        part(type="capsule", fromto="0 0 .92 0 0 1.38", size=".15", rgba=".78 .30 .27 1")
        part(type="sphere", pos="0 0 1.58", size=".11", rgba=".86 .68 .56 1")
    return ET.tostring(root, encoding="unicode")


class Robot:
    def __init__(self, a):
        build = beni_sim.build_xml
        beni_sim.build_xml = lambda root_dir, plan=None: room(build(root_dir), a.room, seated=a.seated, clutter=a.clutter)
        self.person_h = 1.33 if a.seated else PERSON_SIZE[2]   # the top of the person's head
        self.sim = Sim(a)
        self.a = a
        m = self.sim.m
        m.cam_fovy[self.sim.cam] = math.degrees(2 * math.atan(math.tan(HFOV / 2) * H / W))
        self.person_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "person")
        self.head_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "head")
        self.base_body = m.body_rootid[self.head_body]
        self.sim.reset(sitting=True)
        self.lock = threading.Lock()
        self.intent = dict(forward=0.0, turn=0.0, gimbal_yaw=0.0, pitch=0.0, t=0.0)
        self.sub_mode = 0
        self.track_id = None
        self.audio_frames = 0
        self.touched = set()   # everything Beni has bumped into since the sim started
        self.seen = [("", math.inf)] * RAYS   # reading() of the latest step
        self.gesture = None    # {kind, t, dur}: the gesture being played
        self.pose = (0.0, 0.0, 0.11)   # body pitch, roll (rad) and height (m) asked of the policy
        # Camera pitch is carried out by the legs. From the Beni model: with the hips moved by dq, Beni balances
        # where its centre of mass is over the wheel axle, and that is a body pitch (and so a camera pitch)
        # for every dq. tilts: rows of (camera pitch, dq, body pitch), by camera pitch.
        d = mujoco.MjData(m)
        jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
        rows = []
        for dq in np.linspace(-1.0, 1.0, 201):
            mujoco.mj_resetData(m, d)
            d.qpos[3:7] = (1, 0, 0, 0)
            for n, v in beni_sim.DEFAULT_Q.items():
                d.qpos[self.sim.jq[n]] = v + (dq if n in ("L1", "R1") else 0.0)
            mujoco.mj_forward(m, d)
            v = d.subtree_com[self.base_body] - (d.xanchor[jid("LW")] + d.xanchor[jid("RW")]) / 2
            phi = -math.atan2(v[0], v[2])                    # the body pitch that puts the centre of mass over the axle
            f = -d.cam_xmat[self.sim.cam].reshape(3, 3)[:, 2]
            rows.append((math.asin(-f[0] * math.sin(phi) + f[2] * math.cos(phi)), dq, phi))
        self.tilts = np.array(sorted(rows))
        self.level = self.tilts[np.argmin(np.abs(self.tilts[:, 1]))]   # the standing pose: (camera pitch, 0, body pitch)
        self.lean = 0.0                # the body pitch the legs are holding, relative to the standing pose
        obs = self.sim.obs
        def with_pose(gimbal_yaw):
            o = obs(gimbal_yaw)
            o[28:31] = self.pose   # the policy's pose command; the bench sim leaves it at level, 0.11 m
            # The policy balances about the pose the legs are holding: it is shown the hips relative to that
            # pose, and gravity relative to that pose's body pitch.
            o[9:11] -= self.sim.lean.get("L1", 0.0)
            c, s = math.cos(self.lean), math.sin(self.lean)
            o[3], o[5] = o[3] * c + o[5] * s, o[5] * c - o[3] * s
            return o
        self.sim.obs = with_pose
        self.sfx_played = 0
        self.call_open = False
        self.snap = None
        self.jpeg = None
        self.jpeg_seq = 0
        self.jpeg_cv = threading.Condition()

    # ---- geometry ----
    def yaw(self):
        w, x, y, z = self.sim.d.qpos[3:7]
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def camera(self):
        d = self.sim.d
        R = d.cam_xmat[self.sim.cam].reshape(3, 3)
        return d.cam_xpos[self.sim.cam].copy(), R[:, 0].copy(), R[:, 1].copy(), -R[:, 2].copy()   # pos, right, up, forward

    def ray(self, start, to, exclude):
        """First thing a ray from `start` toward `to` reaches: (body id, distance) or (None, None)."""
        vec = np.asarray(to, float) - start
        n = np.linalg.norm(vec)
        gid = np.array([-1], np.int32)
        dist = mujoco.mj_ray(self.sim.m, self.sim.d, start, vec / n, None, 1, exclude, gid)
        return (int(self.sim.m.geom_bodyid[gid[0]]), dist) if gid[0] >= 0 else (None, None)

    def person_target(self):
        """The person's outline in the picture, when a ray from the camera reaches them."""
        if self.person_body < 0:
            return None   # the real room's map has no person in it
        pos, right, up, fwd = self.camera()
        px, py = PERSON
        seen = any(self.ray(pos, (px, py, z), self.head_body)[0] == self.person_body for z in (0.3, 0.6 * self.person_h, 0.92 * self.person_h))
        if not seen:
            return None
        hw, hd, hh = PERSON_SIZE[0], PERSON_SIZE[1], self.person_h
        f = 0.5 / math.tan(HFOV / 2)
        xs, ys = [], []
        for cx in (-hd, hd):
            for cy in (-hw, hw):
                for cz in (0.0, hh):
                    v = np.array([px + cx, py + cy, cz]) - pos
                    zf = v @ fwd
                    if zf <= 0.05:
                        return None   # partly behind the camera: no outline
                    xs.append(0.5 + (v @ right) / zf * f)
                    ys.append(0.5 - (v @ up) / zf * f * W / H)
        x0, x1, y0, y1 = max(0, min(xs)), min(1, max(xs)), max(0, min(ys)), min(1, max(ys))
        if x1 <= x0 or y1 <= y0:
            return None
        return {"id": 1, "center_pos_x": (x0 + x1) / 2, "center_pos_y": (y0 + y1) / 2,
                "width": round((x1 - x0) * W), "height": round((y1 - y0) * H),
                "target_state": 1 if self.track_id == 1 else 0}

    def reading(self):
        """What the picture shows, for the questions the server asks Jev about it: rays from the lens fanned
        across the picture, each ending on the first thing it reaches. -> [(geom name, distance)], left to right."""
        m, d = self.sim.m, self.sim.d
        pos, right, up, fwd = self.camera()
        out = []
        for i in range(RAYS):
            a = (i / (RAYS - 1) - 0.5) * HFOV
            gid = np.array([-1], np.int32)
            dist = mujoco.mj_ray(m, d, pos, fwd * math.cos(a) + right * math.sin(a), None, 1, self.head_body, gid)
            if gid[0] >= 0:
                out.append((mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, gid[0]) or mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[gid[0]]) or "", dist))
            else:
                out.append(("", math.inf))
        return out

    def jev(self, questions):
        """The answers Jev would give for the current picture, from the sim's truth (the sim stands in for Jev
        as it stands in for the robot's person detector). Scores: Jev's levels 0..3 for how near the nearest
        thing is in that third of the picture."""
        seen = self.seen
        third = len(seen) // 3
        def near(part):
            dist = min(r for _, r in part)
            return 0 if dist > 3.0 else 1 if dist > 0.5 else 2 if dist > 0.2 else 3   # far / a few robot lengths / one / right in front
        room_at = [next((ROOM_OF[k] for k in ROOM_OF if name.startswith(k)), None) for name, _ in seen]   # per ray
        rooms = [r for r in room_at if r]
        share = {r: rooms.count(r) / len(rooms) if rooms else 0.0 for r in ROOM_NAMES}
        def box(rays):
            """The part of the picture those rays cover, as Jev's box (edges as fractions of the picture)."""
            if not rays: return {"top": 0.0, "bottom": 1.0, "left": 0.0, "right": 1.0}
            return {"top": 0.0, "bottom": 1.0, "left": min(rays) / len(seen), "right": (max(rays) + 1) / len(seen)}
        best = max(share, key=share.get)
        nearest = min(seen[third:-third], key=lambda s: s[1])[0]   # the nearest thing in the middle third
        ahead = next((v for k, v in AHEAD_OF.items() if nearest.startswith(k)), "wall")
        out = {
            "room_where": {"box": box([i for i, r in enumerate(room_at) if r == best])},
            "path_ahead": {"score": near(seen[third:-third])}, "open_left": {"score": near(seen[:third])}, "open_right": {"score": near(seen[-third:])},
            "thing_in_path": {"noul": 0.0},
            "thing_ahead": {"choice": ahead, "probabilities": {k: 1.0 if k == ahead else 0.0 for k in set(AHEAD_OF.values()) | {"wall"}}},
            "person_visible": {"noul": 1.0 if any(name == "person" for name, _ in seen) else 0.0},
            "person_where": {"box": box([i for i, (name, _) in enumerate(seen) if name == "person"])},
            # the kind of room: the one whose furniture takes up most of the furniture in the picture
            "room": {"choice": best, "probabilities": share},
            "room_fits": {"noul": 1.0 if rooms else 0.0},
        }
        if "at_goal" in questions:
            # a goal in free words: in the picture when it names something of the sim's that a ray ends on
            text = questions["at_goal"]["instructions"].lower()
            words = lambda name: {name.split("_")[-1].rstrip("0123456789"), name.split("_")[0]} - {""}
            on = [i for i, (name, _) in enumerate(seen) if any(w in text for w in words(name))]
            out["at_goal"] = {"noul": 1.0 if on else 0.0}
            out["goal_where"] = {"box": box(on)}
        return {"answers": out}

    # ---- one control period ----
    def step(self, period):
        s, d = self.sim, self.sim.d
        with self.lock:
            it = dict(self.intent)
            sub_mode, track_id = self.sub_mode, self.track_id
        if time.monotonic() - it["t"] > 0.2:
            it.update(forward=0.0, turn=0.0, gimbal_yaw=0.0, pitch=0.0)   # the daemon's 200 ms deadman
        # The joystick frame the daemon would send (beni-daemon core.rs): ch3 pitch 0..62 centre 31, roll
        # centre 31, height 0..31 centre 15. A stick intent sets ch3 = 31 + 20 * pitch. With no stick intent
        # the daemon plays the gesture in progress on the same channels (its motion_curve).
        ch3, roll, height = 31 + 20 * it["pitch"], 31.0, 15.0
        g = self.gesture
        t = (time.monotonic() - g["t"]) / g["dur"] if g and time.monotonic() - it["t"] > 0.2 else 1.0
        if t < 1.0:
            wave = math.sin(t * math.tau)
            if g["kind"] == "nod": ch3 = 31 + wave * 12
            elif g["kind"] == "shake_head": it["gimbal_yaw"] = wave * 0.28
            elif g["kind"] == "tilt_curious": roll = 31 + 8 * math.sin(t * math.pi)
            elif g["kind"] == "happy_wiggle": it["turn"], it["gimbal_yaw"] = wave * 0.2, -wave * 0.22
            elif g["kind"] == "crouch_shy": height = 15 - 4
        # Pitch, roll and height are the Beni model's own pose commands: its policy takes a body pitch and
        # roll of +-0.1 rad and a height of 0.10..0.12 m (open-beni velocity_command.py), and the legs carry
        # them out. Each channel's full range is the policy's full range.
        self.pose = (0.0, (roll - 31) / 31 * 0.1, 0.11 + (height - 15) / 16 * 0.01)
        # The pitch channel is the camera's pitch, TILT_MAX at its end; the hips take the pose that gives it.
        want = self.level[0] + (ch3 - 31) / 31 * TILT_MAX
        dq = float(np.interp(want, self.tilts[:, 0], self.tilts[:, 1]))
        s.lean = {"L1": dq, "R1": dq}
        self.lean = float(np.interp(want, self.tilts[:, 0], self.tilts[:, 2])) - self.level[2]
        x, y, yaw = float(d.qpos[0]), float(d.qpos[1]), self.yaw()
        target = self.person_target()
        tracking = track_id == 1 and target is not None
        if sub_mode == 1 and tracking:
            # Spotlight: the head turns to the person
            rel = math.atan2(PERSON[1] - y, PERSON[0] - x) - yaw
            rel = math.atan2(math.sin(rel), math.cos(rel))
            u = max(-1.0, min(1.0, (rel - s.head.q) / (s.head.RATE * period)))
        else:
            u = -it["gimbal_yaw"]
        head = s.head.step(u, period)
        standing = not s.sit and not s._unfold
        vx = it["forward"] * self.a.vx_max if standing else 0.0
        wz = -it["turn"] * self.a.wz_max if standing else 0.0
        s.step(vx, wz, head)

        pos, right, up, fwd = self.camera()
        ahead = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        start = np.array([x, y, 0.10]) + 0.20 * ahead
        _, od = self.ray(start, start + ahead, self.base_body)
        obstacle = 0xFFFF if od is None else round((od + 0.20) * 100)
        gimbal = -float(d.qpos[s.jq["head_yaw_joint"]])   # + = head turned right
        # sim truth for checking the drive: everything except the floor that any part of Beni is touching
        m, touching = s.m, set()
        for i in range(d.ncon):
            g1, g2 = d.contact[i].geom1, d.contact[i].geom2
            r1, r2 = m.body_rootid[m.geom_bodyid[g1]], m.body_rootid[m.geom_bodyid[g2]]
            if (r1 == self.base_body) != (r2 == self.base_body):
                other = g2 if r1 == self.base_body else g1
                name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, other) or mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[other])
                if name != "floor": touching.add(name)
        self.touched |= touching
        dist = math.hypot(PERSON[0] - x, PERSON[1] - y)
        self.snap = {
            "state": {
                "body_state": {"link": {"connected": True, "staleMs": 0}, "mode": "SIM", "digest": {
                    "is_locked": 0 if standing else 1, "robot_state": 3 if standing else 0, "battery_soc": 100,
                    "gimbal_01deg": round(math.degrees(gimbal) * 10), "obstacle_cm": obstacle,
                    "camera_lens_height_cm": round(float(pos[2]) * 100, 1)}},
                "connection": {"stage": "online", "robot_addr": "mujoco"},
                "hms_faults": [],
                "audio": {"call_open": self.call_open, "frames_sent": self.audio_frames, "sfx_played": self.sfx_played},
                "sim": {"touching": sorted(touching), "touched": sorted(self.touched), "true_pose": [x, y, yaw]},
                "topics": {"device/data/robot/sdk_sensor_batch": {"data": {"gimbal_imu": [{
                    "online": 1, "euler": [math.asin(max(-1, min(1, -right[2]))), -math.asin(max(-1, min(1, fwd[2]))), 0.0]}]}}},
            },
            "odom": {"x": x, "y": y, "yaw": yaw},
            "vision": {
                "targets": [target] if target else [], "target_count": 1 if target else 0,
                "scheduler_status": {"is_locked": 0 if standing else 1, "sub_mode": sub_mode, "current_mode": 1},
                "tracking_status": {"status": (1 if tracking else 2) if track_id == 1 else 0,
                                    "horizontal_dis": round(dist * 100) if tracking else 65535,
                                    "tracking_id": 1 if tracking else 255},
            },
        }

    # ---- picture ----
    def start_video(self):
        self.renderer = mujoco.Renderer(self.sim.m, H, W)
        self.ff = subprocess.Popen(
            ["ffmpeg", "-hide_banner", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
             "-r", str(FPS), "-i", "-", "-f", "mjpeg", "-q:v", "4", "-flush_packets", "1", "-"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        threading.Thread(target=self.read_jpegs, daemon=True).start()

    def render(self):
        self.renderer.update_scene(self.sim.d, camera=self.sim.cam)
        self.seen = self.reading()   # of this picture
        self.ff.stdin.write(self.renderer.render().tobytes())
        self.ff.stdin.flush()

    def read_jpegs(self):
        buf = b""
        while True:
            chunk = self.ff.stdout.read1(1 << 16)
            if not chunk:
                return
            buf += chunk
            while True:
                a = buf.find(b"\xff\xd8")
                b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                if b < 0:
                    break
                with self.jpeg_cv:
                    self.jpeg, self.jpeg_seq = buf[a:b + 2], self.jpeg_seq + 1
                    self.jpeg_cv.notify_all()
                buf = buf[b + 2:]


def handler(robot):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a): pass

        def reply(self, data, error=None):
            b = json.dumps({"ok": False, "error": error} if error else {"ok": True, "data": data}).encode()
            self.send_response(501 if error else 200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            path = self.path.split("?")[0]
            snap = robot.snap
            if path == "/api/state": return self.reply(snap["state"])
            if path == "/api/odom": return self.reply(snap["odom"])
            if path == "/api/vision/targets": return self.reply(snap["vision"])
            if path == "/api/video/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Connection", "close")
                self.end_headers()
                seen = 0
                try:
                    while True:
                        with robot.jpeg_cv:
                            robot.jpeg_cv.wait_for(lambda: robot.jpeg_seq != seen)
                            jpeg, seen = robot.jpeg, robot.jpeg_seq
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg) + jpeg + b"\r\n")
                except OSError:
                    pass
                self.close_connection = True
                return
            self.send_error(404)

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            m = json.loads(self.rfile.read(n) or b"{}")
            path = self.path.split("?")[0]
            out = {}
            if path == "/v1/systemone":   # Jev's address, when the server is started with JEV_URL pointing here
                b = json.dumps(robot.jev(m["questions"])).encode()
                self.send_response(200); self.send_header("Content-Type", "application/json"); self.send_header("Content-Length", str(len(b))); self.end_headers()
                return self.wfile.write(b)
            with robot.lock:
                if path == "/api/joystick/intent":
                    robot.intent = dict(forward=float(m.get("forward", 0)), turn=float(m.get("turn", 0)),
                                        gimbal_yaw=float(m.get("gimbal_yaw", 0)), pitch=max(-1.0, min(1.0, float(m.get("pitch", 0)))), t=time.monotonic())
                elif path == "/api/stand":
                    robot.sim.sit = not m["stand"]
                elif path == "/api/mode":
                    robot.sub_mode = int(m["sub_mode"])
                elif path == "/api/tracking":
                    robot.track_id = int(m["selected_id"]) if m["start"] else None
                    out = {"ack": {"result": 0}}
                elif path == "/api/topic/send":
                    if m["topic"] == "/cmd/audio/op_req":
                        robot.call_open = m["data"]["operation_type"] == 0
                        out = {"data": {"ret_code": 0}}
                    elif m["topic"] == "/data/audio/playback_data":
                        robot.audio_frames += 1
                    else:
                        return self.send_error(400)
                elif path == "/api/gesture":
                    if m["kind"] in POSE_GESTURES:
                        return self.reply(None, f"the simulated Beni cannot {m['kind'].replace('_', ' ')}: the Beni model's policy takes a {POSE_GESTURES[m['kind']]} command and does not follow it")
                    if m["kind"] not in ("shake_head", "happy_wiggle"):
                        return self.reply(None, f"no gesture called {m['kind']}")
                    robot.gesture = dict(kind=m["kind"], t=time.monotonic(), dur=float(m.get("duration_ms", 1400)) / 1000)
                elif path == "/api/sfx":
                    robot.sfx_played += 1   # Beni's own speaker: the sim has none, the count is in /api/state
                elif path == "/api/estop":
                    robot.intent = dict(forward=0.0, turn=0.0, gimbal_yaw=0.0, pitch=0.0, t=0.0)
                elif path in ("/api/preview", "/api/resume"):
                    pass
                else:
                    return self.send_error(404)
            self.reply(out)

    return Handler


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--open-beni", required=True)
    ap.add_argument("--policy")
    ap.add_argument("--beni-firmware", help="Beni's own firmware, its /md partition extracted (fw/0300/mondo_fs): its policies and joint, motor, head and jump figures")
    ap.add_argument("--room", help="map file saved by the mapper (mapper.py --map): the sim's room is built from it")
    ap.add_argument("--port", type=int, default=8767)
    ap.add_argument("--vx-max", type=float, default=1.5, help="m/s at full stick (the bench sim's scale)")
    ap.add_argument("--wz-max", type=float, default=1.8, help="rad/s at full stick (the bench sim's scale)")
    ap.add_argument("--seated", action="store_true", help="the person sits on a chair")
    ap.add_argument("--clutter", action="store_true", help="a rug, and things standing and lying about the floor")
    a = ap.parse_args()
    robot = Robot(a)
    robot.start_video()
    period = DT * DECIMATION
    robot.step(period)
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), handler(robot))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"sim Beni on http://127.0.0.1:{a.port}", flush=True)
    every = max(1, round(1 / (FPS * period)))
    k, t_next = 0, time.monotonic()
    while True:
        robot.step(period)
        if k % every == 0:
            robot.render()
        k += 1
        t_next += period
        dt = t_next - time.monotonic()
        if dt > 0:
            time.sleep(dt)
        else:
            t_next = time.monotonic()


if __name__ == "__main__":
    main()
