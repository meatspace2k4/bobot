"""Beni's own motions and its Ego mode, from its firmware (the /md partition extracted, fw/0300/mondo_fs).

Motions: etc/motion_config.json maps motion ids to etc/motions/<id>/*.mba files, each with a priority, a cooldown
and whether the same priority preempts. A .mba file, as md_function_v2's reader takes it:
  16-byte header  "MBA1", u8 version (1..4), u8 flags (bit 0: gzip body), u16 0, u32 raw size, u32 body size
  body            u16 frame rate (Hz), u32 frames, u32 loop, u16 name length, name (utf-8),
                  channel mask (u8 in version 1, u16 after), version 3+: u8 loop flags, u32 loop duration_ms,
                  then one track per mask bit, in bit order:
    bits 0-5, 7   u32 scale (0: the default, 1000 for bit 5, else 10000), i32 first value, then frames-1 zigzag
                  varint steps; value = running sum / scale
    bit 6         one bit per frame, packed
    bit 8         one byte per frame
                  then LED frames, an audio path pool, audio events and special actions (not read here).
  The tracks, as the motions use them: 0 forward speed m/s, 1 sideways speed, 2 turn rate rad/s, 3 body pitch rad,
  4 body roll rad, 5 body height cm (16 standing; a track left out reads 16), the policy's pose command in m, 6 jump trigger, 7 jump height m,
  8 special action (1 front flip, 2 back flip, 3 left flip, 4 right flip).

Ego (md_function_v2's camera Ego mode; the robot's md_function.camera.ego_enabled, on unless switched off):
  entry gate   Ego acts only while Beni is at rest: commanded and measured speed under the firmware's
               ego.entry_stability (0.2 m/s, 0.2 rad/s), held for ENTRY_STABLE_S
  idle         after idle_entry_cooldown_ms (40 s) at rest with nothing playing, one of the idle motions (id 0)
  gaze         a person in the head camera's view: the gaze motion (111) plays and the head turns to keep the
               person in the middle of the picture; the body turns when the head is turned far
  search       the person lost after a gaze: the turn-and-search motion (301) and a slow turn on the spot until
               the person is seen again or a full turn is done
  requests     a motion id asked for (the app's emotes): played if Beni is at rest and the motion's priority
               is above the one playing (or equal, where the mapping says the same priority preempts)
  manual input a stick moved stops the motion and starts the idle wait again
"""
import gzip
import json
import math
import random
import struct
from pathlib import Path

import mujoco
import numpy as np

HEIGHT_CM = 16.0                   # a motion's standing height (a track left out reads this)


def height_m(h):
    """A motion's height figure -> the policy's height command (m). The motions run from 6 to 30.5 around a
    neutral 16; the firmware stands at 0.11 m (stand_height_m) and the legs reach 0.183 m fully stretched (thigh
    0.07 + shank 0.075 + wheel 0.038). Half a centimetre a unit from 0.11 at 16 fits both ends: 6 -> 0.06,
    30.5 -> 0.1825. Fitted to those figures, not read from md_function_v2's code."""
    return 0.11 + 0.005 * (h - HEIGHT_CM)

ENTRY_STABLE_S = 1.0               # at rest this long before Ego acts
GAZE_LOST_S = 1.5                  # person out of sight this long: lost
SEARCH_RATE = 0.6                  # rad/s, turn while searching
NAMES = {0: "idle", 101: "dance", 102: "jump", 103: "nod", 104: "right flip", 105: "left flip", 107: "photo",
         111: "gaze", 131: "wave walk", 201: "happy", 202: "head shake", 203: "crouch jump", 204: "curious",
         206: "dizzy", 301: "search", 303: "wake flip", 304: "wake left flip", 305: "wake right flip",
         306: "wake front flip", 307: "wake back flip", 308: "come here", 310: "rhythm"}


def zigzag_steps(d, p, n):
    out, v = [], 0
    for _ in range(n):
        r = sh = 0
        while True:
            b = d[p]
            p += 1
            r |= (b & 0x7F) << sh
            sh += 7
            if not b & 0x80:
                break
        v += (r >> 1) ^ -(r & 1)
        out.append(v)
    return out, p


class Motion:
    """One .mba file: frame rate and the body tracks (None where the file has no track)."""

    def __init__(self, path):
        b = Path(path).read_bytes()
        if b[:4] != b"MBA1":
            raise ValueError(f"{path}: not a .mba file")
        ver, flags = b[4], b[5]
        size = struct.unpack_from("<I", b, 12)[0]
        d = gzip.decompress(b[16:16 + size]) if flags & 1 else b[16:16 + size]
        self.path, self.version = Path(path), ver
        self.rate, self.n, self.loop, ln = struct.unpack_from("<HIIH", d, 0)
        p = 12
        self.name = d[p:p + ln].decode("utf-8", "replace")
        p += ln
        if ver > 1:
            mask = struct.unpack_from("<H", d, p)[0]
            p += 2
        else:
            mask, p = d[p], p + 1
        if ver >= 3:
            p += 5
        self.mask, self.tracks = mask, {}
        for bit in range(9):
            if not mask >> bit & 1:
                continue
            if bit == 6:
                nb = (self.n + 7) // 8
                self.tracks[6] = [d[p + (i >> 3)] >> (i & 7) & 1 for i in range(self.n)]
                p += nb
            elif bit == 8:
                self.tracks[8] = list(d[p:p + self.n])
                p += self.n
            else:
                scale, first = struct.unpack_from("<Ii", d, p)
                p += 8
                scale = scale or (1000 if bit == 5 else 10000)
                steps, p = zigzag_steps(d, p, self.n - 1)
                self.tracks[bit] = [(first + s) / scale for s in [0] + steps]
        self.duration = self.n / self.rate if self.rate else 0.

    def frame(self, i):
        g = lambda k, dflt=0.: self.tracks[k][i] if k in self.tracks else dflt
        return dict(vx=g(0), vy=g(1), wz=g(2), pitch=g(3), roll=g(4), height_cm=g(5, HEIGHT_CM),
                    jump=g(6), jump_h=g(7), special=int(g(8)))


class Library:
    """motion_config.json: id -> its files, priority, cooldown, same-priority preempt; the idle settings."""

    def __init__(self, fw_root):
        etc = Path(fw_root).expanduser() / "etc"
        cfg = json.loads((etc / "motion_config.json").read_text())
        self.dir = Path(cfg["motion_dir"].replace("/md/etc", str(etc)))
        self.idle_id = cfg["idle_motion_id"]
        self.idle_after = cfg["idle_entry_cooldown_ms"] / 1000.
        self.jump_height = cfg["jump_height_m"]
        self.maps = {m["id"]: m for m in cfg["mappings"] if m.get("enabled", True) and m["motions"]}
        fn = json.loads((etc / "md_function_v2/md_function_v2_config_p0.json").read_text())
        es = fn["ego"]["entry_stability"]
        self.gate_v, self.gate_w = es["linear_speed_threshold_mps"], es["angular_speed_threshold_radps"]
        self._cache = {}

    def pick(self, mid):
        """One of the id's files, each equally likely (the robot's motion pool with equal weights)."""
        f = random.choice(self.maps[mid]["motions"])
        if f not in self._cache:
            self._cache[f] = Motion(self.dir / f)
        return self._cache[f]


class Player:
    """Plays one motion on the sim: its speeds, body pose, jumps and flips, frame by frame."""

    def __init__(self, sim, mid, motion, prio, body=True):
        self.sim, self.mid, self.motion, self.prio = sim, mid, motion, prio
        self.body = body          # False: the motion plays (its time runs, it shows as playing) and leaves the body alone
        self.t, self.done, self.last_i = 0., motion.n == 0, -1
        self.flips = any(motion.tracks.get(8, ()))
        self.flip_h = getattr(__import__("beni_sim"), "FLIP_HEIGHT", 0.)

    def step(self, dt):
        """Advance dt; returns (vx, wz) for this step and sets the sim's pose, jumps and flips."""
        m = self.motion
        i = min(m.n - 1, int(self.t * m.rate))
        f = m.frame(i)
        sim = self.sim
        if not self.body:
            self.last_i = i
            self.t += dt
            self.done = self.t >= m.duration
            return 0., 0.
        # the sim's flip policies start from a settled, level FLIP_HEIGHT stance, not from a flip motion's crouch
        sim.pose_goal = (0., 0., self.flip_h) if self.flips else (f["pitch"], f["roll"], height_m(f["height_cm"]))
        for k in range(self.last_i + 1, i + 1):        # triggers on frames passed since the last step
            fk = m.frame(k)
            if fk["jump"] and not (k > 0 and m.frame(k - 1)["jump"]):
                sim.jump(fk["jump_h"] or None)
            if fk["special"]:
                sim.flip(fk["special"])
        self.last_i = i
        self.t += dt
        if self.t >= m.duration:
            self.done = True
        return f["vx"], f["wz"]


class Ego:
    """Beni's Ego mode on the sim. tick() each control step with the stick speeds asked for; it returns the speeds
    and head rate to use (Ego's own when it is acting) and plays motions through the sim."""

    def __init__(self, sim, fw_root):
        self.sim, self.lib = sim, Library(fw_root)
        self.enabled = False      # the app's Ego switch
        self.active = False       # Ego running: switch on and Beni standing at rest with the sticks let go
        self.cam = sim.cam
        self.person = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "person")
        self.head_body = sim.m.cam_bodyid[self.cam]
        fovy = math.radians(sim.m.cam_fovy[self.cam])
        self.half_h = math.atan(math.tan(fovy / 2) * 4 / 3)   # the head camera's half horizontal view (4:3)
        self.reset()

    def switch(self, on):
        """The app's Ego switch."""
        self.enabled = bool(on)
        self.stop()
        self.reset()

    def reset(self):
        self.active = False
        self.player, self.stable, self.idle_t, self.ready = None, 0., 0., False
        self.state, self.seen_t, self.lost_t, self.search_turned = "waiting", 0., 0., 0.
        self.bearing, self.note = None, ""

    # -- what the head camera sees
    def look(self):
        """Bearing (rad, + left, from the camera's axis) to the person when the camera sees them, else None."""
        if self.person < 0:
            return None
        d, m = self.sim.d, self.sim.m
        pos = d.cam_xpos[self.cam].copy()
        R = d.cam_xmat[self.cam].reshape(3, 3)
        fwd = -R[:, 2]
        base = d.xpos[self.person]
        best = None
        for z in (0.5, 0.9, 1.2):
            to = np.array([base[0], base[1], z])
            v = to - pos
            dist = np.linalg.norm(v)
            gid = np.array([-1], np.int32)
            mujoco.mj_ray(m, d, pos, v / dist, None, 1, self.head_body, gid)
            if gid[0] < 0 or m.geom_bodyid[gid[0]] != self.person:
                continue
            flat = np.array([fwd[0], fwd[1]])
            b = math.atan2(flat[0] * v[1] - flat[1] * v[0], flat @ v[:2])
            if abs(b) < self.half_h:
                best = b
                break
        return best

    # -- motions
    def request(self, mid, why="asked"):
        """Play motion mid if the firmware's rules allow it now; returns whether it started."""
        mp = self.lib.maps.get(mid)
        if mp is None:
            return False
        if not self.active:
            return False
        if self.player and not self.player.done:
            cur = self.player.prio
            if mp["priority"] < cur or (mp["priority"] == cur and not mp.get("same_priority_preempt")):
                return False
        mo = self.lib.pick(mid)
        # idle motions do not move the body: Beni stays standing as it is while one plays
        self.player = Player(self.sim, mid, mo, mp["priority"], body=mid != self.lib.idle_id)
        self.note = f"{mid} {NAMES.get(mid, '')}: {mo.name}  ({why})"
        print(f"ego: play {self.note}", flush=True)
        return True

    def stop(self):
        if self.player:
            print(f"ego: stop {self.player.mid}", flush=True)
        self.player = None
        self.sim.pose_goal = None

    def tick(self, vx, wz, head_rate, dt):
        """vx, wz, head_rate: what the sticks ask. Returns the (vx, wz, head_rate) to drive with."""
        sim = self.sim
        if not self.enabled:
            self.active = False
            return vx, wz, head_rate
        manual = abs(vx) > 1e-3 or abs(wz) > 1e-3 or abs(head_rate) > 1e-3
        v = float(np.hypot(sim.d.qvel[0], sim.d.qvel[1]))
        w = abs(float(sim.d.qvel[5]))
        if manual or sim.sit or getattr(sim, "_unfold", False) or sim.recovering():
            if self.player or self.state in ("gaze", "search"):
                self.stop()
            self.active = False
            self.state, self.stable, self.idle_t, self.ready = "manual", 0., 0., False
            return vx, wz, head_rate
        # entry gate: at rest (the robot's own Ego motions may move it, so it is checked between motions)
        # (once open, the gate stays open until a stick moves: Ego's own turns and motions do not close it)
        if not self.ready:
            if not sim.flipping() and not sim.recovering() and v < self.lib.gate_v and w < self.lib.gate_w:
                self.stable += dt
            else:
                self.stable = 0.
            self.ready = self.stable >= ENTRY_STABLE_S
        self.active = self.ready
        ready = self.ready
        out_vx = out_wz = out_head = 0.
        b = self.look() if ready else None
        if b is not None:
            self.seen_t += dt
            self.lost_t = 0.
            self.bearing = b
        else:
            self.lost_t += dt
        if not ready:
            self.state = "waiting"
        elif b is not None:
            if self.state != "gaze":
                self.state = "gaze"
                self.request(111, "person seen")
            # head keeps the person in the middle of the picture; the body turns when the head is far round
            out_head = max(-1., min(1., 2.5 * b))
            hq = sim.head.q or 0.
            if abs(hq) > 0.8:
                out_wz = max(-0.8, min(0.8, 1.2 * hq))
                out_head -= out_wz / sim.head.RATE
        elif self.state == "gaze" and self.lost_t >= GAZE_LOST_S:
            self.state, self.search_turned = "search", 0.
            self.request(301, "person lost")
        elif self.state == "search":
            out_wz = SEARCH_RATE
            self.search_turned += SEARCH_RATE * dt
            if self.search_turned >= 2 * math.pi:
                self.state, self.idle_t = "watch", 0.
        elif self.state not in ("gaze",):
            self.state = "watch"
        if self.player:
            mvx, mwz = self.player.step(dt)
            out_vx += mvx
            out_wz += mwz
            if self.player.done:
                print(f"ego: done {self.player.mid}", flush=True)
                self.player = None
                sim.pose_goal = None
                self.idle_t = 0.
        elif ready and self.state == "watch":
            self.idle_t += dt
            if self.idle_t >= self.lib.idle_after:
                self.request(self.lib.idle_id, f"{self.lib.idle_after:.0f} s at rest")
        return out_vx, out_wz, out_head

    def status(self):
        if not self.enabled:
            return "EGO off"
        if self.sim.recovering():
            r = self.sim.recover
            return f"EGO  RECOVERING  try {r['tries'] + 1}  {r['frame'] / 100:.1f} s"
        s = {"manual": "manual input", "waiting": "starting",
             "watch": f"on, idle motion in {max(0., self.lib.idle_after - self.idle_t):.0f} s",
             "gaze": "on, gaze: person in view", "search": f"search {math.degrees(self.search_turned):.0f} deg"}[self.state]
        if self.player:
            s += f"  | {self.note}  {self.player.t:.1f}/{self.player.motion.duration:.1f} s"
        return "EGO  " + s
