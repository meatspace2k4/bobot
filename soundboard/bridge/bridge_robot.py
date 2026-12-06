#!/usr/bin/env python3
"""The real Beni through the Pi bridge (tools/pi/beni_bridge.py), answering the HTTP calls the server makes to
beni-daemon. The bridge carries sticks and video and nothing else, so:

  picture   the bridge's H.265, decoded by ffmpeg, as /api/video/stream. A picture is served after its pose is
            worked out, and carries it (X-Pose on the picture's part), so the two belong together
  pose      /api/odom is the CAMERA's pose, from the pictures (the lens is about 0.1 m ahead of the wheels' centre):
            bridge/sight.py follows points of the room from picture to picture and places the camera from them,
            with the mapper's depth model (POST /depth) measuring a picture when the view has changed.
            Nothing is known before Beni stands: the stand centres the head, and the pose starts at zero there.
  tilt      gimbal_imu euler in /api/state is the camera's pitch and roll, from the floor's plane in the depth
            model's picture and the points followed since
  head      gimbal_01deg is the head model (tools/nav/beni_head.py) stepped with the head sticks sent
  height    camera_lens_height_cm is --cam-h (a number, not a reading)
  motion    /api/joystick/intent -> the bridge's sticks, scaled as the daemon scales them (0.45, head 0.6, tilt 20/31)
  posture   /api/stand -> ch5 as the app sends it: stand 816 (4 s) -> 801 (3 s) -> 546; sit 554 (1.1 s) -> 562
  gestures  nod, shake_head, happy_wiggle: the daemon's curves on the same channels. tilt_curious and crouch_shy
            are roll and height channels the bridge does not carry: refused
  absent    range sensor (no obstacle_cm), person detector (no targets; tracking refused), speaker and sound
            effects (refused), battery
  twin      the twin window (tools/sim/launch.sh twin), when it is open, gets the sticks, ch5 and posture at stick
            rate with the camera's pose, and every picture

  ../.venv-sim/bin/python bridge/bridge_robot.py http://127.0.0.1:18781 --keep http://127.0.0.1:18780 --port 8767
  Offline, the pose worked out from a recording (the mapper running):  bridge_robot.py --video ../captures/nav/real-tour-...-raw.mp4
"""
import argparse, asyncio, json, math, subprocess, sys, threading, time, urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent / "tools" / "nav"))
import cv2
import numpy as np
import websockets
from beni_head import HeadModel
from twin import TwinPublisher
from sight import Sight

HFOV_DEG = json.loads((HERE.parent / "mapper" / "camera.json").read_text())["hfov_deg"]
W, H = 960, 720
FFMPEG = "/opt/homebrew/bin/ffmpeg"
DRIVE, HEAD, TILT = 0.45, 0.6, 20 / 31   # the daemon's scales (beni-daemon core.rs, companion mode)
STAND = ((816, 4.0), (801, 3.0), (546, 0.0))   # ch5 and seconds held, as the app stands Beni
SIT = ((554, 1.1), (562, 0.0))
REFUSED = {"tilt_curious": "body roll", "crouch_shy": "body height"}
# Beni does not move for a throttle or yaw stick under these fractions of full stick (forward, turn); above them
# its speed rises with the stick. A drive or turn command starts at that edge and runs up to DRIVE, so a small
# command is a slow move. The figures are tools/sim/beni_sim.py ROBOT_STICKS (where they come from is noted there).
DEAD = (0.24, 0.11)


def past(u, floor):
    """A drive or turn command -1..1 -> the stick fraction for it: 0 for none, else from the floor up to DRIVE."""
    if abs(u) < 0.02:
        return 0.0
    return math.copysign(floor + min(1.0, abs(u)) * (DRIVE - floor), u)


def measure(url, jpeg):
    """A picture -> the depth model's forward distance for every pixel (mapper.py POST /depth)."""
    req = urllib.request.Request(url + "/depth", data=jpeg, headers={"Content-Type": "image/jpeg"})
    with urllib.request.urlopen(req, timeout=20) as r:
        rows, cols = (int(v) for v in r.headers["X-Shape"].split(","))
        return np.frombuffer(r.read(), np.float16).reshape(rows, cols).astype(np.float32)


class Robot:
    def __init__(self, a):
        self.a = a
        self.lock = threading.Lock()
        self.sight = Sight(HFOV_DEG, a.cam_h, W, H)
        self.intent = dict(forward=0.0, turn=0.0, gimbal_yaw=0.0, pitch=0.0, t=0.0)
        self.gesture = None
        self.ch5 = 562            # the bridge is opened sitting (tools/pi/bb_start_user.sh)
        self.standing = False
        self.changing = False     # a stand or a sit is being carried out
        self.head = HeadModel(None)   # unknown until a posture change centres it
        self.status = {}          # the bridge's own status
        self.ctl_up = False
        self.frame_t = 0.0
        self.fps = 0.0
        self.raw = None
        self.raw_cv = threading.Condition()
        self.jpeg, self.jpeg_seq, self.jpeg_pose = None, 0, None
        self.jpeg_cv = threading.Condition()
        self.shot = None          # (sight's number, JPEG) of the latest picture sight has seen
        self.shot_cv = threading.Condition()
        self.pose = None          # the body pose that goes with the latest served picture
        self.tilt = None          # (pitch, roll) of the camera in that picture
        self.depth_error = None
        self.twin = TwinPublisher()   # to the twin window, when it is open

    # ---- sticks ----
    def sticks(self, dt):
        """What goes to the bridge now: throttle, yaw (+ right), head (+ right), tilt (+ up)."""
        with self.lock:
            it, g, standing = dict(self.intent), self.gesture, self.standing and not self.changing
        live = time.monotonic() - it["t"] <= 0.2                     # the daemon's 200 ms deadman
        t = y = h = v = 0.0
        if live:
            t, y, h, v = past(it["forward"], DEAD[0]), past(it["turn"], DEAD[1]), it["gimbal_yaw"] * HEAD, it["pitch"] * TILT
        elif g and (time.monotonic() - g["t"]) < g["dur"]:
            wave = math.sin((time.monotonic() - g["t"]) / g["dur"] * math.tau)
            if g["kind"] == "nod": v = wave * 12 / 31
            elif g["kind"] == "shake_head": h = wave * 0.28
            elif g["kind"] == "happy_wiggle": y, h = wave * 0.2, -wave * 0.22
        if not standing:
            t = y = h = v = 0.0
        with self.lock:
            self.head.step(-h, dt)                                   # the head model's + is left
        return t, y, h, v

    def posture(self, up):
        for ch5, secs in (STAND if up else SIT):
            with self.lock:
                self.ch5 = ch5
            time.sleep(secs)
        time.sleep(2.0 if up else 2.5)      # as tools/nav/run_real.py holds the last value before anything else
        self.sight.reset()                  # the pose starts where Beni stands up
        with self.lock:
            self.head = HeadModel()         # a posture change centres the head
            self.standing, self.changing = up, False

    def tell(self):
        """The twin window: the channels the bridge is sending, ch5, the posture and the camera's pose, in the twin
        link's frame (x forward, y right, yaw + right). Sent at stick rate, so the sim Beni gets what the real one
        gets when it gets it (the stand's 816 -> 801 -> 546 included)."""
        st = (list(self.status.get("ch") or []) + [1000, 1000, 1000])[:3]     # throttle, yaw, head; neutral where not yet reported
        with self.lock:
            ch5, q, pose, tilt = self.ch5, self.head.q, self.pose, self.tilt
        pitch, roll = tilt or (0.0, 0.0)
        cam = (pose["x"], -pose["y"], self.a.cam_h, -(pose["yaw"] + q), pitch, roll) if pose else (0.0, 0.0, self.a.cam_h, 0.0, pitch, roll)
        body = (cam[0], cam[1], -pose["yaw"]) if pose else (0.0, 0.0, 0.0)
        lift = max(0, min(62, round(31 + pitch / math.radians(45) * 31)))      # the measured pitch, as beni_view mirrors it
        self.twin.state([st[0], st[1], st[2], 1984 | lift, 32, ch5], body, cam, HFOV_DEG, "stand" if ch5 == 546 else "sit")

    async def ctl(self, url, armed):
        wurl = url.replace("http://", "ws://") + "/ctl"
        while True:
            try:
                async with websockets.connect(wurl, ping_interval=5, open_timeout=8, max_size=None) as ws:
                    async def rx():
                        async for m in ws:
                            if armed:
                                self.status = json.loads(m)
                    rt, last = asyncio.ensure_future(rx()), time.monotonic()
                    if armed:
                        self.ctl_up = True
                    while not rt.done():
                        now = time.monotonic()
                        if armed:
                            t, y, h, v = self.sticks(now - last)
                            await ws.send(json.dumps({"t": t, "y": y, "h": h, "v": v, "arm": True, "cap": 1.0, "ch5": self.ch5}))
                            self.tell()
                        else:
                            await ws.send(json.dumps({"arm": False}))
                        last = now
                        await asyncio.sleep(1 / 30)
            except (OSError, websockets.WebSocketException, asyncio.TimeoutError) as e:
                print(f"bridge {url}: {e!r}", flush=True)
            if armed:
                self.ctl_up = False
            await asyncio.sleep(1.0)

    async def links(self):
        main = asyncio.ensure_future(self.ctl(self.a.url, True))
        if self.a.keep:
            while not self.status.get("ucp"):      # Beni takes one session: ours first, then the keep-alive
                await asyncio.sleep(0.2)
            await asyncio.gather(main, self.ctl(self.a.keep, False))
        await main

    # ---- pictures ----
    def video(self):
        cmd = [FFMPEG, "-hide_banner", "-loglevel", "error", "-fflags", "nobuffer", "-flags", "low_delay", "-probesize", "128k",
               "-analyzeduration", "0", "-f", "hevc", "-i", self.a.url + "/video", "-vf", f"scale={W}:{H}", "-pix_fmt", "rgb24",
               "-fps_mode", "passthrough", "-f", "rawvideo", "-"]
        n = W * H * 3
        while True:
            p = subprocess.Popen(cmd, stdout=subprocess.PIPE, bufsize=0)
            while True:
                buf, got = bytearray(n), 0
                mv = memoryview(buf)
                while got < n:
                    k = p.stdout.readinto(mv[got:])
                    if not k:
                        break
                    got += k
                if got < n:
                    break
                with self.raw_cv:
                    self.raw = np.frombuffer(buf, np.uint8).reshape(H, W, 3)
                    self.raw_cv.notify_all()
            p.kill()
            time.sleep(1.0)

    def look(self):
        """Every picture: its pose, then the picture is served with it."""
        last, n, t0 = None, 0, time.monotonic()
        while True:
            with self.raw_cv:
                self.raw_cv.wait_for(lambda: self.raw is not last)
                rgb = last = self.raw
            with self.lock:
                moving = self.standing and not self.changing
            ok, jpeg = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 80])
            jpeg = jpeg.tobytes()
            p = None
            if moving:                              # sitting: Beni is disabled and does not move; no pose
                seq = self.sight.see(rgb)
                p = self.sight.pose()
                with self.shot_cv:
                    self.shot = (seq, jpeg)
                    self.shot_cv.notify_all()
            with self.lock:
                q = self.head.q
                # /api/odom is the body: the camera's heading with the head's turn taken out
                self.pose = {"x": p[0], "y": p[1], "yaw": p[2] - q} if p and q is not None else None
                self.tilt = (p[3], p[4]) if p else None
                pose = self.pose and dict(self.pose, pitch=p[3], roll=p[4], head=q)
            with self.jpeg_cv:
                self.jpeg, self.jpeg_seq, self.jpeg_pose = jpeg, self.jpeg_seq + 1, pose
                self.jpeg_cv.notify_all()
            self.twin.frame(rgb)
            self.frame_t = time.monotonic()
            n += 1
            if self.frame_t - t0 >= 1.0:
                self.fps, n, t0 = n / (self.frame_t - t0), 0, self.frame_t

    def measure(self):
        """The depth model measures the latest picture whenever sight asks for a new key picture."""
        done = 0
        while True:
            with self.shot_cv:
                self.shot_cv.wait_for(lambda: self.shot is not None and self.shot[0] != done)
                seq, jpeg = self.shot
            done = seq
            if not self.sight.wants_key():
                continue
            try:
                fwd = measure(self.a.depth, jpeg)
            except (OSError, KeyError, ValueError) as e:
                self.depth_error = repr(e)
                time.sleep(1.0)
                continue
            self.depth_error = None
            self.sight.keyframe(seq, fwd)

    # ---- what the server reads ----
    def state(self):
        with self.lock:
            q, standing, changing, tilt = self.head.q, self.standing, self.changing, self.tilt
        up = standing and not changing
        digest = {"is_locked": 0 if up else 1, "robot_state": 3 if up else 0, "camera_lens_height_cm": round(self.a.cam_h * 100, 1)}
        if q is not None:
            digest["gimbal_01deg"] = round(math.degrees(-q) * 10)      # + = head turned right
        online = self.ctl_up and bool(self.status.get("ucp")) and time.monotonic() - self.frame_t < 1.0
        s = self.sight
        return {
            "body_state": {"link": {"connected": online, "staleMs": 0}, "mode": "PI BRIDGE", "digest": digest},
            "connection": {"stage": "online" if online else "connecting", "robot_addr": "pi-bridge"},
            "hms_faults": [],
            "audio": {"call_open": False},
            "bridge": {"status": self.status, "fps": round(self.fps, 1), "points": s.points, "lost": s.lost, "keys": s.keys,
                       "depth_error": self.depth_error, "changing_posture": changing},
            "topics": {"device/data/robot/sdk_sensor_batch": {"data": {"gimbal_imu": [
                {"online": 1, "euler": [tilt[1], -tilt[0], 0.0]} if tilt else {"online": 0, "euler": [0.0, 0.0, 0.0]}]}}},
        }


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
            if path == "/api/state": return self.reply(robot.state())
            if path == "/api/odom":
                pose = robot.pose
                return self.reply(pose) if pose else self.reply(None, "no pose: it starts when Beni stands and the camera sees the floor")
            if path == "/api/vision/targets":
                up = robot.standing and not robot.changing
                return self.reply({"targets": [], "target_count": 0, "scheduler_status": {"is_locked": 0 if up else 1, "sub_mode": 0, "current_mode": 1},
                                   "tracking_status": {"status": 0, "horizontal_dis": 65535, "tracking_id": 255}})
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
                            jpeg, seen, pose = robot.jpeg, robot.jpeg_seq, robot.jpeg_pose
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nX-Pose: %s\r\nContent-Length: %d\r\n\r\n"
                                         % (json.dumps(pose).encode(), len(jpeg)) + jpeg + b"\r\n")
                except OSError:
                    pass
                self.close_connection = True
                return
            self.send_error(404)

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            m = json.loads(self.rfile.read(n) or b"{}")
            path = self.path.split("?")[0]
            no = "the Pi bridge carries sticks and video only: no "
            with robot.lock:
                if path == "/api/joystick/intent":
                    robot.intent = dict(forward=max(-1.0, min(1.0, float(m.get("forward", 0)))), turn=max(-1.0, min(1.0, float(m.get("turn", 0)))),
                                        gimbal_yaw=max(-1.0, min(1.0, float(m.get("gimbal_yaw", 0)))), pitch=max(-1.0, min(1.0, float(m.get("pitch", 0)))), t=time.monotonic())
                elif path == "/api/stand":
                    up = bool(m["stand"])
                    if robot.changing:
                        return self.reply(None, "Beni is in the middle of standing up or sitting down")
                    if up == robot.standing:
                        return self.reply(None, f"Beni is already {'standing' if up else 'sitting'}")
                    robot.changing = True
                    threading.Thread(target=robot.posture, args=(up,), daemon=True).start()
                elif path == "/api/estop":
                    robot.intent = dict(forward=0.0, turn=0.0, gimbal_yaw=0.0, pitch=0.0, t=0.0)
                    robot.gesture = None
                elif path == "/api/gesture":
                    if m["kind"] in REFUSED:
                        return self.reply(None, f"{no}{REFUSED[m['kind']]} channel for {m['kind'].replace('_', ' ')}")
                    if m["kind"] not in ("nod", "shake_head", "happy_wiggle"):
                        return self.reply(None, f"no gesture called {m['kind']}")
                    robot.gesture = dict(kind=m["kind"], t=time.monotonic(), dur=float(m.get("duration_ms", 1400)) / 1000)
                elif path == "/api/mode":
                    if int(m["sub_mode"]) != 0:
                        return self.reply(None, no + "person-following modes")
                elif path == "/api/tracking": return self.reply(None, no + "person detector")
                elif path == "/api/topic/send": return self.reply(None, no + "speaker")
                elif path == "/api/sfx": return self.reply(None, no + "sound effects")
                elif path in ("/api/preview", "/api/resume"): pass
                else:
                    return self.send_error(404)
            self.reply({})

    return Handler


def offline(a):
    """The pose worked out from a recording, printed once a second of video. The depth model measures a picture
    when sight asks, and its answer is taken in before the next picture."""
    cap = cv2.VideoCapture(a.video)
    fps, i = cap.get(cv2.CAP_PROP_FPS), 0
    s = Sight(HFOV_DEG, a.cam_h, int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    while True:
        ok, bgr = cap.read()
        if not ok:
            break
        seq = s.see(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
        if s.wants_key():
            s.keyframe(seq, measure(a.depth, cv2.imencode(".jpg", bgr)[1].tobytes()))
        i += 1
        if i % round(fps) == 0:
            p = s.pose()
            print(f"{i / fps:5.0f} s  " + (f"x {p[0]:+.2f} y {p[1]:+.2f} m  yaw {math.degrees(p[2]):+7.1f}  pitch {math.degrees(p[3]):+.1f} roll {math.degrees(p[4]):+.1f} deg" if p else "no pose")
                  + f"  points {s.points:3d}  key pictures {s.keys:3d}  lost {s.lost:3d}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("url", nargs="?", help="the bridge that holds Beni, e.g. http://127.0.0.1:18781")
    ap.add_argument("--keep", help="the Pi's root bridge, held open unarmed so the Pi stays on Beni's Wi-Fi")
    ap.add_argument("--port", type=int, default=8767)
    ap.add_argument("--cam-h", type=float, default=0.19, help="lens height standing, metres (tools/nav/run_real.py)")
    ap.add_argument("--depth", default="http://127.0.0.1:8812", help="the mapper, whose depth model measures pictures")
    ap.add_argument("--video", help="offline: print the pose worked out from a recording")
    a = ap.parse_args()
    if a.video:
        return offline(a)
    robot = Robot(a)
    threading.Thread(target=robot.video, daemon=True).start()
    threading.Thread(target=robot.look, daemon=True).start()
    threading.Thread(target=robot.measure, daemon=True).start()
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), handler(robot))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"Pi bridge Beni on http://127.0.0.1:{a.port}, bridge {a.url}", flush=True)
    asyncio.run(robot.links())


if __name__ == "__main__":
    main()
