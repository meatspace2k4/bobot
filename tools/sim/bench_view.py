"""Bench scene for beni_view: the window's own Beni is the robot.

The sim Beni in the window answers UCP as the real robot does (sticks in, its head camera out as H.265), so
tools/pi/beni_bridge.py --robot 127.0.0.1:19007 and everything behind it drive it unchanged. What that stack then
works out from the camera comes back over the twin link (tools/nav/twin.py) and is drawn over the same sim, as
in the Real Beni scene: the estimated path, the picture it received, the depth model's points as columns. So
one window shows where Beni is and where the stack believes it is.
"""
import socket, threading, time

import mujoco

from beni_sim import Channels, Video, ucp_rx, RobotSticks, Truth, sized_renderer
from twin_view import TwinSource


class BenchSource(TwinSource):
    name = "Bench Beni"

    def __init__(self, sim, step, a, server):
        super().__init__(sim.m, step, None, server=server)
        self.name = "Bench Beni"
        self.a, self.sim = a, sim
        self.chs = Channels()
        self.chs.ch[5] = 562
        self.ch = list(self.chs.ch)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", a.ucp_port))
        threading.Thread(target=ucp_rx, args=(self.sock, self.chs, None), daemon=True).start()
        self.renderer = sized_renderer(sim.m, a.height, a.width)   # created before the viewer (beni_view.Overlay says why)
        self.video = Video(a, self.sock, self.chs)
        self.robot = RobotSticks() if a.robot_sticks else None
        self.truth = Truth(sim, a.truth_port) if a.truth_port else None
        self.fovy = float(sim.m.cam_fovy[sim.cam])
        self.next_frame = 0.0
        self.picture = None

    # ---- source interface
    def start(self, sim):
        self.t = 0.0
        sim.reset(sitting=True)       # as the real Beni is when a session opens
        sim.head.q = 0.0
        self.srv.reset()
        self.grid = {}
        self.session = self.srv.session

    def sticks(self, sim):
        self.t += self.step
        with self.chs.lock:
            ch = list(self.chs.ch)
            stale = time.monotonic() - self.chs.last_rx > .5
        if stale:
            ch = [1000, 1000, 1000, 2015, 32, ch[5]]
        if ch[5] in (554, 562):
            sim.sit = True
        elif ch[5] in (816, 801, 545, 546, 547):
            sim.sit = False
        self.ch = ch
        if self.truth:
            self.truth.update(ch)
        return ch

    def speeds(self, ch, n, a):
        """The speeds Beni takes for these sticks: the real robot's, with --robot-sticks."""
        if self.robot:
            return self.robot.step(n(ch[0]), n(ch[1]), self.step)
        return n(ch[0]) * a.vx_max, -n(ch[1]) * a.wz_max

    def status(self):
        with self.chs.lock:
            peer, age = self.chs.peer, time.monotonic() - self.chs.last_rx
        with self.srv.lock:
            st = self.srv.state
        link = "no bridge" if not peer else "bridge linked, no sticks" if age > .5 else "driven over UCP"
        est = "no pose from the stack" if st is None else "stack's pose ({:+.2f},{:+.2f})".format(*st["pose"][:2])
        return f"udp :{self.a.ucp_port}  {link}  |  {est}"

    def draw(self, v, m, d):
        super().draw(v, m, d)         # what the stack worked out, drawn over the sim
        rgb = None
        with v.lock():
            # the camera is the bench's own: tilt from the tilt channel, not from the stack's estimate
            self.sim.set_tilt((((self.ch[3] & 0x3F) - 31) / 31) * self.a.tilt_max)
            m.cam_fovy[self.cam] = self.fovy
            now = time.monotonic()
            if now >= self.next_frame:
                self.next_frame = max(self.next_frame + 1 / self.a.fps, now)
                self.renderer.update_scene(d, camera=self.cam)
                rgb = self.renderer.render()
        if rgb is not None:
            self.picture = rgb.copy()     # the window's camera picture is this one: the camera is rendered once
            self.video.frame(rgb)
