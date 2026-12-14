#!/usr/bin/env python3
"""The board scene's picture maker: the robot's cameras, drawn on this machine's graphics card.

The board and the board link (the body's physics, the motor lines) run on another machine (board_robot.host()). That
link connects here, on board_robot.PICTURE_PORT, gives the scene's model once and then the body's state 30 times a
second, each with its own clock's time. For each state this draws what the robot's cameras see and sends it back
with that state's time:
    the head camera, 960 x 720, for every second state (15 a second)      ("head", ns, JPEG)
    the body's front stereo pair, 640 x 480 grey, for every state (30)    ("stereo", ns, JPEG left, JPEG right)
JPEG at QUALITY: raw, the pictures are about 33 MB/s, too much for the Wi-Fi between the machines. Every state is
drawn, in the order it came; only when more than BEHIND of them wait (this machine was held up) are the oldest let
go, and counted. A state never drawn is a picture not sent. Nothing here decides anything for the robot: pictures only.

    python board_pictures.py --key D:\\beni\\link.key
"""
import argparse
import os
import sys
import tempfile
import threading
import time
from multiprocessing.connection import Listener

import cv2
import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import board_robot

QUALITY = 90
BEHIND = 4          # states waiting to be drawn before the oldest are let go


def say(msg):
    print(f"{time.strftime('%H:%M:%S')} {msg}", flush=True)


def serve(conn):
    kind, blob = conn.recv()
    if kind != "model":
        raise RuntimeError(f"the link sent {kind!r} first, not the model")
    path = os.path.join(tempfile.gettempdir(), "beni_pictures_model.mjb")
    with open(path, "wb") as f:
        f.write(blob)
    m = mujoco.MjModel.from_binary_path(path)
    head, front = (mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, n) for n in ("head_cam", "depth_front"))
    if head < 0 or front < 0:
        raise RuntimeError("the model lacks the camera 'head_cam' or 'depth_front'")
    HC, SP = board_robot.HeadCamera, board_robot.StereoPair
    m.vis.global_.offwidth, m.vis.global_.offheight = max(m.vis.global_.offwidth, HC.W), max(m.vis.global_.offheight, HC.H)
    rh, rs, d = mujoco.Renderer(m, HC.H, HC.W), mujoco.Renderer(m, SP.H, SP.W), mujoco.MjData(m)
    say(f"model taken ({len(blob) / 1e6:.0f} MB); drawing on {renderer_name()}")
    import collections
    waiting, have, gone, count = collections.deque(), threading.Event(), [False], [0]

    def take():
        try:
            while True:
                s = conn.recv()
                if s[0] == "state":
                    waiting.append((count[0],) + tuple(s[1:]))       # numbered as they come: the head camera takes the even ones
                    count[0] += 1
                    have.set()
        except (OSError, EOFError):
            gone[0] = True
            have.set()
    threading.Thread(target=take, daemon=True).start()
    drawn = size = let_go = 0
    t0 = time.monotonic()
    jpeg = [cv2.IMWRITE_JPEG_QUALITY, QUALITY]
    while True:
        if not waiting:
            have.wait()
            have.clear()
        if gone[0]:
            return
        while len(waiting) > BEHIND:
            waiting.popleft()
            let_go += 1
        if not waiting:
            continue
        n, taken, qpos, mpos, mquat = waiting.popleft()
        d.qpos[:] = np.frombuffer(qpos)
        if m.nmocap:
            d.mocap_pos[:], d.mocap_quat[:] = np.frombuffer(mpos).reshape(-1, 3), np.frombuffer(mquat).reshape(-1, 4)
        mujoco.mj_kinematics(m, d)
        mujoco.mj_camlight(m, d)
        rs.update_scene(d, camera=front)
        left = cv2.cvtColor(rs.render(), cv2.COLOR_RGB2GRAY)
        rs.enable_depth_rendering()                  # the left eye's distances (m along its axis), for SP.give_depth
        depth = SP.small(rs.render())
        rs.disable_depth_rendering()
        d.cam_xpos[front] += d.cam_xmat[front].reshape(3, 3)[:, 0] * SP.BASELINE        # the right eye: to its right
        rs.update_scene(d, camera=front)
        right = cv2.cvtColor(rs.render(), cv2.COLOR_RGB2GRAY)
        a, b = cv2.imencode(".jpg", left, jpeg)[1].tobytes(), cv2.imencode(".jpg", right, jpeg)[1].tobytes()
        conn.send(("stereo", taken, a, b, depth.tobytes()))
        size += len(a) + len(b)
        if n % 2 == 0:
            mujoco.mj_camlight(m, d)
            rh.update_scene(d, camera=head)
            c = cv2.imencode(".jpg", cv2.cvtColor(rh.render(), cv2.COLOR_RGB2BGR), jpeg)[1].tobytes()
            conn.send(("head", taken, c))
            size += len(c)
        drawn += 1
        if time.monotonic() - t0 >= 60:
            dt = time.monotonic() - t0
            say(f"{drawn / dt:.1f} states drawn a second, {let_go} let go, {size / dt / 1e6:.2f} MB/s sent as JPEG quality {QUALITY}")
            drawn, size, let_go, t0 = 0, 0, 0, time.monotonic()


def renderer_name():
    from OpenGL import GL
    return GL.glGetString(GL.GL_RENDERER).decode()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--key", required=True, help="the link's key file (a copy of x5emu run/link.key)")
    a = ap.parse_args()
    with open(a.key, "rb") as f:
        key = f.read()
    with Listener(("0.0.0.0", board_robot.PICTURE_PORT), authkey=key) as door:
        say(f"waiting for the board link on port {board_robot.PICTURE_PORT}")
        while True:
            try:
                conn = door.accept()
            except (OSError, EOFError) as e:
                say(f"a caller did not get in ({type(e).__name__}: {e})")
                continue
            board_robot.at_once(conn)
            say("the board link is attached")
            try:
                serve(conn)
            except (OSError, EOFError) as e:
                say(f"the link's connection ended ({type(e).__name__}: {e})")
            conn.close()
            say("the board link has left; waiting for it")


if __name__ == "__main__":
    main()
