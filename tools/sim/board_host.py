#!/usr/bin/env python3
"""The board scene's link on the board's machine, with the drawing on another machine.

This Mac keeps what the board waits for inside its 1.25 ms control period: the emulator, and here the board link
(the body's physics, the motor lines, the IMU stream, the PMU, the remote). The viewer's window and the robot's
camera pictures are drawn on the PC's graphics card: its viewer (beni_view.py --start board with
BENI_BOARD_LINK=listen) and its picture maker (board_pictures.py). This program builds the same scene model the
viewer builds from the same options, puts the robot down folded as the viewer does, and runs board_robot.host(),
which connects to those two programs on the PC and connects again whenever one is restarted.

    .venv-sim/bin/python tools/sim/board_host.py --drawer 192.168.10.108 -- --open-beni third_party/open-beni \\
        --traces captures/traces --scene soundboard/sim/sim_robot.py --seated --start board
(what follows `--` is the viewer's own command line: the scene is whatever it says)
"""
import argparse
import math
import os
import sys
import tempfile
from pathlib import Path

import mujoco

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--drawer", required=True, help="the machine that draws: its address on the local network")
    ap.add_argument("viewer", nargs=argparse.REMAINDER, help="after --: the viewer's command line, for the scene")
    a = ap.parse_args()
    import beni_view
    import board_robot
    va = beni_view.options([x for x in a.viewer if x != "--"])
    if va.start != "board":
        sys.exit("board_host: the viewer's command line must say --start board")
    beni_view.not_niced("board")
    beni_view.use_scene(va)
    sim = beni_view.Sim(va)
    if va.hfov:
        sim.m.cam_fovy[sim.cam] = math.degrees(2 * math.atan(math.tan(math.radians(va.hfov) / 2) * va.height / va.width))
    model = Path(tempfile.gettempdir()) / "beni_board_model.mjb"
    mujoco.mj_saveModel(sim.m, str(model), None)
    sim.reset(sitting=True)                      # the robot powers on folded, its body on the floor
    mujoco.mj_forward(sim.m, sim.d)
    x5emu = os.environ.get("BENI_X5EMU", str(Path.home() / "Developer/beni-re/x5emu"))
    board_robot.host(model, {"qpos": sim.d.qpos.tolist(), "qvel": sim.d.qvel.tolist()}, x5emu, a.drawer)


if __name__ == "__main__":
    main()
