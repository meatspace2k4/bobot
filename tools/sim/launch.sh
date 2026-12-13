#!/bin/sh
# Sim launch configurations.
#   viewer  normal view: HUD, head-camera inset, history chart, scene tabs, follow camera; opens on Ego (Beni's
#           own Ego mode from its firmware) in the backrooms (tools/sim/backrooms_scene.py)
#   dev     debugger view: MuJoCo's stock viewer and panels (for debugging)
#   twin    normal view opened on the live scene: mirrors / drives the real Beni (tools/nav/run_teleop.py)
#   board   normal view opened on the board scene: the x5emu board drives the body. Not from zsh with a bare &:
#           zsh lowers a background job's priority and the viewer refuses to start (beni_view.not_niced)
#   host    the board link alone, for a board scene drawn on another machine (the PC: launch.cmd draw there)
#   bench   headless bench Beni on udp 127.0.0.1:19007 for beni_bridge.py / the beni SDK
# Needs: third_party/open-beni (git clone https://github.com/Mondo-Robotics/open-beni),
#        .venv-sim (python3 -m venv .venv-sim && .venv-sim/bin/pip install mujoco onnxruntime numpy MNN),
#        ~/beni-firmware/fw/0300/mondo_fs (or BENI_FW): Beni's firmware, its /md partition extracted,
#        captures/traces (tools/topic_trace.py output).
set -e
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
VENV="$ROOT/.venv-sim/bin"
OB="$ROOT/third_party/open-beni"
TR="$ROOT/captures/traces"
# Beni's own firmware, its /md partition extracted: its policies and joint, motor, head and jump figures
FW="${BENI_FW:-$HOME/beni-firmware/fw/0300/mondo_fs}"
# the world: the backrooms, from Sketchfab_2022_04_30_13_07_42.blend (tools/sim/backrooms_scene.py)
ROOM="--scene $ROOT/tools/sim/backrooms_scene.py --no-cut-away"
case "${1:-viewer}" in
  viewer) exec "$VENV/mjpython" "$ROOT/tools/sim/beni_view.py" --open-beni "$OB" --beni-firmware "$FW" --traces "$TR" $ROOM ;;
  dev)    exec "$VENV/mjpython" "$ROOT/tools/sim/beni_view.py" --open-beni "$OB" --beni-firmware "$FW" --traces "$TR" $ROOM --dev ;;
  twin)   exec "$VENV/mjpython" "$ROOT/tools/sim/beni_view.py" --open-beni "$OB" --beni-firmware "$FW" --traces "$TR" --start live ;;
  # BENI_JOINTS=1: the robot's own devices (motor controllers, PMU, remote) are beside the board (x5emu
  # lab/robot/devices.py); the sim is the body behind them and opens none of the board's serial lines.
  # The Mac's microphone as the robot's (micfeed.py) starts with the scene; one already running is left as it is
  # (it connects again by itself after a board restart).
  board)  export BENI_JOINTS="${BENI_JOINTS:-1}"
          pgrep -f 'tools/sim/micfee[d].py' >/dev/null || (cd "$ROOT" && nohup "$VENV/python" tools/sim/micfeed.py >> /tmp/beni_mic.log 2>&1 &)
          exec "$VENV/mjpython" "$ROOT/tools/sim/beni_view.py" --open-beni "$OB" --traces "$TR" $ROOM --start board ;;
  # the board link by itself on this machine (the board's), the viewer and the camera pictures drawn on the PC
  # ($BENI_DRAWER, its address; there: launch.cmd draw). No window here.
  host)   exec "$VENV/python" "$ROOT/tools/sim/board_host.py" --drawer "${BENI_DRAWER:-192.168.10.108}" -- --open-beni "$OB" --traces "$TR" $ROOM --start board ;;
  bench)  exec "$VENV/python" "$ROOT/tools/sim/beni_sim.py" --open-beni "$OB" --beni-firmware "$FW" ;;
  *) echo "usage: $0 [viewer|dev|twin|board|host|bench]" >&2; exit 2 ;;
esac
