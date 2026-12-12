#!/bin/bash
# ./start.sh sim     MuJoCo Beni in a room with a person (sim/sim_robot.py), server in DEV mode: picture, map, driving
# ./start.sh mock    daemon with its built-in mock robot, server in DEV mode (http://127.0.0.1:8811, no Discord sign-in)
# ./start.sh twin    MuJoCo Beni in the real room: the room is built from maps/real.json, the map the real Beni made
# ./start.sh bench [maps/real.json]   the bridge path with the original bench simulator (tools/sim/beni_sim.py) as Beni;
#                    with a map file, in the room built from it
# ./start.sh bridge  real Beni through the Pi bridge (sticks and video only; bridge/bridge_robot.py works the pose out
#                    from the camera), server in DEV mode; the map of the room is kept in maps/real.json
# ./start.sh         real Beni (secrets/beni_pairing.json from the Mondo app), server + public tunnel for the Activity;
#                    the map of the room is kept in maps/real.json
cd "$(dirname "$0")"; HERE=$PWD
mkdir -p maps
MAP=(); { [ -z "$1" ] || [ "$1" = bridge ]; } && MAP=(--map maps/real.json)
[ "$1" = twin ] && { [ -f maps/real.json ] || { echo "missing maps/real.json (run ./start.sh with the real Beni and drive it round the room)"; exit 1; }; }
OMB="${OMB:-$HERE/../third_party/oh-my-beni}"
export BENI_DAEMON="http://127.0.0.1:${DAEMON_PORT:-8767}"
trap 'kill 0' EXIT
# The mapper and brain sidecars are not started in bench mode: the bench is the simulator and the bridge path, and
# the two models (about 2.5 GB and 1.8 GB) sat in the Mac's memory and swap for as long as the bench stayed up.
REPO="$HERE/.."
if [ "$1" != bench ]; then
  # Mapper sidecar (depth model -> floor map). It idles until the server has camera pictures.
  KMP_DUPLICATE_LIB_OK=TRUE PYTORCH_ENABLE_MPS_FALLBACK=1 PYTHONPATH="$REPO/third_party/depth-anything-3/src" \
    "${MAPPER_PYTHON:-$REPO/.venv-perc/bin/python}" -u -W ignore mapper/mapper.py --server "http://127.0.0.1:${PORT:-8811}" "${MAP[@]}" 2>&1 | grep --line-buffered -v 'INFO\|WARN' | sed 's/^/[mapper] /' &
  # Brain sidecar (local language model that picks what to do next).
  "${BRAIN_PYTHON:-$REPO/.venv-brain/bin/python}" -u brain/brain.py 2>&1 | grep --line-buffered -v 'Fetching' | sed 's/^/[brain] /' &
fi
if [ "$1" = sim ]; then
  "$REPO/.venv-sim/bin/python" -u sim/sim_robot.py --open-beni "$REPO/third_party/open-beni" --beni-firmware "${BENI_FW:-$HOME/beni-firmware/fw/0300/mondo_fs}" --port "${DAEMON_PORT:-8767}" 2>&1 | sed 's/^/[sim] /' &
  # With TYPESAFE_API_KEY (in the environment or .env), Jev itself reads the sim's pictures. Without one, the
  # sim answers Jev's questions about the picture (from what its camera faces): nothing is sent out.
  if [ -n "$TYPESAFE_API_KEY" ] || grep -q '^TYPESAFE_API_KEY=.' .env 2>/dev/null; then DEV=1 node src/main.js
  else DEV=1 JEV_URL="$BENI_DAEMON/v1/systemone" node src/main.js; fi
elif [ "$1" = twin ]; then
  "$REPO/.venv-sim/bin/python" -u sim/sim_robot.py --open-beni "$REPO/third_party/open-beni" --beni-firmware "${BENI_FW:-$HOME/beni-firmware/fw/0300/mondo_fs}" --room maps/real.json --port "${DAEMON_PORT:-8767}" 2>&1 | sed 's/^/[sim] /' &
  DEV=1 node src/main.js
elif [ "$1" = bench ]; then
  # The bridge path with no robot: the original bench simulator (tools/sim/beni_sim.py) stands in for Beni on UCP,
  # this repo's bridge talks to it as it talks to Beni, and the adapter and server run as in `bridge`.
  HFOV=$(sed -n 's/.*"hfov_deg": *\([0-9.]*\).*/\1/p' mapper/camera.json)
  # One simulation, in the twin window (tools/sim/beni_view.py, Bench Beni scene): its Beni stands in for the real
  # one on this link (the robot's stick dead zone and slow run-in, the furnished room with clutter and a seated
  # person), and what the stack works out from the camera is drawn over it. Its true state is on :19008 for tests.
  "$REPO/.venv-sim/bin/mjpython" -u "$REPO/tools/sim/beni_view.py" --open-beni "$REPO/third_party/open-beni" --beni-firmware "${BENI_FW:-$HOME/beni-firmware/fw/0300/mondo_fs}" --traces "$REPO/captures/traces" \
    --start live --bench --fps 7 --hfov "$HFOV" ${2:+--room "$2"} --scene sim/sim_robot.py --seated --clutter --robot-sticks --truth-port 19008 2>&1 | sed -l 's/^/[bench] /' &
  python3 -I -u "$REPO/tools/pi/beni_bridge.py" --robot 127.0.0.1:19007 --port 18781 --ch5 562 2>&1 | sed 's/^/[pi-bridge] /' &
  "$REPO/.venv-sim/bin/python" -u bridge/bridge_robot.py http://127.0.0.1:18781 --port "${DAEMON_PORT:-8767}" 2>&1 | sed 's/^/[bridge] /' &
  DEV=1 node src/main.js
elif [ "$1" = bridge ]; then
  # The Pi joins Beni's Wi-Fi (root bridge, 8780) and runs this repo's bridge on 8781, opened sitting. When the
  # adapter goes away the bridges exit and the Pi goes back to the home Wi-Fi.
  PI="${PI:-jpark@192.168.10.218}"
  # (copied over ssh, not scp: PI may be an IPv6 address, which scp's host:path form cannot take)
  ssh -o BatchMode=yes "$PI" 'cat > /tmp/bb.py' < "$REPO/tools/pi/beni_bridge.py" || { echo "could not copy the bridge to the Pi"; exit 1; }
  ssh -o BatchMode=yes "$PI" 'bash -s' < "$REPO/tools/pi/bb_start_user.sh" 2>&1 | sed 's/^/[pi] /'
  ssh -o BatchMode=yes -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -N -L 18781:127.0.0.1:8781 -L 18780:127.0.0.1:8780 "$PI" &
  "$REPO/.venv-sim/bin/python" -u bridge/bridge_robot.py http://127.0.0.1:18781 --keep http://127.0.0.1:18780 --port "${DAEMON_PORT:-8767}" 2>&1 | sed 's/^/[bridge] /' &
  DEV=1 node src/main.js
elif [ "$1" = mock ]; then
  (cd "$OMB" && exec ./target/release/beni-daemon daemon --mock --host 127.0.0.1 --port "${DAEMON_PORT:-8767}") 2>&1 | sed 's/^/[daemon] /' &
  DEV=1 node src/main.js
else
  [ -f secrets/beni_pairing.json ] || { echo "missing secrets/beni_pairing.json (Mondo app > SDK Settings > Copy)"; exit 1; }
  (cd "$OMB" && exec ./target/release/beni-daemon daemon --credentials "$HERE/secrets/beni_pairing.json" --host 127.0.0.1 --port "${DAEMON_PORT:-8767}") 2>&1 | sed 's/^/[daemon] /' &
  cloudflared tunnel --no-autoupdate --url "http://127.0.0.1:${PORT:-8811}" 2>&1 | grep --line-buffered -oE 'https://[a-z0-9-]+\.trycloudflare\.com' | sed 's/^/[tunnel] Activity URL mapping target: /' &
  node src/main.js
fi
