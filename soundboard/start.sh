#!/bin/bash
# ./start.sh sim     MuJoCo Beni in a room with a person (sim/sim_robot.py), server in DEV mode: picture, map, driving
# ./start.sh mock    daemon with its built-in mock robot, server in DEV mode (http://127.0.0.1:8811, no Discord sign-in)
# ./start.sh twin    MuJoCo Beni in the real room: the room is built from maps/real.json, the map the real Beni made
# ./start.sh         real Beni (secrets/beni_pairing.json from the Mondo app), server + public tunnel for the Activity;
#                    the map of the room is kept in maps/real.json
cd "$(dirname "$0")"; HERE=$PWD
mkdir -p maps
MAP=(); [ -z "$1" ] && MAP=(--map maps/real.json)
[ "$1" = twin ] && { [ -f maps/real.json ] || { echo "missing maps/real.json (run ./start.sh with the real Beni and drive it round the room)"; exit 1; }; }
OMB="${OMB:-$HERE/../third_party/oh-my-beni}"
export BENI_DAEMON="http://127.0.0.1:${DAEMON_PORT:-8767}"
trap 'kill 0' EXIT
# Mapper sidecar (depth model -> floor map). It idles until the server has camera pictures.
REPO="$HERE/.."
KMP_DUPLICATE_LIB_OK=TRUE PYTORCH_ENABLE_MPS_FALLBACK=1 PYTHONPATH="$REPO/third_party/depth-anything-3/src" \
  "${MAPPER_PYTHON:-$REPO/.venv-perc/bin/python}" -u -W ignore mapper/mapper.py --server "http://127.0.0.1:${PORT:-8811}" "${MAP[@]}" 2>&1 | grep --line-buffered -v 'INFO\|WARN' | sed 's/^/[mapper] /' &
# Brain sidecar (local language model that picks what to do next).
"${BRAIN_PYTHON:-$REPO/.venv-brain/bin/python}" -u brain/brain.py 2>&1 | grep --line-buffered -v 'Fetching' | sed 's/^/[brain] /' &
if [ "$1" = sim ]; then
  "$REPO/.venv-sim/bin/python" -u sim/sim_robot.py --open-beni "$REPO/third_party/open-beni" --port "${DAEMON_PORT:-8767}" 2>&1 | sed 's/^/[sim] /' &
  DEV=1 node src/main.js
elif [ "$1" = twin ]; then
  "$REPO/.venv-sim/bin/python" -u sim/sim_robot.py --open-beni "$REPO/third_party/open-beni" --room maps/real.json --port "${DAEMON_PORT:-8767}" 2>&1 | sed 's/^/[sim] /' &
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
