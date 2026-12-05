#!/bin/bash
# ./start.sh mock    daemon with its built-in mock robot, server in DEV mode (http://127.0.0.1:8811, no Discord sign-in)
# ./start.sh         real Beni (secrets/beni_pairing.json from the Mondo app), server + public tunnel for the Activity
cd "$(dirname "$0")"; HERE=$PWD
OMB="${OMB:-$HERE/../third_party/oh-my-beni}"
export BENI_DAEMON="http://127.0.0.1:${DAEMON_PORT:-8767}"
trap 'kill 0' EXIT
# Mapper sidecar (depth model -> floor map). It idles until the server has camera pictures.
REPO="$HERE/.."
KMP_DUPLICATE_LIB_OK=TRUE PYTORCH_ENABLE_MPS_FALLBACK=1 PYTHONPATH="$REPO/third_party/depth-anything-3/src" \
  "${MAPPER_PYTHON:-$REPO/.venv-perc/bin/python}" -u -W ignore mapper/mapper.py --server "http://127.0.0.1:${PORT:-8811}" 2>&1 | grep --line-buffered -v 'INFO\|WARN' | sed 's/^/[mapper] /' &
if [ "$1" = mock ]; then
  (cd "$OMB" && exec ./target/release/beni-daemon daemon --mock --host 127.0.0.1 --port "${DAEMON_PORT:-8767}") 2>&1 | sed 's/^/[daemon] /' &
  DEV=1 node src/main.js
else
  [ -f secrets/beni_pairing.json ] || { echo "missing secrets/beni_pairing.json (Mondo app > SDK Settings > Copy)"; exit 1; }
  (cd "$OMB" && exec ./target/release/beni-daemon daemon --credentials "$HERE/secrets/beni_pairing.json" --host 127.0.0.1 --port "${DAEMON_PORT:-8767}") 2>&1 | sed 's/^/[daemon] /' &
  cloudflared tunnel --no-autoupdate --url "http://127.0.0.1:${PORT:-8811}" 2>&1 | grep --line-buffered -oE 'https://[a-z0-9-]+\.trycloudflare\.com' | sed 's/^/[tunnel] Activity URL mapping target: /' &
  node src/main.js
fi
