#!/bin/sh
# The board scene, started from Terminal (double-click, or `open tools/sim/board.command`), not from inside another
# app: a child of an app runs in that app's scheduling group. Log: $BENI_SIM_LOG, else /tmp/beni_sim.log.
cd "$(dirname "$0")/../.." || exit 1
exec tools/sim/launch.sh board >> "${BENI_SIM_LOG:-/tmp/beni_sim.log}" 2>&1
