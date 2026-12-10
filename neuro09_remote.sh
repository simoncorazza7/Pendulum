#!/usr/bin/env bash
# PC side: an ENS3 network evolved at the Stage 0.9 limits (7 m/s^2, 0.42 m/s; docs/neuro_sim.md §9) as the remote
# balance controller from the first sample (no PID catch), in place of the PID of py/remote_ctrl.py. A separate method:
# ./neuro_remote.sh still runs the 2 m/s^2 networks after a PID catch. The PC program only computes commands; what
# moves the cart is the Pi side, started separately by the operator (HARDWARE ACTION there): ./swingup.sh --remote
# (swing-up on the Pi, balance by this network from the hand-over) or ./remote.sh (hand catches). Without the rig:
# build/pendctl --mode remote-sim on the Pi (no GPIO). docs/remote.md.
#
#   ./neuro09_remote.sh [--net py/neuro/nets/stage09_4in.json] [--host pendel.local] [--stay] ...
#   ./neuro09_remote.sh test          checks of the program and the network (py/test_neuro09.py), no network traffic
# Start this first; it waits for the Pi. Ctrl-C ends it; logs go to logs/<time>_remote-pc/ (with ml.json).
set -euo pipefail

if [ -r /proc/device-tree/model ] && grep -qi raspberry /proc/device-tree/model 2>/dev/null; then
    echo "neuro09_remote.sh runs on the PC; on the Pi run ./swingup.sh --remote (or ./remote.sh)." >&2
    exit 1
fi

cd "$(dirname "$0")"
PY=.venv/Scripts/python
[ -x "$PY" ] || PY=.venv/bin/python
[ -x "$PY" ] || { echo "no .venv: python -m venv .venv && $PY -m pip install -r py/requirements.txt" >&2; exit 1; }

if [ "${1:-}" = "test" ]; then
    exec "$PY" py/test_neuro09.py
fi
exec "$PY" py/remote_neuro09.py "$@"
