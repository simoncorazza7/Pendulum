#!/usr/bin/env bash
# PC side: the MPPI planner on the learned model (docs/ml_controllers.md §4)
# as the remote balance controller, in place of the PID of py/remote_ctrl.py. The PC program only computes commands;
# what moves the cart is the Pi side, started separately by the operator (HARDWARE ACTION there): ./swingup.sh --remote
# (swing-up on the Pi, balance by this controller from the hand-over) or ./remote.sh (hand catches). Without the rig:
# build/pendctl --mode remote-sim on the Pi (no GPIO). docs/remote.md.
#
#   ./mppi_remote.sh [--model py/ml/policies/model.json] [--samples 256] [--horizon 30] [--host pendel.local] [--stay] ...
#   ./mppi_remote.sh test          checks of the learned controllers (py/test_ml.py), no network traffic
# Start this first; it waits for the Pi. Ctrl-C ends it; logs go to logs/<time>_remote-pc/ (with ml.json).
set -euo pipefail

if [ -r /proc/device-tree/model ] && grep -qi raspberry /proc/device-tree/model 2>/dev/null; then
    echo "mppi_remote.sh runs on the PC; on the Pi run ./swingup.sh --remote (or ./remote.sh)." >&2
    exit 1
fi

cd "$(dirname "$0")"
PY=.venv/Scripts/python
[ -x "$PY" ] || PY=.venv/bin/python
[ -x "$PY" ] || { echo "no .venv: python -m venv .venv && $PY -m pip install -r py/requirements.txt" >&2; exit 1; }

if [ "${1:-}" = "test" ]; then
    exec "$PY" py/test_ml.py
fi
exec "$PY" py/remote_mppi.py "$@"
