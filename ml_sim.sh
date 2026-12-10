#!/usr/bin/env bash
# PC ONLY, SIMULATION ONLY. The three learned controllers of the remote path (PPO, MPPI on a model learned from the
# logs, DAgger): training, the model fit and the comparison with the PID. No Pi, no GPIO, no motor: nothing here moves
# the cart. A separate method with its own scripts: it changes none of demo.sh, remote.sh, swingup.sh or their code.
# The rig runs go through ./ppo_remote.sh, ./mppi_remote.sh and ./dagger_remote.sh (PC side). docs/ml_controllers.md.
#
#   ./ml_sim.sh test                        checks (py/test_ml.py)
#   ./ml_sim.sh model [--out FILE]          fit the dynamics model to logs/ (py/ml/model.py; ~10 min)
#   ./ml_sim.sh ppo --out DIR [...]         train a PPO policy (py/ml/ppo.py --help; ~1 h on 6 cores)
#   ./ml_sim.sh dagger --out DIR [...]      distil the MPPI expert into a network (py/ml/dagger.py --help; ~1 h)
#   ./ml_sim.sh evaluate [--stress] [...]   the comparison on the test sets (py/ml/evaluate.py --help)
#   ./ml_sim.sh summary EVAL.json [...]     survival, paired tests, medians (py/ml/summarize.py; paths under py/)
set -euo pipefail

if [ -r /proc/device-tree/model ] && grep -qi raspberry /proc/device-tree/model 2>/dev/null; then
    echo "ml_sim.sh is PC-only simulation; refusing to run on the Pi." >&2
    exit 1
fi

cd "$(dirname "$0")"
PY="$PWD/.venv/Scripts/python"
[ -x "$PY" ] || PY="$PWD/.venv/bin/python"
[ -x "$PY" ] || { echo "no .venv: python -m venv .venv && .venv/bin/python -m pip install -r py/requirements.txt" >&2; exit 1; }

export PYTHONIOENCODING=utf-8                  # the result tables print θ, Σ, Δ
cmd="${1:-}"
[ $# -gt 0 ] && shift
case "$cmd" in
    test)     exec "$PY" py/test_ml.py ;;
    model)    cd py && exec "$PY" -m ml.model fit "$@" ;;
    ppo)      cd py && exec "$PY" -m ml.ppo train "$@" ;;
    dagger)   cd py && exec "$PY" -m ml.dagger train "$@" ;;
    evaluate) cd py && exec "$PY" -m ml.evaluate "$@" ;;
    summary)  cd py && exec "$PY" -m ml.summarize "$@" ;;
    *)        sed -n '2,12p' "$0"; exit 2 ;;
esac
