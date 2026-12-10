"""PC side of the remote controller with MPPI (model-predictive path-integral control on a dynamics model learned from
the rig's logs) in place of the PID (a separate method: py/remote_ctrl.py is the plain PID, py/remote_ppo.py and
py/remote_dagger.py the other learned controllers; docs/ml_controllers.md).

    python py/remote_mppi.py [--model py/ml/policies/model.json] [--samples 256] [--horizon 30]
                             [--host pendel.local] [--port 9760] [--normal-priority] [--stay]
Everything else is py/remote_ctrl.py's (same UDP protocol version, packets, priority handling and logs; see its --help
and docs/remote.md). The Pi side is unchanged: ./swingup.sh --remote (and ./remote.sh) work with any of the PC
programs. All safety stays on the Pi: soft limits with the braking distance, theta_abort, the +-a_max clamp of every
reply, the link checks.

The model (ml/model.py) was fitted to the rig's own logs since the rebuild of 2026-12-04 (output-error fit, scored on
held-out runs). The controller is ml/mppi.MppiController on one engagement, as evaluated in the simulation:
  - every sample: an extended Kalman filter on the model estimates the angle, its rate and one constant disturbance
    (the upright offset and slow disturbances together) from the quantised angle and the commands the Pi applied; the
    estimate is carried over the replies in flight; the reply is the plan's feed-forward + LQR feedback, then the
    28.2 Hz notch, the v_max 0.42 m/s taper and +-7 m/s^2 (ml/shield.py);
  - every 5 samples (10 ms): a plan of --samples rollouts of the model over --horizon knots of 10 ms, with the
    soft limits, the braking distance and the abort angle in the cost. The planner runs in its own process: the
    reply to a sample never waits for it. A plan asked for at one knot is used from the next (one knot of latency, as
    simulated); one that is late is replaced by the last plan shifted by a knot (counted in ml.json).
At start the program times the planner on this PC and refuses to run if a plan takes more than 8 ms (p50).
It refuses to run if the Pi's PARAMS are not what it was tuned for: loop.ts 2 ms, a_max >= 7 m/s^2,
v_max >= 0.42 m/s, delay_ticks 1-7.
Logs: py/remote_ctrl.py's logs/<time>_remote-pc/, plus ml.json there (the model file and its sha256, the planner's
times, plans, misses and late plans, the PC's time per sample, the Pi's PARAMS).
"""

from __future__ import annotations

import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import remote_ctrl as rc                           # noqa: E402  (the plain PC program: protocol, loop, priority, logs)
from ml.remote import mppi_main                    # noqa: E402

DEFAULT = HERE / "ml" / "policies" / "model.json"

if __name__ == "__main__":
    sys.exit(mppi_main(rc, "remote_mppi", DEFAULT, __doc__))
