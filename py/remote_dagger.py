"""PC side of the remote controller with a DAGGER STUDENT network in place of the PID (a separate method:
py/remote_ctrl.py is the plain PID, py/remote_ppo.py and py/remote_mppi.py the other learned controllers;
docs/ml_controllers.md).

    python py/remote_dagger.py [--policy py/ml/policies/dagger.json] [--host pendel.local] [--port 9760]
                               [--normal-priority] [--stay]
Everything else is py/remote_ctrl.py's (same UDP protocol version, packets, priority handling and logs; see its --help
and docs/remote.md). The Pi side is unchanged: ./swingup.sh --remote (and ./remote.sh) work with any of the PC
programs. All safety stays on the Pi: soft limits with the braking distance, theta_abort, the +-a_max clamp of every
reply, the link checks.

The network was trained by imitation (ml/dagger.py, DAgger): an MPPI expert that plans from the simulation's true state,
plant and disturbance with 512 rollouts every 10 ms (it could never run on the rig) labelled the states the network
itself visited, iteration after iteration. It runs here exactly as it was trained and evaluated
(ml/policy.PolicyController on one engagement): the same 19 features as the PPO policy without its previous output
(ml/features.py), a 128-128 network every sample, the command 7 m/s^2 * u, then the 28.2 Hz notch, the v_max 0.42 m/s
taper and +-7 m/s^2 (ml/shield.py). It acts from the first sample of every engagement.
It refuses to run if the Pi's PARAMS are not what it was trained for: loop.ts 2 ms, a_max >= 7 m/s^2,
v_max >= 0.42 m/s, delay_ticks 1-7.
Logs: py/remote_ctrl.py's logs/<time>_remote-pc/, plus ml.json there (the policy file and its sha256, its training
meta, the PC's time per sample, the Pi's PARAMS).
"""

from __future__ import annotations

import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import remote_ctrl as rc                           # noqa: E402  (the plain PC program: protocol, loop, priority, logs)
from ml.remote import policy_main                  # noqa: E402

DEFAULT = HERE / "ml" / "policies" / "dagger.json"

if __name__ == "__main__":
    sys.exit(policy_main(rc, "remote_dagger", "dagger", DEFAULT, __doc__))
