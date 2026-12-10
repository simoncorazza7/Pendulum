"""PC side of the remote controller with a PPO POLICY in place of the PID (a separate method: py/remote_ctrl.py is the
plain PID, py/remote_pred.py the delay-compensated PID, py/remote_neuro.py the evolved network; docs/ml_controllers.md).

    python py/remote_ppo.py [--policy py/ml/policies/ppo.json] [--host pendel.local] [--port 9760]
                            [--normal-priority] [--stay]
Everything else is py/remote_ctrl.py's (same UDP protocol version, packets, priority handling and logs; see its --help
and docs/remote.md). The Pi side is unchanged: ./swingup.sh --remote (and ./remote.sh) work with any of the PC
programs. All safety stays on the Pi: soft limits with the braking distance, theta_abort, the +-a_max clamp of every
reply, the link checks.

The policy was trained by proximal policy optimisation (ml/ppo.py) in a domain-randomised simulation of the remote path
(ml/env.py: every engagement its own plant, sensor, upright offset, link delay 4-7 ticks, late replies, disturbance).
It runs here exactly as it was trained and evaluated (ml/policy.PolicyController on one engagement): 19 features of the
samples received and the replies sent (ml/features.py), a 128-128 network every 5 samples (100 Hz), the command
7 m/s^2 * u held in between, then the 28.2 Hz notch, the v_max 0.42 m/s taper and +-7 m/s^2 (ml/shield.py, the Pi
PID's own output chain). It acts from the first sample of every engagement (swing-up hand-over or hand catch).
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

DEFAULT = HERE / "ml" / "policies" / "ppo.json"

if __name__ == "__main__":
    sys.exit(policy_main(rc, "remote_ppo", "ppo", DEFAULT, __doc__))
