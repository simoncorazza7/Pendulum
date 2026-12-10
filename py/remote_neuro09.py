"""PC side of the remote controller with an ENS3 NETWORK EVOLVED AT THE STAGE 0.9 LIMITS in place of the PID (a separate
method: py/remote_neuro.py runs the 2 m/s^2 networks after a PID catch; py/remote_ctrl.py is the plain PID).

    python py/remote_neuro09.py [--net py/neuro/nets/stage09_4in.json] [--host pendel.local] [--port 9760]
                                [--normal-priority] [--stay]
Everything else is py/remote_ctrl.py's (same UDP protocol version, packets, priority handling and logs; see its --help
and docs/remote.md). The Pi side is unchanged: ./swingup.sh --remote (and ./remote.sh) work with any of the PC
programs. All safety stays on the Pi: soft limits with the braking distance, theta_abort, the +-a_max clamp of every
reply, the link checks.

The network (docs/neuro_sim.md section 9, py/neuro/stage09.py) was evolved by ENS3 on the simulated remote path of
py/ml/env.py at a_max 7 m/s^2, v_max 0.42 m/s, from swing-up hand-overs and hand catches alike. It runs here exactly as
it was evolved and evaluated (stage09.NetPolicy on one engagement, through ml/remote.py's Adapter):
  - inputs x / 0.15 m, theta / 12 deg, v / 0.42 m/s, omega / 12 deg (the Pi's theta with the trim and its BD+LP2
    omega, from the SAMPLE packet) and, for 5-input networks, clip(integral of x dt / 0.1 m s, +-1), reset at each
    engagement;
  - one update every meta.every samples (1: every sample), activities 0 at each engagement (the Pi's epoch);
  - command 7 m/s^2 * u, then the 28.2 Hz notch, the v_max 0.42 m/s taper and +-7 m/s^2 (ml/shield.py), the Pi PID's
    own output chain;
  - from the FIRST sample of every engagement: no PID catch.
It refuses to run if the Pi's PARAMS are not what the network was evolved for: loop.ts 2 ms, a_max >= 7 m/s^2,
v_max >= 0.42 m/s, delay_ticks 1-7.
Logs: py/remote_ctrl.py's logs/<time>_remote-pc/, plus ml.json there (the network file and its sha256, its meta, the
PC's time per sample, the Pi's PARAMS).
"""

from __future__ import annotations

import argparse
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import remote_ctrl as rc                           # noqa: E402  (the plain PC program: protocol, loop, priority, logs)
from ml.remote import Adapter, describe, install, time_controller  # noqa: E402
from neuro import stage09 as s9                    # noqa: E402
from neuro.net import Genome                       # noqa: E402

WHO = "remote_neuro09"
DEFAULT = HERE / "neuro" / "nets" / "stage09_4in.json"


def make_controller(g: Genome):
    return s9.NetPolicy([g], 1, int(g.meta.get("every", 1)))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog="All other options are py/remote_ctrl.py's.")
    ap.add_argument("--net", default=str(DEFAULT), help=f"the network (default {DEFAULT.name})")
    a, rest = ap.parse_known_args()
    p = pathlib.Path(a.net)
    try:
        g = Genome.load(p)
        g.check()
        if not g.meta.get("stage09"):
            raise ValueError("not a Stage 0.9 network (meta.stage09); the 2 m/s^2 networks run in py/remote_neuro.py")
        timing = time_controller(make_controller(g))
    except (OSError, ValueError, KeyError, TypeError) as e:
        print(f"{WHO}: cannot load {p}: {e}", file=sys.stderr)
        return 2
    every = int(g.meta.get("every", 1))
    info = {"controller": "neuro09", "net": describe(p), "meta": g.meta, "rows": g.rows(), "every": every,
            "a_scale": s9.A_SCALE, "scales": {"x": s9.X_SCALE, "theta": s9.TH_SCALE, "v": s9.V_SCALE, "int_x": s9.I_SCALE},
            "pc_us_per_sample": timing}
    install(rc, lambda prm: Adapter(prm, make_controller(g), WHO), info, WHO)
    print(f"{WHO}: NETWORK {p.name} ({g.n_in} inputs{', incl. the cart integral' if g.n_in == 5 else ''}, "
          f"{len(g.hidden)} hidden, {g.n_synapses()} connections), an update every {every} sample(s), command 7 m/s^2 * u, "
          f"then notch 28.2 Hz / v_max 0.42 m/s taper / +-7 m/s^2; from the first sample of every engagement (no PID "
          f"catch). PC time per sample: p50 {timing['p50_us']:.0f} us, p99 {timing['p99_us']:.0f} us", flush=True)
    sys.argv = [sys.argv[0]] + rest
    return rc.main()


if __name__ == "__main__":
    sys.exit(main())
