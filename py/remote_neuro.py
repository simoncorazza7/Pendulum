"""PC side of the remote controller with an EVOLVED NETWORK in place of the PID (a separate method; py/remote_ctrl.py
is the plain one, py/remote_pred.py the delay-compensated PID).

    python py/remote_neuro.py [--net py/neuro/nets/rig4_budget_seeded.json] [--host pendel.local] [--port 9760]
                              [--normal-priority] [--stay]
Everything else is py/remote_ctrl.py's (same UDP protocol version, packets, priority handling and logs; see its --help
and docs/remote.md). The Pi side is unchanged: ./swingup.sh --remote (and ./remote.sh) work with any of the three PC
programs. All safety stays on the Pi: soft limits with the braking distance, theta_abort, the +-a_max clamp of every
reply, the link checks.

The controller is a network evolved by ENS3 on the rig model (py/neuro/rig.py, docs/neuro_sim.md), run exactly as in
that model:
  - inputs  x / 0.15 m, theta / 12 deg, v / 0.3 m/s and (4-input nets) omega / 12 deg, where theta and omega are the
    Pi's (the SAMPLE packet's: the encoder angle with the upright trim, and the Pi's BD+LP2 velocity estimate);
  - one network update every meta.net_every ticks (5: 100 Hz) from the engagement on, the command held in between;
  - command a = 2.0 m/s^2 * u, u in [-1, 1], then pid_step's v_max taper (no authority toward a near v_max);
  - activities reset to 0 at every engagement (the Pi's epoch).
CATCH (default --catch pid): the network was evolved on catches within 3.5 deg and 0.4 rad/s of upright; a swing-up
hand-over comes at up to 10 deg and ~1 rad/s, and there the network alone overshoots, runs the cart to v_max (where the
taper leaves it no authority) and into the soft limit: 0 of 26 hand-overs held in the swing-up mirror. So the Pi's PID
(remote_ctrl's, with the Pi's i0 pre-load) catches every engagement, and the network takes over, with fresh
activities, once the state is inside what it was evolved on: >= 1 s engaged and, for the last 0.5 s, |theta| < 1.5 deg,
|omega| < 0.3 rad/s, |v| < 0.05 m/s. From then on only the network commands, to the end of the engagement. In the
mirror (40 rigs, delay 4) it took over at 1.6 s (median) in every run the PID had caught and held all of them to
balance_max. --catch none: the network from the first sample, as evolved (hand catches only).
These scalings belong to the network (they are what it was evolved on), so they are constants here, not the Pi's
PARAMS. The network keeps its own a_max and v_max (2.0 m/s^2, 0.3 m/s) whatever the Pi's limits: the Pi's clamp only
has to contain them. The program refuses to run if the Pi's loop.ts differs from the model's, or if the Pi's a_max or
v_max is below the model's (since Stage 0.9 on 2026-12-08 the Pi runs a_max 7.0 m/s^2; the PID catch uses it).
OUTPUT SCALE (--net-a-max, default 2.0 = as evolved): a = net_a_max * u, at most the Pi's a_max. In the rig model
(400 draws of rig.TEST at the remote delays 4-7, 20 s, 2026-12-08) 2.0 / 3.0 / 4.5 / 7.0 m/s^2 held 254 / 258 / 261 /
211 of 300: no gain up to 4.5 (within sampling noise), clearly worse at 7. The speed input stays v / 0.3 m/s and the
taper at 0.3 m/s whatever the scale (raising the input scaling to 0.42 alone dropped 162 -> 109 of 200).
NOTCH (--notch, default 28.2 Hz, 0 = off; Q 2): the Pi's 28 Hz notch (ctrl.notch_f, docs/notch.md) acts only on the
Pi's own PID, not on a command from the PC, so this program applies it itself: to the PID catch (PidParams.notch_f,
as on the Pi) and to the network's command every tick, before the taper (the held 100 Hz command is filtered at
500 Hz). It costs about 1.5 deg of phase at 1.5 Hz.
The Pi's shadow PID (|PC - local| in its status lines and remote.csv) differs from this command by design.
Logs: py/remote_ctrl.py's logs/<time>_remote-pc/, plus neuro.json there (which network, its sha256, the scalings).
"""

from __future__ import annotations

import argparse
import dataclasses
import hashlib
import json
import math
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import remote_ctrl as rc                           # noqa: E402  (the plain PC program: protocol, loop, priority, logs)

DEFAULT_NET = HERE / "neuro" / "nets" / "rig4_budget_seeded.json"
PID = rc.PidController                             # the catch; kept before install() puts the network in its place
NOTCH_F, NOTCH_Q = 28.2, 2.0                       # Hz; the Pi's ctrl.notch_f / notch_q (docs/notch.md)

# The rig model's command path and input scaling (py/neuro/rig.py RigSpec; the run.json of every rig run of 2026-11-19)
MODEL = {"ts": 0.002,                   # s, loop.ts
         "a_max": 2.0,                  # m/s^2, a = a_max u (balance.a_max)
         "v_max": 0.3,                  # m/s (balance.v_max), input scaling and the taper
         "v_taper": 0.25,               # fraction of v_max over which authority tapers (ctrl.v_taper)
         "x_max": 0.15,                 # m, input scaling (sup.x_max)
         "th_scale": math.pi / 15}      # rad (12 deg), angle and angular-velocity input scaling
TAKEOVER = {"t_min": 1.0,               # s engaged before the network may take over
            "t_hold": 0.5,              # s the state must stay inside the window
            "theta": math.radians(1.5), # rad
            "omega": 0.3,               # rad/s
            "v": 0.05}                  # m/s
EVENTS: list = []                       # take-overs (controller reset count, s engaged), for neuro.json


class Net:
    """neuro.net.NetController (timing 'immediate') in plain Python: a_i(t+1) = b_i + sum_j w_ij o_j(t), o = input
    for input units, tanh (class t) or the logistic (class s) for the others; u = tanh(a_out) or s(a_o1) - s(a_o2).
    py/test_remote_neuro.py checks it against NetController."""

    def __init__(self, d: dict):
        self.n_in, self.cls = int(d["n_in"]), d["cls"]
        if self.cls not in ("t", "s"):
            raise ValueError(f"unknown network class {self.cls!r}")
        n_out = 1 if self.cls == "t" else 2
        order = list(range(self.n_in)) + list(range(self.n_in, self.n_in + n_out)) + sorted(int(h) for h in d["hidden"])
        self.idx = {u: k for k, u in enumerate(order)}
        self.U = len(order)
        self.b = [0.0] * self.U
        for k, v in d["bias"].items():
            self.b[self.idx[int(k)]] = float(v)
        self.rows = [[] for _ in range(self.U)]        # per unit: (from, weight)
        for i, j, v in d["w"]:
            if int(i) < self.n_in:
                raise ValueError("a connection into an input unit")
            self.rows[self.idx[int(i)]].append((self.idx[int(j)], float(v)))
        self.out = [self.idx[u] for u in range(self.n_in, self.n_in + n_out)]
        self.reset()

    def _sig(self, a: float) -> float:
        return math.tanh(a) if self.cls == "t" else 0.5 * (1.0 + math.tanh(0.5 * a))

    def reset(self) -> None:
        self.a = [0.0] * self.U

    def step(self, inp) -> float:
        o = [inp[k] if k < self.n_in else self._sig(self.a[k]) for k in range(self.U)]
        self.a = [self.b[k] + sum(w * o[j] for j, w in self.rows[k]) if k >= self.n_in else 0.0 for k in range(self.U)]
        if self.cls == "t":
            return math.tanh(self.a[self.out[0]])
        s = lambda a: 0.5 * (1.0 + math.tanh(0.5 * a))   # noqa: E731
        return s(self.a[self.out[0]]) - s(self.a[self.out[1]])


class Notch:
    """pendel.control's notch (pid_step's), on its own: zero gain at f0, unity at DC, history primed on the first
    sample after reset() so it starts without a transient."""

    def __init__(self, f0: float, q: float, ts: float):
        self.c = rc.control.notch_coeffs(f0, q, ts)
        self.reset()

    def reset(self) -> None:
        self.h = None

    def step(self, x: float) -> float:
        if self.h is None:
            self.h = [x, x, x, x]                  # x1, x2, y1, y2
        b0, b1, b2, a1, a2 = self.c
        x1, x2, y1, y2 = self.h
        y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
        self.h = [x, x1, y, y1]
        return y


class NeuroController:
    """remote_ctrl.PidController's interface (__init__(prm), reset(i0), step(theta, omega, x, v) -> m/s^2) around a
    network, with the rig model's input scaling, update rate and command path."""

    def __init__(self, prm: dict, net: dict, catch: bool = True, notch_f: float = NOTCH_F,
                 net_a_max: float = MODEL["a_max"]):
        if abs(prm["ts"] - MODEL["ts"]) > 1e-9:
            raise SystemExit(f"remote_neuro: the Pi's ts = {prm['ts']:g}, the network was evolved for {MODEL['ts']:g}; "
                             f"not running it")
        for k in ("a_max", "v_max"):   # the network's command stays inside +-MODEL limits; the Pi's clamp must contain it
            if prm[k] < MODEL[k] - 1e-9:
                raise SystemExit(f"remote_neuro: the Pi's {k} = {prm[k]:g} is below the network's {MODEL[k]:g}; "
                                 f"not running it (restart the Pi side with at least the model's limits)")
        if not (0 < net_a_max <= prm["a_max"] + 1e-9):
            raise SystemExit(f"remote_neuro: --net-a-max {net_a_max:g} must be in (0, the Pi's a_max {prm['a_max']:g}]")
        if not (0 <= notch_f < 200):
            raise SystemExit(f"remote_neuro: --notch {notch_f:g} must be in [0, 200) Hz (0 = off)")
        self.a_max = net_a_max
        self.notch = Notch(notch_f, NOTCH_Q, MODEL["ts"]) if notch_f > 0 else None
        self.theta_ref = prm.get("theta_ref", 0.0)
        self.net = Net(net)
        if self.net.n_in not in (3, 4):
            raise SystemExit(f"remote_neuro: a rig network has 3 or 4 inputs, this one {self.net.n_in}")
        self.every = int(net.get("meta", {}).get("net_every", 5))
        self.pid = PID(prm) if catch else None     # the catch (remote_ctrl's PID on the Pi's PARAMS)
        if self.pid is not None and notch_f > 0:  # the notch the Pi's own PID would have
            self.pid.p = dataclasses.replace(self.pid.p, notch_f=notch_f, notch_q=NOTCH_Q)
        self.epochs = -1                          # resets so far (the Pi's epochs as this program saw them)
        self.reset()

    def reset(self, i0: float = 0.0) -> None:     # a new engagement: the PID catches (or the network from the start)
        if self.pid is not None:
            self.pid.reset(i0)
        self.net_on = self.pid is None
        self.engaged = 0                          # ticks of this engagement
        self.inside = 0                           # ticks in a row inside the take-over window
        self.epochs += 1
        self._net_reset()

    def _net_reset(self) -> None:                 # activities 0, network update on the next sample
        self.net.reset()
        self.k = 0
        self.a = 0.0
        self.raw = 0.0
        if self.notch is not None:
            self.notch.reset()

    def step(self, theta: float, omega: float, x: float, v: float) -> float:
        self.engaged += 1
        if not self.net_on:
            a = self.pid.step(theta, omega, x, v)
            T = TAKEOVER
            ok = abs(theta - self.theta_ref) < T["theta"] and abs(omega) < T["omega"] and abs(v) < T["v"]
            self.inside = self.inside + 1 if ok else 0
            ts = MODEL["ts"]
            if self.engaged * ts >= T["t_min"] - 1e-9 and self.inside * ts >= T["t_hold"] - 1e-9:
                self.net_on = True                # from the next sample on
                self._net_reset()
                EVENTS.append({"reset": self.epochs, "t_engaged": round(self.engaged * ts, 3)})
                print(f"remote_neuro: the NETWORK takes over after {self.engaged * ts:.2f} s of PID catch", flush=True)
            return a
        return self._net_step(theta, omega, x, v)

    def _net_step(self, theta: float, omega: float, x: float, v: float) -> float:
        m = MODEL
        if self.k % self.every == 0:
            th = theta - self.theta_ref
            inp = [x / m["x_max"], th / m["th_scale"], v / m["v_max"]]
            if self.net.n_in == 4:
                inp.append(omega / m["th_scale"])
            self.raw = self.a_max * self.net.step(inp)
            if self.notch is None:
                self.a = self._taper(self.raw, v)       # as in the rig model: tapered at the update, then held
        if self.notch is not None:
            self.a = self._taper(self.notch.step(self.raw), v)
        self.k += 1
        return self.a

    def _taper(self, a: float, v: float) -> float:
        m = MODEL
        w = m["v_taper"] * m["v_max"]                                      # rig.limit / pid_step's saturation
        hi = self.a_max * min(1.0, max(0.0, (m["v_max"] - v) / w))
        lo = -self.a_max * min(1.0, max(0.0, (m["v_max"] + v) / w))
        return min(hi, max(lo, a))


def install(net_path: pathlib.Path, catch: bool = True, notch_f: float = NOTCH_F,
            net_a_max: float = MODEL["a_max"]) -> dict:
    """Make remote_ctrl.main() build the network controller instead of the PID, and add neuro.json to its log."""
    raw = net_path.read_bytes()
    net = json.loads(raw)
    Net(net)                                                               # fail now on a malformed file
    info = {"net": str(net_path), "sha256": hashlib.sha256(raw).hexdigest(), "meta": net.get("meta", {}),
            "model": MODEL, "catch": "pid" if catch else "none", "takeover": TAKEOVER if catch else None,
            "takeovers": EVENTS, "notch": {"f": notch_f, "q": NOTCH_Q} if notch_f > 0 else None, "net_a_max": net_a_max}

    def make(prm: dict):
        info["pi_params"] = prm
        return NeuroController(prm, net, catch, notch_f, net_a_max)
    rc.PidController = make

    write_logs = rc.write_logs

    def write_logs_and_net(log_dir: pathlib.Path, *args) -> None:
        before = set(log_dir.glob("*_remote-pc")) if log_dir.is_dir() else set()
        write_logs(log_dir, *args)
        for d in sorted(set(log_dir.glob("*_remote-pc")) - before):
            (d / "neuro.json").write_text(json.dumps(info, indent=1))
    rc.write_logs = write_logs_and_net
    return net


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog="All other options are py/remote_ctrl.py's.")
    ap.add_argument("--net", default=str(DEFAULT_NET), help="the network (neuro.net.Genome JSON)")
    ap.add_argument("--catch", choices=("pid", "none"), default="pid",
                    help="pid (default): the PID catches, the network takes over inside its window; none: network only")
    ap.add_argument("--notch", type=float, default=NOTCH_F,
                    help=f"Hz, notch on the PID catch and the network's command (default {NOTCH_F}, the Pi's; 0 = off)")
    ap.add_argument("--net-a-max", type=float, default=MODEL["a_max"],
                    help=f"m/s^2, a = net_a_max * u (default {MODEL['a_max']}, as evolved; at most the Pi's a_max)")
    a, rest = ap.parse_known_args()
    p = pathlib.Path(a.net)
    try:
        net = install(p, a.catch == "pid", a.notch, a.net_a_max)
    except (OSError, ValueError, KeyError) as e:
        print(f"remote_neuro: cannot load {p}: {e}", file=sys.stderr)
        return 2
    meta = net.get("meta", {})
    print(f"remote_neuro: NETWORK controller {p.name} ({net['n_in']} inputs, class {net['cls']}, "
          f"{len(net['hidden'])} hidden, {len(net['w'])} connections), update every {meta.get('net_every', 5)} ticks; "
          f"evolved for delays {meta.get('delay_ticks', '?')} ticks; " +
          ("the PID catches, the network takes over within 1.5 deg / 0.3 rad/s / 0.05 m/s held 0.5 s"
           if a.catch == "pid" else "NETWORK ONLY from the first sample (--catch none)") +
          f"; output {a.net_a_max:g} m/s^2 * u; " + (f"notch {a.notch:g} Hz" if a.notch > 0 else "notch OFF"))
    sys.argv = [sys.argv[0]] + rest
    return rc.main()


if __name__ == "__main__":
    sys.exit(main())
