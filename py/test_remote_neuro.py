"""Checks for py/remote_neuro.py (the network as the remote PC's controller). PC only, no hardware.

    .venv/Scripts/python py/test_remote_neuro.py
Prints PASS/FAIL per check; exit code 1 on failure.
"""

from __future__ import annotations

import json
import math
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import numpy as np

import remote_neuro as rn
from neuro import rig
from neuro.net import Batch, Genome, NetController

failures = 0


def check(name: str, ok: bool, detail: str = "") -> None:
    global failures
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}")
    failures += 0 if ok else 1


PRM = {"ts": 0.002, "a_max": 2.0, "v_max": 0.3, "theta_ref": 0.0}
# the Pi's PARAMS as remote_ctrl receives them (the golden packet's values; tests/golden/remote_packets.txt)
FULL = dict(PRM, kp=62.78, ki=96.75, kd=6.556, v_taper=0.25, i_max=1.0, i_delay=0.0, vel_fc=14.0, cart_kx=0.6,
            cart_kv=1.4, cart_theta_max=math.radians(4), cart_ki=0.2, cart_i_max=0.05, delay_ticks=4)


class Policy:
    """A NeuroController as a rig.run policy: rig.run calls act() once per network update, so every = 1 here."""

    def __init__(self, d: dict, K: int):
        self.d = d
        self.P = 1

    def reset(self, K: int) -> None:
        self.c = [rn.NeuroController(PRM, self.d, catch=False, notch_f=0) for _ in range(K)]   # act() = one update
        for c in self.c:
            c.every = 1

    def act(self, x, thm, v, om, dt):
        out = np.zeros_like(x)
        for k, c in enumerate(self.c):
            out[0, k] = c.step(float(thm[0, k]), float(om[0, k]), float(x[0, k]), float(v[0, k]))
        return out


def main() -> int:
    nets_dir = HERE / "neuro" / "nets"
    rng = np.random.default_rng(3)

    # 1. the plain-Python network is neuro.net.NetController, for every kept network (both classes, hidden units)
    worst = 0.0
    for f in sorted(nets_dir.glob("*.json")):
        d = json.loads(f.read_text(encoding="utf-8"))
        ref, mine = NetController(Genome.from_dict(d)), rn.Net(d)
        for _ in range(400):
            inp = rng.normal(0, 1.5, d["n_in"])
            worst = max(worst, abs(ref.step(inp) - mine.step(list(inp))))
        mine.reset()
        ref.reset()
        worst = max(worst, abs(ref.step(np.ones(d["n_in"])) - mine.step([1.0] * d["n_in"])))
    check("Net = NetController on every kept network, 400 random steps and after reset", worst < 1e-12,
          f"max |du| {worst:.1e}")

    # 2. closed loop on the rig model: the controller's command path (scaling, a_max, taper) gives rig.run's own result.
    #    2 s: the two sum in another order (1e-16), and in the unstable loop that grows until a count edge flips (first
    #    after 2.6 s on these draws); from there the runs part like any two runs of a quantised encoder.
    d = json.loads(rn.DEFAULT_NET.read_text(encoding="utf-8"))
    spec = rig.RigSpec(n_in=4)
    ics = rig.draw(np.random.default_rng(11), 8, rig.TEST, spec)
    ref = rig.run(Batch([Genome.from_dict(d)]), ics, spec, t_max=2.0)
    pol = Policy(d, 8)
    mine = rig.run(pol, ics, spec, t_max=2.0)
    dp = float(np.max(np.abs(ref["perf"] - mine["perf"])))
    dx = float(np.max(np.abs(ref["end_x"] - mine["end_x"])))
    check("NeuroController in rig.run = the network in rig.run (8 draws of rig.TEST, 2 s)", dp < 1e-6 and dx < 1e-6,
          f"max |d perf| {dp:.1e} s, |d end x| {dx:.1e} m, kept {int(ref['alive'].sum())}/8")

    # 3. one update every net_every ticks, the command held in between; reset restarts the count and the activities
    c = rn.NeuroController(PRM, d, catch=False, notch_f=0)
    a = [c.step(math.radians(1.0 + 0.1 * k), 0.2, 0.01, 0.0) for k in range(10)]
    held = a[0] == a[4] and a[5] == a[9] and a[0] != a[5]
    c.reset()
    a2 = c.step(math.radians(1.0), 0.2, 0.01, 0.0)
    check("update every 5 ticks, held in between; reset() starts again", held and a2 == a[0] and c.every == 5)

    # 4. the v_max taper: no authority toward a near v_max (the angle asks for +a_max)
    c = rn.NeuroController(PRM, d, catch=False)
    a_far = c.step(math.radians(8), 0.0, 0.0, 0.0)
    c.reset()
    a_near = c.step(math.radians(8), 0.0, 0.0, 0.3)
    check("v_max taper: +a near +a_max at v = 0, 0 at v = v_max", a_far > 1.9 and a_near == 0.0,
          f"{a_far:.3f}, {a_near:.3f} m/s^2")

    # 5. the Pi's limits must contain the model's: lower ones are refused, the Stage 0.9 limits leave the network as it was
    for k, low in (("a_max", 1.5), ("v_max", 0.25), ("ts", 0.004)):
        try:
            rn.NeuroController(dict(FULL, **{k: low}), d)
            ok = False
        except SystemExit:
            ok = True
        check(f"refuses a Pi with {k} {low:g}", ok)
    c_hi = rn.NeuroController(dict(PRM, a_max=7.0, v_max=0.42), d, catch=False)
    c_lo = rn.NeuroController(PRM, d, catch=False)
    same = True
    for k in range(500):
        st = (math.radians(3) * math.cos(0.02 * k), 0.1 * math.sin(0.02 * k), 0.05 * math.sin(0.01 * k),
              0.29 * math.sin(0.03 * k))
        same &= c_hi.step(*st) == c_lo.step(*st)
    check("Pi at 7 m/s^2 / 0.42 m/s: the network's commands are those at 2 / 0.3", same)

    # 6. catch: the PID's command (remote_ctrl's, with i0) until the state stays inside the window; then the network
    c, pid = rn.NeuroController(FULL, d), rn.rc.PidController(FULL)
    pid.p = rn.dataclasses.replace(pid.p, notch_f=rn.NOTCH_F, notch_q=rn.NOTCH_Q)     # the Pi's PID has the notch
    c.reset(0.01)
    pid.reset(0.01)
    same = True
    for k in range(300):                        # 0.6 s outside the window (6 deg decaying, v 0.1 m/s)
        th = math.radians(6) * 0.99 ** k
        same &= abs(c.step(th, -0.3, 0.02, 0.1) - pid.step(th, -0.3, 0.02, 0.1)) < 1e-12
    check("catch: the PID's own commands (with the Pi's i0) while outside the window", same and not c.net_on)
    n_ev = len(rn.EVENTS)
    k_on = None
    for k in range(600):                        # then a quiet state, inside the window
        c.step(math.radians(0.5), 0.05, 0.01, 0.01)
        if c.net_on and k_on is None:
            k_on = k
    check("take-over after 0.5 s inside the window (engaged 1.1 s >= 1 s), one event logged",
          k_on == 249 and len(rn.EVENTS) == n_ev + 1 and rn.EVENTS[-1] == {"reset": 1, "t_engaged": 1.1},
          f"ticks inside {None if k_on is None else k_on + 1}, event {rn.EVENTS[-1] if rn.EVENTS else None}")
    c.reset()
    ref = rn.NeuroController(FULL, d, catch=False)
    c.net_on = True                              # straight to the network, fresh activities
    a1 = [c.step(math.radians(0.5 + 0.1 * k), 0.05, 0.01, 0.01) for k in range(12)]
    a2 = [ref.step(math.radians(0.5 + 0.1 * k), 0.05, 0.01, 0.01) for k in range(12)]
    c.reset()
    check("after the take-over the network's own command (fresh activities); reset() goes back to the PID catch",
          max(abs(p - q) for p, q in zip(a1, a2)) < 1e-12 and not c.net_on)

    # 8. the notch (default on, the Pi's 28.2 Hz): on the PID catch as on the Pi, and on the network's command every
    #    tick; a constant passes unchanged from the first sample; notch_f=0 is the old command path exactly
    c = rn.NeuroController(FULL, d)
    check("notch on by default: the PID catch has the Pi's notch_f / notch_q",
          c.pid.p.notch_f == rn.NOTCH_F and c.pid.p.notch_q == rn.NOTCH_Q and c.notch is not None)
    n = rn.Notch(rn.NOTCH_F, rn.NOTCH_Q, 0.002)
    y = [n.step(math.sin(2 * math.pi * rn.NOTCH_F * 0.002 * k)) for k in range(3000)]
    n.reset()
    yl = [n.step(math.sin(2 * math.pi * 1.5 * 0.002 * k)) for k in range(3000)]
    n.reset()
    dc = [n.step(0.7) for _ in range(50)]
    g28, g15 = max(abs(v) for v in y[2000:]), max(abs(v) for v in yl[2000:])
    check("Notch: 28.2 Hz removed, 1.5 Hz passed, a constant from the first sample",
          g28 < 1e-3 and 0.99 < g15 < 1.01 and max(abs(v - 0.7) for v in dc) < 1e-12,
          f"gain 28.2 Hz {g28:.1e}, 1.5 Hz {g15:.4f}")
    on, off = rn.NeuroController(PRM, d, catch=False), rn.NeuroController(PRM, d, catch=False, notch_f=0)
    a_on, a_off = [], []
    for k in range(2000):                       # 1 deg at 1 Hz plus a 2-count wobble at 28.2 Hz
        th = (math.radians(1) * math.sin(2 * math.pi * 1.0 * 0.002 * k)
              + 2 * 2 * math.pi / 2400 * math.sin(2 * math.pi * 28.2 * 0.002 * k))
        a_on.append(on.step(th, 0.0, 0.0, 0.0))
        a_off.append(off.step(th, 0.0, 0.0, 0.0))

    def band(a, lo, hi):
        z = np.asarray(a[500:]) - np.mean(a[500:])
        F, f = np.fft.rfft(z), np.fft.rfftfreq(len(z), 0.002)
        F[(f < lo) | (f > hi)] = 0
        return float(np.fft.irfft(F, len(z)).std())
    b_on, b_off, l_on, l_off = band(a_on, 20, 35), band(a_off, 20, 35), band(a_on, 0.3, 5), band(a_off, 0.3, 5)
    check("network command: the 20-35 Hz band cut, the balance band (0.3-5 Hz) kept within 5 %",
          b_on < 0.5 * b_off and abs(l_on / l_off - 1) < 0.05,
          f"20-35 Hz {b_off:.3f} -> {b_on:.3f}, 0.3-5 Hz {l_off:.3f} -> {l_on:.3f} m/s^2")

    # 9. --net-a-max: a = net_a_max u (the taper scales with it); above the Pi's a_max refused
    c2, c4 = (rn.NeuroController(dict(PRM, a_max=7.0, v_max=0.42), d, catch=False, notch_f=0, net_a_max=s)
              for s in (2.0, 4.0))
    r = [c4.step(math.radians(0.3 * k), 0.0, 0.0, 0.0) / c2.step(math.radians(0.3 * k), 0.0, 0.0, 0.0)
         for k in range(1, 6)]
    try:
        rn.NeuroController(PRM, d, catch=False, net_a_max=3.0)
        refused = False
    except SystemExit:
        refused = True
    check("--net-a-max 4 doubles the command of 2; above the Pi's a_max refused",
          max(abs(x - 2) for x in r) < 1e-9 and refused, f"ratios {[round(x, 6) for x in r]}")

    # 7. install(): remote_ctrl.main() builds the network controller, whose catch is still the plain PID
    pid_cls, logs = rn.rc.PidController, rn.rc.write_logs
    try:
        rn.install(rn.DEFAULT_NET)
        c = rn.rc.PidController(FULL)
        ok = isinstance(c, rn.NeuroController) and type(c.pid) is pid_cls
    finally:
        rn.rc.PidController, rn.rc.write_logs = pid_cls, logs
    check("install(): remote_ctrl builds the network controller; its catch is remote_ctrl's own PID", ok)

    print(f"\n{'all passed' if failures == 0 else f'{failures} FAILED'}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
