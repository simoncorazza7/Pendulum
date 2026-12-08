"""The 28 Hz notch on the PID output (docs/notch.md): what it costs, and what it buys against the drive-side mode.

    .venv/Scripts/python py/notch_study.py [margins] [tolerance] [saturated] [replay]      (default: all four)

margins    loop model (pendel.linear, BD+LP2 14 Hz): phase and delay margins, and the command a 1-count wobble produces
           at 25 / 28.2 / 32 Hz, for the 14 Hz filter, a 10 Hz filter, and the notch at several Q.
tolerance  time simulation (linear, no saturation): the strongest resonance in the measured angle the loop takes before
           a 15-60 Hz oscillation grows, per mode frequency, without and with the notch. The mode
           q'' + 2 zeta ws q' + ws^2 q = -kq ws^2 (a - a_slow) adds to the angle the encoder reads; it feels only the
           changing part of the cart acceleration (a_slow: 1st-order low-pass at 5 Hz) and has the sign that makes the
           loop pump it. kq (rad per m/s^2) is the strength.
saturated  the same mode at 2x and 3x the no-notch limit, with count quantisation and the +-a_max clip, a_max 2 and 7.
replay     the rig run 2026-12-08T12-18-33 (attempt 1, a_max 7): its measured angle, cart state and velocity estimate
           through the cascade PID with and without the notch (open loop: the command each would have sent).
"""

from __future__ import annotations

import csv
import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import numpy as np

from pendel.control import PidParams, PidState, cascade_step, design_gains, pid_step
from pendel.estimators import BdLp2

ROOT = pathlib.Path(__file__).resolve().parent.parent
TS, W0, BJ, G = 0.002, 4.97, 0.054, 9.81          # s; plant.w0, plant.bJ (2026-11-02 pivot); m/s^2
Q = 2 * math.pi / 2400                             # rad per count
KP, KI, KD = design_gains(W0, BJ, 2 * W0, 0.7, 0.5 * W0)
NOTCH_F, NOTCH_Q = 28.2, 2.0                       # Hz; the rig's mode: 27.8-28.6 Hz (stage1_demo.md, 12-08 run)
SUB = 20                                           # plant substeps per tick
ZETA = 0.02                                        # damping of the simulated mode
RUN = ROOT / "logs" / "2026-12-08T12-18-33_balance"


def notch_response(f0: float, q: float, f) -> np.ndarray:
    w = 2 * math.pi * f0 * TS
    al = math.sin(w) / (2 * q)
    c = math.cos(w)
    z = np.exp(1j * 2 * math.pi * np.asarray(f) * TS)
    return (1 - 2 * c / z + 1 / z ** 2) / ((1 + al) - 2 * c / z + (1 - al) / z ** 2)


def margins() -> None:
    from fc_study import ctrl_gain
    from pendel.linear import build_loop
    from zeta_study import DELAY, PLANT_LIN, W0 as W0Z, pid_for
    print("## Loop model: cost and gain at the mode")
    print("| design | phase margin | at | delay margin | command per count at 25 / 28.2 / 32 Hz (m/s^2) |")
    print("|---|---|---|---|---|")
    for lab, fc, q in (("14 Hz filter (now)", 14, None), ("10 Hz filter", 10, None), ("14 Hz + notch Q 1", 14, 1.0),
                       ("14 Hz + notch Q 2", 14, 2.0), ("14 Hz + notch Q 3", 14, 3.0)):
        pid0 = pid_for(2 * W0Z, 0.7, 0.5 * W0Z)
        pid = pid0.__class__(**{**pid0.__dict__, "vel_fc": float(fc)})
        loop = build_loop(PLANT_LIN, pid, TS, DELAY, eps_int=1e-9, est="lp2", est_fc=fc)
        f = np.logspace(-2, math.log10(0.5 / TS * 0.999), 20000)
        L = loop.L(2 * math.pi * f) * (notch_response(NOTCH_F, q, f) if q else 1)
        idx = np.where(np.diff(np.sign(np.abs(L) - 1)))[0]
        pm_f, pm = min(((f[i], 180 - abs(np.angle(L[i], deg=True))) for i in idx), key=lambda t: t[1])
        n = (lambda x: abs(notch_response(NOTCH_F, q, x))) if q else (lambda x: 1.0)
        c = [ctrl_gain(pid, fc, x) * n(x) for x in (25.0, 28.2, 32.0)]
        print(f"| {lab} | {pm:.0f} deg | {pm_f:.2f} Hz | {math.radians(pm) / (2 * math.pi * pm_f) * 1e3:.0f} ms | "
              f"{c[0]:.2f} / {c[1]:.2f} / {c[2]:.2f} |")
    print()


def simulate(kq: float, fs: float, notch: bool, a_max: float = 1e3, quant: bool = False, T: float = 6.0,
             th0: float = math.radians(0.5)) -> tuple[np.ndarray, bool]:
    """Linear pendulum + the mode in the measured angle + BD+LP2 14 Hz + the PID. Returns (a_cmd per tick, fell)."""
    p = PidParams(kp=KP, ki=KI, kd=KD, a_max=a_max, v_max=1e3, i_max=1.0, vel_fc=14.0,
                  notch_f=NOTCH_F if notch else 0.0, notch_q=NOTCH_Q)
    s, est = PidState(), BdLp2(TS, 14.0)
    th, om, q, qd, a_act, a_slow = th0, 0.0, 0.0, 0.0, 0.0, 0.0
    bs = 1 - math.exp(-2 * math.pi * 5.0 * TS / SUB)
    ws = 2 * math.pi * fs
    out = []
    for k in range(int(T / TS)):
        c = (th + q) / Q
        if quant:
            c = math.floor(c + 0.5)
        w = est.update(k * TS, c, None)
        a, s, _ = pid_step(p, s, c * Q, 0.0, TS, vel_est=w)
        out.append(a)
        if abs(th) > 0.4:
            return np.array(out), True
        h = TS / SUB
        for _ in range(SUB):                                    # a takes effect from the next tick (ZOH)
            al = W0 * W0 * th - BJ * om - W0 * W0 / G * a_act
            a_slow += bs * (a_act - a_slow)
            qa = -2 * ZETA * ws * qd - ws * ws * q - kq * ws * ws * (a_act - a_slow)
            th, om = th + h * om, om + h * al
            q, qd = q + h * qd, qd + h * qa
        a_act = a
    return np.array(out), False


def band(a: np.ndarray, t0: float, t1: float, lo: float, hi: float) -> float:
    seg = a[int(t0 / TS):int(t1 / TS)]
    F = np.fft.rfftfreq(len(seg), TS)
    A = np.fft.rfft((seg - seg.mean()) * np.hanning(len(seg)))
    return math.sqrt(2 * np.sum(np.abs(A[(F >= lo) & (F < hi)]) ** 2)) / np.sum(np.hanning(len(seg)))


def unstable(kq: float, fs: float, notch: bool) -> bool:
    a, fell = simulate(kq, fs, notch)
    return fell or band(a, 5.0, 6.0, 15, 60) > 1.5 * band(a, 1.0, 2.0, 15, 60) + 1e-9


def tolerated(fs: float, notch: bool) -> float:
    lo, hi = 0.0, 1e-5
    while not unstable(hi, fs, notch):
        lo, hi = hi, hi * 2
        if hi > 0.05:
            return math.inf
    for _ in range(14):
        mid = 0.5 * (lo + hi)
        lo, hi = (lo, mid) if unstable(mid, fs, notch) else (mid, hi)
    return 0.5 * (lo + hi)


def tolerance() -> float:
    print(f"## Tolerated mode strength kq (rad per m/s^2), damping {ZETA}")
    print("| mode at | no notch | notch 28.2 Hz, Q 2 | ratio |")
    print("|---|---|---|---|")
    k282 = math.nan
    for fs in (24.0, 26.0, 27.8, 28.2, 28.6, 30.0, 32.0):
        k0, k1 = tolerated(fs, False), tolerated(fs, True)
        if fs == 28.2:
            k282 = k0
        print(f"| {fs:.1f} Hz | {k0:.2e} | {k1:.2e} | {k1 / k0:.1f}x |", flush=True)
    print()
    return k282


def saturated(k0: float) -> None:
    print(f"## Quantised, clipped at +-a_max, mode at 28.2 Hz (no-notch limit kq {k0:.2e}), 20 s")
    print("| strength | a_max | notch | result | max abs a | saturated | 20-40 Hz rms, first / last s |")
    print("|---|---|---|---|---|---|---|")
    for mult in (2.0, 3.0):
        for a_max in (2.0, 7.0):
            for notch in (False, True):
                a, fell = simulate(k0 * mult, 28.2, notch, a_max=a_max, quant=True, T=20.0)
                t = len(a) * TS
                hf = [band(a, s, s + 1, 20, 40) for s in range(0, max(1, int(t) - 1))]
                print(f"| {mult:g}x | {a_max:g} | {'on' if notch else 'off'} | {'fell at %.1f s' % t if fell else 'held'} | "
                      f"{abs(a).max():.2f} | {np.mean(np.abs(a) >= a_max - 1e-9) * 100:.0f} % | {hf[0]:.2f} / {hf[-1]:.2f} |",
                      flush=True)
    print()


def replay() -> None:
    if not (RUN / "data.csv").exists():
        print(f"## Replay: {RUN.name} not in logs/ (py/fetch_runs.py {RUN.name})")
        return
    cfg = {}
    for line in open(RUN / "config_used.conf", encoding="utf-8"):
        line = line.split("#")[0].strip()
        if "=" in line:
            k, v = line.split("=", 1)
            cfg[k.strip()] = v.strip()
    w0, bJ = float(cfg["plant.w0"]), float(cfg["plant.bJ"])
    kp, ki, kd = design_gains(w0, bJ, float(cfg["ctrl.wc_over_w0"]) * w0, float(cfg["ctrl.zeta"]),
                              float(cfg["ctrl.p_over_w0"]) * w0)
    base = dict(kp=kp, ki=ki, kd=kd, a_max=float(cfg["balance.a_max"]), v_max=float(cfg["balance.v_max"]),
                v_taper=float(cfg["ctrl.v_taper"]), i_max=float(cfg["ctrl.i_max"]), vel_fc=float(cfg["ctrl.est_fc"]),
                cart_kx=float(cfg["ctrl.cart_kx"]), cart_kv=float(cfg["ctrl.cart_kv"]),
                cart_theta_max=math.radians(float(cfg["ctrl.cart_theta_max_deg"])), cart_ki=float(cfg["ctrl.cart_ki"]),
                cart_i_max=math.radians(float(cfg["ctrl.cart_i_max_deg"])))
    with open(RUN / "data.csv") as f:
        rd = csv.reader(f)
        h = next(rd)
        ix = {k: i for i, k in enumerate(h)}
        d = np.array([[float(x[ix[c]]) for c in ("attempt", "swing_phase", "theta", "omega", "x", "v", "a_cmd")]
                      for x in rd])
    d = d[(d[:, 0] == 1) & (d[:, 1] == 2)]                 # attempt 1, balancing

    def run(notch: bool) -> np.ndarray:
        p = PidParams(**base, notch_f=NOTCH_F if notch else 0.0, notch_q=NOTCH_Q)
        s, out = PidState(), []
        for th, om, x, v in d[:, 2:6]:
            _, s, dbg = cascade_step(p, s, th, x, v, TS, vel_est=om)
            out.append(dbg["u"])
        return np.array(out)

    rec, u0, u1 = d[:, 6], run(False), run(True)
    print(f"## Replay of {RUN.name}, attempt 1 (balanced 22.8 s at a_max {base['a_max']:g}, then fell)")
    print("Open loop: the command each controller computes from the same measurements. After ~19 s the measurements "
          "are those of the runaway, so only the onset is meaningful.")
    print("| window | recorded, 20-40 Hz rms | replay no notch | replay notch | 0.3-5 Hz rms no notch / notch |")
    print("|---|---|---|---|---|")
    for t0, t1 in ((2, 10), (10, 18), (18, 19), (19, 20)):
        i0, i1 = int(t0 / TS), min(len(rec), int(t1 / TS))
        r, a, b = rec[i0:i1], u0[i0:i1], u1[i0:i1]
        print(f"| {t0}-{t1} s | {band(r, 0, 99, 20, 40):.3f} | {band(a, 0, 99, 20, 40):.3f} | {band(b, 0, 99, 20, 40):.3f} | "
              f"{band(a, 0, 99, 0.3, 5):.3f} / {band(b, 0, 99, 0.3, 5):.3f} |")
    print()


def main() -> None:
    sys.stdout.reconfigure(encoding="utf-8")
    what = set(sys.argv[1:]) or {"margins", "tolerance", "saturated", "replay"}
    print(f"PID Kp {KP:.2f} Ki {KI:.2f} Kd {KD:.3f}; notch {NOTCH_F} Hz, Q {NOTCH_Q}\n")
    if "margins" in what:
        margins()
    k0 = 8.29e-05                                   # the no-notch limit at 28.2 Hz from `tolerance` (2026-12-08)
    if "tolerance" in what:
        k0 = tolerance()
    if "saturated" in what:
        saturated(k0)
    if "replay" in what:
        replay()


if __name__ == "__main__":
    main()
