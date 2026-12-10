"""Algorithm 2, part 1: a dynamics model learned from the rig's own logs (model-based reinforcement learning needs one).

Data, all since the rebuild of 2026-12-04 (about 1.3 million ticks):
  - balance runs (logs/2026-12-0*_balance): swing-up kick, pump, brake and damp-out (large angles, the cart working
    hard) and the balance after hand-overs and hand catches, local and remote;
  - the Stage 0.9 actuator runs of 2026-12-08 (logs/2026-12-08T1*_actuator): acceleration profiles up to 10 m/s^2
    with the pendulum hanging free: open loop, the cleanest excitation there is.
In each tick the log has the angle (counts) and a_cmd, the acceleration sent: the Axis's logged speed integrates a_cmd
exactly (v(k+1) - v(k) = a_cmd(k) ts, rms 0.008 m/s^2 on 12-05), so a_cmd is the cart's acceleration.

Model (continuous time; env.py's plant with a per-run upright offset):
    theta'' = w0^2 sin th - kc a(t - tau) cos th - bJ th' - c sgn(th') - w0^2 delta_run cos th  [+ r(th, th', a, x, v)]
Found on the way (2026-12-09):
  - the counts carry the ~28 Hz drive ripple (+-1 count while the cart works): twice differentiated it is ~80 rad/s^2
    and buries theta'' near upright (a 40 ms Savitzky-Golay fit left 55 rad/s^2 rms). Everything here goes through a
    zero-phase 12 Hz low-pass first (the regressors too: consistent filtering);
  - near upright the data are closed loop (a follows the measured angle, its quantisation noise included): an
    equation-error fit there is biased (hand-catch balances alone: w0 5.3, kc 3.96, negative damping);
  - the latency tau trades off against the damping bJ and is barely identifiable (residuals within 1 % from 0 to 6
    ms); on the open-loop actuator runs with bJ at its free-swing value 0.054 it comes out ~0.75 ms. It is held at
    0.5 ms here (the step thread's compute delay, as env.py has it): no hidden actuation lag.
Fit, on the training runs (the held-out runs score only):
  1. equation error on the large-angle data (|theta| > 0.5 rad from upright), linear least squares;
  2. output error: 200 ms windows simulated open loop from the filtered state with the logged commands, as many near
     upright as swinging, nonlinear least squares (scipy) from step 1: this is what a planner needs to be right;
  3. residual r: an ensemble of 5 small MLPs on what step 2 leaves in theta'' (kept only if it predicts the held-out
     runs better).
Score: held-out runs, the angle predicted open loop over 50 / 100 / 200 ms (each run's offset fitted alone, as the
planner estimates it online), against the config's model (plant.* values of the 2026-11-02 pivot).

Usage (from py/):  python -m ml.model fit [--out ml/policies/model.json]
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import time

import numpy as np
from scipy.optimize import least_squares
from scipy.signal import butter, sosfiltfilt

from .env import G
from .nn import MLP, Adam, Normaliser

LOGS = pathlib.Path(__file__).resolve().parents[2] / "logs"
TS = 0.002                                                   # s
Q = 2 * math.pi / 2400                                       # rad per count
COLS = ["tick", "mode", "theta", "x", "v", "a_cmd", "sent", "driver", "swing_phase"]
ACT_COLS = ["tick", "counts", "x", "v", "a_cmd", "sent", "driver"]
HOLD_OUT = ("2026-12-04T15-44-56_balance", "2026-12-08T13-32-28_balance", "2026-12-08T14-16-56_balance")
CONFIG = {"w0": 4.97, "kc": 4.97 ** 2 / G, "bJ": 0.054, "c": 0.168, "tau": 0.0005}    # plant.* (2026-11-02 pivot)
TAU = 0.0005                                                 # s, held (see above)
LP_FC = 12.0                                                 # Hz: zero-phase low-pass of the angle (and the regressors)
EDGE = 50                                                    # ticks dropped at both ends of a segment (filter transients)
HIST = 2                                                     # ticks of command history per window
RES_IN = 7
_SOS = butter(4, LP_FC, fs=1 / TS, output="sos")


def lowpass(y: np.ndarray) -> np.ndarray:
    """Zero-phase 4th-order Butterworth at LP_FC (8th order after filtfilt: -59 dB at 28 Hz)."""
    return sosfiltfilt(_SOS, y)


# --- data ----------------------------------------------------------------------------------------------------------
def _read(d: pathlib.Path, cols: list) -> dict | None:
    head = (d / "data.csv").open().readline().strip().split(",")
    if not all(c in head for c in cols):
        return None
    a = np.loadtxt(d / "data.csv", delimiter=",", skiprows=1, usecols=[head.index(c) for c in cols], ndmin=2)
    if len(a) < 1000:
        return None
    return {c: a[:, i] for i, c in enumerate(cols)} | {"name": d.name}


def _segment(run: dict, ok: np.ndarray, th: np.ndarray, min_len: int = 300) -> list[dict]:
    ok = ok & (run["sent"] == 1) & (run["driver"] == 1) & (np.abs(run["x"]) < 0.19) & (np.abs(run["v"]) < 1.5)
    ok &= np.r_[True, np.diff(run["tick"]) == 1]
    out = []
    edges = np.flatnonzero(np.diff(np.r_[0, ok.astype(int), 0]))
    for i0, i1 in zip(edges[::2], edges[1::2]):
        if i1 - i0 < min_len:
            continue
        s = {"th": np.unwrap(th[i0:i1]), "a": run["a_cmd"][i0:i1].copy(), "x": run["x"][i0:i1].copy(),
             "v": run["v"][i0:i1].copy(), "run": run["name"]}
        s["th_s"] = lowpass(s["th"])
        s["om"] = np.gradient(s["th_s"], TS)
        s["al"] = np.gradient(s["om"], TS)
        out.append(s)
    return out


def segments(run: dict) -> list[dict]:
    """A balance run: swing-up phases (kick, pump, balance, brake, damp-out) and engaged balance after a hand catch;
    not IDLE/ARMED with the driver holding the cart (the pendulum may be in someone's hand there)."""
    ok = ((run["swing_phase"] >= 0) & (run["swing_phase"] <= 4)) | (run["mode"] == 2)
    return _segment(run, ok, run["theta"])


def actuator_segments(run: dict) -> list[dict]:
    """An actuator run: the pendulum hangs (theta = pi + the counts from where it rested; theta_sign +1)."""
    rest = np.median(run["counts"][:200])
    return _segment(run, np.ones(len(run["tick"]), bool), math.pi + (run["counts"] - rest) * Q)


def load_all(since: str = "2026-12-04") -> tuple[list, list]:
    train, held = [], []
    for d in sorted(LOGS.iterdir()):
        if not d.is_dir() or d.name < since or not (d / "data.csv").exists():
            continue
        if d.name.endswith("_balance"):
            run = _read(d, COLS)
            if run is not None:
                (held if d.name in HOLD_OUT else train).extend(segments(run))
        elif d.name.endswith("_actuator"):
            run = _read(d, ACT_COLS)
            if run is not None:
                train.extend(actuator_segments(run))
    return train, held


def shifted(a: np.ndarray, tau: float) -> np.ndarray:
    """The tick-mean of a(t - tau) for a piecewise-constant command (a[k] acts over tick k); 0 <= tau < 1 tick."""
    f = tau / TS
    return (1 - f) * a + f * np.r_[a[0], a[:-1]]


def upright(th: np.ndarray, lim: float = 0.35) -> np.ndarray:
    return np.abs(np.remainder(th + math.pi, 2 * math.pi) - math.pi) < lim


# --- the physics model --------------------------------------------------------------------------------------------
def fit_equation(segs: list) -> dict:
    """Linear least squares on the large-angle data (|theta| > 0.5 rad from upright): regressors [sin th, a cos th, th',
    sgn th', cos th per run] through the same low-pass as theta''."""
    runs = sorted({s["run"] for s in segs})
    Xs, ys = [], []
    for s in segs:
        th, om = s["th_s"], s["om"]
        X = np.stack([lowpass(np.sin(th)), lowpass(shifted(s["a"], TAU) * np.cos(th)), om, lowpass(np.tanh(om / 0.05))], 1)
        R = np.zeros((len(th), len(runs)))
        R[:, runs.index(s["run"])] = lowpass(np.cos(th))
        m = ~upright(th, 0.5)
        m[:EDGE], m[-EDGE:] = False, False
        Xs.append(np.concatenate([X, R], 1)[m])
        ys.append(s["al"][m])
    X, y = np.concatenate(Xs), np.concatenate(ys)
    p, *_ = np.linalg.lstsq(X, y, rcond=None)
    return {"w0": math.sqrt(p[0]), "kc": -p[1], "bJ": -p[2], "c": -p[3], "tau": TAU,
            "delta": {r: float(-p[4 + i] / p[0]) for i, r in enumerate(runs)},
            "eq_rms": float(np.sqrt(np.mean((y - X @ p) ** 2))), "n": int(len(y))}


def windows(segs: list, H: int, step: int, up: bool | None = None, max_n: int | None = None, seed: int = 0) -> dict:
    """Open-loop windows of H ticks: the start state from the low-passed angle, the commands (with HIST ticks of history),
    the low-passed angle to compare with (the ripple is a sensor artefact, not dynamics)."""
    rows = []
    for s in segs:
        for i in range(EDGE + HIST, len(s["th"]) - H - EDGE, step):
            if up is not None and bool(upright(s["th_s"][i:i + 1])[0]) != up:
                continue
            rows.append((s, i))
    if max_n is not None and len(rows) > max_n:
        rng = np.random.default_rng(seed)
        rows = [rows[j] for j in rng.choice(len(rows), max_n, replace=False)]
    w = {"th0": np.array([s["th_s"][i] for s, i in rows]), "om0": np.array([s["om"][i] for s, i in rows]),
         "A": np.array([s["a"][i - HIST:i + H] for s, i in rows]), "TH": np.array([s["th_s"][i + 1:i + H + 1] for s, i in rows]),
         "X": np.array([s["x"][i:i + H] for s, i in rows]), "V": np.array([s["v"][i:i + H] for s, i in rows]),
         "run": np.array([s["run"] for s, i in rows])}
    return w


def cat(*ws) -> dict:
    return {k: np.concatenate([w[k] for w in ws]) for k in ws[0]}


def simulate(p: dict, w: dict, delta: np.ndarray, residual=None, sub: int = 4) -> np.ndarray:
    """Angles at the ends of the H ticks of every window (vectorised over windows)."""
    th, om = w["th0"].copy(), w["om0"].copy()
    H = w["TH"].shape[1]
    out = np.zeros((len(th), H))
    w2, kc, bJ, c = p["w0"] ** 2, p["kc"], p["bJ"], p["c"]
    f = p["tau"] / TS
    h = TS / sub
    for k in range(H):
        a_now, a_prev = w["A"][:, k + HIST], w["A"][:, k + HIST - 1]
        for s in range(sub):
            frac = np.clip(f * sub - s, 0.0, 1.0)                    # share of this substep still at the old command
            a = frac * a_prev + (1 - frac) * a_now
            acc = w2 * np.sin(th) - kc * a * np.cos(th) - bJ * om - c * np.tanh(om / 0.01) - w2 * delta * np.cos(th)
            if residual is not None:
                acc = acc + residual(th, om, a, w["X"][:, k], w["V"][:, k])
            th = th + om * h + 0.5 * acc * h * h
            om = om + acc * h
        out[:, k] = th
    return out


def fit_output(segs: list, p0: dict, H: int = 100, n_each: int = 2500, seed: int = 0) -> dict:
    """Nonlinear least squares on as many upright as swinging windows (w0, kc, bJ, c and a per-run offset)."""
    w = cat(windows(segs, H, 25, True, n_each, seed), windows(segs, H, 25, False, n_each, seed + 1))
    runs = sorted(set(w["run"]))
    ri = np.array([runs.index(r) for r in w["run"]])
    x0 = np.r_[p0["w0"], p0["kc"], p0["bJ"], p0["c"], [p0["delta"].get(r, 0.0) * 1e3 for r in runs]]

    def unpack(x):
        return {"w0": x[0], "kc": x[1], "bJ": x[2], "c": x[3], "tau": TAU}

    sol = least_squares(lambda x: (simulate(unpack(x), w, x[4:][ri] * 1e-3) - w["TH"]).ravel(), x0, x_scale="jac",
                        max_nfev=40)
    p = {k: float(v) for k, v in unpack(sol.x).items()}
    p["delta"] = {r: float(sol.x[4 + i] * 1e-3) for i, r in enumerate(runs)}
    p["oe_rms_deg"] = float(np.degrees(np.sqrt(np.mean(sol.fun ** 2))))
    return p


def fit_delta(p: dict, w: dict, residual=None) -> np.ndarray:
    """The upright offset of every run in w alone (the physics fixed), as the planner would estimate it online."""
    out = np.zeros(len(w["th0"]))
    for r in sorted(set(w["run"])):
        m = w["run"] == r
        wr = {k: v[m] for k, v in w.items()}
        sol = least_squares(lambda d: (simulate(p, wr, np.full(m.sum(), d[0] * 1e-3), residual) - wr["TH"]).ravel(),
                            [0.0], max_nfev=10)
        out[m] = sol.x[0] * 1e-3
    return out


# --- the residual ensemble -------------------------------------------------------------------------------------------
def res_inputs(th, om, a, x, v) -> np.ndarray:
    return np.stack([np.sin(th), np.cos(th), om / 3.0, np.tanh(om / 0.05), a / 7.0, x / 0.2, v / 0.5], -1)


class Residual:
    """Mean of an ensemble of MLPs (inputs res_inputs, output theta'' in rad/s^2)."""

    def __init__(self, nets: list, norm: Normaliser):
        self.nets, self.norm = nets, norm

    def __call__(self, th, om, a, x, v):
        z = self.norm(res_inputs(th, om, a, x, v))
        return np.mean([n.forward(z)[:, 0] for n in self.nets], axis=0)

    def to_dict(self) -> dict:
        return {"nets": [n.to_dict() for n in self.nets], "norm": self.norm.to_dict()}

    @classmethod
    def from_dict(cls, d: dict) -> "Residual":
        return cls([MLP.from_dict(n) for n in d["nets"]], Normaliser.from_dict(d["norm"]))


def fit_residual(segs: list, p: dict, n_nets: int = 5, epochs: int = 10, max_n: int = 300000, seed: int = 0) -> Residual:
    Xs, ys = [], []
    w2 = p["w0"] ** 2
    for s in segs:
        th, om = s["th_s"], s["om"]
        a = shifted(s["a"], p["tau"])
        d = p["delta"].get(s["run"], 0.0)
        phys = w2 * np.sin(th) - p["kc"] * a * np.cos(th) - p["bJ"] * om - p["c"] * np.tanh(om / 0.01) - w2 * d * np.cos(th)
        Xs.append(res_inputs(th, om, a, s["x"], s["v"])[EDGE:-EDGE])
        ys.append((s["al"] - phys)[EDGE:-EDGE])
    X, y = np.concatenate(Xs), np.concatenate(ys)
    rng = np.random.default_rng(seed)
    if len(X) > max_n:
        keep = rng.choice(len(X), max_n, replace=False)
        X, y = X[keep], y[keep]
    norm = Normaliser(RES_IN)
    norm.update(X)
    Z = norm(X).astype(np.float32)
    y = y.astype(np.float32)
    nets = []
    for _ in range(n_nets):
        net = MLP([RES_IN, 64, 64, 1], rng, out_gain=0.1).astype(np.float32)
        opt = Adam(net.params(), lr=1e-3, max_norm=1.0)
        boot = rng.integers(0, len(Z), len(Z))                      # a bootstrap sample per member
        for _ in range(epochs):
            perm = boot[rng.permutation(len(boot))]
            for i in range(0, len(perm), 4096):
                mb = perm[i:i + 4096]
                out, hs = net.forward(Z[mb], keep=True)
                e = out[:, 0] - y[mb]
                gW, gb = net.backward(hs, (e / len(mb))[:, None].astype(np.float32))
                opt.step(gW + gb)
        nets.append(net.astype(np.float64))
    return Residual(nets, norm)


# --- scoring -------------------------------------------------------------------------------------------------------
def score(p: dict, segs: list, residual=None, horizons=(25, 50, 100), max_n: int = 1500) -> dict:
    """RMS angle error (deg) of open-loop predictions at the horizons, near upright and swinging, offsets fitted per run."""
    out = {}
    for name, up in (("upright", True), ("swinging", False)):
        w = windows(segs, max(horizons), 20, up, max_n, seed=7)
        if not len(w["th0"]):
            continue
        delta = fit_delta(p, w, residual)
        e = simulate(p, w, delta, residual) - w["TH"]
        out[name] = {f"{2 * h} ms": float(np.degrees(np.sqrt(np.mean(e[:, h - 1] ** 2)))) for h in horizons}
        out[name]["windows"] = int(len(w["th0"]))
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description="Learn the pendulum's dynamics from the rig's logs")
    ap.add_argument("cmd", choices=["fit"])
    ap.add_argument("--out", default=str(pathlib.Path(__file__).parent / "policies" / "model.json"))
    a = ap.parse_args()
    t0 = time.time()
    train, held = load_all()
    n_tr, n_he = sum(len(s["th"]) for s in train), sum(len(s["th"]) for s in held)
    print(f"data: {len(train)} training segments ({n_tr} ticks), {len(held)} held-out ({n_he} ticks)  [{time.time() - t0:.0f} s]",
          flush=True)
    show = lambda p: {k: round(v, 4) for k, v in p.items() if isinstance(v, (float, int))}     # noqa: E731
    eq = fit_equation(train)
    print("1. equation error (large angles):", show(eq), flush=True)
    oe = fit_output(train, eq)
    print("2. output error (all windows):   ", show(oe), f"[{time.time() - t0:.0f} s]", flush=True)
    res = fit_residual(train, oe)
    rows = {"config (plant.*)": score(dict(CONFIG), held), "1. equation error": score(eq, held),
            "2. output error": score(oe, held), "2. + residual ensemble": score(oe, held, res)}
    print(f"held-out runs ({', '.join(HOLD_OUT)}): rms angle error of open-loop predictions (deg)  [{time.time() - t0:.0f} s]")
    for k, v in rows.items():
        print(f"  {k:24s} " + "   ".join(f"{reg} ({d['windows']}): " + " ".join(f"{h} {e:.3f}" for h, e in d.items() if h != "windows")
                                          for reg, d in v.items()))
    use_res = all(rows["2. + residual ensemble"][reg]["200 ms"] < rows["2. output error"][reg]["200 ms"]
                  for reg in rows["2. output error"])
    out = {"params": {k: oe[k] for k in ("w0", "kc", "bJ", "c", "tau")}, "delta_train": oe["delta"],
           "residual": res.to_dict() if use_res else None, "scores": rows, "hold_out": list(HOLD_OUT),
           "equation_fit": {k: v for k, v in eq.items() if k != "delta"}, "config": CONFIG}
    pathlib.Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1)
    print(f"residual {'kept' if use_res else 'dropped (no better on the held-out runs)'}; wrote {a.out}")


if __name__ == "__main__":
    main()
