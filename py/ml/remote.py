"""The learned controllers on the rig's remote path: what py/remote_ppo.py, py/remote_mppi.py and py/remote_dagger.py
share.

Each PC program is py/remote_ctrl.py (UDP protocol, loop, priority, logs) with its PidController replaced by an adapter
that runs the simulation's own controller class on one engagement (K = 1), so what was evaluated in ml/env.py is the
code that answers the Pi:
    SAMPLE -> Obs (theta - PARAMS theta_ref, the Pi's omega, x, v; fresh at a new epoch, the epoch's i0, PARAMS
              delay_ticks, k = controller samples since the epoch began) -> controller.act(obs) -> REPLY
Every controller sends its command through shield.Shield (the 28.2 Hz notch, the v_max 0.42 m/s taper, +-7 m/s^2),
as the Pi's own PID does; all safety stays on the Pi (soft limits with the braking distance, theta_abort, the
+-a_max clamp, the link checks).

The adapter refuses to run (before any command is computed) when the Pi's PARAMS are not what the controllers were
trained for: loop.ts 2 ms, a_max at least 7 m/s^2 (the Pi would clamp what the controller expects to apply), v_max at
least 0.42 m/s, delay_ticks 1-7.

MPPI plans in a second process (Planner), so the reply to every sample never waits for a plan: at knot k (every M = 5
samples) the main loop sends the planner the state predicted for the start of the next window and takes the plan it
asked for at knot k - 1, exactly the one knot of latency the simulation assumes. A plan that is not back in time is
replaced by the last plan shifted by one knot (counted as a miss in ml.json; the LQR feedback still acts every sample).
"""

from __future__ import annotations

import hashlib
import itertools
import json
import math
import multiprocessing as mp
import pathlib
import sys
import time
from dataclasses import asdict

import numpy as np

from .env import Obs
from .mppi import Model, MppiConfig, MppiController, Planner

TS = 0.002                      # s, loop.ts the controllers were trained for
A_LIM = 7.0                     # m/s^2, the controllers' command limit (shield a_lim)
V_MAX = 0.42                    # m/s, the shield's taper
MAX_DELAY = 7                   # ticks


def check_params(prm: dict, who: str) -> None:
    """SystemExit unless the Pi's PARAMS are what the controller was trained for."""
    if abs(prm["ts"] - TS) > 1e-9:
        raise SystemExit(f"{who}: the Pi's loop.ts = {prm['ts']:g} s, the controller was trained for {TS:g} s; not running it")
    if prm["a_max"] < A_LIM - 1e-9:
        raise SystemExit(f"{who}: the Pi's a_max = {prm['a_max']:g} m/s^2 is below the controller's {A_LIM:g}; the Pi "
                         f"would clamp commands the controller expects to act. Not running it (Stage 0.9 limits: a_max 7)")
    if prm["v_max"] < V_MAX - 1e-9:
        raise SystemExit(f"{who}: the Pi's v_max = {prm['v_max']:g} m/s is below the controller's {V_MAX:g}; not running it")
    n = int(prm.get("delay_ticks", 0))
    if not 1 <= n <= MAX_DELAY:
        raise SystemExit(f"{who}: the Pi's remote.delay_ticks = {n}; the controllers handle 1-{MAX_DELAY}; not running it")
    if n < 4:       # simulation 2026-12-09: the policies held as at 4, but the DAgger student's command was busier
        print(f"{who}: WARNING remote.delay_ticks = {n} is below the 4-7 the policies were trained for (in simulation "
              f"they held as at 4; the DAgger student's command was 1.4-3x busier at 3-1 ticks)", flush=True)


class Adapter:
    """remote_ctrl.PidController's interface (__init__(prm), reset(i0), step(theta, omega, x, v) -> m/s^2) around a
    simulation controller (act(obs) -> replies) for one engagement."""

    def __init__(self, prm: dict, ctrl, who: str):
        check_params(prm, who)
        self.ctrl = ctrl
        self.theta_ref = float(prm.get("theta_ref", 0.0))
        z = lambda: np.zeros(1)                                             # noqa: E731
        self.obs = Obs(z(), z(), z(), z(), np.ones(1, bool), z(), np.full(1, int(prm["delay_ticks"])), np.zeros(1, int))
        self.engagements = 0
        self.reset()

    def reset(self, i0: float = 0.0) -> None:
        """A new epoch (engagement): the next sample is the controller's fresh one, with the Pi's pre-load i0."""
        self.k = 0
        self.obs.i0[0] = i0

    def step(self, theta: float, omega: float, x: float, v: float) -> float:
        o = self.obs
        o.theta[0], o.omega[0], o.x[0], o.v[0] = theta - self.theta_ref, omega, x, v
        o.fresh[0] = self.k == 0
        o.k[0] = self.k
        if self.k == 0:
            self.engagements += 1
        a = float(self.ctrl.act(o)[0])
        self.k += 1
        return a if math.isfinite(a) else 0.0


# --- MPPI with the planner in its own process ---------------------------------------------------------------------------
def _planner_main(conn, cfg: MppiConfig, model: dict) -> None:
    """The planner process: (tag, zs, d, warm, a_prev) in, (tag, u, cost, seconds) out, until None; "reseed" restarts
    its random numbers (after the start-up timing: the session's plans then match the simulation's draw for draw)."""
    if sys.platform == "win32":                 # above the PC's other programs, below the main loop's time-critical thread
        try:
            import ctypes
            from ctypes import wintypes
            k = ctypes.WinDLL("kernel32")
            k.GetCurrentProcess.restype = wintypes.HANDLE
            k.SetPriorityClass.argtypes = [wintypes.HANDLE, wintypes.DWORD]
            k.SetPriorityClass(k.GetCurrentProcess(), 0x00000080)        # HIGH_PRIORITY_CLASS
        except OSError:
            pass
    pl = Planner(cfg, Model(**model))
    while True:
        msg = conn.recv()
        if msg is None:
            break
        if msg == "reseed":
            pl.rng = np.random.default_rng(cfg.seed)
            conn.send("reseeded")
            continue
        tag, zs, d, warm, a_prev = msg
        t = time.perf_counter()
        u, _, cbar = pl.plan(zs, d, warm, a_prev)
        conn.send((tag, u, float(cbar[0]), time.perf_counter() - t))


class PlannerProcess:
    """One planner process for the program's lifetime (spawned before the Pi connects: numpy's import takes ~1 s)."""

    def __init__(self, cfg: MppiConfig, m: Model):
        self.cfg = cfg
        ctx = mp.get_context("spawn")
        self.conn, child = ctx.Pipe()
        model = {"w0": float(m.w0), "kc": float(m.kc), "bJ": float(m.bJ), "c": float(m.c), "tau": float(m.tau)}
        self.proc = ctx.Process(target=_planner_main, args=(child, cfg, model), daemon=True)
        self.proc.start()
        self.busy = None                        # tag of the request in work
        self.dead = False                       # the planner process is gone: no more plans (feedback only)
        self.times: list[float] = []            # s per plan
        self.misses = 0                         # knots whose plan was not back in time
        self.skipped = 0                        # knots that sent no request (the planner still busy)
        self.late = 0                           # plans discarded because they came back late

    def warm_up(self, n: int = 40) -> dict:
        """Plans from typical states until the times settle; returns their statistics (ms)."""
        rng = np.random.default_rng(1)
        ts = []
        for i in range(n):
            z = np.array([[rng.normal(0, 0.02), rng.normal(0, 0.2), rng.normal(0, 0.03), rng.normal(0, 0.1)]])
            self.conn.send((("warm", i), z, np.zeros(1), np.zeros((1, self.cfg.H)), np.zeros(1)))
            if not self.conn.poll(30.0):
                raise SystemExit("remote_mppi: the planner process does not answer")
            ts.append(self.conn.recv()[3])
        t = np.array(ts[n // 4:]) * 1e3
        return {"p50_ms": round(float(np.median(t)), 2), "p99_ms": round(float(np.percentile(t, 99)), 2),
                "max_ms": round(float(t.max()), 2)}

    def _lost(self, e: Exception) -> None:
        if not self.dead:
            print(f"remote_mppi: WARNING the planner process is gone ({e!r}); feedback only from now on", flush=True)
        self.dead = True

    def request(self, tag, zs, d, warm, a_prev) -> bool:
        if self.dead:
            return False
        if self.busy is not None:
            self.skipped += 1
            return False
        try:
            self.conn.send((tag, zs, d, warm, a_prev))
        except (BrokenPipeError, EOFError, OSError) as e:
            self._lost(e)
            return False
        self.busy = tag
        return True

    def collect(self, tag, wait: float = 0.0):
        """Takes every plan that came back (frees the planner for the next request) and returns the one asked for with
        `tag` (None if it is not back: a miss; tag None: nothing asked for). Plans for other tags are dropped as late.
        wait: s to wait for it (tests only; the PC programs never wait)."""
        got = None
        if self.dead:
            return None
        try:
            if wait > 0 and tag is not None and self.busy == tag:
                self.conn.poll(wait)
            while self.conn.poll():
                rtag, u, _, dt = self.conn.recv()
                self.times.append(dt)
                if rtag == self.busy:
                    self.busy = None
                if tag is not None and rtag == tag:
                    got = u
                else:
                    self.late += 1
        except (BrokenPipeError, EOFError, OSError) as e:
            self._lost(e)
        if got is None and tag is not None:
            self.misses += 1
        return got

    def clear(self) -> None:
        """Wait for a plan in work, drop it, restart the planner's random numbers, zero the counters."""
        try:
            if self.busy is not None and self.busy[0] != "blocked":
                self.conn.poll(5.0)
            while self.conn.poll():
                self.conn.recv()
            self.conn.send("reseed")
            while self.conn.recv() != "reseeded":
                pass
        except (BrokenPipeError, EOFError, OSError) as e:
            self._lost(e)
        self.busy = None
        self.times.clear()
        self.misses = self.skipped = self.late = 0

    def stats(self) -> dict:
        t = np.array(self.times) * 1e3 if self.times else np.zeros(1)
        return {"plans": len(self.times), "misses": self.misses, "skipped": self.skipped, "late": self.late,
                "plan_ms": {"p50": round(float(np.median(t)), 2), "p99": round(float(np.percentile(t, 99)), 2),
                            "max": round(float(t.max()), 2)}}

    def close(self) -> None:
        try:
            self.conn.send(None)
        except (BrokenPipeError, OSError):
            pass
        self.proc.join(timeout=2)


_UID = itertools.count(1)


class AsyncMppi(MppiController):
    """MppiController (K = 1) whose plans come from a PlannerProcess one knot later: the same timing as the simulation's
    controller when every plan is back in time."""

    def __init__(self, m: Model, cfg: MppiConfig, planner: PlannerProcess):
        super().__init__(1, m, cfg)
        self.pp = planner
        self.uid = next(_UID)                   # tags stay unique across controllers sharing the planner
        self.epoch = 0
        self.knot = 0
        self.pending = None                     # the tag of the plan for the coming window
        self.wait = 0.0                         # s to wait for a plan at a knot (tests only)

    def _reset(self, idx) -> None:
        super()._reset(idx)
        self.epoch += 1
        self.knot = 0
        self.pending = None

    def _collect(self, i: np.ndarray) -> np.ndarray:
        u = self.pp.collect(self.pending, self.wait)        # also drains a plan of an engagement that has ended
        if u is None:       # not back in time (or none asked for): the last plan one knot on, ending in 0 (a planner
            return np.concatenate([self.u[i, 1:], np.zeros_like(self.u[i, -1:])], 1)    # that died fades out)
        return u

    def _request(self, i, zs, d, warm, a_prev, m) -> None:
        self.knot += 1
        tag = (self.uid, self.epoch, self.knot)
        self.pending = tag if self.pp.request(tag, zs, d, warm, a_prev) else None


def describe(path: pathlib.Path) -> dict:
    raw = path.read_bytes()
    return {"file": str(path), "sha256": hashlib.sha256(raw).hexdigest()}


def install(rc, make, info: dict, who: str) -> None:
    """Make remote_ctrl.main() build make(prm) instead of its PID, and add ml.json (info) to its log."""

    def factory(prm: dict):
        info["pi_params"] = prm
        return make(prm)
    rc.PidController = factory
    write_logs = rc.write_logs

    def write_logs_and_info(log_dir: pathlib.Path, *args) -> None:
        before = set(log_dir.glob("*_remote-pc")) if log_dir.is_dir() else set()
        write_logs(log_dir, *args)
        for d in sorted(set(log_dir.glob("*_remote-pc")) - before):
            if callable(info.get("final")):
                info["final"] = info["final"]()
            (d / "ml.json").write_text(json.dumps(info, indent=1, default=str))
            print(f"{who}: wrote {d / 'ml.json'}")
    rc.write_logs = write_logs_and_info


# --- the PC programs' main functions ------------------------------------------------------------------------------------
def time_controller(ctrl, n: int = 2000) -> dict:
    """Microseconds per sample of a K = 1 controller on a synthetic engagement (printed at start, logged in ml.json)."""
    rng = np.random.default_rng(0)
    o = Obs(np.zeros(1), np.zeros(1), np.zeros(1), np.zeros(1), np.ones(1, bool), np.zeros(1), np.full(1, 4),
            np.zeros(1, int))
    ts = []
    th = om = x = v = 0.0
    for k in range(n):
        th, om = 0.98 * th + rng.normal(0, 0.002), 0.98 * om + rng.normal(0, 0.02)
        x, v = 0.99 * x + rng.normal(0, 0.001), 0.99 * v + rng.normal(0, 0.005)
        o.theta[0], o.omega[0], o.x[0], o.v[0] = th, om, x, v
        o.fresh[0], o.k[0] = k == 0, k
        t = time.perf_counter_ns()
        ctrl.act(o)
        ts.append(time.perf_counter_ns() - t)
    t = np.array(ts[n // 10:]) / 1e3
    return {"p50_us": round(float(np.median(t)), 1), "p99_us": round(float(np.percentile(t, 99)), 1),
            "max_us": round(float(t.max()), 1)}


def policy_main(rc, who: str, kind: str, default: pathlib.Path, doc: str) -> int:
    """py/remote_ppo.py and py/remote_dagger.py: a policy file (ml/policy.PolicyController) as the remote controller."""
    import argparse
    from .nn import load
    from .policy import PolicyController
    ap = argparse.ArgumentParser(description=doc, formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog="All other options are py/remote_ctrl.py's.")
    ap.add_argument("--policy", default=str(default), help=f"the {kind} policy file (default {default.name})")
    a, rest = ap.parse_known_args()
    p = pathlib.Path(a.policy)
    try:
        pol = load(p)
        timing = time_controller(PolicyController(1, pol))            # also fails now on a malformed file
    except (OSError, ValueError, KeyError, TypeError) as e:
        print(f"{who}: cannot load {p}: {e}", file=sys.stderr)
        return 2
    if pol.get("kind") != kind:
        print(f"{who}: {p} is a {pol.get('kind')!r} policy, not {kind!r}", file=sys.stderr)
        return 2
    meta = {k: v for k, v in pol.get("meta", {}).items() if k != "config"}
    info = {"controller": kind, "policy": describe(p), "meta": meta, "M": pol["M"], "a_scale": pol["a_scale"],
            "u_prev": pol.get("u_prev", True), "pc_us_per_sample": timing}
    install(rc, lambda prm: Adapter(prm, PolicyController(1, pol), who), info, who)
    print(f"{who}: {kind.upper()} policy {p.name} (network {'-'.join(str(s) for s in pol['actor']['sizes'])}, a decision "
          f"every {pol['M']} sample(s), command {pol['a_scale']:g} m/s^2 * u, then notch 28.2 Hz / v_max 0.42 m/s taper / "
          f"+-7 m/s^2); from the first sample of every engagement. PC time per sample: p50 {timing['p50_us']:.0f} us, "
          f"p99 {timing['p99_us']:.0f} us", flush=True)
    sys.argv = [sys.argv[0]] + rest
    return rc.main()


def mppi_main(rc, who: str, default: pathlib.Path, doc: str) -> int:
    """py/remote_mppi.py: MPPI on the learned model, the planner in its own process."""
    import argparse
    from dataclasses import replace
    ap = argparse.ArgumentParser(description=doc, formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog="All other options are py/remote_ctrl.py's.")
    ap.add_argument("--model", default=str(default), help=f"the learned model (default {default.name})")
    ap.add_argument("--samples", type=int, default=MppiConfig.S, help=f"rollouts per plan (default {MppiConfig.S})")
    ap.add_argument("--horizon", type=int, default=MppiConfig.H,
                    help=f"knots of 10 ms per rollout (default {MppiConfig.H})")
    a, rest = ap.parse_known_args()
    p = pathlib.Path(a.model)
    try:
        m = Model.load(str(p))
    except (OSError, ValueError, KeyError) as e:
        print(f"{who}: cannot load {p}: {e}", file=sys.stderr)
        return 2
    if not (16 <= a.samples <= 8192 and 5 <= a.horizon <= 100):
        print(f"{who}: --samples 16-8192, --horizon 5-100", file=sys.stderr)
        return 2
    cfg = replace(MppiConfig(), S=a.samples, H=a.horizon)
    pp = PlannerProcess(cfg, m)
    try:
        warm = pp.warm_up()
    except SystemExit:
        pp.close()
        raise
    budget = cfg.M * TS * 1e3
    print(f"{who}: planner process: {cfg.S} rollouts x {cfg.H} knots per plan: p50 {warm['p50_ms']:.1f} ms, p99 "
          f"{warm['p99_ms']:.1f} ms, max {warm['max_ms']:.1f} ms (budget {budget:.0f} ms per plan)", flush=True)
    if warm["p50_ms"] > 0.8 * budget:
        pp.close()
        print(f"{who}: the planner needs more than {0.8 * budget:.0f} ms per plan on this PC; most plans would miss their "
              f"knot. Not running it (fewer --samples or a shorter --horizon)", file=sys.stderr)
        return 2
    if warm["p99_ms"] > budget:
        print(f"{who}: WARNING some plans take longer than {budget:.0f} ms; a late plan is replaced by the last one "
              f"shifted (counted in ml.json)", flush=True)
    timing = time_controller(AsyncMppi(m, cfg, pp), 2000)               # the reply path (the planner runs alongside)
    pp.clear()
    if pp.dead:
        pp.close()
        print(f"{who}: the planner process stopped during the start-up timing; not running it", file=sys.stderr)
        return 2
    info = {"controller": "mppi", "model": describe(p), "params": {"w0": m.w0, "kc": m.kc, "bJ": m.bJ, "c": m.c},
            "config": asdict(cfg), "planner_warm_up": warm, "pc_us_per_sample": timing, "final": pp.stats}
    install(rc, lambda prm: Adapter(prm, AsyncMppi(m, cfg, pp), who), info, who)
    print(f"{who}: MPPI on {p.name} (w0 {m.w0:.3f}, kc {m.kc:.3f}, bJ {m.bJ:.3f}, c {m.c:.3f}); EKF estimate, "
          f"plans every {cfg.M} samples one knot ahead, LQR feedback every sample; notch 28.2 Hz / v_max 0.42 m/s "
          f"taper / +-7 m/s^2; from the first sample of every engagement. PC time per sample (planning aside): "
          f"p50 {timing['p50_us']:.0f} us, p99 {timing['p99_us']:.0f} us", flush=True)
    sys.argv = [sys.argv[0]] + rest
    try:
        return rc.main()
    finally:
        pp.close()
