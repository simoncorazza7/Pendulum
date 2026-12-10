"""Checks for py/ml (the three learned controllers of the remote path: PPO, MPPI on a learned model, DAgger) and their PC
programs py/remote_ppo.py, py/remote_mppi.py, py/remote_dagger.py. PC only, no hardware, no logs read.

    .venv/Scripts/python py/test_ml.py
Prints PASS/FAIL per check; exit code 1 on failure. About 1-2 minutes: each PC program also runs once against a fake Pi
on loopback (UDP, lock-step, the plant simulated here).
"""

from __future__ import annotations

import json
import math
import pathlib
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from dataclasses import fields, replace

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import numpy as np
from scipy.integrate import solve_ivp

import remote_ctrl as rc
from ml import baselines, env, features, mppi, nn, policy, ppo, remote, shield
from pendel import control

failures = 0


def check(name: str, ok: bool, detail: str = "") -> None:
    global failures
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}")
    failures += 0 if ok else 1


def obs_slice(o: env.Obs, j: int) -> env.Obs:
    return env.Obs(*(np.array(getattr(o, f.name)[j:j + 1], copy=True) for f in fields(env.Obs)))


def random_policy(kind: str, M: int, u_prev: bool, seed: int = 0, gain: float = 0.3) -> dict:
    """An untrained network in a policy file's format (the checks are about the code paths, not the behaviour)."""
    rng = np.random.default_rng(seed)
    net = nn.MLP([features.N_FEAT, 32, 32, 1], rng, out_gain=gain)
    norm = nn.Normaliser(features.N_FEAT)
    norm.mean = rng.normal(0, 0.1, features.N_FEAT)
    norm.var = rng.uniform(0.5, 2.0, features.N_FEAT)
    return {"kind": kind, "actor": net.to_dict(), "norm": norm.to_dict(), "M": M, "a_scale": 7.0, "a_lim": 7.0,
            "w0": 4.97, "bJ": 0.054, "u_prev": u_prev, "meta": {"test": True}}


def pi_params(**kw) -> dict:
    p = dict(baselines.RIG_PRM)
    p.pop("notch_f")
    p.pop("notch_q")
    p["delay_ticks"] = 4
    p.update(kw)
    return p


# --- the simulator ------------------------------------------------------------------------------------------------------
def t_lag_indices():
    ics = env.draw(np.random.default_rng(0), 1, env.NOMINAL)
    for spec, want, what in ((env.Spec(), [1, 0, 0, 0], "the 0.5 ms compute delay"),
                             (env.Spec(compute_delay=False), [0, 0, 0, 0], "no lag"),
                             (env.Spec(extra_lag=0.002), [2, 1, 1, 1], "2.5 ms")):
        got = env.RigSim(ics, spec).lag_idx
        check(f"env: substeps apply the command of the right tick ({what})", got == want, f"{got}")


def pulse(spec: env.Spec, n: int) -> list[float]:
    ics = env.draw(np.random.default_rng(0), 1, env.NOMINAL)
    ics.update(th0=np.zeros(1), thd0=np.zeros(1), x0=np.zeros(1), v0=np.zeros(1), delay=np.array([n]),
               handover=np.zeros(1, bool))
    sim = env.RigSim(ics, spec, t_max=1.0, ripple=False, ref_walk=False)
    vs = []
    for k in range(16):
        sim.tick(np.array([1.0 if k == 5 else 0.0]))
        vs.append(float(sim.v[0]))
    return vs


def t_delay_line():
    ts = 0.002
    for spec, n, first, what in ((env.Spec(), 4, 9, "delay 4, 0.5 ms compute delay"), (env.Spec(), 7, 12, "delay 7"),
                                 (env.Spec(extra_lag=0.002), 4, 10, "delay 4, +2 ms lag")):
        v = pulse(spec, n)
        want = [0.0] * first + [0.75 * ts, ts] + [ts] * (16 - first - 2)
        err = max(abs(a - b) for a, b in zip(v, want))
        check(f"env: the reply to sample 5 moves the cart from tick {first} ({what}), 3/4 of it in that tick",
              err < 1e-12, f"max error {err:.1e} m/s")


def t_free_fall_vs_ode():
    w0, bJ, c = 4.97, 0.054, 0.168
    ics = env.draw(np.random.default_rng(0), 1, env.NOMINAL)
    th0 = math.radians(2.0)
    ics.update(th0=np.array([th0]), thd0=np.zeros(1), x0=np.zeros(1), v0=np.zeros(1), handover=np.zeros(1, bool))
    sim = env.RigSim(ics, env.Spec(), t_max=1.0, ripple=False, ref_walk=False)
    for _ in range(150):
        sim.tick(np.zeros(1))
    sol = solve_ivp(lambda t, y: [y[1], w0 * w0 * math.sin(y[0]) - bJ * y[1] - c * np.sign(y[1])], (0, 0.3), [th0, 0.0],
                    rtol=1e-11, atol=1e-13, max_step=1e-3)
    err = abs(float(sim.th[0]) - sol.y[0, -1])
    check("env: the plant (4 substeps a tick) follows the ODE: 0.3 s of free fall from 2 deg (< 1/50 count)", err < 5e-5,
          f"theta {math.degrees(sim.th[0]):.4f} deg, ODE {math.degrees(sol.y[0, -1]):.4f} deg, error {err:.1e} rad")


# --- the output chain and the baselines ---------------------------------------------------------------------------------
def t_shield_is_pid_steps_chain():
    rng = np.random.default_rng(1)
    K, n = 3, 600
    u = rng.normal(0, 5, (n, K))
    v = np.cumsum(rng.normal(0, 0.02, (n, K)), 0)                      # sweeps through +-v_max
    sh = shield.Shield(K)
    ss = [shield.ScalarShield() for _ in range(K)]
    p = control.PidParams(kp=1.0, ki=0.0, kd=0.0, a_max=7.0, v_max=0.42, v_taper=0.25, notch_f=28.2, notch_q=2.0)
    st = [control.PidState() for _ in range(K)]
    worst = 0.0
    for t in range(n):
        a = sh.apply(u[t], v[t])
        for j in range(K):
            b = ss[j].apply(float(u[t, j]), float(v[t, j]))
            c, st[j], _ = control.pid_step(p, st[j], float(u[t, j]), float(v[t, j]), 0.002)
            worst = max(worst, abs(a[j] - b), abs(a[j] - c))
    check("shield: Shield = ScalarShield = pendel.control.pid_step's output chain (notch, v_max taper, +-7 m/s^2)",
          worst < 1e-12, f"max difference {worst:.1e} m/s^2 over {n} samples with |v| up to {np.abs(v).max():.2f} m/s")


def t_vec_pid_vs_pc_programs():
    K = 8
    ics = env.draw(np.random.default_rng(2), K, env.TEST)
    for predict in (False, True):
        sim = env.RigSim(ics, env.Spec(), t_max=3.0, seed=5)
        vec = baselines.PidController(K, predict=predict)
        if predict:
            try:
                from predict import predictor as pr
            except ImportError:
                check("baselines: the PID with predictor vs predict.predictor (module not present: skipped)", True)
                continue
            scal = [pr.PredictiveController(pi_params(delay_ticks=int(ics["delay"][j])), control, 4.97, 0.054)
                    for j in range(K)]
        else:
            scal = [rc.PidController(pi_params()) for _ in range(K)]
        worst = 0.0
        for _ in range(1500):
            o = sim.obs
            a = vec.act(o)
            for j in range(K):
                if o.fresh[j]:
                    scal[j].reset(float(o.i0[j]))
                b = scal[j].step(float(o.theta[j]), float(o.omega[j]), float(o.x[j]), float(o.v[j]))
                worst = max(worst, abs(a[j] - b))
            sim.tick(a)
        what = "remote_pred's PredictiveController" if predict else "remote_ctrl.PidController"
        check(f"baselines: the vectorised {'PID with predictor' if predict else 'PID'} = {what}, sample for sample "
              f"(8 engagements, delays 4-7, 3 s)", worst < 1e-9, f"max difference {worst:.1e} m/s^2")


# --- networks and their gradients ---------------------------------------------------------------------------------------
def t_mlp_gradients():
    rng = np.random.default_rng(3)
    net = nn.MLP([5, 7, 6, 2], rng, out_gain=1.0)
    x = rng.normal(size=(9, 5))
    dy = rng.normal(size=(9, 2))
    _, hs = net.forward(x, keep=True)
    gW, gb, gx = net.backward(hs, dy, need_dx=True)
    f = lambda: float(np.sum(net.forward(x) * dy))                       # noqa: E731
    worst, eps = 0.0, 1e-6
    for li in range(len(net.W)):
        for (i, j) in ((0, 0), (net.W[li].shape[0] - 1, net.W[li].shape[1] - 1)):
            w = net.W[li][i, j]
            net.W[li][i, j] = w + eps
            fp = f()
            net.W[li][i, j] = w - eps
            fm = f()
            net.W[li][i, j] = w
            worst = max(worst, abs((fp - fm) / (2 * eps) - gW[li][i, j]))
        b = net.b[li][0]
        net.b[li][0] = b + eps
        fp = f()
        net.b[li][0] = b - eps
        fm = f()
        net.b[li][0] = b
        worst = max(worst, abs((fp - fm) / (2 * eps) - gb[li][0]))
    xi = x[2, 3]
    x[2, 3] = xi + eps
    fp = f()
    x[2, 3] = xi - eps
    fm = f()
    x[2, 3] = xi
    worst = max(worst, abs((fp - fm) / (2 * eps) - gx[2, 3]))
    check("nn: MLP.backward = finite differences (weights, biases, input)", worst < 1e-7, f"max error {worst:.1e}")


def t_ppo_gradients():
    cfg = ppo.Config(workers=0, chunks=1)
    p = ppo.PPO(cfg)
    p.actor.astype(np.float64)
    p.critic.astype(np.float64)
    p.actor.W[-1] *= 30
    rng = np.random.default_rng(4)
    n = 48
    x = rng.standard_normal((n, features.N_FEAT))
    xc = rng.standard_normal((n, features.N_FEAT + ppo.N_PRIV))
    ls, std_old = math.log(0.2), 0.25
    mu_old = p.actor.forward(x)[:, 0] + 0.05 * rng.standard_normal(n)
    u = mu_old + std_old * rng.standard_normal(n)
    lp_old = -0.5 * ((u - mu_old) / std_old) ** 2 - math.log(std_old) - 0.5 * ppo.LOG2PI
    adv = rng.standard_normal(n)
    ret = rng.standard_normal(n)

    def surrogate(ls_):
        mu = p.actor.forward(x)[:, 0]
        lp = -0.5 * ((u - mu) / math.exp(ls_)) ** 2 - ls_ - 0.5 * ppo.LOG2PI
        r = np.exp(lp - lp_old)
        return -np.sum(np.minimum(r * adv, np.clip(r, 1 - cfg.clip, 1 + cfg.clip) * adv)) / n

    gW, gb, gls, kl, nclip = p._actor_grads(x, u, lp_old, mu_old, adv, n, ls, std_old)
    eps, worst = 1e-6, 0.0
    for li in range(len(p.actor.W)):
        for _ in range(4):
            i, j = rng.integers(p.actor.W[li].shape[0]), rng.integers(p.actor.W[li].shape[1])
            w = p.actor.W[li][i, j]
            p.actor.W[li][i, j] = w + eps
            fp = surrogate(ls)
            p.actor.W[li][i, j] = w - eps
            fm = surrogate(ls)
            p.actor.W[li][i, j] = w
            fd = (fp - fm) / (2 * eps)
            worst = max(worst, abs(fd - gW[li][i, j]) / (abs(fd) + 1e-6))
    fd_ls = (surrogate(ls + eps) - surrogate(ls - eps)) / (2 * eps)
    check("ppo: clipped-surrogate gradients = finite differences (actor weights, log std)",
          worst < 1e-4 and abs(fd_ls - gls) < 1e-6 * max(1.0, abs(fd_ls)),
          f"worst relative error {worst:.1e}; d/dlog_std {gls:.6f} vs {fd_ls:.6f}; {nclip} of {n} clipped")
    mu = p.actor.forward(x)[:, 0]
    std = math.exp(ls)
    kl_ref = np.sum(np.log(std / std_old) + (std_old ** 2 + (mu_old - mu) ** 2) / (2 * std ** 2) - 0.5)
    check("ppo: the KL divergence the learning rate adapts on = the Gaussians' closed form", abs(kl - kl_ref) < 1e-9,
          f"{kl:.6f} vs {kl_ref:.6f}")

    def value_loss():
        v = p.critic.forward(xc)[:, 0]
        return 0.5 * np.sum((v - ret) ** 2) / n

    gW, gb, _ = p._critic_grads(xc, ret, n)
    worst = 0.0
    for li in range(len(p.critic.W)):
        for _ in range(4):
            i, j = rng.integers(p.critic.W[li].shape[0]), rng.integers(p.critic.W[li].shape[1])
            w = p.critic.W[li][i, j]
            p.critic.W[li][i, j] = w + eps
            fp = value_loss()
            p.critic.W[li][i, j] = w - eps
            fm = value_loss()
            p.critic.W[li][i, j] = w
            fd = (fp - fm) / (2 * eps)
            worst = max(worst, abs(fd - gW[li][i, j]) / (abs(fd) + 1e-6))
    check("ppo: value-loss gradients = finite differences (critic weights)", worst < 1e-4, f"worst relative error {worst:.1e}")


def t_gae():
    rng = np.random.default_rng(5)
    T, K, g, lam = 7, 3, 0.9, 0.8
    r, v, vl = rng.normal(size=(T, K)), rng.normal(size=(T, K)), rng.normal(size=K)
    done = rng.random((T, K)) < 0.3
    adv = ppo.gae(r, v, vl, done.astype(float), g, lam)
    ref = np.zeros((T, K))
    for k in range(K):
        for t in range(T):
            s, f = 0.0, 1.0
            for u in range(t, T):
                nxt = v[u + 1, k] if u + 1 < T else vl[k]
                delta = r[u, k] + g * nxt * (1 - done[u, k]) - v[u, k]
                s += f * delta
                if done[u, k]:
                    break
                f *= g * lam
            ref[t, k] = s
    check("ppo: GAE = its definition (sum of discounted TD errors, cut at episode ends)", np.abs(adv - ref).max() < 1e-12,
          f"max error {np.abs(adv - ref).max():.1e}")


# --- features and the policy controller --------------------------------------------------------------------------------
def t_features_and_policy_vectorised():
    K = 6
    ics = env.draw(np.random.default_rng(6), K, env.TEST)
    for u_prev, M in ((True, 5), (False, 1)):
        pol = random_policy("ppo" if u_prev else "dagger", M, u_prev, seed=7)
        sim = env.RigSim(ics, env.Spec(), t_max=2.0, seed=8)
        vec = policy.PolicyController(K, pol)
        one = [policy.PolicyController(1, pol) for _ in range(K)]
        wf = wa = 0.0
        for _ in range(800):
            o = sim.obs
            a = vec.act(o)
            for j in range(K):
                b = one[j].act(obs_slice(o, j))
                wa = max(wa, abs(a[j] - b[0]))
                wf = max(wf, float(np.abs(vec.feats.f[j] - one[j].feats.f[0]).max()))
            sim.tick(a)
        check(f"features/policy: K engagements at once = one at a time (M {M}, u_prev {u_prev}; the PC programs run K = 1)",
              wa < 1e-9 and wf < 1e-9, f"max difference: command {wa:.1e}, features {wf:.1e} (rounding)")


def t_policy_holds_its_command():
    pol = random_policy("ppo", 5, True, seed=9)
    ics = env.draw(np.random.default_rng(10), 1, env.NOMINAL)
    sim = env.RigSim(ics, env.Spec(compute_delay=False), t_max=1.0, ripple=False, ref_walk=False)
    pc = policy.PolicyController(1, pol)
    pc.shield = shield.Shield(1, notch_f=0.0, v_max=1e9)                # no notch, no taper: the raw command shows
    us = []
    for _ in range(40):
        a = pc.act(sim.obs)
        us.append(float(a[0]))
        sim.tick(a)
    blocks = [us[i:i + 5] for i in range(0, 40, 5)]
    ok = all(max(b) - min(b) < 1e-15 for b in blocks) and len({round(b[0], 12) for b in blocks}) > 1
    check("policy: a new decision every M = 5 samples (from the engagement's first), held in between", ok,
          f"{len({round(b[0], 12) for b in blocks})} different commands in 8 blocks")


# --- the PC programs' adapter --------------------------------------------------------------------------------------------
def t_check_params():
    ok = []
    for kw, refuse in (({}, False), ({"ts": 0.001}, True), ({"a_max": 2.0}, True), ({"v_max": 0.3}, True),
                       ({"delay_ticks": 0}, True), ({"delay_ticks": 8}, True), ({"delay_ticks": 7}, False),
                       ({"a_max": 10.0, "v_max": 0.6}, False)):
        try:
            remote.check_params(pi_params(**kw), "test")
            ok.append(not refuse)
        except SystemExit:
            ok.append(refuse)
    import contextlib
    import io
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):                   # below the trained 4-7: accepted, with a warning
        remote.check_params(pi_params(delay_ticks=1), "test")
    ok.append("WARNING" in buf.getvalue())
    check("remote: the PC programs refuse PARAMS they were not trained for (ts, a_max < 7, v_max < 0.42, delay 1-7) "
          "and warn below delay 4", all(ok), f"{sum(ok)} of {len(ok)} cases")


def drive_pair(make_a, make_b, ics, spec, ticks, prm, wait=None):
    """Controller a (simulation interface) closes the loop; b (the PC programs' adapter on its own K = 1 controller)
    sees the same samples. Returns the largest difference of their commands."""
    sim = env.RigSim(ics, spec, t_max=ticks * spec.ts + 1.0, seed=11)
    a_ctrl = make_a()
    b = remote.Adapter(prm, make_b(), "test")
    if wait is not None:
        b.ctrl.wait = wait
    worst, n = 0.0, 0
    for _ in range(ticks):
        o = sim.obs
        a = a_ctrl.act(o)
        if o.fresh[0]:
            b.reset(float(o.i0[0]))
        y = b.step(float(o.theta[0]) + prm.get("theta_ref", 0.0), float(o.omega[0]), float(o.x[0]), float(o.v[0]))
        worst = max(worst, abs(a[0] - y))
        n += 1
        sim.tick(a)
        if not sim.alive[0]:
            break
    return worst, n


def t_adapter_runs_the_simulation_controller():
    ics = env.draw(np.random.default_rng(12), 1, env.HANDOVER)
    pol = random_policy("ppo", 5, True, seed=13, gain=0.05)
    prm = pi_params(delay_ticks=int(ics["delay"][0]), theta_ref=0.004)
    w, n = drive_pair(lambda: policy.PolicyController(1, pol), lambda: policy.PolicyController(1, pol), ics, env.Spec(),
                      600, prm)
    check("remote: the adapter runs a policy exactly as the simulation does (theta_ref subtracted, k and the epoch's i0)",
          w < 1e-12 and n > 50, f"max difference {w:.1e} m/s^2 over {n} samples")
    m = mppi.Model.load(str(HERE / "ml" / "policies" / "model.json")) if (HERE / "ml" / "policies" / "model.json").exists() \
        else mppi.Model()
    cfg = replace(mppi.MppiConfig(), S=64, H=15)
    pp = remote.PlannerProcess(cfg, m)
    try:
        pp.warm_up(4)
        pp.clear()
        w, n = drive_pair(lambda: mppi.MppiController(1, m, cfg), lambda: remote.AsyncMppi(m, cfg, pp), ics, env.Spec(),
                          600, prm, wait=10.0)
        st = pp.stats()
        check("remote: MPPI with its planner in another process = the simulation's MPPI when every plan is back in time "
              "(one knot of latency in both)", w < 1e-9 and st["misses"] == 0 and n > 50,
              f"max difference {w:.1e} m/s^2 over {n} samples; {st['plans']} plans, {st['misses']} misses")
        # a plan that does not come back: the controller goes on with the last plan shifted
        ctrl = remote.Adapter(prm, remote.AsyncMppi(m, cfg, pp), "test")
        pp.clear()
        ys = []
        sim = env.RigSim(ics, env.Spec(), t_max=2.0, seed=11)
        for k in range(60):
            o = sim.obs
            if o.fresh[0]:
                ctrl.reset(float(o.i0[0]))
            if k % 5 == 0:
                pp.busy = ("blocked",)                                  # as if the planner were stuck
            ys.append(ctrl.step(float(o.theta[0]) + prm["theta_ref"], float(o.omega[0]), float(o.x[0]), float(o.v[0])))
            sim.tick(np.array([ys[-1]]))
        skipped, misses = pp.skipped, pp.misses
        pp.busy = None
        pp.clear()
        check("remote: with no plan back (planner stuck) MPPI still answers every sample (shifted plan + feedback)",
              all(math.isfinite(y) for y in ys) and skipped == 12, f"{len(ys)} replies, {skipped} knots without a plan")
        # engagements that end while a plan is in work: the next engagement must get plans again
        ctrl = remote.Adapter(prm, remote.AsyncMppi(m, cfg, pp), "test")
        got = []
        for e in range(4):
            sim = env.RigSim(env.draw(np.random.default_rng(20 + e), 1, env.HANDOVER), env.Spec(), t_max=2.0, seed=e)
            ctrl.reset(float(sim.obs.i0[0]))
            before = len(pp.times)
            for k in range(23):                                         # ends 3 samples after a knot: a plan in work
                o = sim.obs
                y = ctrl.step(float(o.theta[0]) + prm["theta_ref"], float(o.omega[0]), float(o.x[0]), float(o.v[0]))
                sim.tick(np.array([y]))
                time.sleep(0.002)
            got.append(len(pp.times) - before)
        check("remote: MPPI plans again in every new engagement, also when the last one ended with a plan in work",
              min(got[1:]) >= 2, f"plans back per engagement: {got}")
        pp.clear()
        # the planner process dies: the program says so once, stops asking, and answers every sample on the feedback
        import contextlib
        import io
        ctrl = remote.Adapter(prm, remote.AsyncMppi(m, cfg, pp), "test")
        sim = env.RigSim(ics, env.Spec(), t_max=2.0, seed=11)
        ctrl.reset(float(sim.obs.i0[0]))
        pp.proc.terminate()
        pp.proc.join(5.0)
        buf, ys = io.StringIO(), []
        with contextlib.redirect_stdout(buf):
            for k in range(60):
                o = sim.obs
                ys.append(ctrl.step(float(o.theta[0]) + prm["theta_ref"], float(o.omega[0]), float(o.x[0]),
                                    float(o.v[0])))
                sim.tick(np.array([ys[-1]]))
        check("remote: when the planner process dies, MPPI says so once and answers every sample on the feedback (the "
              "last plan fading out)", all(math.isfinite(y) for y in ys) and pp.dead and
              buf.getvalue().count("WARNING") == 1 and sim.alive[0],
              f"{len(ys)} replies, dead {pp.dead}, warnings {buf.getvalue().count('WARNING')}")
    finally:
        pp.close()


# --- the PC programs against a fake Pi ------------------------------------------------------------------------------------
def fake_pi(script: str, extra: list, n: int = 4, ticks: int = 500, pace: float = 0.0, prm_kw: dict | None = None,
            draws=None, timeout: float = 30.0) -> dict:
    """py/<script> as the PC program, this process as the Pi on loopback: HELLO -> PARAMS -> one SAMPLE per tick, each
    answered before the next (pace: s per tick, busy-waited). The plant is env.RigSim (one engagement from the first
    tick: the Pi's epoch 1, the controller flag set). Returns the samples, replies, flags, the program's text, exit code
    and ml.json."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(30.0)
    port = sock.getsockname()[1]
    tmp = tempfile.mkdtemp(prefix="ml_e2e_")
    proc = subprocess.Popen([sys.executable, str(HERE / script), *extra, "--host", "127.0.0.1", "--port", str(port),
                             "--normal-priority", "--idle-exit", "1.5", "--log-dir", tmp],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    out = {"obs": [], "replies": [], "flags": [], "text": "", "ml": None}
    try:
        data, pc = sock.recvfrom(256)
        magic, ver, _ = rc.HELLO.unpack(data)
        assert magic == rc.MAGIC_HELLO and ver == rc.VERSION, "not a HELLO of this protocol version"
        p = pi_params(delay_ticks=n, **(prm_kw or {}))
        pid_id = 0xC0FFEE
        order = ("ts", "kp", "ki", "kd", "a_max", "v_max", "v_taper", "i_max", "i_delay", "theta_ref", "vel_fc", "cart_kx",
                 "cart_kv", "cart_theta_max", "cart_ki", "cart_i_max")
        sock.sendto(rc.PARAMS.pack(rc.MAGIC_PARAMS, rc.VERSION, n, pid_id, *[p[k] for k in order]), pc)
        sock.settimeout(timeout)
        ics = draws if draws is not None else env.draw(np.random.default_rng(14), 1, env.HANDOVER)
        ics = dict(ics, delay=np.array([n]))
        sim = env.RigSim(ics, env.Spec(), t_max=ticks * 0.002 + 1.0, seed=15)
        t_next = time.perf_counter()
        for k in range(ticks):
            o = sim.obs
            s = rc.SAMPLE.pack(rc.MAGIC_SAMPLE, rc.VERSION, rc.SAMPLE_CONTROLLER, k, 1, pid_id, k * 2_000_000, 0, 0,
                               float(o.theta[0]), float(o.omega[0]), float(o.x[0]), float(o.v[0]), 2, 3, n, float(o.i0[0]))
            out["obs"].append(obs_slice(o, 0))
            sock.sendto(s, pc)
            while True:
                data, _ = sock.recvfrom(256)
                if len(data) == rc.REPLY.size:
                    break
            (rm, _, rflags, rseq, _, rpid, a, _, _) = rc.REPLY.unpack(data)
            assert rm == rc.MAGIC_REPLY and rseq == k and rpid == pid_id, f"bad reply for sample {k}"
            out["replies"].append(a)
            out["flags"].append(rflags)
            sim.tick(np.array([a]))
            if not sim.alive[0]:
                break
            if pace:
                t_next += pace
                while time.perf_counter() < t_next:
                    pass
    except (socket.timeout, AssertionError, ConnectionResetError) as e:
        out["error"] = repr(e)
    finally:
        sock.close()
        try:
            out["text"], _ = proc.communicate(timeout=40)
        except subprocess.TimeoutExpired:
            proc.kill()
            out["text"], _ = proc.communicate()
        out["rc"] = proc.returncode
        for f in pathlib.Path(tmp).glob("*_remote-pc/ml.json"):
            out["ml"] = json.loads(f.read_text())
        shutil.rmtree(tmp, ignore_errors=True)
    return out


def replay(out: dict, make, prm: dict) -> float:
    """The samples of a fake-Pi session through the controller in this process: the largest command difference."""
    a = remote.Adapter(prm, make(), "replay")
    worst = 0.0
    for o, y in zip(out["obs"], out["replies"]):
        if o.fresh[0]:
            a.reset(float(o.i0[0]))
        worst = max(worst, abs(a.step(float(o.theta[0]), float(o.omega[0]), float(o.x[0]), float(o.v[0])) - y))
    return worst


def t_pc_programs_end_to_end():
    tmp = pathlib.Path(tempfile.mkdtemp(prefix="ml_pol_"))
    try:
        for script, kind, M, u_prev in (("remote_ppo.py", "ppo", 5, True), ("remote_dagger.py", "dagger", 1, False)):
            pol = random_policy(kind, M, u_prev, seed=16, gain=0.05)
            f = tmp / f"{kind}.json"
            nn.save(str(f), **pol)
            for n in (4, 7):
                out = fake_pi(script, ["--policy", str(f)], n=n, ticks=400)
                if "error" in out or not out["replies"]:
                    check(f"PC program {script} (N={n}): loopback session ran", False,
                          out.get("error", "") + " | " + out["text"][-400:])
                    continue
                d = replay(out, lambda: policy.PolicyController(1, pol), pi_params(delay_ticks=n))
                flags = all(fl == rc.REPLY_PARAMS_OK | rc.REPLY_COMPUTED for fl in out["flags"])
                ml = out["ml"] or {}
                check(f"PC program {script} (N={n}): over UDP every reply equals the in-process controller on the same "
                      f"samples; ml.json written", d < 1e-12 and flags and out["rc"] == 0 and ml.get("controller") == kind,
                      f"{len(out['replies'])} replies, max difference {d:.1e}, exit {out['rc']}, "
                      f"PC {ml.get('pc_us_per_sample', {}).get('p50_us')} us/sample")
            out = fake_pi(script, ["--policy", str(f)], n=4, ticks=50, prm_kw={"a_max": 2.0}, timeout=3.0)
            check(f"PC program {script}: refuses a Pi with a_max 2 m/s^2 (no command computed)",
                  out["rc"] != 0 and "not running it" in out["text"].lower()
                  and not any(fl & rc.REPLY_COMPUTED for fl in out["flags"]),
                  f"exit {out['rc']}: {[ln[:90] for ln in out['text'].splitlines() if 'not running' in ln.lower()][:1]}")
        mdl = HERE / "ml" / "policies" / "model.json"
        m = mppi.Model.load(str(mdl)) if mdl.exists() else mppi.Model()
        extra = (["--model", str(mdl)] if mdl.exists() else []) + ["--samples", "64", "--horizon", "15"]
        cfg = replace(mppi.MppiConfig(), S=64, H=15)
        out = fake_pi("remote_mppi.py", extra, n=4, ticks=400, pace=0.002)
        if "error" in out or not out["replies"]:
            check("PC program remote_mppi.py: loopback session ran", False, out.get("error", "") + " | " + out["text"][-400:])
        else:
            st = (out["ml"] or {}).get("final", {})
            flags = all(fl == rc.REPLY_PARAMS_OK | rc.REPLY_COMPUTED for fl in out["flags"])
            ok_run = out["rc"] == 0 and flags and st.get("plans", 0) > 0
            if st.get("misses", 1) == 0 and st.get("late", 1) == 0:
                d = replay(out, lambda: mppi.MppiController(1, m, cfg), pi_params(delay_ticks=4))
                check("PC program remote_mppi.py (N=4, paced at 2 ms): over UDP every reply equals the in-process MPPI on "
                      "the same samples (planner process, every plan in time); ml.json with the planner's times",
                      ok_run and d < 1e-9, f"{len(out['replies'])} replies, max difference {d:.1e}, {st.get('plans')} plans, "
                      f"plan p99 {st.get('plan_ms', {}).get('p99')} ms")
            else:
                check("PC program remote_mppi.py (N=4): ran, answered every sample, logged its plans (some plans were "
                      "late on this busy PC: the exact replay is skipped)", ok_run,
                      f"{len(out['replies'])} replies, {st.get('plans')} plans, {st.get('misses')} misses")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def t_fixed_sets():
    """The test and validation sets are fixed draws: docs/ml_controllers.md's numbers hold only for these engagements."""
    from ml.env import TEST_CATCH, TEST_HANDOVER, draw
    from ml.ppo import validation_sets
    ref = {"test hand-overs (seed 1001, 500)": [-4.912653150189, 29.455073687992, -0.578788979998, -0.196595201432,
                                                2485.707360087227, 49.477459459767, 2273.0],
           "test catches (seed 1002, 300)": [-0.157119769458, 2.66848974803, 0.21641248621, 0.478082497253,
                                             1491.167035341451, 30.346369319818, 1385.0],
           "validation hand-overs (seed 3001, 256)": [1.145748034821, -7.352547622042, 1.176508003948, 1.026371210892,
                                                      1274.400174873892, 26.366515552694, 1176.0],
           "validation catches (seed 3002, 128)": [-0.150228565461, -1.921196299991, 0.103817179304, -0.090646097744,
                                                   636.421577242214, 12.869368898229, 581.0]}
    val = validation_sets(256, 128)
    sets = [draw(np.random.default_rng(1001), 500, TEST_HANDOVER), draw(np.random.default_rng(1002), 300, TEST_CATCH),
            val[0][1], val[1][1]]
    bad = []
    for (name, r), ics in zip(ref.items(), sets):
        got = [float(np.sum(ics[k])) for k in ("th0", "thd0", "x0", "v0", "w0", "dist", "delay")]
        if not np.allclose(got, r, rtol=1e-9, atol=1e-12):
            bad.append(name)
    check("sets: the test and validation sets are the draws the documented results used (sums of their start "
          "states, plants, disturbances and delays)", not bad, "changed: " + ", ".join(bad) if bad else "4 sets")


def t_trained_files():
    pol_dir = HERE / "ml" / "policies"
    for name, kind in (("ppo.json", "ppo"), ("dagger.json", "dagger")):
        f = pol_dir / name
        if not f.exists():
            check(f"files: {name} (not trained yet: skipped)", True)
            continue
        pol = nn.load(str(f))
        t = remote.time_controller(policy.PolicyController(1, pol), 1000)
        # the reply must be at the Pi within delay_ticks x 2 ms = 8 ms of the sample, the link takes up to ~2.5 ms
        check(f"files: {name} loads as a {kind} policy; PC time per sample p50 < 1 ms, p99 < 2.5 ms (an idle PC: "
              f"~0.1 / 0.5 ms)", pol.get("kind") == kind and t["p50_us"] < 1000 and t["p99_us"] < 2500,
              f"p50 {t['p50_us']} us, p99 {t['p99_us']} us")
    f = pol_dir / "model.json"
    if f.exists():
        d = json.loads(f.read_text())
        p = d["params"]
        ok = 4.8 < p["w0"] < 5.2 and 2.2 < p["kc"] < 2.9 and 0 <= p["bJ"] < 0.3 and abs(p["tau"] - 0.0005) < 1e-9
        check("files: model.json has plausible physics (w0, kc, b/J, tau held at 0.5 ms)", ok,
              f"w0 {p['w0']:.3f}, kc {p['kc']:.3f}, bJ {p['bJ']:.3f}, c {p['c']:.3f}")


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    for t in (t_lag_indices, t_delay_line, t_free_fall_vs_ode, t_shield_is_pid_steps_chain, t_vec_pid_vs_pc_programs,
              t_mlp_gradients, t_ppo_gradients, t_gae, t_features_and_policy_vectorised, t_policy_holds_its_command,
              t_check_params, t_adapter_runs_the_simulation_controller, t_fixed_sets, t_trained_files,
              t_pc_programs_end_to_end):
        t()
    print(f"\n{'ALL PASS' if not failures else str(failures) + ' FAILED'}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
