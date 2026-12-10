"""A learned policy as a controller: the PPO actor (ml/ppo.py) and the DAgger student (ml/dagger.py) both deploy through
this class, in the simulations (K engagements) and in the PC programs (K = 1, py/remote_ppo.py, py/remote_dagger.py).

    sample -> features.Features -> running normaliser -> MLP -> u (clipped to +-1) every M ticks, held in between
           -> command a_scale * u -> shield.Shield (notch, v_max taper, +-a_lim) -> reply

A policy file (JSON, nn.save) holds: kind, actor (MLP), norm (Normaliser), M (ticks per decision), a_scale (m/s^2 per
unit of u), w0 / bJ (the nominal plant of the features' predictor), a_lim, u_prev (feature 18 on or off) and meta
(how it was trained).
"""

from __future__ import annotations

import numpy as np

from .env import Obs
from .features import N_FEAT, Features
from .nn import MLP, Normaliser, load
from .shield import Shield


class PolicyController:
    def __init__(self, K: int, pol: dict | str):
        pol = load(pol) if isinstance(pol, str) else pol
        self.pol = pol
        self.actor = MLP.from_dict(pol["actor"])
        self.norm = Normaliser.from_dict(pol["norm"])
        if self.actor.sizes[0] != N_FEAT or len(self.norm.mean) != N_FEAT:
            raise ValueError(f"policy expects {self.actor.sizes[0]} features, features.py makes {N_FEAT}")
        self.M = int(pol["M"])
        self.a_scale = float(pol["a_scale"])
        self.feats = Features(K, float(pol["w0"]), float(pol["bJ"]), u_prev=bool(pol.get("u_prev", True)))
        self.shield = Shield(K, a_lim=float(pol.get("a_lim", 7.0)))
        self.u = np.zeros(K)

    def act(self, obs: Obs) -> np.ndarray:
        if obs.fresh.any():
            idx = np.flatnonzero(obs.fresh)
            self.shield.reset(idx)
            self.u[idx] = 0.0
        f = self.feats.update(obs)
        dec = (obs.k % self.M) == 0
        if dec.any():
            mu = self.actor.forward(self.norm(f))[:, 0]
            self.u = np.where(dec, np.clip(mu, -1.0, 1.0), self.u)
        reply = self.shield.apply(self.a_scale * self.u, obs.v)
        self.feats.push(reply, self.u, dec)
        return reply
