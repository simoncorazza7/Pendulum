"""Learning controllers that use the PC's compute on the remote path (docs/ml_controllers.md).

Three separate methods, each with its own PC program and launcher, all on the unchanged Pi side (./remote.sh,
./swingup.sh --remote):
  - PPO: a policy network trained by reinforcement learning in a parallel, randomised simulation (ppo.py);
  - MPPI: sampling-based model-predictive control on a dynamics model learned from the rig's logs (model.py, mppi.py);
  - DAgger: a privileged, slower-than-real-time MPPI expert distilled into a fast network (dagger.py).
Shared: the remote balance path as a vectorised simulator (env.py), the PC-side output chain every PC program applies
(shield.py), the network code (nn.py), the observation features (features.py), a policy file as a controller
(policy.py), the PID yardsticks (baselines.py), the PC programs' adapter and MPPI's planner process (remote.py) and the
comparison on the test sets (evaluate.py). Trained files: policies/ (ppo.json, dagger.json, model.json); training runs
write to runs/ (not in git). NumPy and SciPy only, like the rest of py/: no new packages.
"""
