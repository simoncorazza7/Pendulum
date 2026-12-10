# Learned controllers on the remote path: PPO, MPPI on a learned model, DAgger

Status 2026-12-09: simulation and PC tests only; none of the three has run on the rig. Requested on
2026-12-09: three different machine-learning controllers that take advantage of the PC's compute. Each is a separate
method with its own PC program and launcher beside `./remote.sh` and `./neuro_remote.sh`: `./ppo_remote.sh`,
`./mppi_remote.sh`, `./dagger_remote.sh` (PC side), and `./ml_sim.sh` for training, the model fit and the comparison
(PC only, nothing moves). Code: `py/ml/`, `py/remote_ppo.py`, `py/remote_mppi.py`, `py/remote_dagger.py`,
`py/test_ml.py`. The Pi side is unchanged (`./swingup.sh --remote`, `./remote.sh`), and so are `swingup.sh`,
`demo.sh`, `remote.sh`, `py/pendel` and the protocol.

**In short** (simulation of the remote path, section 6). On the test sets the three learned controllers hold all 500
swing-up hand-overs; MPPI and DAgger also hold all 300 hand catches, PPO 289. The remote PID with the rig's cart gains
holds 77 % of the hand-overs and 90 % of the catches, every loss at the soft limit; with one cart gain raised
(`ctrl.cart_kx` 0.6 → 1.6) it holds 98 % and 100 % (99 % and 100 % with the predictor). That retuned PID is the fair
baseline. Against it the learned controllers gain little in nominal conditions (4 more of the 500 hand-overs; PPO
holds 11 fewer of the 300 catches) and about 18 points of hand-overs under a strong slow disturbance: they keep the
cart nearer the middle (13–15 mm rms against 24 mm), with a busier command. Suggested first on the rig: the DAgger
student (one process, 0.13 ms per sample, the calmest command of the three), then MPPI, whose model learned from the
logs is the part only the rig can judge. The retuned cart loop alone is the cheapest gain; it changes the rig's
config (done on 2026-12-10: `ctrl.cart_kx` 2.5, section 9). With it the C++ unit tests fail 4 tests, on the PC and on the
rig's Pi alike; section 6 traces each to its cause. Under a strong slow disturbance a stiffer loop holds more (1.2: 20
points fewer hand-overs, 2.0: 10 more), for a little more angle.

## How to run (PC)

```
./ml_sim.sh test              # 35 checks, incl. each PC program over UDP against a fake Pi (~30 s idle)
./ml_sim.sh model             # fit the model to logs/ -> py/ml/policies/model.json (~10 min)
./ml_sim.sh ppo --out ml/runs/ppo_a --K 512 --T 48 --iters 160               # paths under py/; ~35 min on 6 cores
./ml_sim.sh ppo --out ml/runs/ppo_b --init ml/runs/ppo_a/state.json --K 1024 --T 64 --workers 4 \
                --p_handover 0.5 --w_du 1.0 --w_tv 0.5
./ml_sim.sh ppo --out ml/runs/ppo_c --init ml/runs/ppo_b/state.json --K 1024 --T 64 --workers 4 \
                --p_handover 0.5 --p_hard 0.5 --w_du 1.0 --w_tv 0.5 --std_init 0.05 --iters 60
./ml_sim.sh dagger --out ml/runs/dagger_a                                     # ~1 h
./ml_sim.sh evaluate --stress --teacher --workers 11                         # section 6 (~1 h on 11 processes)
./ml_sim.sh evaluate --stress --only pid,pid_rt@1.2,pred_rt@1.2              # @KX: the retuned PIDs at cart_kx KX
./ml_sim.sh summary ml/runs/eval_<time>.json [...]                           # its survival, paired tests, medians
./ppo_remote.sh | ./mppi_remote.sh | ./dagger_remote.sh     # PC side of a rig run: section 7, operator's go first
```

The deployed files are `py/ml/policies/ppo.json` (`ppo_c` iteration 10), `dagger.json` (`dagger_a` iteration 7) and
`model.json`; the programs print and log (`ml.json`) the sha256 of the file they run.

## 1. Three ways to spend the PC's compute

The remote path (`docs/remote.md`) already moved the balance controller to the PC, which then runs a 20 µs PID. The
three methods spend the PC's compute in three different places:

| | 1. PPO | 2. MPPI on a learned model | 3. DAgger |
|---|---|---|---|
| family | model-free deep reinforcement learning | model-based (a model learned from the logs + planning) | imitation learning |
| learns from | simulated engagements, each with its own plant, sensor and link (domain randomisation) | the rig's own logs; the behaviour is planned on line | an expert that exists only in the simulation |
| the compute goes into | training: 112 simulated hours in 67 min on the laptop's cores (the deployed policy) | run time: 256 simulated futures of 0.3 s every 10 ms | training: an expert slower than real time (512 rollouts × 2 iterations every 10 ms, with the true state) |
| on the PC per sample | a 19-128-128-1 network every 5 samples: 0.11 ms | estimator + LQR: 0.25 ms; a plan every 10 ms in its own process: 1.8 ms | a 19-128-128-1 network every sample: 0.13 ms |

(Medians on the laptop, idle, 12 threads; the PID: 0.02 ms. The 99th percentiles: 0.5, 1.1 / 2.2 and 0.5 ms. The
reply has ~5.5 ms: 4 ticks of 2 ms less up to ~2.5 ms on the link.)

All three answer every SAMPLE of the unchanged protocol, act from the first sample of an engagement (no PID catch),
and send their command through the Pi PID's own output chain (`py/ml/shield.py`: the 28.2 Hz notch, the v_max 0.42 m/s
taper, ±7 m/s²), so they keep within the limits the Pi's PID keeps. All safety stays on the Pi.

## 2. The simulated remote path (`py/ml/env.py`)

Everything is trained and compared in one vectorised simulation of what the PC sees and what it controls (K
engagements per call, one call per 2 ms tick):
- **Link:** SAMPLE k carries the quantised encoder angle with the upright trim (2400 counts/rev), the Pi's BD+LP2
  velocity at 14 Hz, the Axis's x and v and the epoch's i0. The reply to sample k acts in tick k + N (N = 4 for 70 %
  of the engagements, 5, 6, 7 for 10 % each), 0 before the first reply is due, clamped to ±7 m/s²; late replies (0–1
  per s, 1–3 ticks) hold the last command, as on the Pi.
- **Plant:** θ̈ = ω₀² sin θ − κ(ω₀²/g) a cos θ − (b/J) θ̇ − c sgn θ̇ + d(t), x'' = a after the Axis caps, 4 substeps a
  tick, the new command acting 0.5 ms into the tick (the step thread's compute delay).
- **Per engagement:** ω₀ 4.85–5.10 rad/s, b/J 0.03–0.08 1/s, Coulomb 0.08–0.25 rad/s², κ 0.96–1.04, an upright-
  reference error of ±2.5 counts that also walks (0–0.15 counts/√s), the 28 Hz ripple on the counts while the cart
  works (0–1.2 counts), and a slow disturbance d (std 0–0.2 rad/s², correlation 0.5–2 s). The disturbance is calibrated
  on 11 local PID balances of 12-05..12-08: without it the simulated sway is half the rig's.
- **Ends** as the Pi's supervisor ends an engagement: |θ| > 22°, or the soft limit 0.15 m including the braking
  distance (7 m/s², 6 ms, 1 cm).
- **Start states:** swing-up hand-overs sampled until they pass the Pi's gate (|θ| 7.5–10° moving toward upright at
  0.6–1.4 rad/s, |x| < 70 mm, the predicted cart speed within v_sw), and hand catches (±3.5°, ±0.4 rad/s, ±30 mm,
  ±30 mm/s).
- **Data sets:** training draws are fresh every engagement (`ppo_c` drew half its catches from the "hard corner",
  section 3); validation (choosing policies and gains) seeds 3001/3002; the test sets of section 6 seeds 1001/1002,
  used for nothing else (`py/test_ml.py` checks they are still the same draws).
- **Not modelled:** the drive's ~28 Hz mechanical mode as dynamics (only the ripple on the counts, and the 28 Hz band
  of the command as a metric), lost steps, cable forces, loop overruns. The actuation lag beyond 0.5 ms is uncertain
  (section 4) and is a stress test, not part of training.

## 3. Algorithm 1: PPO (`py/ml/ppo.py`)

Proximal policy optimisation with an asymmetric actor-critic:
- **Actor** (what runs on the PC): 19 features of the samples received and the replies sent (`py/ml/features.py`: the
  sample; the state predicted over the replies in flight, as `py/remote_pred.py` predicts it; finite-difference rates
  over 1–16 ticks; two drift estimates (the upright offset and the slow disturbance as a lean); a leaky integral of x;
  time since the engagement; N; the previous output) → running normaliser → MLP 128-128 tanh → u. Command
  7 m/s² · clip(u, ±1) every 5 samples (100 Hz), held in between, then the shield.
- **Critic** (training only): the same features plus 24 numbers only the simulator knows (true angle and rate, the
  disturbance, the reference error, the plant's parameters, the delay, the replies in flight, the soft-limit margin)
  → MLP 256-256 → value. It may know what the rig never tells the PC because it is not deployed.
- **Reward** per decision: 0.05 × [the mean over its 5 ticks of max(0, 1 − (θ/0.2)² − (x/0.15)² − 0.2 (v/0.42)² −
  0.05 (θ̇/2)² − 0.05 (a/7)²) − w_du Δu² − w_tv |Δu|], and −2 when the engagement fails (it then ends).
- **PPO:** γ 0.995 per decision (a 2 s horizon), GAE λ 0.95, clip 0.2, 5 epochs of minibatches of 16384, the
  learning rate adapted to a KL target of 0.01 (the rule of RSL-RL), exploration std from 0.15 (clamped 0.02–0.5),
  engagements cut after 4–20 s with the value bootstrapped (a cut is not a failure).
- **Compute:** rollout workers in their own processes (single-threaded BLAS each), the update on threads (NumPy
  releases the GIL). Two fixes made the update 5× faster: `(gᵀ h)ᵀ` in place of `hᵀ g` in the backward pass (OpenBLAS
  took 50× longer for the narrow-by-batch product, 48 ms vs 0.9 ms), and the minibatch split over 4 threads.

Three runs, each continuing the last (validation sets, 30 s; Σ|Δa|/s: how much the command moves, m/s² per s; the
28 Hz band of the command in m/s² rms; medians over the engagements held):

| run | what changed | iterations | simulated h | min | hand-overs | catches | rms x | Σ\|Δa\|/s | 28 Hz |
|---|---|---|---|---|---|---|---|---|---|
| `ppo_a` | from scratch, 70 % hand-overs, w_du 0.2 | 159 | 65 | 33 | 254/256 | 119/128 | 29 mm | 53.1 | 0.126 |
| `ppo_b` | from `ppo_a` it. 150: 50 % catches, w_du 1.0, w_tv 0.5 | 64 | 47 | 33 | 256/256 | 118/128 | 14 mm | 25.7 | 0.082 |
| **`ppo_c` it. 10** | from `ppo_b` it. 60: half the catches from the hard corner, std restarted at 0.05 | 10 | 7 | 6 | **256/256** | **119/128** | 16 mm | 23.9 | 0.077 |
| `ppo_c` it. 60 | | 60 | 44 | 34 | 254/256 | 117/128 | 16 mm | 16.4 | 0.057 |

(`ppo_a`: its best iteration, 60; `ppo_b`, `ppo_c`: the iterations saved. Training validated every 10 iterations on
20 s engagements; these are the files re-run at 30 s.) The deployed policy is `ppo_c` iteration 10: the most held of
the PPO candidates, with half the first run's command activity. Iteration 60 is the smoothest PPO policy (its command
moves as much as the retuned PID's of section 6: Σ|Δa|/s 16.4 on the validation sets) but held 4 fewer of the 384.
The difference is within the noise of 384 engagements, so it is the alternative to try if the drive hums
(`./ppo_remote.sh --policy py/ml/runs/ppo_c/last.json`).

**PPO's catches stay at ~93 %.** All of its catch failures (`ppo_a`'s best: 9 of 128) are at the soft limit, 8 of them
within 0.33–0.58 s: the pendulum falling fast, and in 8 of the 9 the cart already 3–28 mm toward the side it must run
to. About 8 % of the uniform catch starts lie in that corner; the retuned PID loses 3 of them, MPPI and the DAgger
student 1–2 (the same two). Two experiments ruled out the obvious causes:
- deciding every sample instead of every 5 changed nothing (the same 9 failures);
- training with half the catches drawn from that corner (`Draw.hc_hard`, 6–7× more of them) for 60 iterations changed
  nothing either (catches 92–94 % throughout), while the command kept getting calmer.

The same network on the same features catches them when DAgger teaches it from a planner (section 5), so it is not the
policy class but what PPO learns from rare, precise manoeuvres with a −2 failure signal. Not pursued further
(section 9).

## 4. Algorithm 2: a model learned from the logs, and MPPI on it (`py/ml/model.py`, `py/ml/mppi.py`)

**The model.** Data: every balance run since the rebuild of 12-04 (swing-up phases and engaged balance; the cart
logged as an exact integral of a_cmd, so a_cmd is the cart's acceleration) and the Stage 0.9 actuator runs of 12-08
(open loop, the pendulum hanging, up to 10 m/s²): 120 training segments, 1.26 M ticks. Three balance runs are held out
(10 segments, 182 k ticks) and only score. Model: the plant above with a per-run upright offset.

What the data showed on the way:
- The counts carry the ~28 Hz drive ripple (±1 count while the cart works). Differentiated twice it is ~80 rad/s² and
  buries θ̈ near upright. Everything goes through a zero-phase 12 Hz low-pass first, the regressors too (consistent
  filtering).
- Near upright the data are closed loop: the command follows the measured angle, its quantisation noise included, so
  an equation-error fit there is biased (on hand-catch balances alone: ω₀ 5.3, κ 1.6, negative damping). Large angles
  give the physics; the output-error fit then uses as many upright as swinging windows.
- The latency τ (when the cart's acceleration acts within the tick) trades off against b/J and is barely identifiable:
  the residuals change by under 1 % between 0 and 6 ms. On the open-loop actuator runs it comes out 2.0–2.5 ms with
  b/J free (0.13–0.16 1/s, against 0.054 from the free swing) and ~0.75 ms with b/J held at 0.054. It is held at
  0.5 ms (the compute delay, as in the simulator), and every controller is stress-tested with 2 ms more that it does
  not know of (section 6).

Fits, held-out rms error of the angle predicted open loop from the filtered state with the logged commands (deg; each
run's offset fitted alone, as the planner estimates it on line):

| model | upright 50 ms | 100 ms | 200 ms | swinging 50 ms | 100 ms | 200 ms |
|---|---|---|---|---|---|---|
| config (plant.*: ω₀ 4.97, κ 1, b/J 0.054, c 0.168) | 0.045 | 0.099 | 0.200 | 0.049 | 0.162 | 0.617 |
| 1. equation error, large angles | 0.051 | 0.129 | 0.354 | 0.048 | 0.157 | 0.603 |
| **2. output error** (ω₀ 4.952, κ 1.014, b/J 0.057, c 0.241) | **0.044** | **0.094** | **0.175** | **0.048** | **0.156** | **0.596** |
| 2. + residual MLP ensemble (5 × 64-64) | 0.051 | 0.142 | 0.450 | 0.051 | 0.169 | 0.628 |

The output-error model predicts 12 % better than the config at 200 ms near upright and 3 % better when swinging. The
residual network learns the training runs and predicts the held-out runs worse, so it is dropped: what the data
resolve, the physics already explains. The learned model mostly confirms the identification of 11-02 and puts the
Coulomb friction higher (0.24 rad/s²). The simulation cannot show what the learned model gains over the config: its
plants are drawn around the config's values. The held-out scores above are the evidence; the rest is for the rig.

**MPPI** (model-predictive path integral control) on the learned model:
- every sample: an extended Kalman filter on the model estimates (θ, θ̇, d) from the quantised angle and the commands
  the Pi applied; d is one constant angular acceleration that stands for the upright offset and the slow disturbances
  together (what the PID needs its integrator for). The estimate is carried over the replies in flight. The reply is
  the plan's feed-forward plus LQR feedback on that state, then the shield;
- every 5 samples (10 ms): 256 rollouts of the model over 30 knots of 10 ms (0.3 s). Each is the last plan plus a
  smooth random perturbation (σ 1 m/s², AR(1) 0.7) on top of the LQR feedback (rollouts of an unstable plant stay
  informative only with feedback). Cost: angle, rate, cart position and speed, the command and its changes, the soft
  limit with the braking distance and a 1 cm margin, the abort angle, and the LQR cost-to-go at the end. The new
  feed-forward is the exp(−cost/λ)-weighted mean, λ set per plan for an effective sample size of 10 %;
- one knot of latency: the plan asked for at one knot is used from the next. On the PC the planner runs in its own
  process, so a reply never waits for a plan; a plan that is late is replaced by the last one shifted (counted in
  `ml.json`). On the laptop, idle, a plan takes 1.8 ms (99th percentile 2.2 ms) of its 10 ms; 1024 rollouts would take
  2.5 ms (`--samples`; not compared in closed loop: at 256 the validation sets were held 256/256 and 126/128).
- if the planner process dies, the program says so and goes on with the feedback alone (the last plan fades out over
  0.3 s): LQR on the same estimate held 256/256 validation hand-overs and 125/128 catches (MPPI: 256, 126), with
  0.55° rms angle in place of 0.34°.

## 5. Algorithm 3: DAgger (`py/ml/dagger.py`)

- **The expert** (`mppi.MppiTeacher`) plans like MPPI but from the simulator's true state, true plant parameters and
  true disturbance, with 512 rollouts and 2 iterations every 10 ms. It could never run on the rig: it knows what the
  rig does not measure, and it is slower than real time.
- **The student** is the PPO actor's architecture on the same features, minus the previous output (next to an
  expert's labels, which change little from tick to tick, the previous output would predict the label almost alone:
  the "copycat" failure of imitation learning), and it answers every sample.
- **DAgger** (Ross, Gordon & Bagnell 2011): iteration 0 lets the expert drive and records (features, expert command);
  from then on the student drives (the expert only in a share β = 0.5ⁱ, half of the rest with 0.3 m/s² of noise), the
  expert labels the states the student visits, the data are aggregated and the student refit (2500 Adam steps). 6
  workers × 48 engagements × 10 s per iteration, 8 iterations, 5.6 M labelled samples, 73 min (shared with PPO).

| iteration | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| validation hand-overs (20 s) | 5.1 % | 99.6 % | 100 % | 100 % | 100 % | 100 % | 100 % | 100 % |
| validation catches | 7.0 % | 97.7 % | 97.7 % | 97.7 % | 98.4 % | 98.4 % | 98.4 % | 98.4 % |
| fit rms error to the expert (m/s²) | 0.13 | 0.42 | 0.44 | 0.45 | 0.46 | 0.45 | 0.44 | 0.44 |

Plain behaviour cloning (iteration 0) failed as the theory says: trained on the expert's own states, it fits the expert
closely (0.13 m/s² rms) and still held 5 % of hand-overs, because its small errors lead it to states the expert never
visited. One iteration on the states the student itself visits fixed that. The deployed student is iteration 7
(validation at 30 s: 256/256 and 127/128, the same as iteration 4, with the lower 28 Hz band, 0.045 m/s²; with other
random streams it loses 2 catches, the two hardest, which MPPI loses too).

## 6. Results (simulation)

**Test sets:** 500 swing-up hand-overs and 300 hand catches (`env.TEST_HANDOVER` / `TEST_CATCH`, seeds 1001/1002, used
for nothing else), 30 s each (the swing-up's balance_max). **Stress tests**, 200 + 100 engagements each, outside what
anything was trained or tuned on: an actuation lag of 2.5 ms instead of 0.5 ms that no controller knows of; every
engagement at delay 7; the slow disturbance at 0.18–0.25 rad/s² std (training: up to 0.2; test sets 0.06–0.14);
ω₀ ±5 % and the acceleration coupling ±8 % (training: about ±2.5 % and ±4 %). Every controller meets the same
engagements and the same random streams, so the comparisons are paired (p: exact McNemar test). Each stress test draws
its own engagements (seeds 1101 + 10 j): compare the controllers within a column, not a column with the nominal one.
The PIDs run as the PC programs run them (`remote_ctrl.py` has no notch). Runs:
`py/ml/runs/eval_2026-12-09T22-26-15.json` (`./ml_sim.sh evaluate --stress --teacher`) and
`eval_2026-12-09T22-15-44.json` (`--stress --only pid,pid_rt`; its PID results are identical to the first file's,
engagement for engagement, so the two pair); the tables: `./ml_sim.sh summary` on both and the three cart_kx files
of 12-10 below (`py/ml/runs/eval_summary.md`).

**The baseline first: the rig's cart loop, retuned.** The cart gains in the config (`ctrl.cart_kx` 0.6, `cart_kv` 1.4,
set on 2026-12-04) were chosen at the old limits (2 m/s², 0.3 m/s). At the Stage 0.9 limits in this simulation the
remote PID with them loses 23 % of the test hand-overs, every one by the cart reaching the soft limit: the "cart
wanders after a swing-up" of `HANDOVER.md` §3.3. A grid on the validation sets (`baselines.RETUNED`; the PID with the
predictor, 256 + 128 engagements, 20 s):

| cart_kx (kv 1.4) | 0.6 | 0.9 | 1.2 | **1.6** | 2.0 | 2.5 | 3.0 |
|---|---|---|---|---|---|---|---|
| hand-overs held | 82 % | 94 % | 98 % | **99 %** | 99 % | 99 % | 99 % |
| catches held | 90 % | 98 % | 98 % | **98 %** | 98 % | 98 % | 98 % |
| rms θ (°) | – | 0.35 | 0.38 | **0.40** | 0.44 | 0.48 | 0.52 |
| rms x (mm) | 47 | 37 | 31 | **25** | 22 | 19 | 18 |

(`py/ml/runs/pid_grid2.log`; the rig's 0.6 from the first, coarser grid, `pid_grid.log`, which did not log the angle.)
kv 1.0 holds fewer; kv 1.8 makes the command busier (its 28 Hz band +40 %); kv 2.5 and 4.0 held 0–10 % (first grid).
Only cart_kx changes, 0.6 → 1.6 1/s²; cart_kv 1.4 and cart_ki 0.2 stay. The retuned loop is the fair baseline: against
the rig's gains every learned controller holds 115 more of the 500 test hand-overs; against the retuned PID, 4 more.

**Survival** (% held for 30 s; HO hand-overs, CA catches):

| controller | test HO | test CA | lag +2 ms HO | CA | delay 7 HO | CA | disturbance HO | CA | plant ±5 % HO | CA |
|---|---|---|---|---|---|---|---|---|---|---|
| PID, rig gains (`remote_ctrl.py`) | 77.0 | 90.3 | 77.5 | 82 | 73.0 | 90 | 11.5 | 17 | 72.0 | 88 |
| PID + predictor, rig gains (`remote_pred.py`) | 79.4 | 88.7 | 79.0 | 85 | 79.5 | 90 | 12.5 | 17 | 79.5 | 90 |
| PID, cart loop retuned | 97.8 | 100 | 98.5 | 98 | 97.0 | 98 | 79.0 | 85 | 96.5 | 100 |
| **PID + predictor, cart loop retuned** | **99.2** | **100** | **100** | **97** | **99.5** | **98** | **81.5** | **85** | **99.0** | **100** |
| PPO | 100 | 96.3 | 100 | 96 | 100 | 92 | 99.0 | 93 | 100 | 94 |
| MPPI | 100 | 100 | 100 | 98 | 100 | 98 | 99.5 | 98 | 100 | 100 |
| DAgger | 100 | 100 | 100 | 98 | 100 | 98 | 99.5 | 97 | 100 | 100 |
| expert (privileged, simulation only) | 100 | 100 | | | | | | | | |

Paired against the retuned PID with predictor (held where it lost / lost where it held), the learned controllers
differ significantly in two places:
- under the strong disturbance: PPO +35/−0 hand-overs (p 6·10⁻¹¹) and +12/−4 catches (p 0.08), MPPI +36/−0 and
  +13/−0 (p 2·10⁻⁴), DAgger +36/−0 and +13/−1 (p 0.002);
- PPO's catches: −11 of 300 on the test set (p 0.001), −6 of 100 at delay 7 and with the plant ±5 % (p 0.03).
Their other differences are 4 engagements or fewer (p ≥ 0.12). Without the predictor the retuned PID holds 7 fewer
test hand-overs (+0/−7, p 0.016).

**How they balance** (test hand-overs, medians over the 368 that every controller held; the catches look the same):

| controller | rms θ (°) | rms x (mm) | max \|x\| (mm) | mean \|a\| (m/s²) | Σ\|Δa\|/s (m/s² per s) | 28 Hz band (m/s² rms) |
|---|---|---|---|---|---|---|
| PID, rig gains | 0.32 | 44 | 106 | 0.26 | 14.9 | 0.109 |
| PID + predictor, cart loop retuned | 0.40 | 24 | 75 | 0.25 | 15.4 | 0.111 |
| PPO | 0.50 | 15 | 48 | 0.39 | 23.5 | 0.076 |
| MPPI | 0.33 | 14 | 48 | 0.23 | 27.1 | 0.074 |
| DAgger | 0.49 | 13 | 45 | 0.21 | 19.4 | 0.044 |
| expert (privileged) | 0.46 | 11 | 44 | 0.15 | 22.3 | 0.042 |

What this says:
1. **The cart loop matters more than the kind of controller.** One gain of the existing PID's cart loop (cart_kx
   0.6 → 1.6) takes the test hand-overs from 77 % to 98 % (99 % with the predictor); the three learned controllers
   reach 100 %. As in the headroom study of `docs/neuro_sim.md` §6 (at the old limits), more computing buys under a
   point in nominal conditions. The learned controllers' margin shows when the slow disturbance is strong: there the
   retuned PID loses 18.5 % of the hand-overs and 15 % of the catches, MPPI and DAgger 0.5 % and 2–3 %.
2. **Why: they keep the cart in the middle.** rms x 13–15 mm against 24 mm, the largest excursion 45–48 mm against
   75 mm (106 mm with the rig's gains), so more travel is left when the pendulum has to be caught again. They pay with
   a busier command (Σ|Δa| 19–27 against 15 m/s² per s), and PPO and DAgger with more angle (0.5° against 0.4° rms).
   Their 28 Hz band is lower than the PIDs' (0.04–0.08 against 0.11 m/s²) because they go through the notch and the
   PC's PID does not.
3. **MPPI and DAgger tie:** within one engagement of each other in every condition. The student moves the cart least
   and has the calmest command of the three, at 0.13 ms per sample and with no second process. MPPI holds the angle
   best (0.33°, as the rig's PID does), and its model comes from the rig's logs: the part only the rig can judge.
4. **PPO is the weakest of the three:** 1,298 of the 1,300 hand-overs over all conditions, but 92–96 % of the catches
   (section 3), and the most acceleration (mean |a| 0.39 m/s² against 0.21–0.26 for the PIDs, MPPI and DAgger).
5. **The privileged expert marks the ceiling** (true state and plant, 512 rollouts, 2 iterations; nominal sets only):
   100 % of both, with the least cart travel (11 mm rms) and acceleration (0.15 m/s²). The deployable controllers
   reach its survival on the test sets; what they lack shows in how much they move.

**The retune against the Pi's C++ unit tests** (2026-12-10). The unit tests (`tests/unit`) read `config/pendctl.conf`
from the folder they run in, so each binary ran in folders whose copy of the config differed only in `ctrl.cart_kx`;
the repo's config is unchanged. On the PC: one binary built as `run_pc.sh` builds it, from the working tree of 12-10
(with another session's uncommitted swing-up change and its test, hence 119 tests). On the rig's Pi (a Raspberry Pi 3
Model B): its own `build/unit_tests` of commit `51b3c67` (g++; it links only the simulated hardware, no libgpiod), in
`/tmp`, at the lowest priority, with nothing else running. Both builds fail the same tests, and the tests that read
the cart gain print the same values on both: the compiler and the processor change nothing here. Logs:
`py/ml/runs/unit_kx/` (the Pi's in `pi/`, with the script that ran them); the two diagnostics below are scratch
tests, not in `tests/unit`.

| ctrl.cart_kx (cart_kv 1.4, cart_ki 0.2) | 0.6 (config) | 0.8 | 1.0 | 1.2 | 1.4 | 1.6 | 2.0 |
|---|---|---|---|---|---|---|---|
| passed on the PC, of 119 | 119 | 117 | 117 | 118 | 118 | 115 | 117 |
| passed on the rig's Pi, of 118 | 118 | – | – | 117 | – | 114 | 116 |
| the noise bound | pass | fail | fail | fail | fail | fail | fail |
| the cart at rest at 20 s | pass | fail | fail | pass | pass | fail | fail |
| the offset estimator, watch and apply (2 tests) | pass | pass | pass | pass | pass | fail | pass |

- **The noise bound** (`balance_identified_plant_bdlp2_20hz_cuts_command_noise`): θ rms below 0.2° in the
  quantisation limit cycle with each of two velocity filters. BD+LP1 30 Hz, which the config does not use, is at
  0.195° with 0.6 and at 0.20–0.27° with every higher gain; BD+LP2 20 Hz, the configured type (the config runs it at
  14 Hz), stays below the bound up to 1.6 (0.14–0.18°) and reaches it at 2.0 (0.199°). What the test is named for,
  LP2 cutting the command noise, holds at every gain (rms command 0.36–0.39 against 0.55–0.58 m/s²). The bound
  predates the cart loop (the test's comment still says angle-only control); a stiffer loop leans the pendulum more,
  the trade of the tables above.
- **The cart at rest** (`session_cascade_holds_the_cart_on_the_track`: |v| < 10 mm/s at the 20 s instant). In this
  simulation the cart never rests, at any gain: it runs a limit cycle of the encoder's quantisation and the pivot's
  friction, 18 mm/s rms within ±8 mm at 0.6, 22 mm/s within ±15 mm at 1.6, 23–24 mm/s within −14…+20 mm at 2.0
  (60 s logged). The one instant found it at 0.3, 7 and 1 mm/s at 0.6, 1.2 and 1.4, and at 23, 25, 14 and 33 mm/s at
  0.8, 1.0, 1.6 and 2.0: the check reads the cycle's phase, not the gain.
- **The offset estimator** (`offset_watch_session_changes_no_command`, `offset_apply_session_trims_the_next_catch`;
  `./offset.sh`, off by default): with the tests' 1-count reference error and release at 2° it learns 2.7 counts at
  1.6 (0.94 at 0.6, 0.85 at 2.0). Over 18 variants (release at 1.1–2.6°; errors of +1, −1 and +2 counts) it meets
  the tests' bounds after 15 s in 13–15 of 18 at every gain up to 1.6 (15 at 0.6 and at 1.6). Wrong-sign or 2–3×
  estimates occur at every gain, 0.6 included (+0.35 counts for a −1 error), and after 30 s 0–2 of 18 remain, with no
  trend in the gain: the tests' one variant is an outlier at 1.6. At 2.0 it learns more slowly: its push detector
  cuts more stretches (8 of 18 variants have under 8 s of data at 15 s, against 3–5 at the lower gains), so 9 of 18
  meet the bounds at 15 s; after 30 s 17 of 18, as at 1.6.
- The remote swing-up with the constant delay (`remote_swingup_balances_on_the_pc_with_the_constant_delay`), which
  0.8/1.6/0.3 failed on 12-04, passes at every gain with cart_kv 1.4 and cart_ki 0.2.

So the unit tests do not rank the gains: every gain above 0.6 fails the noise bound, and the other checks pass or
fail by chance. The simulation of the remote path does rank them. Runs: 1.2 on the test sets in
`py/ml/runs/eval_2026-12-10T09-31-33.json` (`./ml_sim.sh evaluate --only pid_rt@1.2,pred_rt@1.2`) and on the stress
tests in `eval_2026-12-10T10-15-51.json` (`--stress --no-nominal --only pid,pid_rt@1.2,pred_rt@1.2`; its PID results
are identical to the 12-09 file's, engagement for engagement, so the files pair); 2.0 and 2.5 in
`eval_2026-12-10T10-26-45.json` (`--stress --only pid_rt@2.0,pred_rt@2.0,pid_rt@2.5,pred_rt@2.5`). Held by the PID
with predictor (%, hand-overs / catches), and its medians over the 397 test hand-overs that every gain held:

| cart_kx (kv 1.4, ki 0.2) | test sets | lag +2 ms | delay 7 | disturbance | plant ±5 % | rms θ | rms x |
|---|---|---|---|---|---|---|---|
| 0.6 (config) | 79.4 / 88.7 | 79.0 / 85 | 79.5 / 90 | 12.5 / 17 | 79.5 / 90 | 0.33° | 44 mm |
| 1.2 | 97.0 / 100 | 97.5 / 97 | 98.5 / 98 | 61.5 / 63 | 98.0 / 99 | 0.38° | 28 mm |
| 1.6 | 99.2 / 100 | 100 / 97 | 99.5 / 98 | 81.5 / 85 | 99.0 / 100 | 0.40° | 24 mm |
| 2.0 | 99.6 / 100 | 100 / 98 | 99.5 / 98 | 91.0 / 94 | 99.0 / 100 | 0.43° | 21 mm |
| 2.5 | 99.6 / 99.3 | 100 / 98 | 100 / 98 | 96.0 / 97 | 97.5 / 99 | 0.47° | 18 mm |

Without the predictor the pattern is the same (under the disturbance 11.5, 58.5, 79.0, 89.5 and 93.5 % of the
hand-overs). Every loss of every gain is at the soft limit. Paired, each step up holds more under the strong slow
disturbance: 1.6 against 1.2 +41/−1 hand-overs (p 2·10⁻¹¹) and +22/−0 catches (p 5·10⁻⁷); 2.0 against 1.6 +19/−0
(p 4·10⁻⁶) and +9/−0 (p 0.004); 2.5 against 2.0 +11/−1 (p 0.006) and +4/−1 (p 0.4). In the other conditions 1.2
loses 2–15 that 1.6 holds in each (p 0.0005–0.5), 2.0 and 1.6 differ by at most +4/−2 (p ≥ 0.6), and 2.5 begins to
lose a few (with the predictor −2 test catches, −3 hand-overs and −1 catch with the plant ±5 %; p ≥ 0.25). At the
test sets' disturbance (std 0.06–0.14 rad/s², around the 0.10 that matches the rig's balances, section 2) 1.6 to 2.5
hold the same; at 0.18–0.25, about twice that, each step up holds 5–20 points more. The price: about 0.03° more
angle rms per step, a busier command (Σ|Δa| 15.5, 16.2 and 17.0 m/s² per s at 1.6, 2.0 and 2.5; the 28 Hz band
0.112–0.117 m/s²) and a less damped cart loop (kv/(2√kx) 0.55, 0.49 and 0.44). The simulation shows no optimum up to
2.5; the angle, the damping, the noise bound and what the simulation does not model (section 2) argue for the
smallest gain that keeps the cart off the soft limit on the rig. Above 2.5 it gets worse: 3.0 holds fewer than 2.5
in nearly every condition (the PID alone −9 hand-overs under the disturbance and −7 with the plant ±5 %, p 0.02) and
leans 0.52° (`eval_2026-12-10T10-43-04.json`). The Pi's own PID stays stable on the simulated rig through 3.0 (the
unit tests' swing-up and balance tests pass; 116 of 119 at 2.5, 117 at 3.0; `unit_kx/`).

**On the rig, 2026-12-10** (the Pi's own PID, `./swingup.sh --set ctrl.cart_kx=…`, one swing-up per gain, the
operator's runs; `logs/2026-12-10T10-49-10_balance` to `T10-58-51`). Over the balance after the hand-over (from 2 s):

| cart_kx | balanced | ended | rms θ | rms x | max \|x\| | saturated command |
|---|---|---|---|---|---|---|
| 0.6 (config) | 30 s | balance_max | 0.30° | 49 mm | 84 mm | 0 |
| 1.6 | 30 s | balance_max | 0.43° | 20 mm | 87 mm | 0 |
| 2.0 | 30 s | balance_max | 0.53° | 24 mm | 106 mm | 68 ticks |
| 2.5 | 30 s | balance_max | 0.34° | 13 mm | 55 mm | 0 |
| 5.0 | 28 s | soft limit | 1.21° | 23 mm | 132 mm | 102 ticks |
| 10 | 1.0 s | soft limit | 4.3° | 76 mm | 125 mm | 221 ticks |
| 20 | 1.8 s | soft limit | 5.4° | 81 mm | 133 mm | 299 ticks |

At 0.6 the cart wanders as simulated (49 mm rms against 45 mm, a 14 s swing); from 1.6 to 2.5 it stays nearer the
middle (13–24 mm rms, simulated 18–23 mm) and swings every 3–3.5 s, with no overruns and no rise of the 28 Hz band
(0.026–0.033 m/s² at every gain up to 5.0). The 2.0 run's larger angle and excursion come from one event at 14.3 s
(the cart out to +106 mm, 0.13 s of saturated command, recovered by 20 s); the rest of it looks like 1.6 and 2.5.
5.0 swings every 1.6 s and threw the cart toward +x three times until the soft limit; 10 and 20 diverged within 2 s
(the 28 Hz band 0.11–0.16 m/s²). One run per gain shows stability, not survival rates or a ranking of 1.6–2.5: for
that, about 10 swing-ups per gain. The rig agrees with the simulation on where the useful range ends: up to 2.5 the
loop is stable and centres the cart; by 5.0 it is not.

**A batch at 2.5** (same day, `logs/2026-12-10T11-17-56_balance` and `T11-25-34`, `py/ml/runs/rig_kx25_batch.py`):
10 swing-ups. The first was pushed over by hand (set apart); two later attempts ended at once on a latched encoder
fault, by the operator's account caused at the rig, not by the controller (no swing-up started). The other 9 all
balanced the full 30 s: medians rms θ 0.39°, rms x 15 mm, max |x| 70 mm (43–109 mm), 28 Hz band 0.028 m/s², no
saturated command; one run had 2 single overruns. The simulation's medians at 2.5 (the PC's PID): 0.45°, 18 mm,
80 mm. 9 of 9 does not prove the simulated 98 % (with 0.6's simulated 77 % a 9-of-9 streak has a 9 % chance), but
nothing in it argues against the retune.

## 7. On the rig

None of the learned controllers has moved the cart (the cart-gain trial of section 6 ran the Pi's own PID). A rig
run is a hardware action: the operator's explicit go for that specific run.

1. On the PC: `./ml_sim.sh test` (all PASS).
2. Without the rig: the PC program, then `build/pendctl --mode remote-sim` on the Pi (no GPIO), to see PARAMS, the
   samples and the replies flow, and `ml.json` written.
3. On the rig: the PC program first (`./dagger_remote.sh`, `./ppo_remote.sh` or `./mppi_remote.sh`; it prints the
   PC's time per sample and, for MPPI, the plan time, and refuses PARAMS it was not trained for: loop.ts other than
   2 ms, a_max below 7 m/s², v_max below 0.42 m/s, remote.delay_ticks outside 1–7, with a warning below 4), then on
   the Pi `./swingup.sh --remote` (balance from the hand-over) or `./remote.sh` (hand catches).
   - What moves: the cart, within the Pi's limits (a_max 7 m/s², soft limits ±0.15 m with the braking distance, abort
     at 22°) and the PC's v_max 0.42 m/s taper; up to 30 s per balance (swing-up) or until the operator stops it.
   - How it ends: the Pi's supervisor (abort → brake), the operator's stop key. Ctrl-C on the PC stops the replies, and
     the Pi brakes after `remote.max_miss` held ticks. The motor-power cut stays within reach.
   - What the PC program does when something goes wrong: a non-finite command is sent as 0; a late MPPI plan is
     replaced by the last one shifted; a planner process that dies leaves the LQR feedback (section 4).
   - Watch: the drive's ~28 Hz hum, lost steps (the cart's position at the next switch touch), `r_miss` in the Pi's
     status lines, and for MPPI the plan misses in `ml.json`.
4. Copy the logs to the PC (`py/fetch_runs.py`); the PC's `logs/<time>_remote-pc/ml.json` says which file ran (sha256).

## 8. Files and checks

| file | what |
|---|---|
| `py/ml/env.py` | the simulated remote path (section 2), the test-set presets |
| `py/ml/shield.py` | the output chain (notch, taper, ±7), vectorised and scalar |
| `py/ml/baselines.py` | the PID and the PID with predictor, vectorised (`remote_ctrl.PidController`, `remote_pred` exactly); the retuned cart loop of section 6 |
| `py/ml/features.py`, `py/ml/nn.py`, `py/ml/policy.py` | the policies' features, networks and controller |
| `py/ml/ppo.py`, `py/ml/model.py`, `py/ml/mppi.py`, `py/ml/dagger.py` | the three methods |
| `py/ml/remote.py` | the PC programs' adapter, the parameter checks, MPPI's planner process |
| `py/ml/evaluate.py`, `py/ml/summarize.py` | the comparison of section 6; its survival table, paired tests and medians |
| `py/ml/policies/` | `ppo.json`, `dagger.json` (networks with their normalisers and training meta), `model.json` |
| `py/ml/runs/` | training runs, validation and evaluation logs (`eval_*.json`: every engagement's result) |
| `py/remote_ppo.py`, `py/remote_mppi.py`, `py/remote_dagger.py` | the PC programs (`py/remote_ctrl.py` with its PID replaced) |
| `ppo_remote.sh`, `mppi_remote.sh`, `dagger_remote.sh`, `ml_sim.sh` | launchers (PC only; they refuse to run on the Pi) |
| `py/test_ml.py` | the checks |

`py/test_ml.py` checks: the simulator's delay line and lag (to the tick), its plant against an ODE solver, the shield
against `pid_step`'s chain, the vectorised PIDs against `remote_ctrl.PidController` and the predictor sample for
sample, the network and PPO gradients against finite differences, GAE against its definition, K engagements at once
against one at a time, the parameter refusals and the warning below delay 4, the adapter and the planner process
against the simulation's controllers (also a planner that stops answering, an engagement that ends with a plan in
work, and a planner process that dies), the fixed test and validation sets, the trained files and their PC time, and
each PC program over UDP against a fake Pi (every reply equal to the in-process controller's).

The PC programs need `prm["delay_ticks"]` from `py/remote_ctrl.py` (one line it gained with the predictor work of
12-09); without it they refuse to run.

## 9. Open points

1. **The first rig runs**, each with the operator's go (section 7). Suggested order: the DAgger student (one process;
   the calmest command and the lowest 28 Hz band of the three), then MPPI (watch its plan misses in `ml.json`; its
   learned model is the one thing the simulation cannot judge), PPO last. With each, hand catches first (`./remote.sh`,
   the start nearest upright), then hand-overs (`./swingup.sh --remote`). Compare the rig's rms x, command activity and
   28 Hz band with section 6.
2. **The cart loop retune** (`baselines.RETUNED`) is a change of the rig's config, outside this work. **Done on 2026-12-10: `ctrl.cart_kx` 2.5** after the rig batch of section 6 (the simulation's "rig gains",
   `baselines.RIG_PRM`, stay at 0.6: the baseline of the tables above). With it `make test` fails 3 tests (the noise
   bound, the cascade's at-rest instant, one offset-apply variant; section 6): they need updating (the suite belongs to the rig).
   In the simulation `ctrl.cart_kx` 1.6 in place of 0.6 (kv 1.4 and ki 0.2 unchanged) holds about 20 points
   more of the hand-overs and closes most of the gap to the learned controllers, at 0.40° rms angle in place of 0.33°.
   Under a strong slow disturbance a stiffer loop holds more, up to 2.5 at least (1.2: 61.5 %, 1.6: 81.5 %, 2.0: 91 %,
   2.5: 96 % of the hand-overs), for about 0.03° more angle per step; at the rig's usual disturbance 1.6 to 2.5 hold
   the same (section 6). The C++ unit tests, on the PC and on the rig's Pi alike, fail the noise bound at every gain
   above 0.6 (the configured filter reaches the bound at 2.0) and, at some gains, a single-instant check of the cart's
   limit cycle (1.6, 2.0) and one variant of the offset estimator's tests (1.6), which section 6 traces to the instant
   and the variant, not the gain. On the rig (one swing-up each, section 6) 1.6, 2.0 and 2.5 balanced 30 s and
   centred the cart; 5.0 and above did not. Suggested: 1.6 first, 2.0 if the cart still reaches the soft limit.
   Before it: a review of those three tests (they belong to the rig's suite and are unchanged here), then
   a rig trial with `--set ctrl.cart_kx=1.6` on the launcher. The remote-path simulation covers the
   PC's PIDs; for the Pi's own PID, which reads the same gain, the unit tests' simulations are the evidence (its code
   on the simulated rig, without the slow disturbance).
3. **Not committed yet.** The PC programs also need two pieces of the predictor work of 12-09, uncommitted as well: the
   `delay_ticks` line in `py/remote_ctrl.py` (without it they refuse to run) and `py/predict/` (one check of
   `py/test_ml.py`; skipped without it). They go in with this work or before it. Open: whether `py/ml/runs/` (11 MB:
   logs, the evaluation results, every saved policy) goes into git; the numbers here point into it, and the files
   that run are in `py/ml/policies/`.
4. **The actuation lag** beyond the 0.5 ms compute delay is not pinned down (section 4). With 2 ms more, the learned
   controllers held 96–100 % in the simulation; more than that is untested. More open-loop actuator runs (Stage 0.9)
   would narrow it.
5. **PPO's hard catches** (section 3) are unsolved. Not tried: starting PPO from the DAgger student (imitation first,
   then reinforcement learning), or a reward term on the soft-limit margin with the braking distance, which signals
   before the failure does.
6. **What only the rig can show:** the learned model's gain over the config (section 4), and what the simulation does
   not model (section 2): the drive's 28 Hz mode, lost steps, cable forces. The learned controllers' command moves
   25–75 % more than the retuned PID's (Σ|Δa|/s 19–27 against 15), though less of it at 28 Hz: listen for the hum,
   and check the cart's position at the next switch touch.
7. **A command delay below 4 ticks** is outside training. In the simulation at 1–3 both networks held as at 4, but the
   DAgger student's command was 1.4–3× busier. The programs warn below 4 (section 7); the config's 4 is the trained
   case.
8. **Kept in reserve:** PPO `ppo_c` iteration 60 (`py/ml/runs/ppo_c/last.json`, the calmest PPO, section 3) and DAgger
   iteration 4 (`py/ml/runs/dagger_a/best.json`: the same validation result as iteration 7, 28 Hz band 0.050 against
   0.045 m/s²). Each runs with `--policy FILE` on its launcher.
9. **The upright-offset estimator** (`./offset.sh`, off by default; outside this work, found on the way): in the
   simulated sessions of section 6 it gives a wrong-sign or 2–3× estimate in some sessions at every cart gain, today's
   0.6 included. In `apply` mode such an estimate, once it carries enough weight, becomes the next catch's trim. With a
   stiffer cart loop (2.0) its push detector also cuts more of the data, so it learns more slowly. Worth a look
   (`docs/offset_estimator.md`) before `apply` is used, whatever the gain.
