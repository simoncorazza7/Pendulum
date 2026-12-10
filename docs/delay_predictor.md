# Remote delay compensation: a state predictor on the PC (simulation + PC program, 2026-11-30)

Status: built and tested on the PC (simulation, linear analysis, and the PC program end to end over loopback against a
fake Pi). **Not run on the rig** (written on 2026-11-30, while the rig Pi was down; the rig has had a Pi again since 2026-12-03; each rig run needs the operator's go). The Pi side is unchanged:
no new protocol, no new Pi code. A separate method with its own scripts: `py/remote_pred.py` (the PC program),
`./predict_sim.sh` (studies and checks), `py/predict/`. `py/remote_ctrl.py` (the plain PC program) keeps working as
before; its only change is one line that passes the Pi's `delay_ticks` to the controller object.

**Result.**
- On the remote path the Pi applies the PC's reply N ticks after the sample it came from (`remote.delay_ticks`, 4 by
  default). The PC knows the N replies still in flight, so it can propagate the sample through the small-angle model to
  the tick its new reply will act and run the unchanged cascade PID on that predicted state.
- **Linear margins at N = 4:** phase margin 37.3° → 43.6° (local loop: 45.9°), upper gain margin 2.97 → 5.21, peak
  sensitivity 1.82 → 1.52. At N = 7: 30.9° → 41.9°.
- **The 83 real swing-up hand-overs of 11-04 … 11-20** (63 of them remote at N = 4):
  - On the rig, 27 of the 63 remote catches were lost within 2 s (43 %), against 4 of the 20 local ones (20 %).
  - The simulation reproduces both counts: 28 of 63 remote, 4 of 20 local.
  - With the predictor, the simulated remote losses drop from 28 to 8, and the catches kept for 30 s rise from 35 to 55.
- **What it costs:**
  - 20–35 µs more PC time per sample.
  - In quiet balance with the 11-02 pivot friction, 0.02° (0.13 count) more RMS angle.
  - The Pi's shadow check (`|PC − local|`) now shows the predictor's correction instead of 0.
  - The PC must use the same `plant.w0` and `plant.bJ` as the Pi.

```
./predict_sim.sh test        26 checks (incl. the PC program over UDP against a fake Pi)
./predict_sim.sh margins     loop margins (Gate B conventions)
./predict_sim.sh handovers   the 29 rig hand-overs of py/cascade_pi_study.py, delays 0/4/6/7      (~6 min)
./predict_sim.sh draws       the 300 rig.TEST draws at forced delays, late replies               (~4 min)
./predict_sim.sh sweep       survival against the delay
./predict_sim.sh noise       quiet balance: RMS angle and command
./arrival_sim.sh rigstates   the 83 real hand-over states, plain vs predictor (needs logs/, docs/arrival_control.md)
```

## 1. The method (`py/predict/predictor.py`)

At sample k the PC has the Pi's θ, ω (the Pi's BD+LP2 estimate), x and v. Its reply is applied in tick k + N. The
commands applied in ticks k … k+N−1 are its own replies to samples k−N … k−1, which it already sent. So:

    z(k+N) = Φ^N z(k) + Σ_{j=1..N} Φ^(j−1) Γ a(k−j),        z = (θ, θ̇, x, ẋ)

Here Φ and Γ are the exact zero-order-hold discretisation over one tick of

    θ̈ = ω₀² θ − (b/J) θ̇ − (ω₀²/g) a,        ẍ = a.

The controller is `pendel.control.cascade_step`, unchanged (gains, limits, the Stage 3b cart loop), on ẑ(k+N). Its
integrators integrate the predicted error. With a linear plant and an exact model, that makes the delayed loop
*identical* to the delay-free loop (checked to 5e-15, §5).

- **Not modelled.** These are small or unknowable:
  - Coulomb friction: 0.168 rad/s² changes θ̇ by 1.3 mrad/s over 8 ms.
  - The actuator's 0.5 ms compute delay: the same in local and remote mode.
  - The estimator's own lag: ω is used as the rate of its tick.
  - A late reply, which the Pi replaces by the previous command. The PC cannot see it; the next sample's x and v show it.
- **Where the gain comes from.** The predicted rate contains the effect of the commands in flight on θ̇
  (Δθ̇ = −(ω₀²/g)·a·Ts per tick). The Pi's estimate only sees that effect 16 ms later, through the LP2. Dropping those
  terms (pure free-motion extrapolation) leaves the phase margin at 37.6°, i.e. no gain. Extending the horizon beyond N
  to cover the estimator's lag adds < 1° and raises the 28 Hz gain; not used.
- **Epochs.** At a new engagement the commands in flight are zeros: the Pi applies 0 until the first controller sample's
  reply is due, and replies to non-controller samples are 0. A swing-up hand-over is the same.
- **Standard library only**, like `py/remote_ctrl.py`: the PC needs no packages.

## 2. Linear margins (`./predict_sim.sh margins`)

Gate B's conventions:
- exact ZOH, Ts 2 ms, 0.5 ms compute delay, BD+LP2 at 14 Hz;
- the config's gains (wc 2ω₀, ζ 0.7, p 0.5ω₀);
- plant 4.97 / 0.054;
- the loop of `pendel.linear` with the prediction taps added, `py/predict/linear.py`.

The delay margin is the extra delay beyond the modelled one. C28 is the command per encoder count of a 28 Hz wobble
through the whole controller: that is what the drive-side mode sees (`docs/stage1_demo.md`).

| loop | phase margin | delay margin (ms) | gain margin [lo, hi] | peak sensitivity | C28 (m/s² per count) | RMS a, quantisation (m/s²) |
|---|---|---|---|---|---|---|
| local (N = 0) | 45.9° | 42.7 | [0.25, 5.02] | 1.47 | 0.813 | 0.130 |
| remote N = 2, plain | 41.6° | 38.7 | [0.25, 3.69] | 1.62 | 0.813 | 0.130 |
| remote N = 2, predictor | 44.7° | 40.5 | [0.25, 4.97] | 1.49 | 0.796 | 0.127 |
| remote N = 4, plain | 37.3° | 34.7 | [0.25, 2.97] | 1.82 | 0.813 | 0.129 |
| **remote N = 4, predictor** | **43.6°** | **38.6** | **[0.25, 5.21]** | **1.52** | 0.803 | 0.126 |
| remote N = 6, plain | 33.0° | 30.7 | [0.26, 2.49] | 2.07 | 0.813 | 0.128 |
| remote N = 6, predictor | 42.4° | 36.8 | [0.25, 5.67] | 1.55 | 0.842 | 0.127 |
| remote N = 7, plain | 30.9° | 28.7 | [0.26, 2.31] | 2.22 | 0.813 | 0.127 |
| remote N = 7, predictor | 41.9° | 36.0 | [0.25, 6.01] | 1.56 | 0.876 | 0.128 |
| remote N = 10, plain | 24.4° | 22.7 | [0.27, 1.87] | 2.82 | 0.813 | 0.126 |
| remote N = 10, predictor | 40.4° | 33.7 | [0.25, 7.74] | 1.60 | 1.025 | 0.133 |

- **The 28 Hz mode.** The controller's gain there changes by −1 % (N = 4) to +8 % (N = 7). The *total* loop gain at
  28 Hz rises (0.025 → 0.13 at N = 4), but that is the controller's internal command-to-command path through the
  predictor, which never passes the plant. It is a FIR feedback of gain ≤ 0.13 per 4 ticks, so it does not destabilise
  anything. C28 is the number that matters for the mode, and it is unchanged.
- **Model mismatch.** If the predictor's model is off by ω₀ ±3 % or b/J 0.03 … 0.08, the N = 4 phase margin stays at
  43.2–43.9° (N = 7: 41.3–42.5°). If instead the true plant is off by the same amounts, the predictor still holds
  43.3–43.7° where the plain loop has 37.0–37.5°.
- **A larger delay costs little with the predictor.** N = 7 with the predictor (41.9°, gain margin 6.0) beats N = 4
  without it (37.3°, 2.97). On a network whose round trips exceed 8 ms (`docs/remote.md`: p99.9 up to 13.7 ms on
  10.128.110.x), a larger `remote.delay_ticks` with the predictor trades late replies for margin. Choosing N is the
  operator's decision (`docs/remote.md`, "Choosing the delay").

## 3. Closed loop (simulation)

All in `neuro.rig`'s closed loop: the 11-02 plant with Coulomb friction, the 2400-count encoder, BD+LP2 at 14 Hz,
the Stage 3b cascade, a_max 2 / v_max 0.3, soft limits with the braking distance, the constant delay. Late replies
hold the previous command for 1–3 ticks. `py/predict/vec.py` vectorises the controllers and is checked against the
scalar code to rounding.

### The 29 rig hand-overs (`./predict_sim.sh handovers`; integrator pre-loaded, 30 s each)

| reference offset (counts) | local | N = 4 plain | N = 4 predictor | N = 6 plain | N = 6 predictor | N = 7 plain | N = 7 predictor |
|---|---|---|---|---|---|---|---|
| 0 | 22/29 | 16/29 | **23/29** | 12/29 | 23/29 | 10/29 | 24/29 |
| +1.3 | 23/29 | 20/29 | **23/29** | 19/29 | 24/29 | 16/29 | 23/29 |
| +2.5 | 3/29 | 3/29 | 4/29 | 1/29 | 7/29 | 1/29 | 5/29 |

- Late replies at 0.5/s (each holding the previous command for 1–3 ticks) change at most one case per cell.
- At 2.5 counts every loop fails: there the offset decides, not the delay (`docs/offset_estimator.md`).

### The 83 real hand-overs of 11-04 … 11-20 (`./arrival_sim.sh rigstates`)

These are the states (θ, θ̇ as the runtime saw them, x, v) of every swing-up hand-over since Stage 3b, each run as a
30 s catch in the mode its session actually used: 20 local, 63 remote at N = 4.

| catch | reference offset | lost < 2 s, local | lost < 2 s, remote | kept 30 s, remote |
|---|---|---|---|---|
| rig (what happened) | – | 4 of 20 | 27 of 63 | 19 of 63 |
| sim, as on the rig (plain PC) | 0 | 4 of 20 | 28 of 63 | 35 of 63 |
| sim, remote with the predictor | 0 | 4 of 20 | **8 of 63** | **55 of 63** |
| sim, as on the rig (plain PC) | +1 count | 6 of 20 | 34 of 63 | 28 of 63 |
| sim, remote with the predictor | +1 count | 6 of 20 | 15 of 63 | 48 of 63 |

- The simulation reproduces the rig's *rate* of quick losses in both modes.
- Case by case it agrees with the rig on 63–80 % of the catches. The logged θ̇ carries the 28 Hz ripple (±15°/s), so
  the starting states are only known to about ±1° of θ + θ̇/ω₀.
- On the rig, remote catches were lost within 2 s twice as often as local ones. In the simulation the delay is the only
  difference between the two modes, and it reproduces that ratio.

### Forward swing-ups (`./arrival_sim.sh modes`; docs/arrival_control.md §3)

Pumping and catch, 64 runs per row, the rig's plant family and noise, the logged runs' speed gate. 53 of 64 handed over
in each row:

| balance | lost < 2 s after the hand-over | balanced ≥ 8 s |
|---|---|---|
| local | 21 % | 79 % |
| remote 4 ticks, plain PC | 30 % | 70 % |
| remote 4 ticks, predictor PC | **9 %** | **91 %** |

In sessions of consecutive runs (docs/arrival_control.md §6), the predictor raises remote run success from 52 % to 68 %.
With the energy-target learner it reaches 80 %.

### Where it does not matter

- **rig.TEST draws** (300 first catches, offsets to ±2 counts): at N = 4–7 the predictor is level with the plain loop
  or up to 4 points better (N = 6 with late replies: 79 → 83 %), against a sampling error of ±2.3 points. Those losses
  are start states that no controller catches at these limits (`docs/neuro_sim.md` §6).
- **Survival against N up to 14 ticks** (`sweep`): flat within the sampling error for both, on the same draws.

### Quiet balance (`./predict_sim.sh noise`)

| Coulomb (rad/s²) | delay N | RMS angle plain / predictor (°) | RMS command plain / predictor (m/s²) |
|---|---|---|---|
| 0.168 (11-02 pivot) | 4 | 0.152 / 0.171 | 0.285 / 0.260 |
| 0.168 | 7 | 0.165 / 0.174 | 0.239 / 0.241 |
| 0 | 4 | 0.062 / 0.060 | 0.296 / 0.292 |
| 0 | 7 | 0.074 / 0.067 | 0.306 / 0.288 |

- 150 runs per row, 40 s, statistics over the last 30 s; standard error ≤ 0.002°.
- With the pivot's Coulomb friction the predictor's stick-slip limit cycle is 0.02° (0.13 count) larger at N = 4.
- Without Coulomb friction it is the same or smaller.
- The rig balanced at 0.10° RMS locally and remotely (`docs/remote.md`).

## 4. The PC program (`py/remote_pred.py`)

```
python py/remote_pred.py --host pendel.local           instead of   python py/remote_ctrl.py --host pendel.local
```

- **It is `py/remote_ctrl.py` with the controller swapped.** It imports that program and replaces its `PidController`
  by the predictive controller (same three methods). The packets, the protocol version, the logs and the priority
  handling are all `remote_ctrl.py`'s.
- **The horizon** is the Pi's `remote.delay_ticks`, from the Pi's PARAMS. `remote_ctrl.py` now passes it to the
  controller as `prm["delay_ticks"]`, one added line; the plain PID ignores it.
- **The model** is `plant.w0` and `plant.bJ`, read from `config/pendctl.conf` next to the program. `--conf`, `--w0` and
  `--bj` override them, and the program prints what it uses at start. They must match the Pi's (pass them if the Pi
  ran with other `--set plant.*`). A few percent of error moves the margins by tenths of a degree (§2).
- **The Pi needs nothing new.** `./remote.sh` and `./swingup.sh --remote` work with either PC program.
- **What changes in the Pi's reports.** The Pi's shadow PID runs on the raw samples, so `|PC − local|` (status lines,
  `remote.csv`, `meta.json` `remote_*`) now shows the predictor's correction. It is no longer the 0 that proved the
  plain chain. In simulated remote swing-ups it is a median 0.07 m/s² in quiet balance (p99 0.12) and up to 0.5 m/s²
  in the first second of a catch (p99 0.38).
- **Cost:** 37 µs per sample at N = 4 and 53 µs at N = 7, measured on this PC while 12 simulation processes ran
  (plain: 19 µs). The budget is the 2 ms tick; the plain program's measured worst case was 0.99 ms.

## 5. Checks (`./predict_sim.sh test`, 26)

- **The model and the predictor:**
  - `expm` against scipy;
  - Φ, Γ against `pendel.linear`'s ZOH and against a fine RK4;
  - the prediction against stepping the model through the pending commands (N 0–10);
  - reset at a new engagement.
- **The controller:**
  - with N = 0 it is exactly `cascade_step`;
  - **with N > 0, on a linear plant, it issues exactly the delay-free loop's commands, and its state is the delay-free
    state N ticks later** (N 1–10, integrators and cart loop included, 5e-15);
  - the control case (no predictor) does differ, so that test can fail.
- **The linear loop:**
  - the plain loop equals `pendel.linear.margins` (Gate B), with and without 7 ticks of delay;
  - the state-space loop with the prediction taps reproduces an explicit tick-by-tick simulation (plant delays 0/4/7,
    predictor 0/4/7);
  - the 28 Hz controller gain equals `py/fc_study.py`'s;
  - with an exact rate as input, the predictor loop's poles are the delay-free loop's.
- **The vectorised studies:**
  - `VecCascade` equals `cascade_step` (saturation, taper, clamps, i_delay);
  - `VecPolicy(predict)` equals the scalar predictor;
  - in `neuro.rig.run` the plain `VecPolicy` reproduces `rig.PidPolicy` run for run.
- **The PC program, end to end:** `remote_ctrl.py` and `remote_pred.py` run as subprocesses against a fake Pi on
  loopback (lock-step, N = 4 and 7).
  - Every reply equals the in-process controller on the same samples (difference 0).
  - The epoch is reset with i0, and replies are 0 before the engage.
  - The two programs really answer differently.
  - `remote_pred.py` reads `plant.*` from the config.

## 6. On the rig (each run needs the operator's go)

1. **No motion:** `build/pendctl --mode remote-sim` on the Pi (docs/remote.md, procedure step 1), with
   `python py/remote_pred.py` on the PC. Check that the link holds, the PC processing time in the PC's summary, 0
   missed ticks, and that `|PC − local|` stays small and bounded.
2. **Hand catches:** `./remote.sh` with `py/remote_pred.py`. Compare RMS θ, saturation and the quiet-balance limit
   cycle with a plain session on the same day.
3. **Swing-ups:** `./swingup.sh --remote` with `py/remote_pred.py`. This is where the simulation expects the gain:
   catches lost within 2 s should drop from ~40 % toward ~15 %.

## 7. Files

- `py/predict/predictor.py`: the model, the predictor and the predictive controller (standard library only).
- `py/predict/vec.py`: vectorised controllers for the studies.
- `py/predict/linear.py`: loop margins with the prediction taps.
- `py/predict_study.py`: margins, handovers, draws, sweep, noise.
- `py/remote_pred.py`: the PC program.
- `py/test_predict.py`: the checks.
- `predict_sim.sh`: the launcher.
- `py/remote_ctrl.py`: one line added (`prm["delay_ticks"] = f[2]`).
