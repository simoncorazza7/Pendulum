# Evolved recurrent neurocontrollers in simulation (Pasemann 1998, ENS³)

Status 2026-11-19: simulation only, started on request. 2026-12-05: a PC program runs the candidate
network as the remote balance controller after a swing-up (section 8; tested in simulation and against `remote-sim`,
first rig runs the same day: 2 of 2 held 30 s). It is a separate method with its own
script: `py/neuro/`, `py/neuro_check.py`, `py/neuro_evolve.py`, `py/test_neuro.py`, `./neuro_sim.sh`. It changes nothing
in `py/pendel`, the Pi runtime, `demo.sh`, `remote.sh` or `swingup.sh`. Nothing here talks to the Pi.

## How to run (PC)

```
./neuro_sim.sh test                          # 16 checks, incl. rig model = pendel.plant / pid_step / BdLp2 exactly
./neuro_sim.sh check --png docs/img/neuro_benchmark.png
./neuro_sim.sh evolve bench --inputs 4 --gens 1000           # a new run writes logs/<time>_neuro-.../best.json
./neuro_sim.sh evolve rig --rig-inputs 4 --gens 600 --seed 1
./neuro_sim.sh rig py/neuro/nets/rig4_budget_seeded.json --baseline
.venv/Scripts/python py/neuro_check.py replay py/neuro/nets/rig4_budget_seeded.json logs/<time>_balance
```

## 1. The paper reproduces, but only with one reading of its simulator

The weights were decoded from the PDF's text layer with its character spacing honoured. The plain text runs numbers
together, so, for example, w¹'s "15.1 19.97" can otherwise be read as "15.11 9.97". Each network was then run on
the paper's 40 × 40 grid of start states for 120 s.
Simulated with the network's new output applied in the same step and **semi-implicit Euler**, all nine networks
balance 94–97 % of the 1444 squares inside the limits, and they behave as the paper describes. w¹ centres in 4 s.
w⁴'s cart keeps oscillating with a large, constant amplitude. w⁵ settles after 43 s (the paper: under 60 s). w⁸
keeps the pole oscillating.

| net | semi-implicit, output at once | explicit Euler | output one step late |
|---|---|---|---|
| w¹–w³ (4 inputs) | 95–97 % | 95–97 % | 95–97 % |
| w⁴, w⁵, w⁶ (x, θ only) | 96–97 % | 0–1 % | 0 % |
| w⁷, w⁸, w⁹ (x, θ only, s-class) | 94–96 % | 8–49 % | 7–25 % |

![grids](img/neuro_benchmark.png)

The 2-input networks only work because the integrator adds no energy. Their recurrent "velocity estimate" gives
very little damping: w⁴'s self-loop adds about 5 ms of lead, and its pole oscillation takes about 15 s to die out,
as in the paper's figure 6b. Explicit Euler, the formula the explainer doc gives in its section 2, or a single step
of delay is enough to make them fall. Expect the same margin problem on the rig, which has 8 ms of delay.
ENS³ exploits the same thing on the benchmark: within 40 generations it found a 1-neuron, 3-synapse network
(angle plus an inhibitory self-loop) that balances 97 % of the grid.

## 2. The rig model

`py/neuro/rig.py` mirrors `pendel.plant` (pendulum, Axis cap, quantised encoder), `pid_step`'s saturation with the
v_max taper, the Pi's BD+LP2 velocity estimator at 14 Hz, the supervisor's soft limit with braking distance, the
22° abort and a constant command delay. The test checks each of these against the originals exactly.
Validation, with the rig's own controller (`rig.PidPolicy` = `cascade_step` with the config gains), over 200 runs of 20 s:

| controller | training draws | test draws (ref ±2 counts, w0 ±3 %, friction ranges, delay 4–7) |
|---|---|---|
| PID + cart loop (Stage 3b) | 91 % survive, end ~9 mm | 78 % survive, end ~11 mm |
| angle-only PID (Stage 1) | 1 % (drifts into the soft limit by ~2 s) | 0 % |

This matches `py/cascade_study.py` and the rig's history (Stage 1 drifted; the cart loop fixed it).

## 3. Evolution results

The networks start empty, as in the paper. The winning network of every run of 2026-11-19 is kept in `py/neuro/nets/`;
its README lists them. The full run logs stayed in the git-ignored `logs/`.

**Benchmark: ENS³ finds the paper's answers again.** With 4 inputs, after 1000 generations the best network is one
output neuron, w = (0.13, 8.55, 11.90, 15.01, 2.22). That has w¹'s structure and signs and close to its gains (w¹: 10.11,
15.1, 19.97, 2.99), and it balances 1388 grid squares (w¹: 1390). With 2 inputs, after 3000 generations the best network
is w⁴'s architecture, (θ: 23.52, x: 0.34, self-loop −0.58), which balances 1398 squares (w⁴: 1396).

**Rig model.** Each network is scored on 300 fresh runs of 30 s drawn from `rig.TEST`: unseen plants (w0 ±3 %,
b/J 0.03–0.08, Coulomb 0.10–0.25), reference errors to ±2 counts and delays of 4–7 ticks. The runs come from seed 7,
not from the set the winners were picked on.

| controller | survived 30 s | median end abs x | mean abs a | command changes |
|---|---|---|---|---|
| rig PID + cart loop (Stage 3b, `cascade_step`) | 81 % | 6 mm | 0.18 m/s² | 4.9 /s |
| evolved, 4 inputs (x, θ, v, Pi's ω), seeds 1–3 | 85 % each | 14–17 mm | 0.29–0.35 m/s² | 8.0–10.4 /s |
| evolved, 3 inputs (x, θ, v; ω by recurrence), best seed | 52 % | 20 mm | 0.80 m/s² | 7.3 /s |
| evolved, 3 inputs, the other two seeds | 4 %, 1 % | – | – | – |

With the Pi's velocity estimate available, all three seeds converged on the same single neuron with no recurrence,
w = (bias ≈ 0, x 1.0–1.3, θ ≈ 9, v ≈ 2, ω ≈ 1.2). In physical units that is full-state feedback,
a ≈ 88 θ + 12 ω + 17.5 x + 12.5 v. Compare the PID's 63 θ + 6.5 ω, and its cart loop's 2.6 x + 6.4 v plus an integral.
Its strong cart terms replace the integral: a reference error δ parks the cart at about 5 δ (26 mm for 2 counts)
instead of 24 δ for the P cart loop. It survives slightly more runs than the PID, at about 1.7× the control effort and
twice the command changes. Without ω, evolution has to build a velocity estimate from 100 Hz quantised angles. One seed
in three found a usable 2-neuron recurrent network, and it is far weaker.

## 4. Replay of logged rig runs (open loop)

`./neuro_sim.sh` → `py/neuro_check.py replay NET.json logs/<run>`. The network sees the logged x, θ, v and ω of every
balancing stretch and its command is compared with the one the PID sent. This checks that the network behaves sensibly
on real sensor data. It cannot show closed-loop behaviour, because the logged trajectories were the PID's.

| network | session | stretches | corr with PID | rms command: PID / net | at its limit |
|---|---|---|---|---|---|
| 4 inputs (seed 1) | 2026-11-04T10-16-08 (swing-up, Stage 3b) | 3 × 30 s | 0.29–0.40 | 0.34–0.38 / 0.75–0.77 m/s² | ≤ 0.4 % |
| 4 inputs (seed 1) | 2026-11-03T14-32-03 (remote, Stage 3) | 48 s, 5 s, 60 s | 0.35–0.58 | 0.33–0.68 / 0.99–1.21 m/s² | ≤ 5 % |
| 3 inputs (seed 2) | 2026-11-03T14-32-03 | same | −0.01–0.23 | 0.33–0.68 / 1.57–1.72 m/s² | 23–39 % |

The 4-input network is plausible on real data: bounded, rarely saturated, about as smooth per update as the PID, and
2–3 times as aggressive (mostly its cart terms reacting to the ±100 mm the PID let the cart wander). The 3-input
recurrent network is not: its output is unrelated to the PID's and pinned at its limit a quarter of the time. Its
recurrent velocity estimate does not survive real quantisation and vibration. That is the same thin margin as section 1.

## 5. Re-evolution at the PID's effort

The first 4-input winner bought its survival with 1.7× the PID's effort. Three more runs (`--budget --delay 4
--delay-max 7 --stall-rate 0.5`) made the PID's own effort free (mean |a| 0.18 m/s², 4.9 command changes per s) and
anything above it expensive. They also trained with the remote path's delay range and late replies: the Pi holds the
last command for 1–3 ticks, 0.5 times per second. One run started from the first winner, two from empty networks.
They were tested on fresh draws: 300 runs of 30 s, `rig.TEST`, seed 7. With 0.5 late replies per second, no number moves
by more than 1 point or 2 mm.

| controller | survived 30 s | median end abs x | mean abs a | command changes |
|---|---|---|---|---|
| rig PID + cart loop (Stage 3b) | 81 % | 6 mm | 0.18 m/s² | 4.9 /s |
| first 4-input winner (no budget) | 85 % | 13 mm | 0.31 m/s² | 9.0 /s |
| budget, started from it | 85 % | 29–31 mm | 0.18 m/s² | 4.5 /s |
| budget, from scratch, seed 2 | 83 % | 16 mm | 0.16 m/s² | 3.7 /s |
| budget, from scratch, seed 3 | 81 % | 15–16 mm | 0.15 m/s² | 3.8 /s |

At the PID's effort, evolution finds the PID again. All three winners are one neuron with almost no recurrence; the
seeded one keeps a −0.21 self-loop. In physical units they are a ≈ 43–64 θ + 5.5 ω + 6–9 x + 7–8 v. Compare the PID's
63 θ + 6.5 ω, and its cart loop's 2.6 x + 6.4 v plus an integral. On the same draws they survive as often as the PID,
0–4 points more. With no integral, a reference error parks the cart 15–31 mm from centre instead of 6 mm.

Replayed on the logged rig runs, the seeded winner now acts like the PID. On the three 30 s balances of
2026-11-04T10-16-08 its commands correlate 0.67–0.72 with the PID's (first winner: 0.29–0.40), at the same rms
(0.35–0.39 against 0.34–0.38 m/s²). It changes slightly less per update and is almost never at its limit (0.1 %).
On the 2026-11-03 remote session the correlation is 0.48–0.73.

## 6. Headroom: would more computing on the PC help?

`py/headroom_study.py` takes every start the PID or the network loses on the same 300 test draws and asks whether any
controller could catch it within the rig's limits. Linear programs decide feasibility over 4 s, ending at rest, with the
command delay respected. Two versions:
- relaxed: no margin, the full 22°, and Coulomb friction chosen in the controller's favour. A "no" here is final.
- robust: 1 cm of slack beyond the rig's 1 cm margin, staying within 18°.
An oracle MPC (true state and plant, re-planning every 40 ms) then tries each start in the nonlinear model.
The oracle holds all 40 sampled starts that both controllers keep, and the 7 slow drifts that only the PID loses.

| the 45 starts both controllers lose | starts |
|---|---|
| no acceleration profile catches them (2 m/s², 0.3 m/s, ±0.15 m with braking distance, 8–14 ms delay) | 22 |
| catchable only with zero slack: the cart runs at v_max and grazes the braking boundary | 20 |
| catchable with 1 cm of slack | 3 (the oracle MPC holds 1) |

The failures sort by the divergent lean at engage, ξ₀ = θ₀ + θ̇₀/ω₀. Below 4° both controllers keep 98–100 %; at
4–6° about half; at 6–8° none. After a catch the cart moves at about v₀ + (g/ω₀) ξ₀. That is the swing-up gate's
predicted speed, and for 6–8° it is 0.21–0.28 m/s, inside the v_max taper. The best of PID, network and oracle keeps
256 of 300 (85 %); the network alone keeps 254. **At today's limits, more computing buys at most about 1 point.**

The binding constraints are the limits themselves. Here are the same 45 starts at the config's own priors for after
Stage 0.9:

| a_max | v_max | catchable with 1 cm slack | catchable at all |
|---|---|---|---|
| 2.0 m/s² (balance mode now) | 0.3 m/s (now) | 3 | 23 |
| 2.0 m/s² | 0.5 m/s | 13 | 27 |
| 3.0 m/s² | 0.3 m/s | 21 | 28 |
| 3.0 m/s² (`ctrl.a_max` prior) | 0.5 m/s (`ctrl.v_max` prior) | 28 | 38 |

At 3 m/s² and 0.5 m/s, 28 of the 45 become robustly catchable: up to about 94 % on these draws, against 86 % for the
best possible controller at today's limits. Stage 0.9 has to show whether the motor gets there without losing steps,
without growing the 28 Hz mode and without blowing the 1 A VMOT fuse. The PID would then be retuned, or the network
re-evolved, for the new limits.

## 7. Where this stands

- Steps 1–4 of the explainer's section 8 are done in simulation, now also at the PID's effort and the remote path's
  timing.
- Result: on this rig, with the Pi's velocity estimate, evolution converges on the tuned PID + cart loop without its
  integral. It does not beat it: survival is equal within noise and centring is worse. Pasemann's recurrent, angle-only
  design is fragile here (sections 3–4).
- Headroom (section 6): the remaining failures come from the actuator limits, not the controller. Even an oracle MPC
  adds about 1 point. Raising a_max and v_max after Stage 0.9 is the lever (about +9 points), not computing power.
- A rig run would therefore demonstrate an evolved controller, not improve balancing. The candidate is
  `py/neuro/nets/rig4_budget_seeded.json`, the closest to the PID on replay. It would need its own PC program and
  launcher script beside `remote.sh` (not `swingup.sh`), a test against `pendctl --mode remote-sim`, and an explicit
  go for each run. Built on 2026-12-05: section 8.

## 8. The network on the rig's remote path (2026-12-05)

`py/remote_neuro.py` (launcher `./neuro_remote.sh`, checks `./neuro_remote.sh test` = `py/test_remote_neuro.py`, 9
checks) is `py/remote_ctrl.py` with the PID replaced, the way `py/remote_pred.py` does it: same protocol (version 4),
packets, priority handling and logs, plus `neuro.json` in the PC's log folder (which network, its sha256, the
take-overs). The Pi side is unchanged: `./swingup.sh --remote` or `./remote.sh`; all safety stays on the Pi.
The network runs exactly as in the rig model: inputs x/0.15 m, θ/12°, v/0.3 m/s, ω/12° (the Pi's θ with the trim and
its BD+LP2 ω, from the SAMPLE packet), one update every 5 ticks with the command held in between, a = 2 m/s² · u, then
the v_max taper. It is plain Python (no numpy): check 1 matches `NetController` on every kept network to 1e-15, check 2
reproduces `rig.run`'s own closed-loop result. The program refuses to run if the Pi's ts, a_max or v_max differ from
the model's.

**The network alone cannot take a swing-up hand-over.** It was evolved on catches within 3.5° and 0.4 rad/s
(`rig.TEST`); the hand-over gate passes up to |θ| 10° at about 1 rad/s. In the swing-up mirror (`py/arrival`, coast on,
config values, remote delay 4 ticks, Pi gate on θ_f) it overshoots to about 3.5°, accelerates the cart to v_max, where
the taper leaves it no authority, and runs into the soft limit within 0.7 s: **1 of 63** hand-overs held (80 rigs,
Coulomb 0.10–0.20, ripple 0.9 count, c_bottom error σ 0.5 count).

**So the PID catches and the network balances** (`--catch pid`, the default). Every engagement starts with
`remote_ctrl`'s own PID (the Pi's PARAMS and its integrator pre-load i0). The network takes over, with fresh
activities, once the state is inside what it was evolved on: at least 1 s engaged and, for the last 0.5 s, |θ| < 1.5°,
|ω| < 0.3 rad/s, |v| < 0.05 m/s. From then on only the network commands until the engagement ends. `--catch none`
gives the network from the first sample (hand catches only).

| balance by (swing-up mirror, 80 rigs, delay 4 ticks) | handed over | held to balance_max (30 s) | soft limit in balance |
|---|---|---|---|
| PID (`remote_ctrl.py`) | 63 | 47 | 16 |
| `remote_neuro.py --catch pid` | 63 | 47 | 16 |
| `remote_neuro.py --catch none` | 63 | 1 | 62 |

With `--catch pid` the network took over in all 47 runs the PID had caught, 1.6 s after the hand-over (median), and
held every one of them to the end (max |x| under the network: median 74 mm). The 16 failures are the PID's own catches
through the 4-tick delay, before any take-over; they are the same with the plain PC program, and the local PID loses
fewer (24 of 40 against 19 of 40 on another draw). The mirror run is a scratch script over the untracked `py/arrival`.

End to end against `build/pendctl --mode remote-sim` on the Pi (simulated pendulum, no GPIO, 1° taps every 5 s,
40 s): the PC's Wi-Fi gave 9–36 ms round trips and both programs aborted on missing commands, as the remote path
requires the wired link (`docs/remote.md`). Run on the Pi itself over 127.0.0.1 (a copy outside the repo, logs to
`~/simlogs`, since the Pi's `logs/` belongs to root after the sudo runs): 0 missed, worst round trip 1.2 ms, PC
processing p99 0.27 ms. The network took over after 1.0 s and finished the 40 s; after the first second max |x|
123 mm, rms θ 0.58°, mean |a| 0.27 m/s². The plain PID in the same run aborted at 31.5 s (θ_abort after a tap took
the cart to v_max; max |x| 466 mm on remote-sim's 20 m track). That is one run each, not a ranking.

**First rig runs, 2026-12-05** (`logs/2026-12-05T19-14-03_balance`, `./swingup.sh --remote`, PC program run from another PC with its own Python; its PC-side log stayed there). Two swing-ups, both handed over at θ −9.1° / −9.2° and **both balanced the full 30 s** (`balance_max`), then the normal energy removal. The Pi's `remote.csv` shows the PC's command equal to its shadow PID for the first 1.11 s / 1.29 s (the catch) and different after: the network took over there and balanced the remaining ~29 s each time. Under the network, against the two local-PID coast-on runs of `logs/2026-12-05T18-24-02_balance` after their first 2 s:

| | rms θ | mean θ | max \|x\| | rms x | mean \|a\| | cart sway period |
|---|---|---|---|---|---|---|
| network (2 runs) | 0.68° / 0.56° | +0.02° / −0.04° | 131 / 115 mm | 71 / 62 mm | 0.20 / 0.18 m/s² | 5.8 s |
| local PID (2 runs) | 0.41° / 0.37° | +0.07° / −0.17° | 98 / 125 mm | 49 / 60 mm | 0.24 / 0.25 m/s² | 9–14 s |

So the network balances on the rig as the simulation said it would: the PID's balance without its integral, with less effort, a looser angle and a faster, wider cart sway (closest approach to the soft limit 19 mm). Two runs, so this is a demonstration, not a ranking.

On the rig: wired PC, `./neuro_remote.sh` first, then `./swingup.sh --remote` on the Pi (the operator's go). The
Pi's status lines show |PC − local| > 0 once the network has taken over: its shadow PID no longer matches, by design.


### 8.1 At the Stage 0.9 limits (2026-12-08)

`logs/2026-12-08T14-00-57_balance` (Pi `071c893`: a_max 7, v_max 0.42, the 28 Hz notch on the Pi's PID; PC
`py/remote_neuro.py` without a notch; PC at 10.128.110.46, round trip p99.9 1.2 ms, no late replies). Both swing-ups
handed over and the network balanced, then **both ended at the +x soft limit, after 14.5 s and 4.0 s**. The cart swayed
as on 12-05 (period 5.1 s, ±110 mm), but about +30 mm off-centre (−79…+139 mm, against −131…+119 on 12-05). No 28 Hz
oscillation (20–35 Hz band ≤ 0.17 m/s² rms per 1 s), no saturation.

- **Cause: the upright reference.** Mean angle while balancing: −1.26 counts (network, 14:00) and −0.97 / −1.04 counts
  (the PID, 13:32), against −0.00 / −0.23 on 12-05. The PID's cart integral leans against such an offset; the network
  has no integral and parks its sway off-centre instead. Next run: `--set encoder.trim=-0.15` on the Pi (−1.15 minus
  the −1.0-count offset), or `./offset.sh watch --swingup --remote` to measure it first.
- **Output scale (`--net-a-max`, default 2.0 as evolved).** Rig model, 300 draws of `rig.TEST` at the remote delays,
  20 s, speed input v / 0.3 m/s and taper at 0.3 or 0.42: 2.0 / 3.0 / 4.5 / 7.0 m/s² · u held 254 / 258 / 261 / 211.
  No gain up to 4.5 (within sampling noise), clearly worse at 7. Raising the speed-input scaling to 0.42 alone dropped
  162 → 109 of 200. So the network keeps 2.0 and 0.3; its PID catch uses the Pi's 7 / 0.42.
- **Notch (`--notch`, default 28.2 Hz, 0 = off).** The Pi's notch acts only on its own PID, so `remote_neuro.py` now
  applies it to its PID catch (then equal to the Pi's shadow again) and to the network's command each tick, before the
  taper. Checks in `py/test_remote_neuro.py` (16): 28 Hz band of the command 0.220 → 0.007 m/s², balance band
  unchanged. Not run in a closed loop with the network yet (the rig model updates the network at 100 Hz only).

**Second session, `logs/2026-12-08T14-16-56_balance` (PC: `remote_neuro.py` at `51b3c67`, notch on): 4 of 4 swing-ups
handed over and balanced the full 30 s.** The PC's PID catch now equals the Pi's shadow PID 4 ticks earlier exactly
(at 14:00, without the notch on the PC, they differed by up to 0.38 m/s²).

| Run | Hand-over | x after 2 s (mean) | Sway period | Max \|v\| | Mean angle | θ rms | 28 Hz band max |
|---|---|---|---|---|---|---|---|
| 1 | 16.5 s | −137…+121 mm (+0) | 5.6 s | 180 mm/s | +0.31 counts | 0.56° | 0.075 m/s² |
| 2 | 26.7 s | −74…+107 (+6) | 6.7 s | 122 | +0.17 | 0.37° | 0.085 |
| 3 | 24.1 s | −72…+95 (+7) | 6.4 s | 131 | +0.18 | 0.34° | 0.078 |
| 4 | 15.2 s | −74…+100 (+31) | 6.6 s | 107 | −1.02 | 0.30° | 0.093 |

- **The trim was not applied.** The command line read `--set encoder.trim-=0.15°` (a typo); `config_used.conf` still
  has −1.15. `Config::setFromAssignment` stores any key and nothing reports keys never read (`Config::unusedKeys()`
  exists but has no caller), so the override was silently ignored.
- Without it the offset of this program start was +0.2 counts in runs 1–3: the −1.26 of 14:00 belonged to that
  start's c_bottom fit, and −0.15 would have pushed these runs about 1.2 counts the other way. Run 4 drifted to
  −1.0 within the same start, and its sway centre moved to +31 mm, as at 14:00. **The offset moves between program
  starts and even between runs**, so a fixed trim is not the cure; a per-run estimate (`./offset.sh watch` to measure,
  an integral-like correction for the network) would be.

## 9. Re-evolved at the Stage 0.9 limits: the network catches the swing-up itself (2026-12-10)

Simulation and PC tests only; not run on the rig. Asked for by the maintainer on 2026-12-10: make the network use the
new acceleration and speed limits. A separate method beside §8 (nothing in `py/neuro/rig.py`, `net.py`, `ens3.py`,
`py/remote_neuro.py` or `./neuro_remote.sh` changed): `py/neuro/stage09.py`, `py/neuro09_evolve.py`,
`py/neuro09_eval.py`, `py/remote_neuro09.py`, `./neuro09_remote.sh`, checks `py/test_neuro09.py` (18,
`./neuro09_remote.sh test`). The kept network is `py/neuro/nets/stage09_4in.json`.

**Why the §8 network could not just be scaled up.** It was evolved at 2 m/s², 0.3 m/s and 1 m/s² brakes, and on catches
within 3.5° and 0.4 rad/s; on the rig a PID catches every engagement and the network takes over later. In the
remote-path simulation of `docs/ml_controllers.md` §2 (`py/ml/env.py`: a_max 7, v_max 0.42 through the Pi PID's own
notch-and-taper chain, brakes 7 m/s², swing-up hand-overs as the gate passes them, a wandering upright offset, the slow
disturbance, late replies, delays 4–7) it holds **0 of 128** validation hand-overs on its own (34 of 64 catches). Its
weights rescaled to a = 7 u and v / 0.42 m/s (`stage09.from_rig4`, the same small-signal command) hold 43 of 128.

**The method.** ENS³ as in §3, on `py/ml/env.py` instead of `py/neuro/rig.py`:
- inputs x / 0.15 m, θ / 12°, v / 0.42 m/s, ω / 12° (the SAMPLE packet), optionally a 5th: the clipped integral of x;
  an update every sample (500 Hz) or every 5; command 7 m/s² · u through `ml/shield.py`; from the first sample of the
  engagement, hand-overs included (no PID catch);
- each generation: fresh engagements from `ml.env.TRAIN` (70 % hand-overs), every network on the same engagements with
  the same random streams (common random numbers, `stage09.TiledRng`), 10 s each; fitness = the paper's performance
  (§2, per second) − 0.005 per neuron − 0.001 per synapse − 0.5 per m/s² of mean |a| above 0.25 − 0.005 per m/s² per s
  of command change above 16 (0.25 and 16: the retuned PID's effort);
- the pick: the saved elite that holds most of the validation sets (`ml.env` seeds 3001 / 3002, 20 s), ties by rms x.
  The test sets (seeds 1001 / 1002) and the stress tests of `docs/ml_controllers.md` §6 only score the pick, paired
  engagement for engagement with the controllers evaluated there (`py/neuro09_eval.py` reproduces `ml.evaluate`'s draws,
  chunks and random streams exactly).

**Runs** (`logs/2026-12-10T11-39-33_neuro09-*`, `…T13-32-5[9]_neuro09-*` and `…T13-33-00_…`; git-ignored):
- Round 1, 50 networks × 16 engagements, from the rescaled §8 network: 4 inputs at 500 Hz, 5 inputs at 500 Hz and at
  100 Hz. All three hold 128 of 128 validation hand-overs within ~250 generations. From empty networks (5 inputs) nothing
  survived a hand-over in 375 generations: the start from the §8 network is what works. Stopped at ~gen 300 (the laptop
  ran on battery and throttled; the fitness had been flat since ~175).
- Round 2, 32 engagements a generation, 400 generations, from round 1's best: 4 inputs; 4 inputs with 30 % of the catches
  from the "hard corner" (`Draw.hc_hard`: falling fast with the cart already on the side it must run to); 5 inputs with
  the hard corner. On 256 + 128 validation engagements every pick holds 380–381 of 384, the PID at today's config 377:
  a plateau, not a further gain. The pick is the hard-corner run's elite of gen 350.
- **The cart integral is never used.** Every 5-input network evolved its weight to ~0 (one at 0.09); they handle the upright
  offset with a stiff cart term instead (below). The kept network has 4 inputs.
- Round 1's four candidates were also run on the test sets before round 2 (`py/ml/runs/eval_neuro09_2026-12-10T13-32-19.json`),
  so those sets were seen once before the pick; the pick itself used validation only.

**The kept network** (`stage09_4in.json`): one output neuron, no hidden units, no recurrence,
u = tanh(0.016 + 0.335 x/0.15 + 1.803 θ/12° + 0.840 v/0.42 + 0.273 ω/12°), a = 7 u. Linearised:

| a (m/s²) = | θ | ω | x | v | constant |
|---|---|---|---|---|---|
| this network | 60.3 | 9.1 | 15.7 | 14.0 | 0.11 |
| PID at today's config (Kp, Kd; cart_kx 2.5, cart_kv 1.4 through Kp/g) | 62.8 | 6.5 | 16.0 | 9.0 | (+ integrals) |
| §8 network (a = 2 u) | 64 | 5.4 | 6.3 | 6.6 | |

Evolution arrived at the PID's angle gain and at the cart stiffness of cart_kx 2.5 (set on the rig the same day,
`docs/ml_controllers.md` §6; the network never saw that config), with about 50 % more damping on both the cart and the
pendulum, and no integral. The constant 0.11 m/s² would park the cart ~7 mm off centre at zero offset.

**Results** (`py/ml/runs/eval_neuro09_2026-12-10T15-52-33.json`; 30 s; survival, and in brackets held / lost against
the PID at today's config, `remote_ctrl.py` with cart_kx 2.5, on the same engagements):

| | test hand-overs (500) | test catches (300) | lag +2 ms HO / CA | delay 7 HO / CA | disturbance HO / CA | plant ±5 % HO / CA |
|---|---|---|---|---|---|---|
| PID, rig gains of 12-08 (cart_kx 0.6) | 77.0 % | 90.3 % | 77.5 / 82 | 73.0 / 90 | 11.5 / 17 | 72.0 / 88 |
| PID, today's config (cart_kx 2.5) | 98.0 % | 100 % | 98.0 / 98 | 99.5 / 98 | 93.5 / 98 | 96.0 / 100 |
| PID + predictor, cart_kx 1.6 | 99.2 % | 100 % | 100 / 97 | 99.5 / 98 | 81.5 / 85 | 99.0 / 100 |
| MPPI / DAgger | 100 % | 100 % | 100 / 98 | 100 / 98 | 99.5 / 98, 97 | 100 / 100 |
| **this network** | **100 %** (+10 / −0) | **99.3 %** (+0 / −2) | **100 / 98** (+4 / −0, +0 / −0) | **100 / 98** (+1 / −0, +0 / −0) | **99.0 / 96** (+11 / −0, +0 / −2) | **100 / 98** (+8 / −0, +0 / −2) |

| test hand-overs, medians over the held | rms θ | rms x | max \|x\| | mean \|a\| | Σ\|Δa\| / s | 28 Hz band |
|---|---|---|---|---|---|---|
| PID, today's config | 0.46° | 18 mm | 84 mm | 0.27 m/s² | 17.1 | 0.118 m/s² |
| this network | 0.46° | 20 mm | 60 mm | 0.28 m/s² | 18.2 | 0.093 m/s² |
| DAgger | 0.50° | 13 mm | 46 mm | 0.22 m/s² | 20.0 | 0.045 m/s² |

So at the Stage 0.9 limits the network takes the swing-up hand-over by itself (the §8 network: 0 %), and against the
rig's own PID with today's cart gain it holds every hand-over the PID holds plus 10 of 500 (+4 to +11 per stress test),
at the same angle and effort, with a smaller largest excursion and a lower 28 Hz band. It loses 2 catches the PID
holds in three of the five conditions (2 of 100–300; not significant, the same few "hard corner" starts every time).
It matches MPPI and DAgger on hand-overs; they keep the cart nearer the middle (13–15 mm rms) and their 28 Hz band is
half of it. The remaining weakness is the same as the PID's: no integral, so a large upright offset parks the cart off
centre (the 12-08 14:00 runs of §8.1). At rest (θ = 0, a = 0) an offset δ parks the cart at x = (60.3 / 15.7) δ,
10 mm per count, against 64 / 6.3, 27 mm per count, for the §8 network (its 1.26 counts at 12-08 14:00 predict the
+30 mm off-centre sway seen there; this network would park ~13 mm).

**On the rig** (not run; each run needs the operator's go): wired PC, `./neuro09_remote.sh` first (it refuses a Pi
whose loop.ts, a_max, v_max or delay_ticks differ from what it was evolved for), then `./swingup.sh --remote` on the
Pi. The network commands from the first sample of each engagement; there is no PID catch, so the Pi's shadow PID
(|PC − local|) differs from the first tick. PC time per sample 32 µs (median). It depends on the uncommitted
`py/ml/` package (`env.py`, `shield.py`, `remote.py`; `docs/ml_controllers.md`): commit it with or before this.

### 9.1 First rig session, 2026-12-10 (`logs/2026-12-10T16-13-58_balance`)

`./swingup.sh --remote` on the Pi (binary `071c893`, config with cart_kx 2.5 for its shadow PID), `py/remote_neuro09.py`
at `34928bc` on the wired lab PC (10.128.110.46; its PC-side log stayed there). **5 of 5 swing-ups handed over and held
the full 30 s** (`balance_max`), hand-overs at 8.9–9.4°. Link: 218 936 replies, 0 late, 0 missed ticks, round trip p99.9
1.6 ms. Replaying the logged samples through `stage09_4in.json` reproduces all 75 005 engaged replies in `remote.csv` to
1e-5 m/s² (float32), and they differ from the Pi's shadow PID from the first sample: the network caught every hand-over
itself.

Per run, after the first 2 s (medians in the last rows; the PID batch at cart_kx 2.5 of the same morning,
`logs/2026-12-10T11-17-56_balance` and `T11-25-34`, without the run pushed over by hand; the §8 network after a PID
catch, `logs/2026-12-08T14-16-56_balance`):

| | rms θ | mean θ | rms x | max \|x\| | max \|x\| first 2 s | mean \|a\| | Σ\|Δa\| / s | 28 Hz band | sway |
|---|---|---|---|---|---|---|---|---|---|
| run 1 | 0.27° | −0.57 counts | 8 mm | 16 mm | 61 mm | 0.20 m/s² | 25.4 | 0.092 m/s² | 3.1 s |
| run 2 | 0.28° | −0.64 | 8 | 17 | 77 | 0.22 | 23.7 | 0.096 | 3.1 |
| run 3 | 0.32° | −0.53 | 10 | 18 | 29 | 0.25 | 22.3 | 0.098 | 3.1 |
| run 4 | 0.34° | −0.48 | 10 | 19 | 29 | 0.26 | 21.1 | 0.096 | 2.8 |
| run 5 (five disturbances) | 1.00° | −1.29 | 28 | 138 | 42 | 0.39 | 25.5 | 0.101 | – |
| **this network, median of 5** | **0.32°** | −0.57 | **10 mm** | **18 mm** | 42 mm | 0.25 | 23.7 | 0.096 | 3.1 s |
| PID, cart_kx 2.5, median of 9 | 0.40° | −0.80 | 15 mm | 43 mm | 69 mm | 0.20 | 16.6 | 0.076 | 3.1 s |
| §8 network after a PID catch, median of 4 | 0.35° | +0.18 | 45 mm | 104 mm | 119 mm | 0.17 | 37.3 | 0.068 | 7.0 s |

- It balances tighter than the rig's PID at today's cart gain: two thirds of its rms x and four fifths of its rms angle, a largest
  excursion of 16–19 mm against 26–54 mm, and a smaller catch. The simulation had it level with the PID (§9: 20 against
  18 mm); on the rig both are quieter than the simulated disturbance makes them, the network more so.
- The price is a busier command: Σ|Δa| 24 against 17 m/s² per s and a 28 Hz band about 25 % above the PID's (still
  below the 0.11 of the simulation, no saturation). Worth watching if the drive hums.
- Run 5: from a quiet balance the angle jumped to 4–6° five times (3, 7, 10, 13, 17 s; |ω| up to 0.6 rad/s; cause not
  logged, the shape of a tap). Each was caught within ~1 s with the cart back in the middle; the largest took it to
  138 mm, 12 mm inside the soft limit, at up to 0.43 m/s (the v_max taper). After 19 s the run was as quiet as runs 1–4.
- Upright offset: −0.5…−0.6 counts in runs 1–4; the cart's mean sat within 2 mm of centre, as the §9 park estimate says
  (10 mm per count, minus the network's 7 mm bias).
