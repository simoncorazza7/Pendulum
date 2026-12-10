# Swing-up arrival control (simulation + rig-log analysis, 2026-11-30)

Status: simulation and analysis of the logged rig runs, PC only. **Nothing here runs on the Pi yet**, and no Pi code was
changed by this work. (Another session fixed the speed gate in `src/runtime/swingup.cpp` the same day, §5.)
A separate method with its own script: `./arrival_sim.sh`, `py/arrival/`, `py/arrival_study.py`, `py/test_arrival.py`.
`swingup.sh` and the swing-up code are not touched by it.

**Result.**
- **A Python mirror of the swing-up runtime** (`py/arrival/runtime.py`) reproduces the rig's logged runs command for
  command: local and remote, late replies included, 285 000 ticks, no phase mismatch. Closed on a simulated rig
  calibrated to the logs, it is the test bench for everything below.
- **What decided the rig's swing-ups since 11-04** (99 runs, 83 hand-overs):
  - 31 catches were lost within 2 s, and 63 of the 83 hand-overs ran the balance remotely.
  - The remote catches were lost twice as often as the local ones: 43 % against 20 %. The simulation reproduces both.
  - So the biggest single lever is the remote delay: `docs/delay_predictor.md` (run success 52 → 68 % in sessions).
- **The energy-target learner** sets `swingup.e_ref` at the start of each run from the arrival energies of the earlier
  runs. In simulated sessions it adds 9–12 points of run success in every mode (local 67 → 77 %).
  - A fixed retune does not do this: lower fixed targets were worse.
  - It needs no change to the swing-up runtime: the session feeds it from the run's records and sets `e_ref` when the
    next run starts, as the offset estimator does.
- **Predictor and learner together:** a remote run succeeds 80 % of the time, against 52 % as the rig ran in November.
- **The speed gate on the current angle** (another session's finding, reproduced here) separates the rig's quick losses
  far better (AUC 0.74 against 0.56). In closed loop it trades hand-overs for fewer quick losses: −3 to +5 points of run
  success, within the sampling error.
- **Rehearsing the catch ahead as the hand-over gate** is the strongest change in the simulation: run success
  67 → 81 % locally, 52 → 78 % remote, quick losses down to 1–4 %. It is also the least proven.
  - Its model is the simulation's own, so that result is optimistic.
  - On the real hand-overs it separates no better than the current-angle gate (AUC 0.74), and it would have refused 48
    of the 83, 13 of them among the 32 that lasted.
  - Next step: watch mode on the rig (§8).

```
./arrival_sim.sh test        13 checks (the replay checks need logs/)
./arrival_sim.sh replay      the mirror against logged runs, tick for tick                 (needs logs/)
./arrival_sim.sh rigdata     the 99 rig runs since 11-04 through the mirror -> logs/.arrival_rigdata.pkl  (~3 min)
./arrival_sim.sh rigstates   the 83 real hand-over states as catches: local, remote, predictor
./arrival_sim.sh gates       the speed-gate variants scored on the real hand-overs
./arrival_sim.sh modes       forward swing-ups: local, remote plain, remote predictor        (~2 min)
./arrival_sim.sh eref        fixed energy targets against the pivot's friction               (~6 min)
./arrival_sim.sh sessions    the learner and the gates in simulated sessions                 (~25 min)
```

Success, everywhere below: the run handed over **and** balanced ≥ 8 s. In simulation every balance that passes 8 s
goes on to the 30 s `swingup.balance_max`.

## 1. The mirror (`py/arrival/runtime.py`, `py/arrival/replay.py`)

`SwingUp.tick(sample)` is `rt::SwingUpRuntime::tick` line by line: the same estimator and LP2 on the counts, θ_f, the
energy, the KICK/PUMP/BALANCE/BRAKE/DAMP_OUT/STOPPING phases, every abort, the pumping law, the hand-over window and
gate, the Stage 3b balance with the pre-load. The remote balance is mirrored too: the PC's reply from `remote_delay`
ticks earlier, and a late reply holds the previous command. A run's commands follow only from the samples it read. So the
logged samples of a real run, fed through the mirror, must give the logged commands:

| session | mode | runs | ticks | phase mismatches | max \|a − a_log\| (m/s²) | max \|E − E_log\| |
|---|---|---|---|---|---|---|
| 2026-11-04T10-16-08 | local | 7 | 151 981 | 0 | 2.3e-4 | 5.0e-6 |
| 2026-11-09T09-59-20 | remote 4 ticks | 5 | 133 392 | 0 | 2.7e-2 | 5.0e-6 |

- The residuals are the log's rounding: a_cmd is logged to 6 decimals and the energy to 5. Add to that the cart centre,
  which the replay recovers from the logged x, and in the remote session the logged late replies.
- In `2026-11-18T11-28-56` two of eight runs end differently from the log at the end of their balance. Those ends are
  an operator key or a remote-link abort, which the log does not contain.
- **The speed gate in the mirror.**
  - Its default follows the source: since the fix of 2026-11-30 the gate predicts with the current angle (§5).
  - Logs recorded before that replay with θ_f, the gate they were recorded with (`replay.session_config`).
  - `test_arrival.py` checks that the mirror's default matches `swingup.cpp`.

## 2. The rig's swing-ups since Stage 3b (`./arrival_sim.sh rigdata`)

All 99 swing-up runs from 2026-11-04 10:16 (Stage 3b, speed gate `swingup.v_sw` 0.07) to 11-20, through the mirror:

- **Hand-overs.**
  - 83 of 99 runs handed over, after 13.3–15.5 s of pumping. The pumping time fell from 15.5 s (11-04) to 13.3–13.9 s
    (11-18).
  - Of the 16 runs without a hand-over, 10 went over the top with a peak energy of 1.025–1.08 and never passed the gate.
- **At the hand-over.**
  - Energy 1.002–1.009 (median 1.005; 1 = upright) with `e_ref` 0.010, i.e. 0.1–0.8 % below the target 1.010
    (median 0.5 %): what the last swing loses to friction while the pumping fades out.
  - u = θ_f + θ̇/ω₀ had a median of 3.3°: arrivals at the edge of the 5° window, with excess speed.
- **The balances.** 31 were lost within 2 s, 20 ended within 2–8 s, 32 lasted ≥ 8 s (26 the full 30 s).
- **63 of the 83 hand-overs ran the balance remotely** (`./swingup.sh --remote`, 4 ticks). Of those, 27 were lost within
  2 s (43 %), against 4 of the 20 local ones (20 %).
- **How the quick ones are lost.** The cart is near the centre, moving 50–90 mm/s toward the lean side, and the arrival
  has 3–4.5° of u. The PID saturates at 2 m/s² for ~0.2 s and reverses the cart to 250–290 mm/s. Then the soft limit
  with its braking distance ends the run within 0.5 s.

## 3. The simulated rig (`py/arrival/sim.py`)

- **The plant.** The mirror on `pendel.simhw.SimHw` (the C++ SimHw's mirror: RK4, viscous and Coulomb pivot friction,
  the Axis cap, the 0.5 ms compute delay, encoder edges) with the rig's geometry. A draw sets:
  - Coulomb 0.08–0.20 rad/s², b/J 0.04–0.065, ω₀ 4.94–5.00;
  - the start-up calibration's error (sd 0.5 count), the encoder phase, and the starting swing.
- **Noise: a 28 Hz ripple on the counts**, 0.9 count while the cart works hard.
  - It is exogenous: the rig's loop does not grow the mode at est_fc 14 Hz.
  - It was fitted to the rig's high-passed θ̇ estimate: 5.3°/s RMS while pumping and 4.8 in the first second of a
    balance, against 2.9 and 1.8 without it. The simulation then gives 5.4 and 4.9.
- **How it compares with the rig:**
  - Pumping time 13.1–14.8 s against 13.3–15.5 on the rig; energy at the hand-over 1.004–1.006 against 1.005.
  - Run from the 83 real hand-over states in each session's own mode, it loses 4 of 20 local and 28 of 63 remote catches
    within 2 s. The rig lost 4 and 27 (`./arrival_sim.sh rigstates`; docs/delay_predictor.md §3).
  - Case by case it agrees with the rig on 63–80 % of the catches. The logged θ̇ carries the ripple (±15°/s), so the
    states are only known to ±1° of u.

## 4. The energy target and the learner (`py/arrival/arrive.py`)

**What the target does** (`./arrival_sim.sh eref`; local balance, the logged runs' gate, 48 runs per cell):

| Coulomb (rad/s²) | e_ref 0.003: success / E_ho | e_ref 0.006 | e_ref 0.010 (config) | e_ref 0.014 |
|---|---|---|---|---|
| 0.08 | 0 % / – | 75 % / 1.0007 | 85 % / 1.0050 | 17 % / 1.0087 |
| 0.11 | 0 % / – | 88 % / 1.0018 | 75 % / 1.0059 | 33 % / 1.0079 |
| 0.14 | 0 % / – | 15 % / 1.0001 | 100 % / 1.0039 | 69 % / 1.0080 |
| 0.17 | 0 % / – | 46 % / 1.0007 | 85 % / 1.0049 | 69 % / 1.0075 |

- E_ho is the median energy at the hand-over (1 = upright). The arrival follows `e_ref` minus the friction loss of the
  last swing.
- **Too low a target is a cliff.** At 0.003 the pendulum never reaches the window, and 0.006 hands over at 15–88 %
  depending on the pivot. Too high a target (0.014) arrives with too much speed.
- **The config's 0.010 is good on average,** but these rows hold everything but the Coulomb friction fixed. In the
  sessions of §6 every rig is a different mix of friction, ω₀, offset and noise, and there the learner gains 9–12
  points. The pivot also changes from week to week (§2: the pumping time fell by 2 s).

**The learner** (`ArrivalLearner`, `ArrivalTracker`):
- **Measuring an arrival.** The tracker gets the runtime's record every tick (phase, θ_f, θ̇, energy), as the session
  does. While pumping, it takes one measurement per approach to the top: the energy averaged over the last 18 ticks,
  where |θ_f| first drops below `theta_sw`. If the swing turns back before that, it takes the energy at the turning
  point.
  - 18 ticks is one period of the 28 Hz ripple. In simulation this mean has 0.087 % RMS error near the top, against
    0.128 % for the raw estimate and 0.129 % for a least-squares fit to the counts (that fit was tried and dropped).
  - Measurements outside [1 − 0.008, 1 + 0.10] are ignored. Below that band the swing is still being pumped up (it turns
    back more than ~10° short); above it the energy is far past any hand-over.
- **The update.** Each measurement moves `e_ref` by 0.3 × (target − (arrival − 1)), at most 0.002 per arrival, kept in
  [0, 0.025]. The target arrival is +0.3 % of 2ω₀². Each run starts with the `e_ref` learnt so far and holds it.
- **Within the run, or between runs?** In simulation, updating `e_ref` after every approach within a run (81 %) did no
  better than setting it at the start of each run (82 %; fixed 0.010: 67 %; 144 local runs each). That was a prototype
  study whose arrival measurement used the dropped least-squares fit. The between-runs design needs no change to the
  runtime.
- **What a fixed retune would do.** In the same prototype, fixed lower targets were worse than the config's 0.010: 44 %
  at 0.0085 and 35 % at 0.007, against 61 % at 0.010 and 81 % for the learner (108 local runs each).
- The shipped learner's median end value is 0.0107 (§6), close to 0.010. It works by moving each pivot's target the way
  that pivot needs, not by shifting the average.

## 5. The speed gate (`./arrival_sim.sh gates`)

The rig's gate hands over when the cart speed predicted after the catch, |v + (g/ω₀) u|, is below `swingup.v_sw`
(0.07 m/s).
- Until 2026-11-30 it used u = θ_f + θ̇/ω₀. θ_f is about 16 ms old, about 1° at the 55–75°/s of an arrival, which moved
  the prediction ~35 mm/s toward passing.
- Another session found this (docs/stage3_cascade.md) and changed `swingup.cpp` to the current angle the same day
  (uncommitted at the time of writing; not built on the Pi).

On the 83 real hand-overs (all of which passed the old gate), the prediction recomputed three ways:

| gate | u | above 0.07 m/s | of those lost < 2 s | of those lasted ≥ 8 s | AUC, lost < 2 s vs ≥ 8 s |
|---|---|---|---|---|---|
| v (until 11-30) | θ_f + θ̇/ω₀ | 0 | 0 | 0 | 0.56 |
| **v_now (since 11-30)** | θ + θ̇/ω₀ (current angle) | 26 | 19 | 5 | **0.74** |
| v_adv | (θ_f + θ̇/ω₀) e^(ω₀·17 ms) | 13 | 9 | 2 | 0.68 |

The physically consistent version (v_adv advances the filtered pair together) separates less well than v_now. The rig
data decides: v_now.

## 6. Sessions (`./arrival_sim.sh sessions`)

24 simulated rigs × 6 consecutive swing-ups (144 runs per row, seed 101). The learner starts each session at the
config's 0.010.

| balance | e_ref | gate | success | handed over | lost < 2 s | hand-over at (median, s) |
|---|---|---|---|---|---|---|
| local | fixed 0.010 | v | 67 % ± 4 % | 83 % | 15 % | 14.0 |
| local | fixed 0.010 | v_now | 67 % ± 4 % | 78 % | 12 % | 13.9 |
| local | learner | v | 77 % ± 4 % | 85 % | 8 % | 14.0 |
| local | learner | v_now | 76 % ± 4 % | 83 % | 6 % | 14.0 |
| remote 4, plain PC (as the rig ran) | fixed 0.010 | v | 52 % ± 4 % | 83 % | 31 % | 14.0 |
| remote 4, plain PC | fixed 0.010 | v_now | 54 % ± 4 % | 78 % | 24 % | 13.9 |
| remote 4, plain PC | learner | v | 62 % ± 4 % | 85 % | 24 % | 14.0 |
| remote 4, plain PC | learner | v_now | 67 % ± 4 % | 83 % | 15 % | 14.0 |
| remote 4, predictor PC | fixed 0.010 | v | 68 % ± 4 % | 83 % | 15 % | 14.0 |
| remote 4, predictor PC | fixed 0.010 | v_now | 67 % ± 4 % | 78 % | 11 % | 13.9 |
| **remote 4, predictor PC** | **learner** | v | **80 % ± 3 %** | 85 % | 6 % | 14.0 |
| remote 4, predictor PC | learner | v_now | 77 % ± 4 % | 83 % | 6 % | 14.0 |

- **The learner:** +9 to +12 points of success in every mode, mainly through more hand-overs and fewer quick losses.
- **The predictor:** +16 points remotely (52 → 68 %). See docs/delay_predictor.md.
- **The v_now gate:**
  - It hands over in 2–5 points fewer runs and cuts the runs lost within 2 s by 0–9 points.
  - A refused pass comes round again, or the pumping runs out of time, and that eats most of the gain the AUC promises.
  - Net: −3 to +5 points, within the sampling error, except remote plain PC with the learner (+5).

## 7. Rehearsing the catch (`rehearse`, gate "rehearse")

- **What it does.** While the pendulum is in the hand-over window, every 5 ticks, the gate simulates the catch that a
  hand-over now would start. It uses the runtime's own controller on the nominal plant (config `plant.*`): the Stage 3b
  cascade with its limits and the pre-load or, for a remote balance, the PC's controller with its replies N ticks late.
  The rate goes through the runtime's BD+LP2, and the run starts from the angle and rate as the runtime sees them.
- **What passes.** It hands over only if, for 2 s, the cart stays 20 mm inside the soft limits (with the supervisor's
  braking distance) and |θ| stays below 15°.
- **Cost.** About 1000 model ticks per rehearsal: an estimated 0.1 ms in C++ on the Pi, not measured.

The sessions of §6 with this gate (`./arrival_sim.sh sessions --gates rehearse`):

| balance | e_ref | success | handed over | lost < 2 s | (gate v / v_now, §6) |
|---|---|---|---|---|---|
| local | fixed 0.010 | 81 % ± 3 % | 83 % | 2 % | 67 / 67 % |
| local | learner | 88 % ± 3 % | 89 % | 1 % | 77 / 76 % |
| remote 4, plain PC | fixed 0.010 | 78 % ± 3 % | 82 % | 3 % | 52 / 54 % |
| remote 4, plain PC | learner | 85 % ± 3 % | 89 % | 4 % | 62 / 67 % |
| remote 4, predictor PC | fixed 0.010 | 83 % ± 3 % | 85 % | 2 % | 68 / 67 % |
| remote 4, predictor PC | learner | 87 % ± 3 % | 89 % | 2 % | 80 / 77 % |

**Why this is optimistic.** The rehearsal's plant and controller are the simulation's, less the noise and the pivot
draws. In the simulation it predicts its own world. On the rig's 83 real hand-overs (the session's mode, the logged state):
- it would have refused 48, of them 26 of the 31 quick losses but also 13 of the 32 that lasted ≥ 8 s;
- of the 35 it passes, 5 were lost within 2 s and 19 lasted;
- AUC 0.74, the same as the current-angle speed gate.

What the rig would gain depends on how often a refused pass comes round to a better one. The logs cannot show that,
and the simulation is the optimistic case.

**Earlier result, superseded.** A first prototype fed the rehearsal a least-squares-smoothed state and learnt within the
run. There it lost 5–8 points against the learner alone. The version here starts from the state the controller itself
gets, and gains 7–26 points over gate v. The smoothed start predicted a catch that the noisy controller then did not perform.

## 8. Bringing it to the rig (not done; each rig run needs the operator's go)

In order of evidence and risk:

- **The learner in the Pi session.** It sits where the offset estimator sits (`rt::Session`, `docs/offset_estimator.md`
  §6). The session already reads every `SwingRecord` (phase, θ_f, θ̇, energy).
  - It would feed a `core::ArrivalLearner` (a port of `ArrivalLearner` and `ArrivalTracker`, golden-tested against the
    Python) and set `SwingUpConfig.e_ref` when it creates the next run.
  - Config keys would be `arrival.mode` (off / watch / apply, default off) and `arrival.target`, `arrival.gain`, …;
    logs would get `meta.json` entries and per-run lines.
  - No change to `swingup.cpp`.
- **The procedure.**
  1. Watch: the learner logs what it would set, `e_ref` stays as configured. Compare its arrival measurements with
     `py/swingup_report.py`.
  2. Apply, with the swing-ups of one session.
  3. Remote: `./swingup.sh --remote` with `py/remote_pred.py` on the PC.
- **What to look for.** Arrivals near +0.3 % (`energy` at the hand-over ~1.003), fewer runs coming round over the top,
  fewer quick losses.
- **The rehearsal gate, in watch mode first.** In `SwingUpRuntime` the rehearsal runs in the window and only logs its
  verdict (`rehearse_ok`, the smallest room), with the gate unchanged.
  - One session then shows, on the rig, how its verdicts match the catches.
  - Applying it means changing the hand-over condition in `swingup.cpp`. That is a separate change, to make after the
    watch data.

## 9. Files

- `py/arrival/runtime.py`: the mirror of `rt::SwingUpRuntime` (local and remote) with the gate variants.
- `py/arrival/replay.py`: log loading, the replay, per-run summaries.
- `py/arrival/sim.py`: the simulated rig (SimHw, the rig's geometry, the ripple model).
- `py/arrival/arrive.py`: `ArrivalLearner`, `ArrivalTracker`, `rehearse` (the rehearsal gate, §7).
- `py/arrival/mc.py`: plant draws, sessions, the process pool.
- `py/arrival_study.py`: replay, rigdata, rigstates, gates, modes, eref, sessions.
- `py/test_arrival.py`: the checks.
- `arrival_sim.sh`: the launcher.
