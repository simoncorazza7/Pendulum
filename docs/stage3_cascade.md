# Stage 3: cascaded PID (outer cart loop), 2026-11-03

Asked for by Simon after the first remote swing-up (2026-11-03): with angle-only control the cart keeps whatever
speed it has when the balance starts, so a catch lasts until the soft limit. Brief §4, Stage 3: "An outer cart
position/velocity loop sets the angle reference, for sustained balancing within the finite track."

## The law

```
a_d       = -cart_kx x - cart_kv v                       (the cart acceleration the outer loop wants)
theta_ref = theta_ref_trim + clamp(a_d / g, +-cart_theta_max)
a         = PID(theta - theta_ref)                       (the Stage 1 balance PID, unchanged)
```

- **Why a lean.** Holding the pendulum at a lean θ takes a cart acceleration gθ (θ̈ = 0 in the model). The angle loop
  drives θ to θ_ref, so at frequencies well below its own bandwidth the cart obeys x'' ≈ a_d: a mass on a spring and
  damper with ω_x = √cart_kx, ζ_x = cart_kv / (2ω_x).
- **Why slow.** To accelerate toward −x the cart must first step toward +x, to lean the pendulum the other way (the
  non-minimum-phase zero at ω₀ ≈ 5 rad/s). The outer loop has to stay far below that and below the angle loop's
  crossover (~10 rad/s).
- **Code.** `core::cartThetaRef` / `core::cascadeStep` (`src/core/pid.*`) and the mirror `control.cart_theta_ref` /
  `cascade_step` (`py/pendel/control.py`), golden-tested (`tests/golden/cascade_*.csv`). With cart_kx = cart_kv = 0 it
  is exactly the angle-only `pidStep` (`cascade_off_is_exactly_the_angle_pid`). Hand catches (`rt::BalanceRuntime`), the
  swing-up's BALANCE phase and the remote PC (`py/remote_ctrl.py`; the gains travel in PARAMS, protocol version 3) all
  use it. Config: `ctrl.cart_kx`, `ctrl.cart_kv`, `ctrl.cart_theta_max_deg`.

## Choosing the gains (`py/cascade_study.py`)

Simulated with the 11-02 plant (catch-study model: estimator, quantisation, actuator, soft limits with the braking
distance), 30 s per case. Cases: 7 real swing-up hand-overs (10-02-18, 15-32-17; cart up to ±55 mm moving up to
253 mm/s), 3 hand releases (v0 ±90 mm/s, x 30 mm), a ±1-count reference error, and the 6-tick remote delay.

| outer loop (ω_x rad/s, ζ_x, lean clamp) | kept 30 s | worst max \|x\| | worst RMS θ |
|---|---|---|---|
| angle only (Stage 1) | 0/13 | — | — |
| **0.5, 1.0, ±4° (default)** | **12/13** | 114 mm | **0.15°** |
| 0.7, 0.7, ±4° | 12/13 | 111 mm | 0.16° |
| 0.7, 1.0, ±4° | 11/13 | 126 mm | 0.19° |
| 0.85, 1.0, ±4° | 10/13 | 131 mm | 0.31° |
| 1.0–2.0, 1.0 | ≤ 5/13 | | sways 1.5–3° |
| 0.7, 1.4, ±4° | 7/13 | 119 mm | 0.55° |

- **Default: ω_x 0.5 rad/s, ζ_x 1 → cart_kx 0.25 1/s², cart_kv 1.0 1/s, clamp ±4°.** Critically damped: the cart
  returns to the centre in ~8 s without overshoot. The velocity term does most of the work: it bleeds off the
  hand-over speed. The clamp never binds in normal balancing (θ_ref = 0.6° at 0.1 m/s).
- **The one loss** is hand-over 15-32-17 #6: −41 mm at −253 mm/s, close to v_max; the soft limit comes in 0.2 s
  whatever the controller does. Remedy (not built): hand over only below a cart speed, else come round again.
- **Reference offset.** A proportional outer loop parks the cart at x ≈ g·δ / cart_kx off-centre for a reference
  error δ: ~0.10 m per count at kx 0.25 (the simulated pivot's stiction band moved it to 70 mm). With the trim within
  ±0.5 count that is ≤ 50 mm. An outer integral would remove it; not added (slower, less margin).

## Tests (PC 94/94)

- `cascade_golden_matches_python`: C++ = Python on 9000 samples (rig gains, a clamping case, off).
- `session_cascade_holds_the_cart_on_the_track`: the 1-count reference error that drives the angle-only session into
  the soft limit (`session_full_flow_two_catches_recentre_quit`, now explicitly angle-only) balances 20 s, parked at
  70 mm, at rest.
- The swing-up tests (local, session, remote) now balance the full 30 s (`balance_max`) instead of 1.5 s.
- `remote_*`: the fake PC runs `cascadeStep` on x, v; every BALANCE tick bit-identical to the shadow controller.

## On the rig (first runs need Simon's go)

1. `./demo.sh` (hand catches): after the release the cart should slow down and come back toward the centre over
   ~5–10 s instead of drifting into the soft limit. Runs now end by Enter or `sup.max_run_time` (60 s).
2. `./swingup.sh` and `./swingup.sh --remote`: balances should reach `swingup.balance_max` (30 s) unless the hand-over
   is already at the speed limit.
3. To compare with Stage 1: `--set ctrl.cart_kx=0 --set ctrl.cart_kv=0`.
4. Watch for a slow sway (0.1–0.3 Hz) that grows: that would be the outer loop too fast for the real rig; halve
   cart_kx and cart_kv.

## Stage 3b: cart integral and hand-over gate (2026-11-04)

**What the rig showed** (Stage 3, P loop; sessions 08-58-08 … 09-36-34): 16 of 17 balances ended at the **+x** soft
limit, including ones handed over moving toward −x. The angle loop tracked θ_ref within ~0.3 counts, but the cart
barely accelerated while the measured pendulum leaned 2–3 counts: the reference error was **+1.2 … +1.4 counts**
(`stage1_report.py balance`; +0.08 the day before). A P outer loop parks at g·δ/kx ≈ 0.13 m, i.e. at the soft limit.
Separately, hand-overs with the cart near v_max ended within 0.2–0.5 s.

**Integral.** a_d = −kx·x − kv·v − ki·∫x dt, gains from (s² + 2ζωs + ω²)(s + p). Anti-windup: ∫x only integrates while
θ_ref is inside its clamp, and |ki·∫x|/g ≤ `cart_i_max` (2°; 1.3 counts needs 0.2°). Reset at each catch, on the Pi
and the PC alike (`PidState.x_int`). `py/cascade_pi_study.py`, the 29 rig hand-overs of 11-03/04, sim offset 1.3 counts:

| outer loop | kept 30 s | losses |
|---|---|---|
| P, kx 0.25, kv 1.0 (Stage 3) | 2/29 | 0.2–11 s |
| **PI, ω 0.5, ζ 0.8, p 0.2: kx 0.41, kv 1.0, ki 0.05 (default)** | **20/29** | all within 1.2 s (the catch kick) |
| PI, ω 0.5, ζ 1.0, p 0.15 / 0.25 | 18/29 | ≤ 1.4 s |
| PI, ω 0.6, ζ 1.0, p 0.2 | 14/29 | ≤ 1.6 s |

At a 2.5-count error every design keeps only 5–10/29: the integral (time constant ~5 s) is too slow to catch up
before the P part has run the cart out. Keep the trim within ~1.5 counts.

**Gate.** The catch changes the cart speed by about L_eq·ω₀·u = (g/ω₀)·u (34 mm/s per degree of u = θ + θ̇/ω₀). Hand
over only if the predicted speed after the catch |v + (g/ω₀)(θ + θ̇/ω₀)| < `swingup.v_sw` = 0.07 m/s; otherwise the
pendulum comes round again. On the rig (29 hand-overs): every balance ≥ 8 s had |v_pred| ≤ 62 mm/s; every one above
90 mm/s ended within 2 s, even where the simulation held it. The prediction sweeps during the approach, so the gate
takes the first tick in the angle window where it is inside (`swingup_speed_gate_picks_a_slow_hand_over`). Until
2026-11-30 the gate used θ_f, the low-pass filtered angle; since then it uses the current angle θ (see "Rig sessions
2026-11-04 (from 10:35) to 11-20" for why).

**Tests (PC 95/95).** Cascade golden regenerated with the integral (x_int compared too); the angle-only momentum test
now sets the cart gains to 0 explicitly and reproduces the pre-Stage-3 numbers exactly (+13.9 / +45.8 mm/s); the
1-count session now returns the cart to 2 mm of the centre in 20 s (P loop: parked at 70 mm). Remote protocol
version 4 (PARAMS + cart_ki, cart_i_max).

## Rig sessions (2026-11-04)

**Stage 3, P outer loop** (commit `7853407`):
- Hand catches `logs/2026-11-04T08-58-08_balance` and `09-09-03`: all 5 runs ended at the +x soft limit, at +139 mm,
  after 4.7–8.7 s.
- Swing-up, local `09-15-27`: balances 0.2–18.5 s. Remote `09-20-36`: 0.2–1.9 s.
- The causes (the reference error and the hand-over speed) are analysed under "Stage 3b" above.

**Stage 3b, local swing-up `logs/2026-11-04T10-16-08_balance`:**
- 6 of 7 runs handed over. Balances: **30, 30 and 30 s** (`swingup.balance_max`), 3.9, 3.5 and 0.7 s.
- The gate refused run 5 (predicted speed 106 mm/s). The pendulum came round again, and the run ended at the soft
  limit while pumping.
- **Open:**
  - The cart wanders ±90–136 mm while balancing (soft limits ±0.15 m).
  - The gate ignores the cart position: run 2 was accepted at x = +68 mm.
  - Stage 3b has not been tried in hand catches (`./demo.sh`). Remote mode: see the next section.

## Rig sessions 2026-11-04 (from 10:35) to 11-20

Written up on 2026-11-30 from the run folders recovered from the failed Pi's card (`pi_failures.md`); until then
no note mentioned them. **TODO (handover):** what these sessions were for (tuning, demonstrations, a lab
course?), and which PC and network the remote runs used from 11-06 on.

All ran the Stage 3b defaults unchanged: every session's `config_used.conf` equals the config of commit `fad2469`
(11-04) or, on 11-20, `94de94c`, and every remote session used the same PC parameter set (`remote_params_id`).
Almost all are swing-ups with the controller on the PC (`./swingup.sh --remote`). Per-session numbers:
`run_index.md`; per-run hand-over states: `py/swingup_report.py <run>`.

| Day | Sessions | Mode | Runs | Handed over | Balanced 30 s | 2–30 s | Under 2 s | Other ends |
|---|---|---|---|---|---|---|---|---|
| 11-04 from 10:35 | 3 | remote, wired PC | 6 | 4 | 3 | 1 (27 s) | 0 | 2× soft limit while pumping |
| 11-05 | 1 | remote, wired PC | 1 | 0 | | | | stopped after 40 s of pumping |
| 11-06 | 3 | remote, other network | 15 | 12 | 2 | 3 | 7 | 2× remote link, 3× soft limit while pumping |
| 11-09 | 9 | remote, other network | 27 | 26 | 10 | 2 | 14 | 1× soft limit while pumping |
| 11-18 | 15 | remote, other network | 28 | 22 | 4 | 12 | 6 | 4× encoder fault, 1× stop, 1× soft limit while pumping |
| 11-18 | 5 | local | 7 | 6 | 1 | 3 | 2 | 2× fell (θ > 22°) |
| 11-20 | 1 | local | 1 | 1 | 0 | 1 | 0 | |
| **Total** | **37** | | **85** | **71** | **20** | **22** | **29** | |

Sessions (`logs/2026-…_balance`): **11-04** 10-35-46, 13-51-05, 13-58-44; **11-05** 09-42-07; **11-06** 13-22-55, 13-46-07, 14-07-26; **11-09** 09-27-51, 09-39-13, 09-42-25, 09-48-56, 09-59-20, 10-19-08, 10-21-16, 14-57-34, 15-03-43; **11-18** 11-28-56, 11-31-52, 11-47-59, 11-49-26, 11-52-02, 11-56-41, 12-01-17, 12-03-25, 12-04-16, 12-52-02, 12-56-57, 13-00-50, 13-03-39, 13-15-38, 14-07-52, 14-10-58, 14-14-29, 14-37-39, 15-38-55, 15-43-34; **11-20** 10-04-04.

Five of the 37 sessions ended without a run (quit before the first swing-up, or no PC).
`2026-11-20T14-04-42_balance` (the first offset-estimator watch session, 8 runs) is in `offset_estimator.md`.

**Remote Stage 3b on the wired lab network works as well as local.** On 11-04 from 10:35 (PC at 192.168.0.103,
`10-35-46`, `13-51-05`, `13-58-44`) all 4 hand-overs balanced 27–30 s. The link: round trip p99.9 1.9–2.4 ms,
1–4 late replies per session.

**The link was much worse from the other network.** From 11-06 the PC was at 10.128.110.25, later .46, not on the
192.168.0.x lab network.
- From .25 (11-06, the first two sessions of 11-09): round trip p50 0.9 ms, p99.9 6.5–13.7 ms, max 28 ms, against
  the 8 ms of `remote.delay_ticks` = 4. 50–1671 late replies per session, up to 96 held ticks. Two balances ended
  with "remote link" (5 held ticks in a row) after 16 and 24 s (`11-06T13-46-07`, runs 7 and 9).
- From .46 (later on 11-09, and 11-18): p99.9 1.6–6.3 ms (one session 11 ms), max 4–16 ms, 0–107 late replies.
  No link aborts.
- Before remote runs on an unfamiliar network, measure it first (`remote.md`, "Choosing the delay").

**The speed gate lets through hand-overs it was meant to refuse.** Recomputed from the logged state at the hand-over
tick (θ, θ̇ and v in `data.csv`), the predicted speed after the catch |v + (g/ω₀)(θ + θ̇/ω₀)| exceeded `swingup.v_sw`
(70 mm/s) in 26 of 83 hand-overs (10-16-08 to 14-04-42). 19 of those 26 ended within 2 s, and only 3 balanced 30 s.

| Predicted speed (current θ) | Hand-overs | Balanced 30 s | Ended within 2 s |
|---|---|---|---|
| under 35 mm/s | 36 | 13 | 8 |
| 35–70 mm/s | 21 | 10 | 4 |
| over 70 mm/s | 26 | 3 | 19 |

- Why they passed: the gate evaluates the angle after the estimator's low-pass filter (`theta_f` in
  `src/runtime/swingup.cpp`, about 16 ms behind), not the current angle. At the hand-over the pendulum turns at
  55–75 °/s, so the filtered angle is about 1° behind, which moves the prediction by about 35 mm/s, always toward
  passing. With the angle 16 ms earlier the recomputed values fall to at most 79 mm/s; the filter is not a pure
  delay, so this does not reproduce the gate exactly.
- The typical failure: the pendulum arrives from θ ≈ −9° turning at +65 °/s while the cart moves at −60 to −90 mm/s.
  The catch reverses the cart to +300 mm/s (v_max) within 0.5 s, and the soft limit with its braking distance ends
  the run at +93 mm. Mirror-image cases end at −93 mm.
- **Fixed in the code on 2026-11-30, not yet run on the rig:** the gate now uses the current angle θ
  (`src/runtime/swingup.cpp`); the hand-over window (\|θ_f\| < 10°, \|u_f\| < 5°) and the energy still use θ_f.
  Of the candidate predictors, current θ with the filtered θ̇ separated the short balances from the long ones best
  on these 83 hand-overs (AUC 0.74), against 0.68 for θ_f and θ̇ advanced by the filter's lag and 0.56 for the old
  gate (checked independently in a Python replay, `py/arrival/`). The test `swingup_speed_gate_uses_the_current_angle`
  pins the formula: it finds a simulated hand-over the old gate would have refused.
- **Closed loop, the fix gains little** (simulation, 2026-11-30: the Python mirror of the swing-up runtime in
  `py/arrival/`, 24 simulated rigs × 6 swing-ups = 144 runs per row, spread over the rig's friction, ω₀, offset
  and 28 Hz noise; it reproduces the rig's quick-loss rates). A run succeeds if it hands over and balances ≥ 8 s.

  | Setting | Gate | Run success | Runs handed over | Lost within 2 s |
  |---|---|---|---|---|
  | local | θ_f (old) | 67 % | 83 % | 15 % |
  | local | current θ | 67 % | 78 % | 12 % |
  | remote, 4 ticks | θ_f (old) | 52 % | 83 % | 31 % |
  | remote, 4 ticks | current θ | 54 % | 78 % | 24 % |
  | remote, 4 ticks, state predictor on the PC | θ_f (old) | 68 % | 83 % | 15 % |
  | remote, 4 ticks, state predictor on the PC | current θ | 67 % | 78 % | 11 % |

  The fixed gate refuses about 5 % of runs' hand-overs and removes 3–7 % of the quick losses. Refused arrivals come
  round again or pumping runs out, which eats most of the gain: the net change in run success is −3 to +5 points,
  within the ±4 % sampling error. Hand-over time is unchanged (median 13.9–14 s). The fix makes the gate do what it
  says, and it is kept for that, but **it is not what makes swing-up reliable.** The bigger simulated levers are the
  state predictor for remote mode (quick losses 31 % → 15 %) and arrival control. Reproduce: `./arrival_sim.sh
  gates` after `./arrival_sim.sh rigdata`.

**The cart still wanders.** Of the 42 balances that lasted more than 2 s, 22 ended before 30 s: 18 at a soft limit
(most after 4–11 s, at ±136–140 mm), 2 on the link, 2 fell. The soft-limit ends are the open item above, unchanged.

**Something changed at the rig between 11-09 and 11-18; no note records what.** The track span fell from 5938–5941
µsteps (11-02 to 11-09) to 5930–5935 (11-18, 11-20; one session 5963). The median pumping time fell from 14.4 s to
13.4 s. On 11-06/09, 33 of 38 hand-overs came from the −θ side; on 11-18, 21 of 28 from the +θ side. Four balances
fell (θ beyond 22°) after 2.8–3.4 s: two local ones on 11-18 and two in the 11-20 watch session. None of the 56
hand-overs from 11-04 10-16 to 11-18 11-28 fell. **TODO (handover):** what was changed (the
switches, the carriage, the pivot?).

**Encoder faults latch.** In `11-18T12-01-17` run 1 ended normally, then runs 2–5 each ended "encoder fault" at
once: lost edges (`encoder_same_type` 2) set a flag that stays set for the rest of the program run. The
operator restarted 2 minutes later and the fault did not recur. When it happens, quit and restart (`02` §10). What
caused the lost edge was not analysed.
