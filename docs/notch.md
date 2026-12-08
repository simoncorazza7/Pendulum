# A 28 Hz notch on the PID output (2026-12-08)

Status: **built and tested on the PC and in simulation; off by default (`ctrl.notch_f = 0`); on the rig in 2 sessions
with `--set ctrl.notch_f=28.2` (13:07, and 13:32 with balance.v_max 0.42): no 28 Hz oscillation (Rig results).**
Code: `src/core/pid.{h,cpp}` (`PidParams::notch_f`, `notch_q`, `notchCoeffs`), its Python mirror
`py/pendel/control.py` (`notch_coeffs`), the golden case `pid_notch` (`py/make_golden.py`), the study
`py/notch_study.py`. Switch it on for a run with `--set ctrl.notch_f=28.2`.

## Why

Stage 0.9 measured that the cart reliably reaches at least 10 m/s² up to 0.6 m/s (`stage0_9_actuator.md`), and
`balance.a_max` went from 2 to 7 m/s². The first swing-ups at 7 (`logs/2026-12-08T12-18-33_balance`) were worse:

- **Run 1** balanced 18 s as quietly as at 2 m/s² (command 0.3 m/s² rms, pendulum about 0.1° rms). Then, within about
  2 s, a 28 Hz oscillation grew from under 1 m/s² to the full ±7 m/s². In 1 s windows: 0.8, 5.1, then 6.6 m/s² rms,
  87–98 % of the command in the 20–35 Hz band, saturated 83–88 % of the time. The pendulum fell at 22.8 s.
- **Runs 2 and 3** reached the 0.3 m/s speed limit within 0.6 s of the hand-over and ended at the soft limit. Such
  ends also happen at a_max 2 (session 11:16 the same morning), so they are not clearly due to the new limit.

The oscillation is the **~28 Hz drive-side mode** (`stage1_demo.md`: 28.1–28.6 Hz in moves, 27.8–28.1 Hz in
swing-ups; cause not identified, most likely the driven cart or belt). The PID's derivative path still has about
0.8 m/s² of command per count of 28 Hz wobble with the 14 Hz velocity filter. While the clip was 2 m/s², a growing
oscillation hit it after about 1 m/s² and could grow no further. At 7 m/s² it has room. The gains themselves do not
depend on a_max (pole placement from ω₀); what changed is how much of the 28 Hz loop the clip used to hide.

## Design

A second-order notch on the PID's output u (Kp e + Ki I + Kd θ̇), before the saturation, so the clip, the
v_max taper and the anti-windup all see the notched command:

- RBJ notch, bilinear with prewarp at f₀: `y = b0 x + b1 x1 + b2 x2 − a1 y1 − a2 y2`, unity gain at DC, zero at
  f₀. The coefficients follow each tick's dt.
- On the first sample of an engagement (the controller state is reset at every engage) the history is filled with
  that sample, so the notch starts without a transient.
- **f₀ = 28.2 Hz, Q = 2** (−3 dB width ≈ 14 Hz, so 21–35 Hz is cut by at least half).
- Placed on the whole output, not only on the derivative: the proportional path also carries the 28 Hz counts
  (0.16 m/s² per count). It costs the same phase at the balance frequencies either way.
- **Where it acts:** everything that runs the PID on the Pi, i.e. `./demo.sh` and `./swingup.sh` (and the cascade
  on top). **Not** the remote modes: there the PC computes the command (`py/remote_ctrl.py`, `py/remote_neuro.py`),
  and the Pi's PID is only a shadow. The PC's PID would need the notch in the PARAMS packet (a protocol change).

### Cost and gain (loop model, `py/notch_study.py margins`)

| Design | Phase margin | Delay margin | Command per count at 25 / 28.2 / 32 Hz |
|---|---|---|---|
| 14 Hz filter (now) | 46° | 43 ms | 0.91 / 0.81 / 0.72 m/s² |
| 10 Hz filter | 40° | 36 ms | 0.51 / 0.45 / 0.40 |
| **14 Hz + notch, Q 2** | **43°** | **40 ms** | **0.40 / 0.00 / 0.33** |
| 14 Hz + notch, Q 1 | 40° | 38 ms | 0.22 / 0.00 / 0.18 |
| 14 Hz + notch, Q 3 | 44° | 41 ms | 0.54 / 0.00 / 0.44 |

Q 2 removes the 28 Hz gain entirely for 3° of phase margin, half of what lowering the velocity filter to 10 Hz costs
for only a 45 % cut. Measured through the C++ PID (unit test): gain 0.9997 and 1.5° lag at 1.5 Hz, 0.9986 and 3.0°
at 3 Hz, 0.44 / 1.5 × 10⁻¹³ / 0.46 at 25 / 28.2 / 32 Hz.

### Against a simulated drive-side mode (`py/notch_study.py tolerance saturated`)

The mode is modelled as a lightly damped resonance (ζ 0.02) in the angle the encoder reads, excited by the changing
part of the cart acceleration, with the sign that lets the loop pump it. Its strength kq (rad per m/s²) is raised
until a 15–60 Hz oscillation grows:

| Mode at | Tolerated kq, no notch | With the notch | Ratio |
|---|---|---|---|
| 24.0 Hz | 9.0 × 10⁻⁵ | 1.5 × 10⁻⁴ | 1.6× |
| 26.0 Hz | 8.6 × 10⁻⁵ | 2.9 × 10⁻⁴ | 3.3× |
| 27.8 Hz | 8.3 × 10⁻⁵ | 1.1 × 10⁻³ | 13× |
| 28.2 Hz | 8.3 × 10⁻⁵ | 6.8 × 10⁻³ | 82× |
| 28.6 Hz | 8.3 × 10⁻⁵ | 5.7 × 10⁻³ | 68× |
| 30.0 Hz | 8.1 × 10⁻⁵ | 9.5 × 10⁻⁴ | 12× |
| 32.0 Hz | 8.0 × 10⁻⁵ | 4.0 × 10⁻⁴ | 5.0× |

With count quantisation and the clip, at 2× the no-notch limit (20 s):

| a_max | Notch | Max \|a\| | Saturated | 20–40 Hz rms, first / last s |
|---|---|---|---|---|
| 2 | off | 2.00 | 69 % | 0.39 / 2.15 m/s² |
| 2 | on | 0.72 | 0 % | 0.06 / 0.02 |
| 7 | off | 7.00 | 67 % | 0.39 / 7.53 |
| 7 | on | 0.72 | 0 % | 0.06 / 0.02 |

Without the notch the oscillation grows until the clip stops it, 3.5× larger at a_max 7 than at 2, as on the rig.
With it, both stay quiet. 3× gives the same picture. The model is a stand-in: the rig's mode is not identified, so the
numbers show the mechanism and the margin, not a prediction of the rig.

### The rig run replayed (`py/notch_study.py replay`)

Run 1 of 12-18-33: its measured angle, cart state and velocity estimate through the cascade PID, open loop (the
command each version would have computed from the same measurements). The replay without the notch reproduces the
recorded command exactly until the saturation starts.

| Window | Recorded, 20–40 Hz rms | Replay, no notch | Replay, notch | 0.3–5 Hz rms, no notch / notch |
|---|---|---|---|---|
| 2–10 s | 0.221 | 0.221 | 0.091 m/s² | 0.113 / 0.113 |
| 10–18 s | 0.249 | 0.249 | 0.093 | 0.091 / 0.091 |
| 18–19 s (onset) | 0.688 | 0.688 | 0.096 | 0.027 / 0.029 |

At the onset the notch would have sent 7× less 28 Hz command, and the balancing part (0.3–5 Hz) is unchanged.

## Tests (PC, 2026-12-08)

- `bash tests/unit/run_pc.sh`: all pass. The three old PID golden cases are byte-identical with the notch off; the new
  case `pid_notch` (a quantised 28 Hz wobble, long periods) matches Python with worst difference 0.
- `pid_notch_removes_28_hz_and_keeps_the_balance_band`, `pid_notch_starts_without_a_transient_and_passes_dc`,
  `pid_validate_rejects_bad_params` (notch_f in [0, 200) Hz, Q in [0.3, 20]), `params_load_from_the_rig_config`
  (off by default).
- The whole test suite with `ctrl.notch_f = 28.2` in the config: every simulated catch, cascade and swing-up passes
  (swing-up: hand-over at 13.9 s and 30 s balanced, as without; cart range within 4 mm).

## Rig results

`2026-12-08T13-32-28_balance` (commit `6833b1b`, a_max 7, balance.v_max 0.42, swingup.v_pump 0.3, notch 28.2 Hz):

| Attempt | Hand-over | Balanced | Max \|a\| | Saturated | Max \|v\| | x range | θ rms | 20–35 Hz rms per 1 s window, max / median |
|---|---|---|---|---|---|---|---|---|
| 1 | 15.1 s | 30 s (balance_max) | 3.0 m/s² | 0 % | 0.327 m/s | −94…+133 mm | 0.56° | 0.11 / 0.07 m/s² |
| 2 | 15.1 s | 9.6 s, pushed off by hand, ended at the soft limit | 5.9 | 3.2 % | 0.420 | −125…+69 | 0.97° | 0.09 / 0.07 |

Against 12-18-33 run 1 without the notch (0.8, 5.1, then 6.6 m/s² in the 28 Hz band before the fall), the band stays
at 0.07–0.11 m/s² through 30 s. Attempt 1's catch reached 0.327 m/s, above the old 0.3 limit, unsaturated. The cart
still wanders (to +133 mm of the 150 mm soft limit), the known open problem.

## On the rig (next)

`./swingup.sh --set ctrl.notch_f=28.2` and `./demo.sh --set ctrl.notch_f=28.2`, at a_max 7. Judge by the 28 Hz band
of the command per 1 s window (the analysis above), the number of 30 s balances, and the saturation. If it holds,
set `ctrl.notch_f = 28.2` in the config. If the mode moves (a mechanical change), re-measure it (`py/osc_speed.py`)
and move f₀.

With it, `balance.v_max` went from 0.3 to 0.42 m/s (`stage0_9_actuator.md`, Results): a 7 m/s² catch reaches 0.3 m/s from rest
in about 40 ms, and in `2026-12-08T13-07-13_balance` run 2 the speed limit, not the clip, ended the catch. Pumping
keeps 0.3 (`swingup.v_pump`).
