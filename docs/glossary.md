# Glossary

The words the notes, the code and the program's messages use, each with a short definition and where to read more.
Config keys are written as `section.key` (`config/pendctl.conf`). Values are today's defaults unless a date is given.
General control, network and Linux terms (anti-windup, phase margin, Padé, SCHED_FIFO, mDNS, …) are in
`01_theory_and_technical_reference.md` §6.1.

Sections: [the rig](#the-rig) · [signs, units and references](#signs-units-and-references) ·
[model and control](#model-and-control) · [a balance session](#a-balance-session) · [swing-up](#swing-up) ·
[remote mode](#remote-mode) · [modes, tools and tests](#modes-tools-and-tests) · [project](#project)

## The rig

| Term | Meaning | More |
|---|---|---|
| **A4988** | The stepper driver on the carrier PCB. Takes STEP and DIR pulses from the Pi; its current limit is set by Vref, which has never been recorded. | `pcb_bringup.md`, `stage0_9_actuator.md` |
| **Axis** | The C++ class (from the thesis code) that turns acceleration commands into step pulses in its own thread, and tracks the cart position by counting steps. There is no cart encoder: the position is open-loop. | `01` §4.2 |
| **Carrier PCB, the board** | The PCB under the Pi: 24 V in, fuses F1 (logic) and F2 (motor), a 5 V converter (U1), the A4988, the encoder and switch connectors. In the rig since 2026-11-02. | `pcb_bringup.md`, `pcb/export/` |
| **Carriage** | The part that rides on the rail and carries the pivot. Replaced on 2026-10-20 to 11-02. | `stage1_demo.md`, "Rebuild on the new PCB and carriage" |
| **Driver off, GPIO24** | The A4988's enable line (low = enabled). `setup_pi.sh --rig` holds it high (driver off) from boot. After anything unexpected, `pinctrl get 24` must read high. | `02` §7.5 |
| **Encoder** | The pendulum's angle sensor at the pivot: quadrature, 600 pulses per revolution, 2400 counts per revolution. It has no index, so the program cannot know the absolute angle at start-up (see *c_bottom*). | `01` §4.1, `stage0_6_7_10_results.md` |
| **Limit switches, LEFT and RIGHT** | One at each end of the track (normally open, pulled up: 1 = free). LEFT (GPIO9) is at +x, RIGHT (GPIO2) at −x, as seen from the rig's front. They are used for homing and the step-loss audit; outside homing they do not stop the cart by themselves. | `CLAUDE.md`, Conventions |
| **Mock chip, gpio-mockup** | A simulated GPIO chip in the Pi's kernel (`gpiochip2`). Programs run on it for tests: nothing moves. The real chip is `gpiochip4`, which every mode refuses unless `…allow_real_chip=true` is set (the launch scripts do that after their checklist). | `stage0_3_safe_bringup.md` |
| **Pivot** | The bearing the pendulum rod turns on, with the encoder on its shaft. Reworked on 2026-11-02, which raised its friction 14-fold. Any change at the pivot means re-identifying the plant. | `stage1_demo.md`, "After a pivot change" |
| **Rocker switch** | The rig's power switch: cuts the motor **and** the Pi at once. The hard emergency stop. It also risks corrupting the Pi's SD card. | `02` §6.1, `pi_failures.md` |
| **Test points** | Where to measure the board's supplies with power on: 5 V at C4 +, 3.3 V at R3's 3V3 end, VMOT at C5 +, black lead on J2's GND. Never on the 40-pin header. | `pcb_bringup.md` |
| **VMOT** | The motor supply (24 V) into the A4988, fused at 1 A (F2). | `pcb_bringup.md` |

## Signs, units and references

| Term | Meaning | More |
|---|---|---|
| **+x** | Increasing step count, toward the LEFT switch. Fixed physically on 2026-10-09 (`calib.x_sign = 1`). | `CLAUDE.md`, Conventions |
| **θ (theta)** | The pendulum angle from upright, positive when the top leans toward +x (`calib.theta_sign = 1`). Hanging is θ = π. A wrong sign turns the balance loop into positive feedback, so it is re-checked after every rebuild. | `stage1_demo.md`, "After a mechanical rebuild" |
| **u** | θ + θ̇/ω₀: how much of the motion is in the pendulum's unstable mode. The swing-up hands over only when \|u\| is small. | `swingup_notes.md` |
| **Count** | One encoder count: 2π/2400 rad = 0.15°. Offsets and references are quoted in counts. | |
| **µstep** | One microstep of the motor at 1/8 step: 13 333 µsteps per metre (0.075 mm). Positions in the logs and the track span are in µsteps. The original thesis protocol counts *step toggles*, two per µstep. | `gateA_report.md` |
| **Tick** | One pass of the control loop: 2 ms (`loop.ts`), 500 Hz. Delays in remote mode are counted in ticks. | |
| **Track span** | The distance between the two switches found by homing: about 5930–5940 µsteps (0.445 m) on the current carriage. A span far from the configured `balance.span_usteps` means a wrong step mode, and the session stops before anything else. | `stage1_demo.md` |
| **c_bottom** | The encoder count at which the pendulum hangs straight down. With no index on the encoder, it is fitted from a small free swing at every program start (`calib.*`), and every angle is measured from it. | `stage0_7_0_10_fits.md`, `calib_bias.md` |
| **Start-up calibration** | That fit: the pendulum swings freely at 2–20° for a few seconds; two fits 0.5 s apart must agree within `calib.agree` (0.2 count). Its error is about 0.2 count (sd), unbiased. | `calib_bias.md` |
| **Trim** | `encoder.trim`: a fixed correction in counts added to the fitted c_bottom, for a mounting where upright is not exactly opposite hanging. 0 since the new carriage. | `stage1_demo.md` |
| **Reference error, upright offset, δ** | The difference between the angle the controller treats as upright and the true balance point. A steady δ makes the cart accelerate steadily (about g·δ), so sub-count precision matters. Seen from +0.08 to +1.4 counts between days. | `offset_estimator.md`, `stage3_cascade.md` |
| **Hanging equilibrium, centres** | Where the pendulum comes to rest after a run, fitted from the logged edges (`./offset_sim.sh centres`). Used to check that the count reference has not moved. | `offset_estimator.md` |

## Model and control

| Term | Meaning | More |
|---|---|---|
| **Plant** | The model of the pendulum: θ̈ = ω₀²θ − (b/J)θ̇ − (ω₀²/g)·a near upright, with the cart acceleration a as input. Its numbers are `plant.*`. | `01` §2.4, `model_derivation.md` |
| **ω₀ (w0)** | The small-angle hanging frequency: 4.97 rad/s (period 1.26 s). Fitted from a free swing. The gains are designed from it. | `stage0_7_0_10_fits.md` |
| **L_eq** | The equivalent simple-pendulum length g/ω₀² = 0.397 m. | |
| **b/J (bJ)** | Viscous pivot friction, 0.054 1/s. | |
| **Coulomb friction, stiction band** | Constant-magnitude pivot friction, 0.168 rad/s²; near rest it holds the pendulum within about ±2.6 counts of hanging. | `stage1_demo.md` |
| **Free swing** | Letting the pendulum swing with the motor off, recorded with `--mode encoder-log` and fitted with `py/fit_swing.py`. How the plant is identified. | `stage1_demo.md`, "After a pivot change" |
| **Balance PID** | a = Kp·θ + Ki∫θ + Kd·θ̇ around θ_ref, with gains from pole placement: bandwidth ω_c = 2ω₀ (`ctrl.wc_over_w0`), damping ζ = 0.7, integral pole p = 0.5ω₀. | `01` §3.2, `gateB_report.md` |
| **Velocity estimator, BD+LP2** | θ̇ from a backward difference of θ, filtered by a 2nd-order low-pass at `ctrl.est_fc` = 14 Hz (lowered from 20 Hz because of the ~28 Hz mode). | `stage0_11_estimators.md` |
| **a_max, v_max** | The cart's acceleration and speed limits while balancing: 2 m/s² and 0.3 m/s, the only values proven on the rig. Stage 0.9 is meant to raise them. | `stage0_9_actuator.md` |
| **Saturation (sat)** | The fraction of ticks where the command hit a_max or the speed taper. Reported per run. | |
| **Cascade, outer loop, θ_ref** | Stage 3: a slow cart loop on top of the balance PID. It sets a lean θ_ref = clamp(a_d/g, ±4°) with a_d = −kx·x − kv·v − ki∫x, which steers the cart back to the centre. Gains `ctrl.cart_kx`, `cart_kv`, `cart_ki`. | `01` §3.4, `stage3_cascade.md` |
| **Stage 3b** | The outer loop with its integral (`ctrl.cart_ki`) plus the swing-up speed gate (`swingup.v_sw`). On by default since 2026-11-04. | `stage3_cascade.md` |
| **Pre-load** | Starting the PID's integrator at θ̇/ω₀² when it engages, so the catch does not first push the cart the wrong way. On for the swing-up hand-over; for hand catches it needs engage-on-release, which is built but off. | `stage1_drift.md` |
| **Offset estimator** | Estimates δ during each balance and, in `apply` mode, sets θ_ref for the next catch. Built and on the Pi, off by default (`offset.mode`: off, watch, apply). | `offset_estimator.md` |
| **~28 Hz mode** | A vibration at 28.1–28.6 Hz on the drive side, cause unknown. Why `ctrl.est_fc` is 14 Hz. | `stage1_demo.md` |

## A balance session

| Term | Meaning | More |
|---|---|---|
| **Session** | One start of `pendctl --mode balance` (via `./demo.sh`, `./swingup.sh` or `./remote.sh`): calibrate, home, then any number of runs until the operator quits. One session = one run folder in `logs/`. | `stage1_demo.md` |
| **Run, attempt** | One catch or one swing-up inside a session, started with Enter. `meta.json` lists them under `runs`. | |
| **Homing** | At the start of a session the cart seeks the RIGHT switch, then the LEFT, measures the span, and moves to the centre. | `stage1_demo.md` |
| **Re-centre, touch error** | Between runs the cart touches a switch to correct its position. The difference between where the step count says the switch is and where it is found is the touch error: a step-loss audit. Errors of a few µsteps mean no steps were lost. | `stage1_demo.md` |
| **Supervisor** | The safety state machine around every controller: IDLE → ARMED (pendulum hanging still, cart centred) → ENGAGED (controller in charge) → STOPPING (controlled brake) → IDLE. It aborts on a switch, an encoder fault, \|θ\| > 22°, the soft limits, 3 late ticks in a row, or a lost remote link. | `01` §3.5 |
| **Catch, hand catch** | Lifting the pendulum to upright by hand; the controller engages once \|θ\| < 4° and \|θ̇\| < 0.5 rad/s for 50 ms (`sup.*`). | `02` §7 |
| **Soft limits** | ±0.15 m from the centre (`sup.x_min`, `x_max`), checked with the braking distance at `sup.a_brake`. "Balanced until the soft limit" means the cart ran out of track, not that the pendulum fell. | `stage1_drift.md` |
| **Max run time** | `sup.max_run_time` = 60 s: a hand-catch run that balances this long ends by itself. | |
| **Encoder fault** | An impossible encoder transition (a lost edge). The flag is **sticky**: every later run of that session aborts at once, so restart the program. `encoder_same_type` in `meta.json` counts them. | `02` §10 |
| **Run folder** | `logs/<date>T<time>_<mode>/`: `meta.json` (commit, result, per-run summary), `data.csv` (every tick), `edges.csv` (encoder edges), `config_used.conf`. Listed in `run_index.md`. | `stage0_4_instrumentation.md` |

## Swing-up

| Term | Meaning | More |
|---|---|---|
| **Swing-up** | The cart pumps energy into the hanging pendulum until it arrives near upright, then hands over to the balance controller. `./swingup.sh`, or `--remote`. | `swingup_notes.md` |
| **Phases** | KICK (a short push from rest) → PUMP (energy pumping) → BALANCE (after the hand-over) → BRAKE → DAMP OUT (energy removed until the pendulum hangs quietly) → done. | `swingup_notes.md` |
| **Energy E** | ½θ̇² + ω₀²(cos θ − 1), zero upright at rest. The reports scale it so 0 = hanging at rest, 1 = upright at rest. The pump aims slightly above 1 (`swingup.e_ref` = 0.01 above) to cover the friction loss on the last approach. | `swingup_notes.md` |
| **Hand-over** | The tick at which the swing-up switches to the balance controller: \|θ\| < 10° and \|u\| < 5° (`swingup.theta_sw_deg`, `u_sw_deg`), and the speed gate passes. | `stage3_cascade.md` |
| **Speed gate, v_pred** | Stage 3b: the catch will change the cart speed by about (g/ω₀)·u, so the predicted speed after the catch is v + (g/ω₀)·u, with u from the current angle (until 2026-11-30 from the filtered one, which let fast hand-overs through). Hand over only if it is below `swingup.v_sw` = 0.07 m/s; otherwise the pendulum comes round again. | `stage3_cascade.md` |
| **balance_max** | `swingup.balance_max` = 30 s: a swing-up balance that lasts this long ends normally ("balance_max reached"). | |
| **Soft limit while pumping** | The run ended because the cart reached a soft limit before any hand-over. | |

## Remote mode

| Term | Meaning | More |
|---|---|---|
| **Remote mode** | The balance controller runs on a PC (`py/remote_ctrl.py`); the Pi samples, sends each sample over UDP, and applies the PC's command. Safety, homing and logging stay on the Pi. `./remote.sh`, `./swingup.sh --remote`. | `remote.md` |
| **Constant delay, delay_ticks** | The Pi applies the PC's reply for tick k at tick k + N (`remote.delay_ticks` = 4, 8 ms), whatever the network does, so the loop sees a fixed delay instead of jitter. | `remote.md` |
| **Late reply, held tick, missed tick** | A reply that arrives after its tick: that tick holds the previous command. `remote.max_miss` (5) held ticks in a row while ENGAGED abort the run ("remote link"). | `remote.md` |
| **Shadow controller** | The Pi computes the same controller locally and compares it with the PC's commands: `remote_max_abs_diff` 0 means bit-identical. | `remote.md` |
| **PARAMS, protocol version** | The PC sends its gains and settings in a PARAMS packet; the Pi refuses replies from a different parameter set. The protocol version (now 4) changes whenever the packet changes; both sides must match. | `remote.md` |
| **RTT** | Round-trip time: from the Pi sending a sample to the reply arriving. `meta.json` reports p50, p99.9 and max. | `remote.md` |

## Modes, tools and tests

| Term | Meaning | More |
|---|---|---|
| **pendctl** | The project's program on the Pi (`build/pendctl --mode …`): balance, actuator, encoder-log, move, shadow, damp, remote-sim, pcb-test, timing-probe, log-selftest. | `01` §5.2 |
| **main** | The original thesis program (TCP server on port 8080). Starting it homes the cart at once: it is a hardware action. | `gateA_report.md` |
| **Launch scripts** | `demo.sh` (hand catches), `swingup.sh`, `remote.sh`, `actuator.sh`, `offset.sh`, `pcbtest.sh`: each runs its checklist, builds, and starts pendctl on the real chip. New controllers get their own script. | `02` §7 |
| **Shadow mode** | `--mode shadow`: the controller runs on real sensor data, the motor never moves. Used for sign checks. | `stage1_damp.md` |
| **Damp mode, 0.10 pulse** | Early Stage 1 checks: damping the hanging pendulum with the cart, and a single acceleration pulse to confirm the combined sign. | `stage1_damp.md` |
| **remote-sim** | `--mode remote-sim`: remote mode against a simulated pendulum, no GPIO. Measures the link. | `remote.md` |
| **Actuator test, ladder, rung, rep** | Stage 0.9 (`--mode actuator`): out-and-back moves at increasing acceleration (rungs of a ladder), several reps each, with a switch-touch audit after each rep. Blocks B0–B6. | `stage0_9_actuator.md` |
| **Stall guard** | In the actuator mode: if no command arrives for 20 ms, the step thread brakes the cart by itself. | `stage0_9_actuator.md` |
| **Golden test** | A C++ function checked sample-for-sample against its Python twin on stored data (`tests/golden/`). | `stage1_runtime.md` |
| **SimHw** | Simulated hardware for the C++ tests: a pendulum, the cart and the encoder, so whole sessions run on the PC. | `stage1_runtime.md` |
| **Mock tests** | Session tests on the Pi on the mock chip (`tests/mock/run_*_mock.sh`): nothing moves. | `stage0_3_safe_bringup.md` |
| **Run catalogue** | `run_index.md`, generated by `py/run_index.py` from every `meta.json`. | `run_index.md` |

## Project

| Term | Meaning | More |
|---|---|---|
| **Brief** | `CONTROL_BRIEF.md`: the plan of record (ground rules, model, stages, gates). | |
| **Stages** | The plan's steps. 0: bring-up, audit, identification (0.1–0.12; 0.9 is the actuator test). 1: on-Pi balance PID. 2a/2b: delay, remote controller. 3/3b: cart loop. 4: swing-up. | `CONTROL_BRIEF.md`, `01` §3.8 |
| **Gates A, B, C** | Review points where work stops for a review. A: audit of the thesis code (passed). B: design from measured parameters (draft, waits for 0.9). C: the Stage 1 report (not written). | `gateA_report.md`, `gateB_report.md` |
| **Re-commissioning** | The checks after any mechanical change, before the first catch: θ sign, span, plant, offset. | `stage1_demo.md` |
| **control-dev, pi, upstream** | `control-dev` is the working branch. The git remote `pi` is the Pi's copy, updated only by `git push pi control-dev`. `upstream` is the thesis repository: never pushed to. | `02` §4 |
| **ENS³** | Evolved neural controllers (Pasemann 1998). Studied in simulation; on the rig since 2026-12-05 only as the remote balance controller after a PID catch. | `neuro_sim.md` |
| **Headroom study** | How many lost catches any controller could save at the current actuator limits (`py/headroom_study.py`). The answer pointed at Stage 0.9. | `neuro_sim.md` §6 |
