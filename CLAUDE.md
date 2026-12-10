# CLAUDE.md: Pendel cart-pole controller

Working rules for Claude Code sessions on this rig, and the facts every session needs. Read it first, every session.
The plan of record is `CONTROL_BRIEF.md`; where the project stands is `HANDOVER.md`; every other document is indexed
in `docs/README.md`; the project's words are in `docs/glossary.md`. Derivations and long notes go in `docs/`. Keep
this file under ~150 lines: update it when a value, fact or convention is established, never as a diary.

**Roles.** *The operator* is the person at the rig: the only one who can see it, and the one who gives the go for
each run. *The maintainer* sets the scope and signs off the gates (`HANDOVER.md` §6). They may be the same person.

## Scope
A 2025/26 bachelor-thesis cart-pole rig, redeveloped in stages from October 2026 (`CONTROL_BRIEF.md`).
- In scope: **Stage 0** (bring-up, audit, identification; 0.9, the actuator test, is open) and **Stage 1** (on-Pi
  balance PID, Gate C open).
- Started early, as agreed exceptions to the brief's order: swing-up (Stage 4, `./swingup.sh`,
  `docs/swingup_notes.md`); remote controller on the PC (Stage 2b, `./remote.sh`, `docs/remote.md`); cascaded cart
  loop (Stage 3/3b, `docs/stage3_cascade.md`); the upright-offset estimator (`./offset.sh`, off by default,
  `docs/offset_estimator.md`); evolved neurocontrollers (ENS³: simulation, `./neuro_sim.sh`, `docs/neuro_sim.md`; on
  the rig since 2026-12-05, so far only as the remote balance controller after a PID catch: `./neuro_remote.sh` on the
  PC, then `./swingup.sh --remote`, `docs/neuro_sim.md` §8; re-evolved at the Stage 0.9 limits to catch the swing-up
  itself, simulation and PC tests only: `./neuro09_remote.sh`, §9); three learned remote controllers (PPO, MPPI on a model
  learned from the logs, DAgger; 2026-12-09, simulation and PC tests only: `./ml_sim.sh`, `./ppo_remote.sh`,
  `./mppi_remote.sh`, `./dagger_remote.sh`, `docs/ml_controllers.md`).
- Anything beyond that needs the maintainer's agreement first. Next steps proposed: `HANDOVER.md` §3.5.
- **A new controller gets its own mode and its own launcher script**, next to `demo.sh`, `swingup.sh`, `remote.sh`.
  Never build it into `swingup.sh` or the swing-up code. Simulation and PC tests first (`docs/01` §3.8).
- Explain the reasoning behind design choices.

## Safety rules (non-negotiable)
- Claude cannot see the rig. **Never** run anything that energises the motor, moves the cart, or arms a controller
  without the operator's explicit "go" for *that specific run*. A go for one run does not cover the next.
- Before each run, state what moves, its direction, max distance/speed/accel, duration, how it ends, and how to
  abort. Before the first motion test, confirm a motor-power cut is within reach.
- **Starting the original `main` is a hardware action**: the `Axis` constructor calls `home()`, enables the driver,
  and drives toward the right limit switch.
- **Incident 2026-10-08**: a failed build plus `;` ran a stale `main` twice, and the cart moved. Rules: `rm -f` the
  binary before building; gate every run with `&&` on the build; never run any binary that can open the real chip
  (`gpiochip0`/`gpiochip4`) without a go. Use the mock chip for checks. After anything unexpected, run
  `pinctrl get 24` and restore `pinctrl set 24 op dh` (driver off).
- Ask first for: `sudo`/system changes, package installs, pin/driver changes, deleting or restructuring code, and
  changes to the original TCP protocol. No drive-by refactors.
- Fix nothing on a hunch; show evidence (a test or a log) first. If a hardware fact is uncertain, ask; if it is
  measurable, design a measurement.
- The operator types passwords; never handle them. Never push without asking. Never push to `upstream`.
- Stop at Gates A, B and C, report, and wait for the maintainer.
- **Never ask anyone to probe the 40-pin header while anything is powered** (2026-10-22: a probe across pins 1-2 put
  5 V on the Pi's 3V3 and killed the rig's Pi). Powered test points, black lead on J2's GND: 5 V = C4 +,
  3V3 = R3's 3V3 end, VMOT = C5 +. Bench supply in constant-voltage mode only (2 A in CC mode burned L1).
- **No Pi goes on the board** until the board's 5 V, 3V3 and VMOT were measured with no Pi fitted
  (`docs/pcb_bringup.md` stages A/B). Two Pis have died in the rig (`docs/pi_failures.md`).
- **The rocker switch cuts the Pi too**, and hard power cuts corrupt its SD card. Suggest `sudo shutdown -h now`
  (the operator's call) before a planned power-off, and copy the logs to the PC after every session.

## Conventions
- SI internally (m, s, rad, m/s²). Counts/steps only at the hardware boundary. Unit comment on every constant. Log
  raw integers (counts, steps) next to the SI values.
- Git: branch `control-dev`, small descriptive commits.
- **+x = increasing Axis step count = toward the LEFT switch** (seen from the rig's front), established physically on
  2026-10-09 (`calib.x_sign = 1`). The RIGHT switch (GPIO2) is at the low-pos end. θ = angle from upright, + when
  the top leans toward +x (**`calib.theta_sign = +1`**; hand test 2026-10-09: bob pushed toward +x lowered the counts).
  Re-check both after any rebuild (`docs/stage1_demo.md`, "After a mechanical rebuild").
  ```
     LEFT switch (GPIO9)                                    RIGHT switch (GPIO2)
     pos high  |<========== +x (pos increasing) ==========|  pos low
               |<--- ~0.445 m, 5930-5941 usteps at 1/8 step -->|
  ```
- Step mode: 1/8 step, MS1/MS2 driven by the PCB. Homing's span check (`balance.span_usteps` ± 5 %) stops a session
  whose step mode is wrong before anything else moves.
- Documents: operator-neutral wording (no personal names in steps or rules). Results go into the topic note in
  `docs/`, with the run folder named; regenerate `docs/run_index.md` (`py/run_index.py`) after copying runs; one
  dated line per session at the end of `docs/status_log.md`.
- German identifiers: Winkel = angle, Flanke = edge, Drehgeber = encoder, Endschalter = limit switch.

## System facts (✱ = unverified)
- **Pi**: Pi 4 Model B Rev 1.5, 4 GB, the third rig Pi (set up 2026-11-30 on its own USB-C supply, **not yet on the
  board**; `docs/pi_failures.md`). Host `pendel`, user `pendel`, `pendel@pendel.local` (resolves from PowerShell /
  Windows ssh, not Git Bash; DHCP on the lab LAN, seen at 192.168.0.100–.102). SSH host key ED25519
  `SHA256:pCGGP1Ox2P5+4g0XUuzbphNK/RjUOrrL7iTAvbRg5iI`. Raspberry Pi OS bookworm, **32-bit armhf userland** (stay on
  bookworm: the code uses libgpiod v1, Trixie ships only v2), kernel 6.12 PREEMPT (not RT), desktop running.
  g++ 12.2, Python 3.11, no gnuplot, no cmake. Set up by `setup_pi.sh --rig` (holds GPIO24 high from boot).
- **PC**: Windows; Python venv in `.venv`; C++ unit tests with LLVM clang++ + VS Build Tools (`docs/02` §5).
- Upstream: https://github.com/lzprograms/Pendel (push disabled). It does NOT compile as published.
- NEMA 23 (23HS2430) on an A4988 (≤ 2 A; Vref never recorded ✱: record it, don't change it), 24 V, 1/8 µstep
  (MS1 = MS2 = 1, MS3 not connected, held low by the A4988). 13 333 µsteps/m (GT2, 60T pulley). No cart encoder:
  the cart position is open-loop, audited by switch touches.
- Carrier PCB (in the rig since 2026-11-02, KiCad 10 in `pcb/`, exports in `pcb/export/`): 24 V in on J2; F1 (1 A)
  logic, F2 (1 A) VMOT, which may blow in hard acceleration tests; TSR 3-2450 at 5 V; pull-ups encoder 4.7 kΩ,
  switches 10 kΩ. The Pi's 5 V comes from the 24 V, so the rocker switch cuts the Pi too.
- Pendulum encoder: quadrature, NPN open collector, pull-ups to 3.3 V, 600 PPR → 2400 counts/rev (verified 0.6). No
  index: c_bottom is re-fitted from a small free swing at every program start.
- Limit switches NO, pulled up (1 = free, 0 = pressed). They do not stop the cart by themselves outside homing.
- GPIO (BCM), same map on the new PCB: enc A=10, B=19; STEP=27, DIR=22, EN=24 (0 = enabled); limit R=2, L=9;
  MS1=20, MS2=21. `/dev/gpiochip4` → `gpiochip0` (udev), so the code's `"gpiochip4"` works. User `pendel` is in
  group `gpio`.
- Plant (pivot of 2026-11-02, config `plant.*`): ω₀ 4.97 rad/s, b/J 0.054 1/s, Coulomb 0.168 rad/s². Re-identify
  after any change at the pivot (`docs/stage1_demo.md`, "After a pivot change").
- Original code (Gate A, `docs/gateA_report.md`): C++17, libgpiod v1, `main` = TCP server :8080 (protocol must not
  change). Protocol *rates* are STEP toggles = half-µsteps; positions are µsteps. +accel → +pos. Limit switches
  never stop motion. `persist_gpio_outputs=Y`: after any exit of `main`, EN stays 0 (driver on, holding).

## Model (§3 of the brief)
Input = cart accel a. Near upright: θ̈ = ω₀²θ − (b/J)θ̇ − (ω₀²/g)a. ω₀ and b/J come from a hanging free swing.
PID a = Kpθ + Ki∫θ + Kdθ̇. Pole placement (s²+2ζω_c s+ω_c²)(s+p):
Kp = g(1+(ω_c²+2ζω_c p)/ω₀²), Kd = (2ζω_c+p−b/J)g/ω₀², Ki = gω_c²p/ω₀². Kp > g is required.
Defaults: ω_c = 2ω₀, ζ = 0.7, p = 0.5ω₀; velocity by BD+LP2 at 14 Hz. A reference offset δ gives a steady cart
accel ≈ gδ, so sub-count upright calibration matters. Cart loop (Stage 3b) on top: `docs/01` §3.4.

## Stage plan
- **Stage 0**: 0.1 discovery → 0.2 build as-is → **Gate A** (passed) → 0.3 safe bring-up → 0.4 logging →
  0.5 RT timing → 0.6 encoder integrity → 0.7 upright reference → 0.8 cart conventions → **0.9 actuator capability
  (open: only block B0 has run)** → 0.10 pendulum ID → 0.11 velocity estimator → 0.12 Python sim → **Gate B** (draft,
  waits for 0.9).
- **Stage 1**: step-function controller + supervisor (IDLE→ARMED→ENGAGED→STOPPING), sim-backed HW interface. Shadow →
  hanging damping → catches → experiments → `docs/stage1_report.md` (not written) → **Gate C**.

## Code sync (PC ↔ Pi)
- Edit and commit on the PC (branch `control-dev`); GitHub `origin` holds `control-dev` (its `main` is out of date).
- `git push pi control-dev` updates the Pi's `~/Pendel-main` working tree (`updateInstead`); the Pi tree must be
  clean. Never edit on the Pi directly. Never push to `upstream`.
- `pi-baseline` = the Pi code as found (upstream `eb760fe` + 2 build fixes), commit `345ab78`.
- SSH from the PC (PowerShell): `ssh -o BatchMode=yes pendel@pendel.local '<cmd>'` (key `~/.ssh/id_ed25519`).
- Other sessions may be editing the same checkout: run `git status` first and commit with explicit paths.

## Build / run
- `make` (Pi) → `build/main`, `build/pendctl`, `build/unit_tests`; `make test` runs the unit tests (114 on
  2026-11-30). PC: `bash tests/unit/run_pc.sh` (same tests).
- Runs go to `logs/<time>_<mode>/` (data.csv, meta.json with the git commit, config_used.conf). PC:
  `.venv/Scripts/python py/fetch_runs.py`, then `py/plot_run.py` and the mode's report script. `logs/` is not in git.
- Mock tests (no hardware): `sudo /sbin/modprobe gpio-mockup gpio_mockup_ranges=-1,28 gpio_mockup_named_lines=1`
  (per boot), then `tests/mock/run_mock_tests.sh` and `run_*_mock.sh` (`docs/stage0_3_safe_bringup.md`). Keep the Pi otherwise idle during
  mock and rig runs (a busy Pi stalled the loop on 2026-11-20).
- Launchers on the real chip (checklist, build, interactive; the operator runs them in `ssh -t`; Claude only with a
  go, stdin through a FIFO as in the mocks): `./demo.sh` (hand catches, `docs/stage1_demo.md`), `./swingup.sh
  [--remote]`, `./remote.sh` (PC program `py/remote_ctrl.py` first), `./actuator.sh` (Stage 0.9), `./offset.sh
  watch|apply`, `./pcbtest.sh C|D|E`. `pendctl --mode remote-sim` has no GPIO.
- Original program: `./Kompilierer.sh` builds `main`; `./start.sh [--home] [--plot] [--chip NAME]` runs it (HARDWARE
  ACTION; default bring-up mode: no homing, EN = 1 until the first motion command).

## Status (2026-11-30)
- **The rig cannot run**: the replacement Pi is not on the board yet (board check first, `docs/pi_failures.md` §4).
- Shown on the rig: hand-catch balance (60 s), swing-up, remote balance and swing-up, Stage 3b (`HANDOVER.md` §3.1).
- Main open problems (`HANDOVER.md` §3.3): actuator limits (0.9); the day-to-day upright offset; the cart wanders
  after a swing-up. The swing-up speed gate now uses the current angle (fixed 2026-11-30, PC tests only: build and
  `make test` on the Pi, then judge it on the rig).
- History: `docs/status_log.md` (to 2026-11-23) and the topic notes; every run: `docs/run_index.md`.
