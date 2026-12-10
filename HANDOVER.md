# Pendel: handover

For whoever picks up the rig next: where the project stands, what is open, and where everything is.
Status as of **2026-11-30**, except the rig's Pi (§3.0), "Today" (§1), the Stage 0.9 and cart-gain results (§3.1, §3.2, §3.3 item 1) and the 28 Hz notch (§3.3 item 5), which are as of **2026-12-10**. Items marked **TODO (handover)** still need input.
List them with `grep -n "TODO (handover)" HANDOVER.md`, and delete each marker once it is filled in.

- Every other document, and whether it is current or a dated record: [`docs/README.md`](docs/README.md).
- Every recorded run, and which document discusses it: [`docs/run_index.md`](docs/run_index.md).
- The project's own words (c_bottom, hand-over, soft limit, …): [`docs/glossary.md`](docs/glossary.md).
- The full history, session by session, to 2026-11-23: [`docs/status_log.md`](docs/status_log.md).

## 1. The project in short

- **The rig.** A stepper motor drives a cart along a ~0.5 m track between two limit switches. The pendulum hangs on a
  600-pulse quadrature encoder (2400 counts per revolution). A Raspberry Pi (a Pi 3 Model B since 2026-12-03) on a custom carrier PCB runs a 500 Hz
  C++ controller (`pendctl`). The controller runs either on the Pi (local mode) or on a PC over UDP with a constant
  delay (remote mode).
- **History.** The rig was built for a 2025/26 bachelor thesis. The thesis code is upstream at
  https://github.com/lzprograms/Pendel and does not compile as published. From October 2026 the software was
  redeveloped in stages, following [`CONTROL_BRIEF.md`](CONTROL_BRIEF.md):
  - Stage 0: bring-up and identification.
  - Stage 1: a balance PID on the Pi.
  - Later: swing-up, remote mode, a cascaded cart loop, and evolved neural controllers (a simulation study, then
    the first rig runs on 2026-12-05).

  The hardware also changed: a new carrier PCB, a new carriage and a reworked pivot.
- **Today.** The rig catches the pendulum by hand and balances it for the full 60 s run limit. It swings the
  pendulum up and hands over to the balance controller. Both work with the controller on a PC. The actuator test
  (Stage 0.9) ran on 2026-12-08: the limits are now a_max 7 m/s² and balance v_max 0.42 m/s, with a 28 Hz notch on
  the PID output, and the cart gain `ctrl.cart_kx` is 2.5 since 2026-12-10 (§3.1, §3.3). The rig's Pi died on
  2026-11-23, and its replacement on 2026-12-02 (§3.0). Another Pi, a Raspberry Pi 3 Model B, has been on the board
  since 2026-12-03 and runs the rig.

## 2. Start here

**Reading order.** Nothing in it moves anything.
1. This file.
2. "Safety first" in [`docs/02_setup_and_operation_guide.md`](docs/02_setup_and_operation_guide.md) (`docs/02`
   from here on), before going near the rig.
3. [`docs/01_theory_and_technical_reference.md`](docs/01_theory_and_technical_reference.md) (`docs/01`):
   - §1: the rig.
   - §2.4–2.6: the model.
   - §3.1–3.5: the controllers and the supervisor.
   - §4.6: safety.
   - §5: the software.
4. `docs/02` §0–6 to set up a PC and reach the Pi. Then §7 (local runs) and §8 (remote runs).
5. [`config/pendctl.conf`](config/pendctl.conf): every setting, with its unit and the reason for its value.
6. Any topic note as needed, via [`docs/README.md`](docs/README.md). Unfamiliar words:
   [`docs/glossary.md`](docs/glossary.md).

**First steps.** Steps 1–4 never move the cart.
1. Get access (§6). Clone the `control-dev` branch (`docs/02` §4) and set up the Python environment (`docs/02` §5).
2. Run the PC tests: `bash tests/unit/run_pc.sh`. Every test must pass.
3. Put the code on the Pi (`docs/02` §6.6), then run `make && make test` there. For tests on a simulated GPIO
   chip, see [`docs/stage0_3_safe_bringup.md`](docs/stage0_3_safe_bringup.md).
4. Plot a recorded run with `py/plot_run.py` (`docs/02` §7.6), for example `logs/2026-11-03T10-02-18_balance`.
   This needs the log archive (§5).
5. First motion: `./demo.sh`, after the pre-flight checklist (`docs/02` §7.2). If possible, have someone with you
   who has run it before.
6. If the rig was rebuilt, moved or rewired, work through "After a mechanical rebuild" in
   [`docs/stage1_demo.md`](docs/stage1_demo.md) before the first catch. If anything at the pivot changed, also work
   through "After a pivot change" there: re-identify the plant and check the upright offset.

## 3. Where things stand

### 3.0 Read first: the rig's Pi

The full account, the evidence and the checklist: [`docs/pi_failures.md`](docs/pi_failures.md).

- **What happened.** On 2026-11-23 the rig's Pi did not boot after a power cut (red and green LEDs solid, display
  dark, never on the network). A fresh card, the Pi alone on its own USB-C supply, and the bootloader-recovery card
  all failed: the Pi is dead, the cause unknown. It is the second Pi lost in five weeks (the first: a probe on the
  powered header, 2026-10-22). Its SD card's root filesystem was badly corrupted, the kind of damage hard power cuts
  cause.
- **Third Pi.** A replacement Pi 4 was set up on 2026-11-30 on its own USB-C supply: `setup_pi.sh --rig`, `make` and
  `make test` 114/114. On 2026-12-02 it was fitted on the board and died: an aluminium heat sink stuck on the
  A4988 had shifted and bridged its coil and logic pins. The motor driver was replaced. That is the third Pi lost in
  six weeks.
- **Now.** Another Pi was fitted on the board on 2026-12-03 and worked. Read over SSH on 2026-12-10: a **Raspberry Pi
  3 Model B** (1 GB), bookworm 32-bit, SSH host key ED25519 `SHA256:S7XrJMbc5dcA+S4I1Se6JW9/1XXfxZ4pFMQ+j/45Fg0`
  (`docs/02` §6.2, `docs/pi_failures.md` §3), set up as `setup_pi.sh --rig` leaves it, `make test` 118/118. **Not
  recorded yet:** the new driver's Vref, and whether the board was measured with no Pi first. **TODO (handover):**
  record them here and in `CLAUDE.md`.
- **Before the next Pi goes on the board,** check that nothing conductive can touch the A4988's pins, then measure
  the board with no Pi fitted: 5 V at C4 +, 3.3 V at R3's 3.3 V end, VMOT
  at C5 + (black lead on J2's GND, never on the header; `docs/pcb_bringup.md` stages A and B). This needs a
  multimeter. The last logged measurement is from 2026-10-30.
- **Until the checks above are recorded,** only steps 1–4 of "First steps" (§2) should be done.
- **Data.** The card held 97 run folders that existed nowhere else. All were recovered and copied into `logs/` on
  2026-11-26 (§5).

### 3.1 Shown on the rig

| What | Result | Run (`logs/`) | Details |
|---|---|---|---|
| Hand catches, angle-only PID (Stage 1) | RMS θ 0.08° on the first catches; a full 60 s run (the limit) on the new PCB and carriage | `2026-10-12T15-30-52_balance`, `2026-11-02T15-52-23_balance` | [`docs/stage1_demo.md`](docs/stage1_demo.md), including "Rebuild on the new PCB and carriage" |
| Swing-up by energy pumping, local | 6 of 6 handed over; 2 balanced the full 30 s (the limit) | `2026-11-03T10-02-18_balance` | [`docs/swingup_notes.md`](docs/swingup_notes.md) §8 |
| Remote balance: PID on a wired PC, 4 ticks (8 ms) of constant delay | 60 s at RMS θ 0.099°, as good as local; 172 907 replies, none lost | `2026-11-03T14-32-03_balance` | [`docs/remote.md`](docs/remote.md) |
| Remote swing-up: pumping on the Pi, balance on the PC | 5 of 7 handed over; 2 balanced 30 s | `2026-11-03T15-32-17_balance` | [`docs/remote.md`](docs/remote.md) |
| Stage 3b (cart loop with integral, hand-over speed gate), local swing-up | 6 of 7 handed over; 3 balanced 30 s | `2026-11-04T10-16-08_balance` | [`docs/stage3_cascade.md`](docs/stage3_cascade.md), "Rig sessions" |
| Stage 3b, remote swing-up on the wired lab network | 4 of 4 hand-overs balanced 27–30 s | `2026-11-04T10-35-46`, `13-51-05`, `13-58-44` | `docs/stage3_cascade.md`, "Rig sessions 2026-11-04 (from 10:35) to 11-20" |
| Stage 3b swing-up over 37 sessions (11-04 to 11-20), mostly remote | 71 of 85 runs handed over; 20 balanced 30 s, 29 ended within 2 s | listed in the note | `docs/stage3_cascade.md`, same section |
| Stage 0.9 block B0 (tool check at the proven limits) | 3 reps at 2 m/s² and 0.3 m/s, all within ±1 µstep | `2026-11-23T11-11-42_actuator` | [`docs/stage0_9_actuator.md`](docs/stage0_9_actuator.md) |
| Evolved network (ENS³) as the remote balance controller, swing-up: the PID catches the hand-over, the network takes over | 2 of 2 balanced the full 30 s; the network took over after 1.11 s and 1.29 s; RMS θ 0.6–0.7°, against about 0.4° for the local PID (two runs each: a demonstration, not a ranking) | `2026-12-05T19-14-03_balance` (local PID for comparison: `2026-12-05T18-24-02_balance`) | [`docs/neuro_sim.md`](docs/neuro_sim.md) §8 |
| Stage 0.9 blocks B0–B5b on the fourth Pi | a_rel ≥ 10 m/s² at 0.3, 0.45 and 0.6 m/s; no step lost in 52 reps. Config set to a_max 7, v_max 0.42 (70 %); B4 (0.8 m/s) and B6 not run | `2026-12-08T11-33-25_actuator` to `T11-55-16` | [`docs/stage0_9_actuator.md`](docs/stage0_9_actuator.md) |
| Swing-up at a_max 7 with the 28 Hz notch (`ctrl.notch_f` 28.2, on by default) | attempt 1 handed over at 15.1 s and balanced 30 s, no saturation; without the notch the 28 Hz mode grew to the full ±7 m/s² | `2026-12-08T13-32-28_balance` (without the notch: `T12-18-33`) | [`docs/notch.md`](docs/notch.md) |
| Cart gain `ctrl.cart_kx` 2.5 (config since 2026-12-10), local swing-up | 9 of 9 unpushed swing-ups balanced 30 s; median rms x 15 mm against about 49 mm at 0.6 | `2026-12-10T11-17-56_balance`, `T11-25-34` | [`docs/ml_controllers.md`](docs/ml_controllers.md) §6 |
| Plant after the pivot rework | ω₀ 4.97 rad/s, b/J 0.054 1/s, Coulomb 0.168 rad/s² (now the config defaults) | `2026-11-02T15-43-11_encoder-log` | `docs/stage1_demo.md`, "Rebuild on the new PCB and carriage" |

### 3.2 Built, but not run on the rig

- **The current defaults with hand catches.** Stage 3b is on by default and has run in 37 swing-up sessions, but
  never with hand catches (`./demo.sh`). All 5 hand catches with the earlier P-only cart loop ended at the soft
  limit. Stage 3b is the fix, but it is untested there.
- **Stage 0.9 actuator test** (`pendctl --mode actuator`, `./actuator.sh`, `py/actuator_report.py`). It was built
  and tested on the PC on 2026-11-19 (commit `94de94c`). On 2026-11-20 it was built and tested on the Pi. Mock test
  A6 then failed on loop stalls, which came from printing inside the real-time loop. Since 2026-11-23 a stall guard
  is in, the printing runs in a separate thread, and the actuator and balance mock tests pass on the Pi (28/28
  each; `make test` 114/114 then). On the rig, B0 ran on 2026-11-23 and B0–B5b on 2026-12-08 (§3.1); B4 and B6
  have not. Plan, prerequisites, rig blocks and the latest status:
  [`docs/stage0_9_actuator.md`](docs/stage0_9_actuator.md).
- **Upright-offset estimate carried between catches** (`./offset_sim.sh`,
  [`docs/offset_estimator.md`](docs/offset_estimator.md)). In progress since 2026-11-19: simulation and log replay,
  plus a port into the Pi runtime (commit `5af4951`, off by default, `./offset.sh watch|apply`). On the Pi, `make
  test` passes 113/113, and on real data the Pi's estimate equals the offline replay exactly. Whether to apply it is
  not judged yet: the first rig session (`2026-11-20T14-04-42_balance`) was spoilt when the pivot nut was loosened
  part-way through.
- **Engage on release, with the integrator pre-load** (`sup.engage_on_release`, `ctrl.preload`). Built, but off
  by default (`docs/stage1_drift.md`).
- **Evolved neural controllers (ENS³): mostly simulation** (`./neuro_sim.sh`, [`docs/neuro_sim.md`](docs/neuro_sim.md)).
  They converge on the PID without its integral and do not beat it. On the rig only one use has run: the network as
  the remote balance controller after a PID catch (`./neuro_remote.sh`, two swing-ups on 2026-12-05, §3.1). Not run
  on the rig: the network from the first sample (`--catch none`, hand catches only). Alone it cannot take a swing-up
  hand-over (1 of 63 in simulation).
- **PCB bring-up stages D and E** (`./pcbtest.sh D|E`, [`docs/pcb_bringup.md`](docs/pcb_bringup.md)). Never logged,
  although the board has run the rig since 2026-11-02.

### 3.3 Open problems, most important first

1. **Actuator limits (Stage 0.9).** Measured on 2026-12-08 (§3.1), and the config now balances at a_max 7 m/s² and
   v_max 0.42 m/s (swing-up pumping stays at 0.3 m/s). The reasoning below was written for the old limits of
   a_max 2 m/s² and v_max 0.3 m/s, and shows why the limits, not the controller, were what limited balancing:
   - In simulation, 45 starts are lost by both the PID and the evolved controllers. At today's limits, 22 of them
     cannot be caught by any controller.
   - At 3 m/s² and 0.5 m/s, 28 of the 45 become robustly catchable: about 94 % success, against 86 % for the best
     possible controller at today's limits (`docs/neuro_sim.md` §6).
   - Better control buys at most about 1 point.

   Still open from "Before the first 0.9 motion" in `docs/stage0_9_actuator.md`:
   - record the A4988 Vref (it is 0 in every `meta.json` of 2026-12-08);
   - fit a motor-only power cut, with a bulk capacitor at VMOT;
   - pad the end stops.

   The 1 A VMOT fuse may blow during hard acceleration tests. Gate B's PENDING rows and the catch and swing-up
   studies have not been re-run at the new limits.
2. **The upright reference shifts from day to day.** The fitted offset was +0.08 counts on 2026-11-03 and +1.2 to
   +1.4 counts on 2026-11-04. An offset δ makes the cart accelerate steadily (about g·δ). The Stage 3b cart integral
   copes with up to about 1.5 counts; at 2.5 counts only 5–10 of 29 simulated hand-overs survive
   (`docs/stage3_cascade.md`). A possible fix is to estimate the offset online (`docs/01` §3.8, "State estimation").
   A first version runs on the Pi in watch mode, and is not yet judged on the rig (`docs/offset_estimator.md`).
3. **The swing-up speed gate lets through hand-overs it should refuse.** It evaluates the low-pass filtered angle,
   about 16 ms old, which shifts the predicted cart speed by about 35 mm/s toward passing. Recomputed with the
   current angle, 26 of 83 rig hand-overs were above the 70 mm/s limit, and 19 of those ended within 2 s: most of
   the short balances. **Fixed in the code on 2026-11-30** (the gate now uses the current angle; PC tests 115/115),
   not yet built on the Pi or run on the rig. In a closed-loop simulation the fix removes a few quick losses but
   refuses about as many hand-overs, so run success changes by −3 to +5 points, within noise. It corrects the
   gate; it does not by itself make swing-up reliable (`docs/stage3_cascade.md`, "Rig sessions 2026-11-04 (from
   10:35) to 11-20").
4. **The cart wanders while balancing after a swing-up.** Of the 42 swing-up balances from 11-04 to 11-20 that
   lasted over 2 s, 18 still ended at a soft limit before 30 s, most after 4–11 s. The hand-over gate also ignores
   the cart position: one run was accepted at x = +68 mm (`docs/01` §3.8).
5. **The ~28 Hz vibration.** A mode at 28.1–28.6 Hz, cause unknown. At a_max 7 it grew to the full command range
   in a swing-up (2026-12-08); a notch on the PID output (`ctrl.notch_f` 28.2, on by default, `docs/notch.md`) stops
   that, and the cause is still not found:
   - It stays at that frequency whatever the cart speed, so it is not the belt teeth or the step rate.
   - It does not ring when tapped with the motor off, so it is probably on the drive side
     (`docs/stage1_demo.md`, analysis of 2026-10-26).
   - It is still there on the new carriage. On 2026-11-19, `py/osc_speed.py` was run on `2026-11-02T15-52-23`,
     `2026-11-03T10-02-18` and `2026-11-04T10-16-08`. It found peaks at 27.8–28.6 Hz in open-loop moves and during
     swing-up.
   - It found none while balancing, where the velocity filter's cut-off (`ctrl.est_fc`) is 14 Hz. It was lowered
     from 20 Hz because the mode grew in some balance runs.
6. **Gates B and C are open.**
   - The Gate B report ([`docs/gateB_report.md`](docs/gateB_report.md)) is a draft waiting for 0.9. Its numbers
     use the original pivot and the 20 Hz filter.
   - Gate C needs `docs/stage1_report.md`, which was never written. Its data tool, `py/stage1_report.py`, exists.
7. **Smaller loose ends.**
   - GitHub's `main` was old and inconsistent (its Pi code spoke remote protocol v1, its `py/remote_ctrl.py` v4). It
     was merged up to `control-dev` on 2026-12-10; keep working on `control-dev` (`docs/02` §4.2).
   - The encoder reader once stalled for 7.3 ms during a fast spin. It was never explained
     (`docs/stage0_6_7_10_results.md`).
   - `pendctl --mode remote-sim` with the reworked pivot's friction sticks the simulated rod: pass
     `--set plant.coulomb=0`. A 10-minute confirming run at `remote.delay_ticks` 4 is also still open
     (`docs/remote.md`, "Open").
   - Remote mode from another network (PC at 10.128.110.x, 11-06 to 11-18) had round trips up to 28 ms against the
     8 ms delay, and two balances ended on the link. The delay was never re-chosen for that network
     (`docs/remote.md`).
   - Something changed at the rig between 11-09 and 11-18: the track span shrank by about 8 µsteps and the swing-up
     behaved differently. Nothing records what (`docs/stage3_cascade.md`).
   - An encoder fault latches for the rest of the session: quit and restart (`docs/02` §10).
   - 18 rig runs of 2026-10-13 to 11-03 are listed in `docs/run_index.md` but discussed in no note.
   - 13 places in `docs/01` and `docs/02` are marked "TODO / unverified"; most need a measurement on the rig.

### 3.4 What was tried, and what it taught

- **Angle-only control cannot keep the cart on the track.** Any upright offset or release momentum carries it to a
  soft limit (`docs/stage1_drift.md`). Hence the cart loop (Stage 3).
- **A P-only cart loop parks the cart at g·δ/kx.** For a 1.3-count offset that is about 0.13 m: the soft limit.
  Hence the integral (Stage 3b).
- **Hand-overs with the cart near v_max end within 0.2–0.5 s.** Hence the speed gate `swingup.v_sw` (Stage 3b).
- **The swing-up arrival needs about 1 % energy precision.** `swingup.e_ref` 0.02 with `swingup.u_sw_deg` 3 gave
  0 of 4 hand-overs. `swingup.e_ref` 0.01 with `swingup.u_sw_deg` 5 gave 6 of 6 (`docs/swingup_notes.md` §8).
- **A support bearing added on the encoder shaft raised the pivot friction 27-fold.** The start-up calibration then
  never accepted. Realigning the bearing brought the friction down to 14× the original. Re-identify the plant after
  any change at the pivot (`docs/stage1_demo.md`, "Rebuild on the new PCB and carriage", and the procedure in
  "After a pivot change").
- **Loosening the pivot nut moved the hanging reference by about 1.9 counts** (`2026-11-20T14-04-42_balance`), and
  that spoilt the session's offset estimates. Fix the pivot first, then identify and calibrate
  (`docs/stage1_demo.md`, "After a pivot change").
- **A toothed idler would not cure the 28 Hz mode.** The spectrum has no belt-tooth line (`docs/stage1_demo.md`).
- **v_max 0.4 m/s fails the soft-limit braking check** on this track (`docs/swingup_notes.md` §8).
- **Evolved neural controllers rediscover the PID** and do not beat it (`docs/neuro_sim.md`).
- **Remote mode is only as good as the network.** On the wired lab network it matched local control; from another
  network the same delay was too short (`docs/remote.md`). Measure a new network before trusting it.
- **Incidents behind the safety rules in §4:**
  - 2026-10-08: a stale binary moved the cart.
  - 2026-10-22: a probe on the powered 40-pin header killed the rig's Pi.
  - 2026-10-22: a bench supply in constant-current mode at 2 A burned inductor L1 on the PCB (`docs/pcb_bringup.md`).
  - 2026-11-23: the second Pi died after a power cut, cause unknown. Three weeks of runs existed only on its SD card
    (`docs/pi_failures.md`).
  - 2026-12-02: the third Pi died when fitted on the board: an aluminium heat sink stuck on the A4988 shifted and
    bridged its coil and logic pins (`docs/pi_failures.md`).

### 3.5 Next steps (draft)

**TODO (handover):** confirm, reorder or replace this list. Add what you would do with another month, and why.

The draft follows the evidence above and a review of controller options on 2026-11-19:
1. **Finish Stage 0.9.** Blocks B0–B5b are done and a_max and v_max are set (2026-12-08). What is left: B4 and B6,
   the Vref, the motor-only cut, and closing Gate B with the current plant and limits.
2. **Keep the upright offset across catches and sessions.** First, carry the Stage 3b integral's settled lean over
   as the trim. Then add a Kalman filter on θ, θ̇ and the offset, with the commanded acceleration as a known input.
   Validate it offline on logged runs first. A first version is in progress: it estimates the offset during each
   balance and applies it as the trim at the next catch (`docs/offset_estimator.md`).
3. **Swing-up: control the arrival.** The speed gate is fixed in the code (§3.3, item 3), but simulation expects
   little from it on its own. Add the predicted cart position to the gate, and adapt `swingup.e_ref` from run to
   run. On the rig, judge each change by the share of runs that balance 30 s (20 of 71 hand-overs before).
4. **Remote mode: a state predictor on the PC** over the 4–6 commands in flight. Built and tested in simulation
   and on the PC (`docs/delay_predictor.md`, `py/remote_pred.py`); not yet run on the rig. Three learned remote
   controllers (PPO, MPPI, DAgger; `docs/ml_controllers.md`) are in the same state.
5. **LQR/LQI as the building block.** MPC only after 0.9 has measured the real limits; re-run
   `py/headroom_study.py` first.
6. **Write `docs/stage1_report.md`** for Gate C.

Each new controller gets its own mode and its own launcher script, next to `demo.sh`, `remote.sh` and `swingup.sh`.
It is built and tested in simulation first; `docs/01` §3.8 describes the pattern.

## 4. Rules that are not optional

The full lists are "Safety first" in `docs/02`, §4.6 of `docs/01`, and the working rules in `CLAUDE.md`.
- **Nothing that can move the cart runs** without the pre-flight checklist (`docs/02` §7.2), with the rocker switch
  within reach.
- **Before building, `rm -f` the old binary.** Chain the build and the run with `&&`, never `;`.
- **Never put a probe on the Pi's 40-pin header while anything is powered.** Use these test points instead, with
  the black lead on J2's GND:
  - 5 V: C4 +.
  - 3.3 V: R3's 3.3 V end.
  - VMOT: C5 +.
- **Run the bench supply in constant-voltage mode only.**
- **Edit on the PC, commit, then `git push pi control-dev`.** Never edit on the Pi. Never push to `upstream`.
- **After any mechanical change, re-commission before the first catch.** See "After a mechanical rebuild" and,
  for the pivot, "After a pivot change" in `docs/stage1_demo.md`.
- **After anything unexpected, check that the motor driver is off.** `pinctrl get 24` must read high
  (`docs/02` §7.5).
- **Protect the SD card.** When there is time, `sudo shutdown -h now` before the rocker switch. Copy the logs to the
  PC after every session (`py/fetch_runs.py`), then run `py/run_index.py` (`docs/pi_failures.md`).

## 5. Where everything is

| What | Where | Notes |
|---|---|---|
| Code, docs, config | GitHub `simoncorazza7/Pendulum`, branch `control-dev` | Private, on a personal account (§6). `main` was merged up to it on 2026-12-10. |
| The Pi's copy | `pendel@pendel.local:~/Pendel-main` (git remote `pi`) | Updated only by `git push pi control-dev`. Its tree must stay clean. On the Pi fitted 2026-12-03 (§3.0), a Raspberry Pi 3 Model B; its SSH host key is in `docs/02` §6.2. |
| Settings | `config/pendctl.conf` | `--set key=value` overrides a key for one run (`docs/02` §9). |
| Run logs | `logs/`, **not in git**: about 1 GB of runs and studies | Rig runs are written on the Pi and copied to the PC with `py/fetch_runs.py`. The October runs were recorded on the Pi that died on 2026-10-22, so the PC copy may be the only one. Another 97 run folders (1.1 GB; the 2026-10-30 pcb-test-C report and the balance sessions of 2026-11-02 to 11-18) were recovered from the failed Pi's card on 2026-11-23. They are in `logs/` since 2026-11-26 (copied; the originals stay in `sdcard-check\recovered-logs` beside the repo). What each run is: [`docs/run_index.md`](docs/run_index.md), regenerated by `py/run_index.py`. **TODO (handover):** archive location. |
| Bachelor thesis (German) | PDF in the folder above the repo, not in git | Summary: `docs/thesis_notes.md`. **TODO (handover):** where a successor gets it. |
| CAD and datasheets | `cad/` in the folder above the repo, not in git | `cad/README.md`, `docs/parts_reference.md`. **TODO (handover):** move into the repo or onto a shared drive. |
| PCB design | `pcb/` (KiCad 10) | Exports (schematic PDF, BOM, layout PDF, Gerbers, drill file) are in `pcb/export/`, made on 2026-11-23 (`pcb/export/README.md`). KiCad 9 cannot open the design. |
| Browser simulator | `pendulum-lab.html` in the folder above the repo, not in git | One-file cart-pole sim with a force or stepper actuator; it can load `config/pendctl.conf`. **TODO (handover):** move into the repo. |
| Explainer of the ENS³ paper (Pasemann 1998) | A Claude Docs document on a personal account | Nobody else can open it, and it has suggested edits pending. **TODO (handover):** export it into `docs/`. |
| Original thesis code | https://github.com/lzprograms/Pendel (git remote `upstream`) | Read only; pushing there is disabled on purpose. |
| Image of the rig Pi's SD card | None usable | A raw image of the failed card (2026-11-23) is in `sdcard-check\` beside the repo, but its root filesystem is corrupt: it is evidence, not a restore image. It holds the old Pi's SSH host keys, so keep it private. **TODO (handover):** image the replacement Pi's card once it is set up. A fresh Pi can be set up with `setup_pi.sh --rig` (`docs/02` §6.6). |

## 6. Access and people

| What | Now | Before the handover |
|---|---|---|
| GitHub repository | Private, owned by a personal account. Only the owner can add people. | Transfer it to the lab's organisation, or give the supervisor admin rights. |
| Pi login | Host `pendel`, user `pendel`. The password is deliberately not in the repo. | **TODO (handover):** record who holds it. |
| SSH keys | The previous maintainer's PC key is in the Pi's `~/.ssh/authorized_keys`. | Newcomers add their own key (`docs/02` §6.3). Remove the outgoing key. |
| Network | Lab LAN with DHCP, so the address changes (seen at .100–.102). Use `pendel.local`, which resolves from PowerShell but not from Git Bash. From 2026-11-06 to 11-18 the remote PC was on another network (10.128.110.x). | **TODO (handover):** which network and PC that was. |
| Supervisor, owner of the rig | **TODO (handover)** | |
| Lab: room, keys, hours, who to ask | **TODO (handover)** | |

## 7. Handover checklist

Delete this section when every box is ticked.

- [ ] Get the rig a working Pi (§3.0). Done: the driver was replaced and another Pi was fitted and worked (2026-12-03).
      Left: record the new driver's Vref; measure the board's rails with a multimeter
      (`docs/pcb_bringup.md` stages A and B); run PCB stage C (`docs/pi_failures.md` §4).
- [ ] Commit and push `control-dev` once more at the end. On 2026-11-24 everything was pushed (up to `6f7a5ba`);
      `git log origin/control-dev..` and `git status` show anything newer.
- [ ] Archive `logs/` where the lab keeps data (it includes the logs recovered from the failed Pi's card), and fill
      in §5.
- [ ] Move or hand over `cad/`, `pendulum-lab.html` and the thesis PDF; fill in §5.
- [ ] Export the ENS³ explainer into `docs/`. Accept or reject its pending suggestions first.
- [ ] Transfer the GitHub repository or add an admin. Record who holds the Pi password. Remove your SSH key from
      the Pi.
- [ ] Image the replacement Pi's SD card once it is set up, and record where the image is.
- [ ] Add photos to `docs/img/`:
  - the rig from the front, with +x, LEFT and RIGHT marked;
  - the PCB, with the powered test points circled;
  - the power path, with the rocker switch.
- [ ] Record a short video of one full session: power on, SSH, `./demo.sh`, a catch, stop, fetch the logs.
- [x] Export the PCB: schematic PDF, Gerbers, BOM (`pcb/export/`, 2026-11-23).
- [x] Write the rig sessions of 2026-11-02 to 11-20 into their topic notes (2026-11-30). Write later sessions into
      their topic notes too, with one dated line in `docs/status_log.md`.
- [ ] Say what the 2026-11-04 to 11-18 sessions were for, which PC and network the remote runs used, and what
      changed at the rig between 11-09 and 11-18 (the TODOs in `docs/stage3_cascade.md`).
- [x] Make `CLAUDE.md` work for the next person (2026-11-30): operator-neutral, with "the operator" and "the
      maintainer" as roles; its run-by-run log moved unchanged to `docs/status_log.md`.
- [ ] Fill in every **TODO (handover)** in this file, and confirm §3.5.
- [ ] Run one supervised `./demo.sh` session together with the successor.
