# Status log (2026-10-08 to 2026-11-23)

Status: **Record.** This is the run-by-run Status section that `CLAUDE.md` carried until 2026-11-30, moved here
unchanged so that `CLAUDE.md` can stay short. It was written during the sessions themselves, by and for the
operator of the day, so it names that person and uses shorthand. The topic notes in `docs/` have the same results
written out (`README.md` says which note covers what); the runs themselves are catalogued in `run_index.md`; the
words are explained in `glossary.md`.

Not in this log: the 37 rig sessions of 2026-11-04 (from 10:35) to 11-20, written up only on 2026-11-30, in
`stage3_cascade.md` and `remote.md`; the Pi failure of 2026-11-23 and the replacement Pi of 11-30 in full, in
`pi_failures.md`.

From 2026-11-30, add new entries at the end, dated, one bullet per session: what ran (run folder), the result, what
changed, and what is next. Write the details into the topic note.

## Entries
- Claude runs on a Windows PC and drives the Pi over SSH (host key ED25519
  SHA256:S7XrJMbc5dcA+S4I1Se6JW9/1XXfxZ4pFMQ+j/45Fg0, the Pi on the board since 12-03; the entries below name the earlier Pis). Tests: `bash tests/unit/run_pc.sh` / Pi `make test` (106, both, 11-20).
  Pi = 192.168.0.101 on the lab LAN (DHCP; .100-.102 seen); pendel.local resolves only from PowerShell/Windows ssh, not Git Bash.
- Done: 0.1–0.5 (scope check passed 2026-10-09), Gate A. GPIO24 held high from boot (`gpio=24=op,dh`).
- E-stop: the rocker switch (cuts motor AND Pi); a motor-only switch (+ bulk cap at VMOT) before the aggressive 0.9 runs.
- **New PCB soldered 2026-10-21** (KiCad in `pcb/`; same pin map; TSR 3-2450 5 V, MS1/MS2 on board). Bring-up A-E:
  `docs/pcb_bringup.md`, `./pcbtest.sh C|D|E` (virtual board: `tests/pcb/run_pcb_fake.sh`). Not yet run on the rig.
  2026-10-22: stage B had no 5 V (fixed; readings not reported); then the **rig Pi 4 died** (probe spark across header pins 1-2, Pi on the
  board): red on, green dark/solid, no HDMI even on USB-C. Earlier, 2 A in bench-supply CC mode burned L1 (U1 may have
  seen >30 V). 10-23: new Pi set up (`setup_pi.sh --rig`, GPIO24 op hi at boot, make + 88 tests OK), NOT on the PCB until
  the board re-check passes (Ω at J2+/C6+/C4+, 5 V at C4+ with no Pi).
- 0.5 (`docs/stage0_5_timing.md`): loop p99 6/35 µs idle/load; step edges p99 ≤ 12 µs. SoC heatsink fitted 10-09.
- C++ core mirrors Python with golden tests (pid, supervisor, units, swingfit, estimator, SimHw); `docs/model_derivation.md`.
- **c_bottom must be re-found after every program start** (no index): small swing + `core::fitOffset`.
- 2026-10-09 (`docs/stage0_6_7_10_results.md`): CPR = 2400 exact, no lost edges, c_bottom repeatable ±0.13 counts.
  **Plant: ω₀ = 4.931 rad/s (L_eq 0.4035 m), b/J 0.024 1/s, Coulomb 0.0117 rad/s²** (config `plant.*`). Open: 7.3 ms reader stall.
- 2026-10-09 first motion (0.8): right switch at low pos; θ sign by hand (theta_sign = +1); EN verified (3.3 V at ENABLE).
  Afternoon (`docs/stage1_damp.md`): start-up swing calibration, `--mode shadow` / `--mode damp`; on the rig shadow,
  0.10 pulse (gain 93 %, signs confirmed), hanging damping (decay 1.02 vs 0.99 1/s). Stage 1 steps 1-2 done.
- Drift (`docs/stage1_drift.md`): v_inf = v + L_eq*theta' + g*int(theta) at engage; i_delay 0; a hand holding the rod after
  ENGAGED ~90 mm/s per 50 ms (`py/hand_hold.py`). Engage on release + pre-load built but OFF. Reference offset -> trim.
- 0.11: BD+LP2 20 Hz (`docs/stage0_11_estimators.md`). Open for Gate B: 0.9 with the new PCB; 0.6b.
- 2026-10-12: 0.12 validated on the rig data (`py/sim_validate.py`); **Gate B draft `docs/gateB_report.md`**
  (PID wc=2w0, LP2 20 Hz: GM [0.25, 6.9], PM 50 deg, DM 48 ms; catch region set by actuator limits). PENDING 0.9.
  2026-10-14 **zeta 0.7 kept**: Ms minimal at 0.6-0.7; zeta 1 doesn't remove the catch overshoot (integrator);
  Ts 2 ms: w_gc*Ts = 0.036 (Gate B appendix; py/zeta_study.py, zeta_sweep.py, ts_study.py).
- 2026-10-12 **balance session** (`rt::Session` + `rt::Mover`, `./demo.sh`, `docs/stage1_demo.md`): homing with span check
  (6104 usteps = 1/8 step), shaped moves (one period T0), switch-touch re-centre (step-loss audit), a_max 2 / v_max 0.3,
  `keep_driver_on` hold. First rig catches 15-30-52: RMS theta 0.08 deg (= sim); drift from a +2.1-count offset; long runs = hand.
- 2026-10-14 `10-20-52_balance`: **trim -2.1 validated** (residual -3 mm/s^2, run 11 14.9 s untouched) -> config default.
  Open: **~28 Hz oscillation** (all runs peak 27-32 Hz; runs 2-6 grew, a_cmd saturated): suspected structural/actuator
  resonance. Tap test (motor off): no ring -> likely drive side (cart rocking/belt while driven). 10-26 `py/osc_speed.py`:
  a **fixed 28.1-28.6 Hz mode** at 15-300 mm/s, also in open-loop moves; no belt-tooth line (500/m), so a toothed idler
  won't fix it; the full-step ripple (1667/m) is visible. Old carriage only: the rig is disassembled (10-26), no new-carriage
  runs yet, so rerun it on the first ones. **est_fc 20 -> 14 Hz
  default** (0 of 7 runs grown vs 3 of 17; PM 46, DM 43 ms). **Trim -1.6** (5 sessions, start-to-start scatter ~0.5
  counts). Limit now: release momentum (+80..100 mm/s).
- 2026-10-14 **swing-up built** (`rt::SwingUpRuntime`, `./swingup.sh`; energy from LP2(theta)). Rig 11-36-43: **7/7 swung
  up and handed over** (18-19.5 s), energy out 7/7; balance 0.25-11.6 s: cart at 70-110 mm/s at hand-over -> soft limit.
  Tuned e_ref 0.007, u_sw 3. Real fix: Stage 2 cart feedback.
- 2026-10-19 **remote controller** (Stage 2b, `docs/remote.md`): constant delay remote.delay_ticks, shadow PID, `RemoteFault`.
  PC 82/82 (bit-exact = delay line under jitter); WSL e2e OK; Windows PC program worst answer 0.99 ms (default priority).
  Next: wired Windows PC measurement, Pi build. 10-20: **new carriage** being fitted: re-commission first
  (`docs/stage1_demo.md` "After a mechanical rebuild": theta sign, span, trim, plant).
- 2026-11-02 rig rebuilt on the new PCB + carriage (Pi now 192.168.0.101); PCB stages C/D/E and re-commissioning not
  logged. An external support bearing was added on the encoder shaft: demo calibration never accepts. Free swing
  `11-02T15-27-20_encoder-log`: 43 deg -> rest in 16 s, **Coulomb 0.31 rad/s^2 (27x), stiction +-4.4 counts**, linear
  decay; w0 ~5.0 at small amplitude. Replayed calibration: no `calib.swing_sigma`/`plant.w0` passes (rms 5-10 counts).
  Decision: fix the bearing friction first (alignment / seals), then re-record and update `plant.*`.
  After the bearing fix, `15-43-11` (fit --t0 2 --t1 29): 43 deg -> rest in ~27 s, **Coulomb 0.168 (14x old), b/J
  0.054, w0 4.97** (A^2 coeff 0.071, ~rigid). Calibration replay: accepts at 12-18 deg with w0 4.97, swing_sigma 0.12
  (c 1.8-2.0 consistent); current defaults still reject. Sim (catch_study plant): no falls, runs reach the soft limit
  sooner (3-4.6 s vs 4-10 s). Not yet in config: pass via `--set` for the demo.
  `./demo.sh` was then run with those `--set`s: `11-02T15-52-23_balance` calib accepted (se 0.03), **span 5938 usteps**
  (new carriage, -2.7 %, inside tol), touch errors 0/1; 3 catches: 2.8 s, **60 s (max run time)**, 16.4 s -> theta sign and
  combined loop OK on the new PCB/carriage. pcb-test: only stage C logged (10-30). Next: swing-up. Estimated
  extra loss on the last approach with the new friction ~+2 % of 2w0^2 (bJ*4w0 + coulomb*pi), so e_ref 0.007 may turn
  back ~15 deg short: first run at 0.007, then raise e_ref from the measured arrival energy (`py/swingup_report.py`).
- 2026-11-03 swing-up `09-44-23_balance` (defaults + plant --sets): 2 runs, **no hand-over in 40 s, peak energy 0.92 /
  0.84**, x -53..+63 mm, |v| <= 220 mm/s. Energy balance from data.csv (input = -a theta' cos theta / 2g, a from v):
  input ~0.08-0.10/s vs loss 0.07-0.09/s at E 0.8-0.9 (model bJ*<theta'^2> + coulomb*<|theta'|> gives 0.064; old
  plant ~0.02). Next try (looser limits): a_pump 1.1, k_e 2, e_ref 0.02 (old arrival loss 0.7 % x ~3.5),
  pump_max 60; v_max kept 0.3 (0.4 fails the soft-limit + braking reach check and the move.max_speed guard).
  Result `09-52-36_balance`: pumping now reaches the top in 17-18 s (4/4), but **0/4 hand-overs**: arrivals E 0.99-1.015
  (over the top at 30-70 deg/s, or turned back at 10-11 deg), min |u| 2.9-5.6 deg vs u_sw 3; cart at x +-50..100 mm,
  |v| 150-250 mm/s at the top; all 4 ended "soft limit while pumping". Arrival ~0.7-1 % below e_ref at k_e 2 (not 2.4 %).
  **`10-02-18_balance` (e_ref 0.01, u_sw 5): 6/6 handed over** (pump 16.6-21 s, x -81..+95 mm), arrivals E 1.0008-1.0048,
  hand-over at |theta| 9.1 deg, u 1.3-3.8 deg. Balanced 2.8, 0.35, 0.36, 0.96, **30, 30 s** (balance_max). Short runs: cart
  +52 mm at +190 mm/s at hand-over (soft limit in 0.35 s). Run 5: RMS theta 0.10 deg, 0 % sat, x -65..+91; run 6: RMS
  1.19 deg, 22 % sat, 1.6 Hz, many identity-residual steps (hand? note the identity ignores the new Coulomb torque).
  **Config defaults now = these values** (11-03): plant 4.97/0.054/0.168, calib.swing_sigma 0.12 (swing ~20 deg),
  encoder.trim 0, swingup a_pump 1.1, k_e 2, e_ref 0.01, u_sw 5, pump_max 60. Session/swing-up tests simulate the new plant.
- 2026-11-03 remote (wired PC 192.168.0.103): `14-14-50_remote-sim` 42 085 replies, 0 lost, RTT p99.9 2.39 / max 4.17 ms ->
  **remote.delay_ticks 4**. remote-sim with the new plant.coulomb: the sim rod sticks at upright and the cart runs away
  (fell at 6.04 s, 3 runs); use `--set plant.coulomb=0` (gains don't use it). Next: 10-min confirm run, then `./remote.sh`.
  **First rig remote session `14-32-03_balance`** (delay 4): 3 catches 47.9 s (RMS 0.70 deg, 1.1 Hz, pushes flagged),
  5.1 s, **60 s at RMS 0.099 deg** (= local quality). Trim residual +0.08 counts (trim 0 holds). Link 5.8 min, 172 907
  replies, 0 lost; RTT p99.9 2.5 ms but clustered stalls to **13.2 ms** (at 5.9 s, 56 s): 8 late, 4 held ticks engaged,
  longest run 3 (abort at 5). Report: N=7 covers all, 6 leaves 2 single holds. Confirm sim 14-25-13 (no taps): max 9.3 ms,
  1 late; ended at the 9.5 m sim soft limit after 68.6 s (angle-only drift), not the link. -> **remote.delay_ticks 6**.
- 2026-11-03 **remote swing-up built** (`./swingup.sh --remote`; docs/remote.md "Remote swing-up"): pumping on the Pi,
  BALANCE on the PC with the constant delay; protocol v2 sends the pre-load as `i0` (old PC program: link never up).
  Sim (`py/remote_catch_study.py`, 10-02-18 hand-overs): 6 ticks no worse than local, no pre-load worse. PC 91/91.
  Pi 91/91 + e2e 4/4. **First rig run `15-32-17_balance`: 5/7 handed over, 30 s + 30 s (balance_max) remotely**, also 1.8,
  0.36, 0.18 s (cart at -41..-51 mm moving -200..-253 mm/s at hand-over). Link 180 793 replies, 0 late, 0 missed, max
  10.0 ms; |PC - shadow| = 0 (pre-load i0 arrived). Runs 4-5 never pumped up: sudden energy losses of 0.1-0.25/s (10x
  friction; run 4 at E 0.26 = 61 deg, run 5 every ~1.5 s at ~30 deg) = deliberate interference by hand. No step loss
  (touch errors 0/-1). `15-26-06`: encoder_same_type 2, both runs "encoder fault": pendulum taken off, program started,
  pendulum put back on. Not a wiring fault.
- 2026-11-03 **Stage 3 cascade built**: theta_ref = clamp(-(cart_kx x + cart_kv v)/g, +-4 deg) into the
  balance PID (`core::cascadeStep`, `control.cascade_step`, golden). Default ON: cart_kx 0.25, cart_kv 1.0 (w_x 0.5, zeta 1;
  `py/cascade_study.py`: 12/13 sim cases kept 30 s vs 0/13 angle only). Hand catches, swing-up BALANCE, remote (protocol
  v3). P outer loop parks ~0.1 m per count of reference error. PC 94/94. Not on the rig yet; 0/0 = Stage 1.
- 2026-11-04 first Stage 3 rig sessions (7853407): hand catches 08-58-08 / 09-09-03 all 5 runs ended at the soft limit
  at +139 mm after 4.7-8.7 s; swing-up local 09-15-27 0.2-18.5 s, remote 09-20-36 0.2-1.9 s. Cause 1: reference offset
  +1.2/+1.4 counts today (stage1_report; yesterday +0.08): the inner loop tracks theta_ref within 0.3 counts, but the
  P outer loop parks at g delta / kx = 0.13 m -> soft limit. Needs an outer integral (or the trim). Cause 2: hand-overs at
  +228..+242 mm/s (v_max 0.3) end in 0.2-0.5 s -> hand-over speed gate. remote.delay_ticks back to 4 (d7b9710).
- 2026-11-04 **Stage 3b built**: cart integral (kx 0.41, kv 1.0, ki 0.05, i_max 2 deg; reset per catch) + swing-up gate
  swingup.v_sw 0.07 on |v + (g/w0) u| (rig: all >= 8 s balances had <= 62 mm/s). Sim at 1.3 counts: 20/29 vs P 2/29.
  Protocol v4. PC 95/95. docs/stage3_cascade.md "Stage 3b". Not on the rig yet.
  Pi (fad2469): 95/95 after fixing a 128-byte test buffer (PARAMS 140 B overflowed it: UB, wrong value on ARM only);
  e2e 4/4 (one earlier abort = a 464 ms stall of the non-RT Python on the Pi). Rig `10-16-08` (local swing-up, Stage 3b):
  6/7 handed over, **3 x 30 s**, 3.9 / 3.5 / 0.7 s; gate refused run 5 (v_pred 106 mm/s) -> came round -> soft limit
  while pumping. Open: cart wanders +-90..136 mm while balancing; the gate ignores x (run 2 accepted at x +68 mm).
- 2026-11-19 **ENS³ neurocontrollers, simulation only** (`docs/neuro_sim.md`, `./neuro_sim.sh test` 14/14): paper reproduced only
  with output-at-once + semi-implicit Euler (explicit Euler: 2-input nets 0 %). `py/neuro/rig.py` = pendel.plant/pid_step/BdLp2
  exactly. Unseen plants, 300 x 30 s: PID + cart loop 81 %, evolved 4-input net (x, theta, v, omega; one neuron, no recurrence)
  85 % at 1.7x effort; 3-input recurrent nets fragile, not sane on replayed rig logs. No PC program, no launcher, no rig run.
  Re-evolved at the PID's effort (`--budget`, delays 4-7, late replies): 81-85 % at 0.15-0.18 m/s^2; the gains converge on
  the PID's own (a ~ 43-64 theta + 5.5 omega + 6-9 x + 7-8 v, no integral: ends 15-31 mm off centre vs 6 mm). No gain over the PID.
  Headroom (`py/headroom_study.py`, LP feasibility + oracle MPC): of 45 starts both lose, 22 uncatchable by any controller at
  a_max 2 / v_max 0.3, 20 only with zero slack, 3 robust: more PC compute buys <= 1 point. a_max 3 / v_max 0.5 (the ctrl.*
  priors) makes 28 of 45 robustly catchable (~94 %): Stage 0.9's actuator limits are the lever.
- 2026-11-19 **0.9 actuator test built** (`docs/stage0_9_actuator.md`: plan, blocks B0-B6 with commands; sizing
  `py/actuator_sizing.py`). `pendctl --mode actuator` (`rt::ActuatorTest`, `src/app/actuator_mode.cpp`, `actuator.*` keys)
  + `./actuator.sh`: homes, then ladders of out-and-back reps (return at T0 leaves the pendulum ~at rest), oneway/bang/
  chirp/table profiles, switch-touch audit after each rep (pass +-3 usteps, 4-7 repeat, >= 8 fail + skip that speed; one
  slip = 32); aborts brake at the rung's a. `py/actuator_report.py` (audit, step-generator delay, pendulum fit with
  Coulomb, 28 Hz, a_rel, 50-70 % limits), `py/actuator_replay.py` (rig a_cmd -> table). Commit 94de94c, pushed to the Pi
  11-20: make (0 warnings, 441 s) + make test 106/106 there (PC the same). Mock 13:46: A1-A5 pass (20/20 checks);
  A6 FAILED homing "tracking error": the loop stalled up to 377 ms (190 late ticks) while the Pi was busy (pendctl
  rebuilt with the offset code, then a real swing-up session at 13:55). Rerun A6 on an idle Pi. During a stall the Axis
  keeps the last ACCELERATE command, so the actuator mode now turns on a STALL GUARD (Axis::setCommandWatchdog, opt-in,
  off for main and the other modes): no command for actuator.stall_timeout (20 ms) -> the step thread brakes the cart
  at the ladder's hardest a. SimHw model + test: 0.4 s stall at 10 m/s^2 peaks at 0.40 m/s with it, 2.3 m/s without.
  reps.csv has worst_late_ms per rep. Pi 11-23 (2cc0116; 2ad3299 did not link on armhf: 64-bit atomic): make 0 warnings,
  make test 114/114. The stalls themselves came from printing in the RT loop (stdout to the SD card / an ssh pty
  blocked 0.23-1.56 s): the actuator mode now prints from a SCHED_OTHER thread via a lock-free queue (273dfb5,
  3668a12). Mock 11-23 (3668a12): 28/28, worst loop lateness 0.0 ms, 0 guard trips. The balance mode
  (demo/swingup/remote) does the same since f280ff9 (shared src/app/line_queue.h; printer SCHED_OTHER, any core).
  Mocks 11-23 (c647334): balance 28/28 (its swing now uses plant.w0 / calib.swing_sigma, 15 deg: B2-B7 had failed
  calibration since the 11-03 config), actuator 28/28, worst loop lateness 0.0 ms. Keep the Pi idle during blocks.
  Baseline: 2 m/s^2 at <= 0.3 m/s proven (22 audits <= 2 usteps). Open: Vref, motor-only cut, end-stop padding.
- 2026-11-23 **PCB exported** (`pcb/export/`, KiCad 10.0.8 command line, 82a01c2): schematic PDF, BOM, layout PDF, Gerbers, drill file.
  The design needs KiCad 10 (KiCad 9 cannot open it); the silkscreen font is substituted in the exports.
- 2026-11-23 **rig Pi stopped booting** (rig switched on ~15:00): red + green LED solid, display dark, never on the network (same
  signature as 10-22). Card imaged (`sdcard-check\rig-pi-sd-2026-11-23.img`, outside the repo, holds the SSH host keys): flash fine, ext4
  root badly corrupt, so evidence, not a restore image. The 97 run folders that existed only on the card were recovered to
  `sdcard-check\recovered-logs` (copied into `logs/` on 11-26), incl. `10-30T14-01-07_pcb-test-C` (39 PASS, 0 FAIL: 5 V at C4+ 5 V, 3V3 at R3 3.3 V,
  get_throttled 0x0; Vref not measured). 11-24: a freshly flashed card, the Pi alone on USB-C and the bootloader-recovery card all fail:
  **Pi dead, cause unknown; the rig cannot run until a replacement is fitted.** Before ANY replacement goes on the board: 5 V (C4 +),
  3V3 (R3) and VMOT (C5 +) with no Pi fitted (`docs/pcb_bringup.md` A/B, multimeter), burn the new Pi in on its own USB-C, then
  `setup_pi.sh --rig` (new SSH host key: `ssh-keygen -R pendel.local`). HANDOVER.md §3.0.

- 2026-11-30 **Remote delay predictor and swing-up arrival control** (simulation, PC only; not on the rig): `docs/delay_predictor.md` (`py/remote_pred.py` replaces `py/remote_ctrl.py` on the PC, Pi unchanged; on the 83 real hand-over states the simulated remote catches lost < 2 s drop from 28 to 8 of 63) and `docs/arrival_control.md` (`./arrival_sim.sh`: a Python mirror of the swing-up runtime replays the logged runs command for command; an e_ref learner adds 9-12 points of run success; predictor + learner 80 % against 52 % for remote runs as the rig ran them).

- 2026-12-03 **Errors on the first push and build to the Pi, and the fresh-Pi procedure written down** (docs only; nothing moved): `git remote add pi` was typed in an ssh session on the Pi (`fatal: not a git repository`; it belongs on the PC); `git push pi control-dev` asked for a password (no key on that Pi yet) and failed with `fatal: 'Pendel-main' does not appear to be a git repository` (no repository at `~/Pendel-main`); once the code was on the Pi, `make` failed on `gpiod.h` (libgpiod-dev not installed; `make` deletes the old binary first and the `&&` kept `make test` from running, so no GPIO was opened). Steps and errors: `docs/02` §6.7, with short forms in `docs/working_with_the_pi.md` and `docs/02` §10. **TODO:** `docs/pi_failures.md` §3 records the 2026-11-30 Pi as set up with `setup_pi.sh --rig`, a push, `make` and 114/114, yet this Pi had no repository and no libgpiod, so it is a re-flashed card or another Pi (not confirmed). Its host-key fingerprint, and whether `setup_pi.sh --rig` has run on it since, are not recorded.

- 2026-12-04 **New build: shorter track, span check re-based** (config + mock scripts; nothing moved on the rig from this change): a `balance` run on the rebuilt rig stopped at homing with `FAILED: track span 5788 usteps (0.434 m), expected 6104 +- 5 %` (`logs/2026-12-04T14-47-11_balance`; driver left off, GPIO24 high). The step mode was right (a wrong mode is off by 2x or more); the build is different, so the track is shorter than the old build's 5930-5941. `balance.span_usteps` 6104 -> 5788 (tol 0.05 -> 5499-6077) in `config/pendctl.conf`; the mock scripts `run_balance_mock.sh` and `run_actuator_mock.sh` now time their virtual switches for 5788. 5788 is one homing result: confirm it on the next run and re-set it if two homings differ by more than a few usteps. Not run yet: the mock tests (Pi) and the rig.

- 2026-12-05 **The evolved network as the remote balance controller after a swing-up** (PC program + simulation; nothing moved): `py/remote_neuro.py` (`./neuro_remote.sh`, 9 checks) runs `py/neuro/nets/rig4_budget_seeded.json` on the remote path in place of the PID; the Pi side is unchanged (`./swingup.sh --remote`). The network alone held 1 of 63 simulated swing-up hand-overs (they come at up to 10 deg, it was evolved within 3.5 deg), so by default the PID catches and the network takes over once |theta| < 1.5 deg, |omega| < 0.3 rad/s, |v| < 0.05 m/s for 0.5 s: 47 of 80 rigs held to balance_max, the same as the plain PID, and every run the network took over was held. Against `pendctl --mode remote-sim` on the Pi over localhost: 40 s, 0 missed, the network from 1.0 s. Over the PC's Wi-Fi both programs aborted (9-36 ms round trips): the rig run needs the wired link. `docs/neuro_sim.md` §8.

- 2026-12-05 **First rig runs of the evolved network** (`logs/2026-12-05T19-14-03_balance`, `./swingup.sh --remote` with `py/remote_neuro.py` on another, wired PC): 2 swing-ups, both handed over and balanced the full 30 s; the network took over from the PID catch after 1.11 s and 1.29 s (`remote.csv`: PC command = shadow PID until then). Against the local PID: rms theta 0.56-0.68 vs 0.37-0.41 deg, max |x| 115-131 vs 98-125 mm, mean |a| 0.18-0.20 vs 0.24-0.25 m/s^2, cart sway period 5.8 s vs 9-14 s. `docs/neuro_sim.md` §8.

- 2026-12-08 **Swing-up at the Stage 0.9 limits with the 28 Hz notch** (`logs/2026-12-08T13-32-28_balance`, commit `6833b1b`: a_max 7, balance.v_max 0.42, swingup.v_pump 0.3, `--set ctrl.notch_f=28.2`): attempt 1 handed over at 15.1 s and balanced the full 30 s, no saturation, 28 Hz band of the command at most 0.11 m/s^2 rms per 1 s (6.6 m/s^2 without the notch in 12-18-33), catch peak 0.327 m/s; attempt 2 handed over and held 9.6 s until pushed off by hand. `docs/notch.md` (Rig results).

- 2026-12-08 **The evolved network at the Stage 0.9 limits** (`logs/2026-12-08T14-00-57_balance`, `./swingup.sh --remote` + `py/remote_neuro.py`): 2 hand-overs, both balanced by the network and ended at the +x soft limit (14.5 s, 4.0 s); the sway (±110 mm, 5 s) sat ~30 mm off-centre because of a ~1-count upright offset that the PID's cart integral hides and the network cannot. `remote_neuro.py` gained the notch (default on) and `--net-a-max` (default 2.0; the rig model shows no gain from more). `docs/neuro_sim.md` §8.1.

- 2026-12-08 **The evolved network, second session** (`logs/2026-12-08T14-16-56_balance`, PC `remote_neuro.py` with the notch): 4 of 4 swing-ups handed over and balanced 30 s (sway ±75–130 mm, 5.6–6.7 s). The intended `encoder.trim` override was mistyped (`encoder.trim-=0.15°`) and silently ignored: the upright offset was +0.2 counts in runs 1–3 and −1.0 in run 4, so it moves between program starts and runs. `docs/neuro_sim.md` §8.1.

- 2026-12-09 **Three learned remote controllers, simulation and PC tests only** (no rig run; not committed yet): PPO trained in a randomised simulation of the remote path, MPPI on a model learned from the logs, and DAgger distilling a privileged MPPI expert into a network, each with its own PC program and launcher (`./ppo_remote.sh`, `./mppi_remote.sh`, `./dagger_remote.sh`; `./ml_sim.sh` for training, tests and the comparison; the Pi side unchanged). On 500 + 300 simulated test engagements all three held every hand-over, MPPI and DAgger every catch (PPO 96 %). The remote PID with the rig's cart gains held 77 % of the hand-overs, every loss at the soft limit; with `ctrl.cart_kx` 1.6 in place of 0.6 it held 98 % (simulation only, the config is unchanged). 35 checks pass (`./ml_sim.sh test`). `docs/ml_controllers.md`.

- 2026-12-10 **The cart-loop retune: the Pi's C++ unit tests and stiffer gains** (PC and the rig's Pi; nothing moved; the config unchanged; not committed): the unit tests ran with copies of the config differing only in `ctrl.cart_kx`, on the PC (0.6–2.0) and on the rig's Pi (its own `build/unit_tests` of `51b3c67` in /tmp, a binary with no GPIO), with the same failures on both: 0.6 (config) passes all, 1.2 fails 1, 1.6 4, 2.0 2. Every gain above 0.6 fails the 0.2° noise bound (on the unused BD+LP1 filter; the configured LP2 reaches it at 2.0); the others are a single-instant "cart at rest" check of a quantisation limit cycle and one variant of the offset-estimator tests, chance rather than the gain. In the remote-path simulation (PID with predictor) a stiffer loop holds more under a strong slow disturbance, 61.5, 81.5, 91.0 and 96.0 % of the hand-overs at 1.2, 1.6, 2.0 and 2.5, and the same at the rig's usual disturbance, for ~0.03° more angle rms per step; suggested 1.6 first, 2.0 if the cart still reaches the soft limit. The rig's Pi is a Raspberry Pi 3 Model B with a voluntary-preemption kernel, not the PREEMPT one Stage 0's timing was measured on (`docs/pi_failures.md` §3, `CLAUDE.md`). `docs/ml_controllers.md` §6 and §9; logs in `py/ml/runs/unit_kx/`, runs `py/ml/runs/eval_2026-12-10T*.json`.
- 2026-12-10 **Rig trial of the cart gain** (the operator's runs, the Pi's own PID, `./swingup.sh --set ctrl.cart_kx=…`, one swing-up each; `logs/2026-12-10T10-49-10_balance` to `T10-58-51`): 0.6, 1.6, 2.0 and 2.5 balanced the full 30 s; rms x 49 mm at 0.6 against 13–24 mm at 1.6–2.5 (as simulated), rms θ 0.30° against 0.34–0.53°, no overruns, no rise of the 28 Hz band; 2.0 had one +106 mm excursion at 14.3 s and recovered. 5.0 reached the soft limit at 28 s after repeated excursions; 10 and 20 diverged within 2 s. Config unchanged (0.6). `docs/ml_controllers.md` §6.
- 2026-12-10 **Batch at cart_kx 2.5** (the operator's runs, `./swingup.sh --set ctrl.cart_kx=2.5`, `logs/2026-12-10T11-17-56_balance`, `T11-25-34`): 9 of 9 unpushed swing-ups balanced 30 s (one more pushed over by hand; two attempts ended on an encoder fault the operator caused). Medians rms θ 0.39°, rms x 15 mm, max |x| 70 mm, no saturation, 28 Hz band unchanged. Config unchanged (0.6). `docs/ml_controllers.md` §6.
- 2026-12-10 **`ctrl.cart_kx` 0.6 → 2.5 in `config/pendctl.conf`** (after the rig batch; committed as `5013e5f` and pushed to the Pi, not to GitHub). `make test` with it: 116/119 on the PC (the noise bound, the cascade's at-rest instant, one offset-apply variant; `docs/ml_controllers.md` §6).
- 2026-12-10 **ENS³ re-evolved at the Stage 0.9 limits** (simulation and PC tests only; nothing moved): the §8 network alone holds 0 of 128 simulated swing-up hand-overs at a_max 7 / v_max 0.42, rescaled 43. Re-evolved on `py/ml/env.py` from it, a one-neuron network (`py/neuro/nets/stage09_4in.json`, a ≈ 60θ + 9.1ω + 15.7x + 14.0v) commands from the first sample, no PID catch: test sets 500/500 hand-overs (PID at cart_kx 2.5: 490) and 298/300 catches (300), +4 to +11 hand-overs in each stress test; the cart-integral input was never used. PC program `./neuro09_remote.sh` (18 checks incl. UDP against a fake Pi). `docs/neuro_sim.md` §9.
- 2026-12-10 **Rig: the re-evolved network held 5 of 5 swing-ups 30 s** (`logs/2026-12-10T16-13-58_balance`, `./swingup.sh --remote` with `py/remote_neuro09.py` at `34928bc` on the wired PC): it caught every hand-over itself (replay of all 75 005 replies matches the network), 0 late replies; medians rms θ 0.32°, rms x 10 mm, max |x| 18 mm against 0.40°, 15 mm, 43 mm for the PID at cart_kx 2.5 that morning, at a busier command (Σ|Δa| 24 vs 17 m/s² per s, 28 Hz band +25 %); run 5 recovered from five hand taps of 4–6° (largest excursion 138 mm). `docs/neuro_sim.md` §9.1.
