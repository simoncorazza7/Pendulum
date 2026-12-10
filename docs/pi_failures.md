# Rig Pi failures (2026-10-22, 2026-11-23 and 2026-12-02)

Status: **Record**, written 2026-11-30, updated 2026-12-10. Three Raspberry Pis have died in the rig in six weeks.
The first and third deaths have a known cause; the second does not. This note collects the evidence, what was
ruled out, and what to do so the next Pi does not go the same way. How to operate the rig safely is in `02_setup_and_operation_guide.md`; the
board's power path and test points are in `pcb_bringup.md`.

| | Pi 1 (original, 1 GB) | Pi 2 (Pi 4B Rev 1.5, 4 GB) | Pi 3 (Pi 4B Rev 1.5, 4 GB) | Pi 4 |
|---|---|---|---|---|
| In the rig | until 2026-10-22 | 2026-11-02 to 11-23 (set up 10-23) | 2026-12-02 (set up 11-30) | on the board since 2026-12-03 |
| Failure | 2026-10-22: a probe across header pins 1–2 | 2026-11-23: did not boot after a power cut | 2026-12-02: failed on the board | — |
| Symptom | spark; red LED on, green dark or solid, no HDMI, no Ethernet link, also alone on USB-C | red and green LEDs solid, 7" display dark, never on the network, also alone on USB-C | not recorded | — |
| Cause | 5 V on the Pi's 3.3 V rail | **unknown** | an aluminium heat sink on the A4988 shifted and bridged its coil and logic pins | — |
| Data lost | none known; the October logs had been copied to the PC | none: the 97 run folders that were only on its card were recovered | none known | — |

The LED signature was the same both times. It does not tell a dead Pi from an SD card it cannot boot from, which is
why the second failure needed the card checks below.

## 1. 2026-10-22: a probe across header pins 1 and 2

During PCB bring-up stage B the board first had no 5 V. After that was fixed, a multimeter probe touched header
pin 1 (3.3 V) and pin 2 (5 V) at once with the Pi powered on the board. That puts 5 V on the 3.3 V rail, which feeds
the SoC's I/O and the SD card. The Pi never booted again, with or without the board.

The same day, the bench supply in constant-current mode at 2 A burned out L1 on the board (`pcb_bringup.md`).

What came of it:
- The rule **never put a probe on the 40-pin header while anything is powered**, and three safe test points with
  the black lead on J2's GND: 5 V at C4 +, 3.3 V at R3's 3V3 end, VMOT at C5 + (`pcb_bringup.md`, `02` "Safety
  first", `../HANDOVER.md` §4).
- Run the bench supply in constant-voltage mode only.
- Pi 2 was set up on 2026-10-23 with `setup_pi.sh --rig`. The plan was to fit it only after a re-check of the board
  without a Pi. That re-check was not logged; the first logged readings with Pi 2 on the board are the stage C test
  of 2026-10-30.

## 2. 2026-11-23: Pi 2 stopped booting

### What happened

| Time (local) | Event |
|---|---|
| morning | Normal work over SSH: `make -j3`, mock tests on the gpio-mockup chip. A read-only check at 09:59 showed `throttled=0x0` (no under-voltage), the SD card as a 14.6 GiB SDHC card named "NCard" (no brand), and an ext4 "orphan cleanup on readonly fs" line in the kernel log. That line is what an earlier hard power cut leaves behind. |
| 10:23–11:01 | Balance mock tests (`run_balance_mock.sh`, nothing moves). |
| 11:11 | Stage 0.9 block B0 on the rig: 3 reps at 0.3 m/s and 2 m/s², all within ±1 µstep (`stage0_9_actuator.md`). |
| 11:12 | Last contact from the PC (copying the B0 log). |
| 11:17–11:18 | A desktop (GUI) shutdown ran: the card's logs show fake-hwclock, wtmp, rfkill and lightdm writing their shutdown entries. The final unmount of the root filesystem never finished, so power was lost in the last seconds of the shutdown, or it hung. The rig was switched off with the rocker switch, which also cuts the Pi. |
| ~15:00 | Rig switched on. Red and green LEDs solid, the display dark, the Pi never on the network. A power cycle changed nothing. |

### The SD card, checked the same afternoon

The card was imaged on the PC and checked from the image:
- **The flash is healthy.** Every sector read (0 unreadable, 48 MB/s). Only about 12 GiB had been written since it
  was flashed on 2026-10-06, so it is not worn out.
- **The boot partition is fine.** The MBR and the FAT boot partition read completely; `cmdline.txt` points at the
  right root partition; both FAT copies are identical. Only the "dirty" flag was set (Windows calls it "Full Repair
  Needed").
- **The root filesystem is badly corrupted.** `e2fsck` on a scratch copy of the image fixed about 4,100 corrupt
  directories, 1,200 garbage inodes and 12,700 inodes with cross-linked blocks. The damage sits in the most recently
  written files. That is typical of an SD card losing power while writing. Whether it happened in the one power cut
  of 11-23 or built up over several cannot be told.
- **The Pi never reached its root filesystem that afternoon.** The ext4 journal-recovery flag was still set, so
  nothing had mounted or checked the root since the morning. A corrupt root filesystem alone does not explain a dark
  display: the Pi should still have started booting from the intact boot partition.

### Tests on 2026-11-24

| Test | Result |
|---|---|
| A freshly flashed card (Raspberry Pi OS bookworm, 32-bit) | no display, never on the network |
| The Pi alone on its own USB-C supply, no board | no boot |
| The Pi 4 bootloader-recovery card (Raspberry Pi Imager: Misc utility images → Bootloader → SD Card Boot) | nothing |

**Conclusion: Pi 2 is dead. The cause is unknown.**

Ruled out on the software side: no session that day ran `apt`, edited `config.txt` or `cmdline.txt`, touched the
EEPROM, or shut the Pi down from the command line.

Not ruled out: something on the board's 5 V or 3.3 V side. The last readings are from the stage C test of
2026-10-30 (`logs/2026-10-30T14-01-07_pcb-test-C`, 39 pass, 0 fail): 5 V at C4 +, 3.3 V at R3 under the CPU load
test, `get_throttled` 0x0. Nothing has been measured since.

### Data

The card held 97 run folders (1.1 GB) that existed nowhere else: the only PCB stage C report, and the rig sessions
of 2026-11-02 to 11-18. All were recovered intact from the image (one folder, `2026-11-18T13-12-40_balance`, was
already empty, probably an aborted start) and copied into `logs/` on 2026-11-26, checked by SHA-256. The run
catalogue lists them: `run_index.md`.

The image and the recovered originals are outside the repository, in `sdcard-check\` next to it:
`rig-pi-sd-2026-11-23.img` with its SHA-256 beside it, and `recovered-logs\`. **Keep the image private:** it holds the
old Pi's SSH host keys. It is evidence, not a restore image.

## 3. Pi 3 (2026-11-30 to 12-02) and Pi 4 (from 2026-12-03)

### Pi 3

A Pi 4B Rev 1.5 with 4 GB, on a new 32 GB card with Raspberry Pi OS bookworm, 32-bit (the code uses libgpiod v1;
Raspberry Pi OS Trixie ships only v2). Host `pendel`, user `pendel`, as before.

Set up and burnt in on its own USB-C supply first: `setup_pi.sh --rig`, a reboot (`pinctrl get 24`
reads `op hi`: driver off), `git push pi control-dev`, `make` with 0 warnings, `make test` 114/114.

It had a new SSH host key (ED25519 `SHA256:pCGGP1Ox2P5+4g0XUuzbphNK/RjUOrrL7iTAvbRg5iI`). On the PC, remove the
old one with `ssh-keygen -R pendel.local` before the first login (`02` §6.4).

Pi 3 was fitted on the board on 2026-12-02 and failed there. The cause was an aluminium heat sink stuck onto the
A4988 that day: it shifted and bridged the driver's coil pins to its logic pins, and that killed the Pi. The motor
driver was replaced. Readings from the 12-02 session, with the Pi removed and the encoder and switches unplugged:
5 V was 5.04 V, 3V3 was 0 V, and there were no shorts. They were taken after the failure and were not logged. The
failure's symptoms were not recorded.

### Pi 4 (from 2026-12-03)

Another Pi was fitted on the board on 2026-12-03 and worked. Read over SSH on 2026-12-10 (nothing changed on it): a
**Raspberry Pi 3 Model B** Rev 1.2 (4 cores, 1 GB), ED25519 host key
`SHA256:S7XrJMbc5dcA+S4I1Se6JW9/1XXfxZ4pFMQ+j/45Fg0`; Raspberry Pi OS bookworm, 32-bit armhf, kernel
6.12.119+rpt-rpi-v7 with voluntary preemption
(`CONFIG_PREEMPT_VOLUNTARY`; Stage 0's Pi 4 ran a 64-bit PREEMPT kernel, `stage0_discovery.md`, so
`stage0_5_timing.md` was not measured on this Pi); g++ 12.2, Python 3.11.2, libgpiod 1.6.3. Its setup is what
`setup_pi.sh --rig` leaves (`gpio=24=op,dh` in config.txt, GPIO24 `op hi` two minutes after boot, user `pendel` in
group `gpio`). `build/` holds `make`'s binaries of `51b3c67`, up to date, and that `unit_tests` passed 118/118 at the
config's values (run in a copy of the config and goldens: `ml_controllers.md` §6). **Not recorded yet:** the new
A4988's Vref, and whether the board's rails were measured with no Pi fitted first. **TODO (handover):** record them
here and in `CLAUDE.md`.

## 4. Before the next Pi goes on the board

Three Pis have died. The first and third had a cause on the board (a probe, a heat sink short); the second has none
known. The board's rails were last logged on 2026-10-30. So:
1. **Look at the A4988 first.** Nothing conductive may be able to touch its pins: a heat sink must be insulated and
   fixed in place (Pi 3 died of one that was not).
2. **Measure the board with no Pi fitted** (`pcb_bringup.md` stages A and B; this needs a multimeter). Black lead on
   J2's GND. 5 V at C4 +, 3.3 V at R3's 3V3 end, VMOT at C5 +. Never on the header while powered.
3. Mount the Pi with the rig off. Switch on, and check from the PC: `vcgencmd get_throttled` must read
   `throttled=0x0`, and `pinctrl get 24` must read high (driver off).
4. Run the PCB stage C test (`./pcbtest.sh C`) and keep its report: it is the new baseline.
5. Image the card once everything works, and record where the image is (`../HANDOVER.md` §5).

## 5. Practice that protects the card and the Pi

- **The rocker switch cuts the Pi too.** Every hard power cut risks the SD card. When there is time, shut the Pi down
  first: `sudo shutdown -h now` over SSH, then wait until the green LED has stopped flashing (about 10 s) before the
  rocker. The 11-23 shutdown lost its final unmount, which is what waiting avoids.
- **In an emergency, use the rocker anyway.** The card is replaceable; a person or the rig is not.
- **A motor-only cut** (planned before the aggressive Stage 0.9 blocks, `stage0_9_actuator.md`) would let an
  emergency stop leave the Pi running.
- **Use a branded card** (A1 or A2 class), not a no-name one.
- **Copy the logs to the PC after every session** (`py/fetch_runs.py`), then regenerate the run catalogue
  (`py/run_index.py`). Three weeks of rig sessions existed only on the card that failed.
- **Keep a card image** of a working setup, so a failure costs a re-flash, not a day of setup.
