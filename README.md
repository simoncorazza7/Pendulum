# Pendel

Cart-pole (inverted pendulum) rig: a stepper-driven cart on a rail, a pendulum on a quadrature encoder, and a
Raspberry Pi 4 on a custom carrier PCB running a 500 Hz C++ controller (`pendctl`). The controller runs either on
the Pi (local mode) or on a PC over UDP with a constant delay (remote mode).

## Documentation

- **New here? Start with [HANDOVER.md](HANDOVER.md):** where the project stands, the open problems, where everything
  is, and access.
- [Theory and technical reference](docs/01_theory_and_technical_reference.md): the rig, the physics and model,
  PID and cascade control, latency, hardware and pinout, software architecture, the remote protocol.
- [Setup and operation guide](docs/02_setup_and_operation_guide.md): installing git and Python, getting the code,
  reaching the Pi, running local and remote mode safely, changing settings, troubleshooting, cheat sheet.

Also: `CONTROL_BRIEF.md` (the project brief), `CLAUDE.md` (rules and conventions for Claude Code sessions), and the
design notes and measurements in `docs/`. [docs/README.md](docs/README.md) lists every document and says which are
current and which are dated records.

## Photos and videos

- [photos/](photos/): photos of the build, in order: mechanics, carrier PCB on the plate, wiring, the powered rig, and the electronics enclosure.
- [Build videos](https://github.com/simoncorazza7/Pendulum/releases/tag/build-videos): two videos of the rig, attached to a GitHub Release because they are too large for the repository.
