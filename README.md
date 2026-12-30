# SGL — Sharks Gamepiece Localization

An experimental gamepiece localization system for FRC team **Sharks 9199**.

I started this project with a simple question. If the robot has already seen a gamepiece, why should it have to search the entire field again just because it turned around?

SGL uses the robot's estimated field pose and camera observations to maintain a short-lived map of gamepieces. The map can guide the robot back toward a previously observed piece, but the robot must confirm it with a fresh detection before driving forward.

This repository isolates the Swerve MK4i drivetrain, autonomous routines and simulated vision from our [team codebase](https://github.com/sharks9199/Swerve-MK4i/tree/c1da5c401e84b5696d14db17f907ef9e798d6e6e). It is a simulation-only research project, not a competition-ready robot program.

## Getting started

Use WPILib 2026 and its Java 17 toolchain.

```bash
bash gradlew simulateJava
bash gradlew test
```

Connect a DualSense to the simulation's **Joystick[0]**, disable Xbox-style gamepad remapping and enable Teleoperated. This project reads native raw axes **0, 1 and 3** through `CommandPS5Controller`. See the [bench guide](docs/bancada.md) for the full setup, dashboard and autonomous tests.

| Control | Action |
| --- | --- |
| Left stick | Field-relative translation (axes 0 and 1) |
| Right stick | Rotation (axis 3) |
| R1 (hold) | Memory-assisted search |
| L1 (hold) | Camera-only search |
| Triangle | Reset scenario |
| Circle | Remove the first simulated gamepiece |
| Cross | Toggle slow mode |

## What the simulation showed

My initial comparison gave 3.04 s with memory and 5.32 s without it. However, the camera-only search was limited to a lower angular velocity. I discarded that comparison for the performance claim and repeated it with both limits set to 3 rad/s.

![Search time for eight starting angles](docs/tempos.svg)

Across eight paired scenarios, mean search time was **2.945 s with SGL** and **3.3325 s without memory**, an 11.6% reduction in this particular simulation. At +60°, the camera-only routine reached a different gamepiece sooner. At −90°, the difference was just one 20 ms control cycle.

The more important experiment was removing a ball after the robot had seen it. SGL turned back, failed to confirm the piece and rejected the target after 1.62 s without significant translation. That is the behavior I want to validate on the real field.

These figures measure approach, not collection or scoring. The scenes, camera and noise model are simulated. The current experiment does not establish a general match-performance improvement.

## Competition integration

The normal autonomous route should remain responsible for reaching collection areas. PathPlanner can invoke the existing named command `TrackGamepiece` or `SGL` as a separate search step. My next design goal is to use live vision first and reserve memory as a bounded fallback, then resume the planned route if neither yields a confirmed target. The current controlled experiment compares two search strategies; it does not yet implement that complete competition policy or a Choreo integration.

## Research notes

- [Bench setup and telemetry](docs/bancada.md)
- [Experiment notebook and methodology](docs/caderno.md)
- [Raw trial results](docs/angulos.csv)
- [Interactive replay](docs/SGL.html) — download and open locally in a browser.

The controller mapping is covered by virtual joystick tests. A physical DualSense and real camera still need validation at SENAI.
