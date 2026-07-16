# 5805 Offseason 2026

Team 5805's offseason clone of [Team 581's 2026 comp-bot](https://github.com/team581/frc-2026),
rebuilt on [FrcCatalyst](https://github.com/TomAs-1226/FrcCatalyst) v1.0.0.

## Status

**Driveable base.** Swerve drives field-centric in simulation and is covered by tests. No
mechanisms yet — see the implementation order in [docs/PORT_SPEC.md](docs/PORT_SPEC.md).

| Step | | |
|---|---|---|
| 0 | Build skeleton | done |
| 2 | Driveable base | done (placeholder `TunerConstants`) |
| 3 | Logging + config plumbing | done |
| 1 | Pure functions + unit tests | not started |
| 4 | Catalyst library changes | not started |
| 5–20 | Mechanisms, managers, autos | not started |

## Before this drives a real robot

- **`TunerConstants.java` is Team 581's practice-bot data, not ours.** Re-run the Phoenix Tuner X
  Swerve Project Generator on our chassis and replace the file. Every CANcoder offset, CAN ID, the
  CANivore name, and `kSpeedAt12Volts` are wrong until you do.
- **`Constants.CANIVORE_BUS_NAME` is `"5805CANivore"`** — it must match what our CANivore is
  actually named in Tuner X, or nothing on the bus constructs.
- **Do we have a Phoenix Pro license?** Not needed for the drive base, but 581's shooter is entirely
  torque-current FOC, which requires Pro per device.

## Build

```sh
./gradlew build          # compile + test
./gradlew test           # tests only
./gradlew simulateJava   # run in the simulator
./gradlew deploy         # deploy to the roboRIO
```

Java 17, GradleRIO 2026.2.1, Phoenix 6 26.3.0, FrcCatalyst 1.0.0 (via JitPack).

## Docs

- **[docs/PORT_SPEC.md](docs/PORT_SPEC.md)** — the full port mapping: what maps to Catalyst, what
  must be hand-written, the file plan, and the 22-step implementation order.
- **[docs/CATALYST_DELTAS.md](docs/CATALYST_DELTAS.md)** — Catalyst gaps and bugs, Team 581 defects
  we are carrying deliberately, and where this port diverges. **Read before changing behavior.**

## Layout

```
src/main/java/frc/robot/
  Constants.java              every CAN ID, bus, DIO port — the single hardware edit point
  Robot.java                  logging sink, tuning gate, scheduler
  RobotContainer.java         subsystems + driver bindings
  config/                     RobotKind, DSOption(s), FeatureFlag(s), GlobalConfig
  generated/TunerConstants.java   Tuner X output — PLACEHOLDER, regenerate
src/test/java/frc/robot/
  SwerveSimTest.java          proves the base actually drives in sim
```
