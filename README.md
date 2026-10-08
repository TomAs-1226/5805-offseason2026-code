# 5805 Offseason 2026 - Numbers

Team 5805's offseason clone of [Team 581's 2026 comp-bot](https://github.com/team581/frc-2026),
"Numbers", on Systemcore and [FrcCatalyst](https://github.com/TomAs-1226/FrcCatalyst) 2.x. This is the
`systemcore` branch: WPILib 2027 alpha-6, Systemcore image 13, FrcCatalyst 2.0.0-rc.4-a6 (mavenLocal),
Phoenix 26.50.0-alpha-1. Its template is Catalyst X1, the one Catalyst 2.x robot proven on this stack.

## Status

**On the robot since 2026-10-06; first competition about 2026-10-09.** The drivetrain, the intake
extension, the hood, the flywheel, the conveyor and the feeder run on the robot with the robot's own CAN
ids. The intake rollers are not wired and the shooter camera is not set up, so shooting on the move and
the autos' moving shot have run in the simulator only.

- **[docs/HANDOFF.md](docs/HANDOFF.md)** - where the robot stands: what is measured, what has never run
  on hardware, what is still to be decided.
- **[docs/SHOP_PLAN.md](docs/SHOP_PLAN.md)** - the next session on the robot, step by step.
- **[AGENTS.md](AGENTS.md)** - for AI coding agents: the rules and the traps.

## Before this drives a real robot

Work through **[docs/BRING_UP.md](docs/BRING_UP.md)**, in order: install the CANivore's package on
Systemcore, assign the CAN ids, check each with Find motor, zero the wheels, check directions on
blocks, measure the wheel radius and the slip current, bring the mechanisms up one at a time, then drive.
`/Catalyst/Numbers/Placeholders` lists what is still unmeasured, and `/Catalyst/Numbers/DriveGuard`
says why the drivetrain is being held still.

Tuner X cannot generate swerve constants for Phoenix 26.50.0-alpha-1, so `TunerConstants.java` is
written by hand and the robot measures its own wheel zeros, ratios and wheel radius.

## Op modes

| Group | Mode | |
|---|---|---|
| Numbers | Drive (teleop) | one driver, one pad: `docs/controller-map.png` |
| Numbers | Selected on dashboard, Do nothing, Leave, Shoot and leave, Left / Right shallow 2-sweep, Left / Right deep 2-sweep (autonomous) | the sweeps are `docs/autos/` |
| Bring-up | System check, Find motor, Zero wheels here, Wheel directions (on blocks), Wheel radius calibration, Slip current, Zero hood here, Zero intake here | |
| Field Lab | Field day (full), Field day (drivetrain only) | |
| SysId | Drive quasistatic / dynamic, forward / reverse | |

## Build

```sh
devtools gradle -- build          # compile + test (Java 25, picked per branch by devtools)
devtools gradle -- simulateJava   # run in the simulator
python tools/deploy.py            # deploy, then check the robot runs this commit
python tools/preflight.py         # go / no-go against the robot
```

Tests run one JVM per class (`forkEvery = 1`): Commands v3's scheduler is a process-wide singleton, and
sim tests sharing one inherit each other's mechanisms.

## Docs

- **[docs/BRING_UP.md](docs/BRING_UP.md)** - the hardware-day checklist.
- **[docs/NOTES.md](docs/NOTES.md)** - what the port found: 581's code traps, what changed since July,
  the calls made and why, and what is still unmeasured.
- **[docs/PORT_SPEC.md](docs/PORT_SPEC.md)** - the port mapping from 581's code: what maps to Catalyst,
  what is hand-written, and the implementation order.
- **[docs/CATALYST_DELTAS.md](docs/CATALYST_DELTAS.md)** - Catalyst gaps, 581 defects carried
  deliberately, and where this port diverges. **Read before changing behavior.**
- **[docs/SIMULATION.md](docs/SIMULATION.md)** - the maple-sim wiring, which waits for a 2027 build of
  maple-sim; until then the drivetrain simulates on Phoenix's own model.

## Layout

```
src/main/java/frc/robot/
  Robot.java                  the op modes the Driver Station lists (OpModeRobot)
  Numbers.java                the composition root: every device, manager and Catalyst service
  Constants.java              every CAN id, bus and port (the wiring plan), placeholders, chassis
  TunerConstants.java         the swerve constants, hand-written, placeholders until measured
  DriveGuard.java             whether the drivetrain may move, from the placeholders
  NumbersDrivetrain.java      the drivetrain's CAN claims and roster
  WheelSetup.java             module map, ratios and wheel zeroing, by hand
  MotorFinder.java            the Find motor mode
  NumbersChecks.java          the system check and motor health checks
  NumbersAutos.java           the auto chooser and its start poses
  NumbersTunables/Controls    what Catalyst Console may change, and what the buttons do
  managers/ + mechanisms      581's RobotManager, HopperManager and six mechanisms
  aiming/                     shooting on the move: ShotAim (581's model), V8, the drive shaper
  power/                      581's power manager: the supply-current table, written off the loop
  autos/                      the four sweep autos: routine steps, the path follower, aimed shots
  field/                      581's field model (zones, trench, feed locations) on WPILib shapes
  drive/Overdrive.java        when overdrive engages, and its speed cap
tools/                        preflight, deploy, record, run-report
```
