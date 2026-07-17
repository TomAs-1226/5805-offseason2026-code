# Simulation

`./gradlew simulateJava` runs the robot inside **maple-sim**, a physics engine: the robot has mass,
the wheels have grip and slip, and the 2026 field has walls and structures you can hit. This is the
path Catalyst's own `docs/advanced/simulation.md` recommends.

Mechanisms are different — Catalyst's mechanisms simulate themselves with no setup, and
`SimDashboard` drives them from a browser. Only **swerve** needed wiring, and this file is about that
wiring: how it works now, and why the first version was abandoned.

## How it works (mechanism-level bridge)

maple-sim ships **no CTRE integration** — not one Phoenix class in its jar. Catalyst owns the CTRE
drivetrain privately and exposes `setSimPose()`, a pose-in seam.
[`MapleSimSwerve`](../src/main/java/frc/robot/sim/MapleSimSwerve.java) joins them at the
**mechanism** level:

```
Catalyst SwerveSubsystem
    -> Phoenix computes ModuleTargets from the drive request     (kinematics)
        -> drivetrain.getState().ModuleTargets                   (the de-facto "speeds-out" seam)
            -> SelfControlledSwerveDriveSimulation.runSwerveStates(targets)
                -> maple-sim chases the targets with its own module loops, inside the physics
        -> setSimPose(actual physics pose)                       (pins Catalyst's odometry)
```

`MapleSimSwerve` also calls `disableInternalSim()` in its constructor. Catalyst v1.1.0 grew an
internal Phoenix sim thread (so swerve moves out of the box with no maple-sim); it starts lazily on
the first `periodic()` and stands down permanently once yielded — but it must never run alongside
this bridge, or two models fight over the pose.

## Why not bridge at the device level?

The first version of `MapleSimSwerve` wrote TalonFX and CANcoder **sim states** directly, so
Phoenix's real control loops ran against physics-derived sensors. Higher fidelity on paper. In
practice the steer loops closed through `FusedCANcoder` sim states whose rotor/encoder conventions —
per-module magnet offsets, per-module inversions, orientation enums, the fused rotor↔CANcoder sync —
all had to be reproduced exactly, and the result was **marginally stable**: the same test drove
straight on one run and pirouetted on another, with individual modules latching 90° off.
Run-to-run nondeterminism in a simulator is worse than lower fidelity, so that bridge is gone.

Learnings from that dead end, kept because they generalize:

- **A steer loop fed wrong-sign or wrong-offset feedback fails sideways.** The battery browns out
  (steer winds up, drive gets nothing), or the module latches at a constant wrong angle. Neither
  symptom points at steer feedback.
- **Phoenix's `kSteerInertia` (0.0005) is not a physical MOI** — it is a knob for Phoenix's own
  simplified sim. maple-sim's presets use 0.03, 60× larger. Still true for the current bridge, which
  keeps `STEER_MOI_KG_M2 = 0.03`.
- **Phoenix reports `position = raw + MagnetOffset`** — anything writing CANcoder sim state must
  cancel the offset, per module.
- **`new Pose2d()` is the field corner.** Spawn there and the robot fights the wall, which reads as
  drivetrain drift.

## What good looks like

From `SwerveSimTest` (empty field), commanding 2 m/s:

- All four modules track their target angle exactly (0.0°), uniformly at ~1.89 m/s — the ~5% gap is
  friction, deterministic across runs.
- **Field-centric is verified as a property**: spawned facing 90°, commanded field +X, the robot
  crabs — lateral drift 0.00 m, heading held 89.9°, travel along field X.
- Catalyst's pose tracks the physics pose to < 5 cm.

A loop-overrun warning in the simulator is normal; physics costs more than a 20 ms loop has.

## Watching it (AdvantageScope)

1. `./gradlew simulateJava`
2. Open AdvantageScope (ships with WPILib, under `wpilib/2026/advantagescope`)
3. **File -> Connect to Simulator**
4. Open a **2D Field** or **3D Field** tab and drag these on:

| Key | What it is | Add as |
|---|---|---|
| `/Catalyst/Swerve/Pose` | what the robot *believes* its pose is | Robot |
| `/Sim/TruePose` | where the robot *actually* is in the physics world | Ghost |
| `/Sim/Fuel` | every fuel ball on the field | Pose3d[] / game piece |
| `/Catalyst/Swerve/ModuleTargets` | what the modules were *told* to do | Swerve states |

The believed-vs-actual gap is odometry error. They coincide today because `setSimPose()` pins them;
once vision lands, that gap is the thing worth watching. Note `/Catalyst/Swerve/ModuleStates`
(measured) reads zeros under this bridge — no device sim states are written — use `ModuleTargets`.

A static render of the verification runs (trajectories, fuel, collision points) is published as the
**"5805 Sim Verification — Drive Physics"** artifact.

## Tests

`SwerveSimTest` runs on **`ArenaEvergreen`** — walls, no game structures — because it asks "does the
drivetrain work," not "can it navigate the 2026 field." Robot code keeps the real `Arena2026Rebuilt`
default. Driving across the middle of the real field hits the hub at x ≈ 4 m; that is the field
working, not a bug.

`SimulatedArena.overrideInstance()` is **global static state** — a test that wants a particular
field must claim it in its own setup. `RenderPublishTest` passed alone and failed in a suite before
learning this.

## Known-fake numbers

| Constant | Value | Status |
|---|---|---|
| `ROBOT_MASS_LBS` | 115 | **Guess.** Weigh the robot. |
| `BUMPER_LENGTH/WIDTH_INCHES` | 35 × 35 | **Guess.** Collisions only. |
| `WHEEL_COF` | 1.2 | maple-sim default. Lower if sim out-accelerates reality. |
| `STEER_MOI_KG_M2` | 0.03 | maple-sim's value for a comparable module. Fine. |
| everything in `TunerConstants` | — | **581's practice bot.** The placeholder guard holds the robot still until regenerated. |

## maple-sim's vendordep is broken

`vendordeps/maple-sim.json` is **hand-edited**: upstream advertises `0.4.0-beta-obstacles-fix`,
which is not published in its own Maven repo. Pinned to `0.4.0-beta`, which resolves. Re-downloading
the vendordep through the WPILib extension breaks it again.

## FrcCatalyst is currently consumed from mavenLocal

JitPack's build of Catalyst v1.1.0 failed on a transient DNS error and JitPack caches failures, so
`com.github.TomAs-1226:FrcCatalyst:v1.1.0` resolves for nobody. Until a rebuild is triggered
upstream: build Catalyst locally (`./gradlew publishToMavenLocal` in the FrcCatalyst checkout, on
the `fix/sim-opt-out` branch — the bridge needs `disableInternalSim()` from PR #19) and this
project's `build.gradle` picks it up from `mavenLocal()` as `com.frccatalyst:FrcCatalyst:1.1.0`.
