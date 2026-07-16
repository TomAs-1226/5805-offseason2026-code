# Simulation

`./gradlew simulateJava` runs the robot inside **maple-sim**, a physics engine: the robot has mass,
the wheels have grip and slip, and the field has walls you can hit. This is the path Catalyst's own
`docs/advanced/simulation.md` recommends.

Mechanisms are different — Catalyst's mechanisms simulate themselves with no setup, and
`SimDashboard` will drive them from a browser. Only **swerve** needed wiring, and this file is about
that wiring: what it is, and the four ways it silently failed while being built.

## How it fits together

maple-sim ships **no CTRE integration** — there is not one Phoenix class in its jar. It offers a
`SimulatedMotorController` interface and expects you to bridge your own motors. Catalyst, at the
other end, owns the CTRE drivetrain privately and exposes only `setSimPose()` — a *pose-in* seam,
with no matching way to read out commanded speeds. So neither side can reach the other, and
[`MapleSimSwerve`](../src/main/java/frc/robot/sim/MapleSimSwerve.java) joins them underneath, at the
motor level:

```
Catalyst SwerveSubsystem
    -> Phoenix drivetrain.setControl(...)          Phoenix decides a voltage
        -> TalonFXBridge reads that voltage
            -> maple-sim integrates real physics
                -> writes rotor + CANcoder back into Phoenix's sim state
        -> setSimPose() pins Catalyst's odometry to the physics pose
```

Phoenix's closed-loop control and odometry run against physics-derived sensor values and never know
the difference.

**Do not also run Phoenix's own sim thread.** `updateSimState()` and this bridge both write the same
rotor states; running both means they fight. The `startSimThread()` that briefly lived in
`TunerConstants` was removed for exactly this reason.

## Four traps, all of which look like something else

Every one of these presents as "the robot won't drive," and none of them points at its own cause.
They are written down because the next person to touch this will otherwise rediscover them.

**1. The CANcoder must be bridged, not just the TalonFX.** Steer feedback is `FusedCANcoder`. Bridge
only the TalonFX rotor and the CANcoder sits frozen at its offset, so the steer PID (kP = 200) never
sees the module turn, winds up to full output, and draws enough current that maple-sim's simulated
battery browns out. The *drive* motors then get ~0 V and the robot twitches in place — a drive
symptom with a steer cause.

**2. Phoenix's `SteerInertia` is not a physical MOI.** Tuner X emits `kSteerInertia = 0.0005`, a
tuning knob for Phoenix's own simplified sim. maple-sim's presets use **0.03** — 60× larger. Feed
Phoenix's number to a real physics engine and the steering accelerates 60× too hard; with kP = 200
the loop diverges numerically. Observed steer current running away to 1e15 A, then 1e40, then 1e64,
within a few ticks. Use `STEER_MOI_KG_M2 = 0.03`.

**3. The CANcoder magnet offset has to be cancelled.** Phoenix reports `position = raw +
MagnetOffset`. Write the module's true facing straight into `raw` and Phoenix believes the module is
`MagnetOffset` away from where it is — 79.5° on this robot — then steers to correct an error that
does not exist. The robot drives at an angle to where it was told. `MapleSimSwerve` subtracts the
offset before writing. Each module has **its own** offset; using `FrontLeft`'s for all four leaves
three modules wrong.

**4. `new Pose2d()` is the field corner, not the middle.** Spawn there and the robot is half inside
a wall, gets shoved out, and fights the boundary for the rest of the run — which reads as "the
drivetrain drifts." Real physics means real walls. Spawn somewhere open.

## What good looks like

From `SwerveSimTest`, commanding 2.0 m/s straight ahead for 3 s on an empty field:

- travels ~3 m, tracking straight (Y holds to within a couple of centimetres)
- settles at **~1.65 m/s**, about 85% of commanded — this is correct, not a bug. Catalyst hardcodes
  `DriveRequestType.OpenLoopVoltage`, so the request is a voltage, not a closed-loop speed target.
- Catalyst's own pose stays within 5 cm of the physics pose

A loop-overrun warning in the simulator is normal; physics costs more than a 20 ms loop has.

## Watching it (AdvantageScope)

There is a render. `SwerveSubsystem` and `MapleSimSwerve` stream the world to NetworkTables;
AdvantageScope draws it.

1. `./gradlew simulateJava`
2. Open AdvantageScope (ships with WPILib, under `wpilib/2026/advantagescope`)
3. **File -> Connect to Simulator**
4. Open a **2D Field** or **3D Field** tab and drag these on:

| Key | What it is | Add as |
|---|---|---|
| `/Catalyst/Swerve/Pose` | what the robot *believes* its pose is | Robot |
| `/Sim/TruePose` | where the robot *actually* is in the physics world | Ghost |
| `/Sim/Fuel` | every fuel ball on the field | Pose3d[] / game piece |
| `/Catalyst/Swerve/ModuleStates` | live module angles + speeds | Swerve states |
| `/Catalyst/Swerve/ModuleTargets` | what the modules were *told* to do | Swerve states |

Adding both `Pose` and `TruePose` is the useful bit: the gap between them is odometry error. Right
now they sit on top of each other because `setSimPose()` pins the estimator to truth — once vision
lands, that gap becomes the thing worth watching.

`ModuleStates` against `ModuleTargets` shows the steer loop chasing its setpoint.

## Tests

`SwerveSimTest` runs on **`ArenaEvergreen`** — a bare field with walls and no game structures —
because those tests ask "does the drivetrain work," not "can it navigate the 2026 field." Robot code
keeps the real `Arena2026Rebuilt` that `SimulatedArena.getInstance()` returns by default. Driving a
few metres across the middle of that field *will* hit something, and that is the field working.

`SimulatedArena.overrideInstance()` is **global static state**, so a test that wants a particular
field has to claim it in its own setup rather than trusting the default. `RenderPublishTest` learned
this the hard way: it passed alone and failed in a suite, because the evergreen field has no fuel on
it to render.

## Known-fake numbers

Fix these before trusting the physics quantitatively:

| Constant | Value | Status |
|---|---|---|
| `ROBOT_MASS_LBS` | 115 | **Guess.** Weigh the robot. Drives acceleration and collisions. |
| `BUMPER_LENGTH/WIDTH_INCHES` | 35 × 35 | **Guess.** Collisions only. |
| `WHEEL_COF` | 1.2 | maple-sim's default. Lower it if sim out-accelerates reality. |
| `STEER_MOI_KG_M2` | 0.03 | maple-sim's value for a comparable module. Fine to keep. |
| everything in `TunerConstants` | — | **581's practice bot.** See the placeholder guard in `Robot`. |

## maple-sim's vendordep is broken

`vendordeps/maple-sim.json` is **hand-edited**. Upstream advertises version
`0.4.0-beta-obstacles-fix`, which is not published in its own Maven repo — nothing resolves. The
latest version that actually exists is `0.4.0-beta`, so the file is pinned to that.

If you re-download the vendordep through the WPILib extension, it will break again. Re-apply the pin.

maple-sim is beta software on a fast-moving API — Catalyst's docs warn that method names change
between releases, which is exactly why Catalyst does not bundle it. Expect this bridge to need
attention on upgrade.
