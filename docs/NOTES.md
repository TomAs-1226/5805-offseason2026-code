# What the port found

## October 27: offline heading and auto candidate

Last deployed build is `685f5f4`; this candidate is prepared offline for the next deployment.
The reported Red Deep Right two-pass issue was wrong shooter direction after the bump; user did not
identify the pass and no physical log exists. First upgrade needs independent disabled MT1 or known
autostart/driver-reset heading reference. Subsequent offline deploys use a one-shot checkpoint
bounded to same OS boot, matching target and 120 s; missing/invalid checkpoint is advisory and does
not block loading or DS enable. Deep X is 7.30 m; the ineffective intermediate point is removed and
the unchanged corridor/full-outline/plant/shove/deadline bounds pass. 187 unique targeted checks
are verified across scoped runs (not the full suite); 11 Python deploy tests, 13 heading tests,
focused 40 tests and assembly pass. Stock maps were restored/read back October 27. Current
continuous-pass agitation (`79b444a`) supersedes older October 12 double-pass notes; floor/feeder
shooting voltage is 13/12 V. Simulation does not verify physical loaded scoring.

## October 15: deployed sideways bump crossings

The latest [auto crossing candidate](AUTO_DEPLOYED_BUMP_2026-10-15.md) supersedes the older
square-heading/tuck-before-bump descriptions below. Sweep bump crossings retain intake extension
and correct position without a mandatory bump-facing turn. Initial trench stow, normal shot
agitation and physical/navigation protections remain. Robot validation/deployment is outstanding.

October 10 Q24: Thomas confirmed a slipping left intake pulley and authorized right-only CAN 31
on can_s4. CAN 50 stays neutral; Find motor refuses it. See the field follow-up for log evidence,
limits, repair/restoration instructions and the required one-ball check.

Current Q7 follow-up (October 10): whole-body bump clearance and bounded traversal momentum,
OUT-triggered autonomous collection with cleanup, and an explicit guarded manual-shuttle chord.
Evidence and current controls: [Field follow-up](FIELD_FOLLOWUP_2026-10-10.md). The historical port
notes below do not describe every behavior of the game-day branch.

The next batch adds a collection-only +1 V boost after two continuous enabled seconds, with reset
on stopping/mode changes/disable and a 10 V ceiling. Normal scoring's separate 1555/1560 trim
reduces about 5 RPM at 1560 without changing shuttle or the physical table; the offline tuner
accounts for it when saving points and supports original-baseline restoration.

Numbers was ported from team 581's code in July, onto Catalyst 1.x on the roboRIO (the `main` branch);
this `systemcore` line starts from the mechanical WPILib 2027 port of 2026-08-25 (commit c3bb85e). On
2026-09-18 the port was audited against 581's then-current code
(team581/offseason-2026 on GitHub, `comp-bot/` and `shared/`), Numbers' own CAD, and Catalyst X1
(5805's test drivebase). Nothing here has run on Numbers' hardware yet; each claim below says how it
was checked.

## Where each part came from

- **581's comp-bot code**: the mechanisms, RobotManager, HopperManager, HubActivity, the shot and
  hood tables, the power-manager table, the field model's zones and feed locations, the four autos'
  points. Data and logic only - 581's own libraries (their Trailblazer path follower, DogLog) are not
  used; Catalyst's equivalents are.
- **Catalyst X1**: the V8 heading controller (`aiming/HeadingTracker`), the drive shaper
  (`aiming/AimDriveShaper`), the bring-up tools and modes, `tools/*.py`.
- **Numbers' own Onshape CAD** (glTF export of 2026-09-17, measured into Catalyst Console's
  `src/vendor/robot.json`): swerve steering axes at x = ±11.0 in, y = ±11.75 in; wheel radius 2.00 in;
  hood pivot 0.286 m behind the robot's centre.

## Traps in 581's code (do not copy)

1. Their comp bot's drive never follows their power table. `Swerve.applyCurrentLimits` writes
   `IS_COMP_BOT ? comp.CurrentLimits : practice.CurrentLimits.withSupplyCurrentLimit(amps)`; the method
   call binds to the practice-bot side only, so the comp bot keeps its initial 40 A drive supply limit
   in every state. The table's drive column (IDLE 35, SCORING 30, BEAST_MODE 20, TURBO 70, ...) has
   only ever run on their practice bot.
2. Their comp bot's `CompTunerConstants` puts the modules at ±5.5 x ±5.875 in: exactly half their
   practice bot's ±11 x ±11.75, which Numbers' CAD confirms to the millimetre. A halving mistake.
3. `Shooter.setTurboMode` / `turboMode` and `ShooterConfig.TURBO_MODE_FF_CURRENT` are dead code. Their
   turbo is only the power table (operator Y held); releasing it goes to IDLE whatever RobotManager
   wanted.
4. Every shot table (RPM, time of flight, hood angle, heading tolerance) is keyed by the distance from
   the robot's CENTRE: their `SHOOTER_TO_ROBOT` turns half a turn and moves nowhere.
5. Their hood table carries the comment "TODO: Update interpolating map numbers later": it is their
   working table.
6. `HopperManager.isShooting()` returns true when the hopper is NOT in a shooting state. It reads
   inverted but their autos rely on it (a shot waits until the hopper has really shot); Numbers keeps
   it.
7. They keep tuning the same robot: seven values changed between July and 2026-09-18 (next section).

## What changed since July (commit 8365cad)

Old -> new, all from 581's comp bot as of 2026-09-18. The July values stay in comments beside each so
they can be restored.

| Value | Old (July) | New (2026-09-18) | Where |
|---|---|---|---|
| Feeder current -> shooter feedforward, 20 A | 0 | 10 | ShooterConfig |
| Feeder current -> shooter feedforward, 30 A | 15 | 24 | ShooterConfig |
| Feeder current -> shooter feedforward, 50 A | 22 | 27 | ShooterConfig |
| Feeding RPM at 8.71 m | 2500 | 2300 | ShooterConfig |
| Feeder-to-shooter travel time | 0.25 s | 0.15 s | ShooterConfig - "calculated from average of CAPIN logs" |
| Feeder BALL_FILLING / INTAKING | 1.0 V / -1.0 V | 1.5 V / -1.5 V | Feeder |
| Hopper compaction delay | 0.7 s | 0.25 s | HopperManager - tunable `HopperManager/CompactionDelay` |
| Score compaction | held in | shuffled between compaction and full extension every 0.25 s | HopperManager - tunable `HopperManager/CompactionShuffleInterval`, 0 restores the July behaviour |
| Score compaction waiting length | MAX - 3.5 in | MAX - 2.5 in | HopperManager |

## What the July port was missing

- **The hood angle table.** 581's `ShooterHoodConfig`: score 1.42 m -> 12.5 deg, 2.38 m -> 20 deg,
  3.46 m -> 29 deg, 4.92 m -> 33 deg; feed 6 m -> 35 deg, 8.71 m -> 40 deg, 13.6 m -> 40 deg. The port
  shot every distance at a fixed 30 degrees. Now `hood/HoodConfig`, read by RobotManager at the same
  distance as the shooter RPM (commit f5f2999).
- **The power manager.** Every mechanism ran its boot supply limit in every state. Now `power/`
  (commit 78257e0).
- **Beast mode** was disabled; now 581's rule, the last 5 s of teleop (`HubActivity.shouldBeastMode`).
- **Aiming.** RobotManager's aim questions were stubs. Now `aiming/` (ShotAim, NumbersAiming) answers
  them.
- **Loop order.** RobotManager ran after HopperManager each loop although its own documentation says
  before (a loop of lag between a feed request and the hopper acting); now before.
- **Fixed by the restructure** (commit 7d9ab8f and after): the intake was on bus "rio" (Catalyst read
  it as a CANivore named rio, so the intake would never be found), the tower sensor was on DIO 9
  (Systemcore has SmartIO 0-5 only; it would throw at boot), and nothing called
  HubActivity.autonomousInit / teleopInit or RobotManager.teleopInit.

## Calls made, and why

- **Drive supply limit**: 40 A in every state, 70 A only in turbo. That is what 581's comp bot actually
  drives with (trap 1) plus the turbo value from their table; following their whole column would put
  the drive at 20 A in beast mode, which their comp bot never ran.
- **Turbo and the operator's intake priority** are held overlays: letting go gives back whatever
  RobotManager asked for meanwhile (581 goes to IDLE).
- **Power writes run off the main loop**, on one background thread, as 581's do: a limit change is a
  configuration write each motor acknowledges, and the first full write of Numbers' 21 motors takes
  about a second in simulation. Every cut is written before any raise, so the budget is never over
  while a change is half written: turbo cuts the mechanisms before it raises the drive, and letting go
  lowers the drive before they get theirs back. A failed write is retried once a second.
- **Overdrive is the driver's right bumper** (581's turbo was the operator's Y; Numbers' operator Y is
  unjam). It engages only in teleop, never while the robot is warming up, preparing or taking a shot,
  and drops out on a brownout warning until the button is let go. It lifts the driver's cap from 581's
  normal 4.75 m/s to the drivetrain's top speed and requests the TURBO power state. With 581's 7.67:1
  gearing the top speed is 4.02 m/s, under that cap, so on that gearing the current is all it adds.
  Catalyst Console shows it with two stripes sweeping past the robot (the Model S Plaid's cue).
- **Shot tables are read at the centre distance** (trap 4). The aim solve still models the ball leaving
  0.286 m behind the centre, for the velocity the ball gets when the robot turns;
  `/Catalyst/Numbers/Aim/ExitBehindM` set to 0 reproduces 581's model exactly (commit 0080e01 fixed a
  version that read the tables 0.286 m short, 20 to 60 RPM low).
- **The aim turns the robot** during WARMUP, PREPARE and the shot, as 581's swerve does; the driver
  keeps translation, capped at 1.5 m/s scoring and 4.0 m/s feeding.
  `/Catalyst/Numbers/Aim/Turns` off hands the turn back to the driver while the shot still waits for
  the heading.
- **Autos**: each 581 spline segment became one Catalyst `driveToPose` leg to its marked point. Every
  shot is an "aimed shot" held for 581's window (at least 2 s, then until the hopper stops shooting,
  3.25 s at most): 581's LEFT_SHOOT pose arrives about 40 degrees off the hub, and without the aim the
  heading gate would never open. The collect legs ask for 581's AUTO_FIRST_SEGMENT and
  PRIORITIZE_INTAKE power states.
- **Drive ratio and coupling** default to 7.6737 and 5.4 (the WCP X2 "X1" ratio kit with a 10T
  pinion), which both of 581's bots run; they are placeholders measured in BRING_UP step 5. The
  right-side drive inversion differs between 581's bots (practice true, comp false): step 7 decides.

## Catalyst library fixes found here

Both shipped in FrcCatalyst 2.0.0-alpha.4 (tag `v2.0.0-alpha.4`, 2026-09-19, a source build like
every release of the alpha-6 line), which Numbers built against until 2026-09-29 (it moved to 2.0.0-rc.2-a6 that day and to 2.0.0-rc.3-a6 on 2026-09-30, see below):

- **6911f3c**: `CatalystMotor.setSupplyCurrentLimit` (and the stator/both variants) wrote the leader
  only, so a follower kept its boot limit through every power state. On alpha.3 Numbers'
  `power/SupplyLimits` wrote each follower itself; now it is Catalyst's own call.
- **7570ca5**: `AllianceFlipUtil`, `VisionConfig` and `CatalystMath` defaulted to a 16.54 x 8.21 m
  field (2024's width) while claiming REBUILT; REBUILT is 16.541 x 8.069 m (WPILib's
  2026-rebuilt-welded AprilTag layout). Numbers configures the field itself anyway, with the field
  model's numbers.

## Still unmeasured

Each lives in `Constants` or `TunerConstants`, and `/Catalyst/Numbers/Placeholders` lists what is
left:

- Every CAN id (581's plan) and the CANivore's name.
- The four wheel zeros.
- Drive and coupling ratio; wheel radius; slip current.
- Pigeon mount and IMU positions.
- Robot mass and centre-of-mass height.
- The three Limelights' addresses and mounts.
- The tower sensor port.
- Whether a PDH is on the bus.
- The hopper CANrange "full" distance (90 mm guess).

Also to find out on the robot: the aim's heading gain and turn-rate limit on a robot this heavy
(`Aim/Kp`, X1's 6.0; `Aim/MaxRateRadps`, 3.0), whether 581's shot and hood tables suit Numbers'
shooter, and each auto, run in simulation and then walked at low speed before full speed (straight
legs replace 581's curves, and nothing gates the bump crossing on the IMU yet).

## How it was checked

- Unit and simulation tests: 209 tests pass (`devtools gradle -- test`, 2026-09-18).
- A whole-robot simulation test builds Numbers in HAL simulation and runs its op modes
  (`NumbersSimTest`).
- A second one (`NumbersShootingSimTest`) sets the robot down in the blue alliance zone facing the
  wrong way and asks RobotManager to score: the aim takes the drivetrain and turns the robot's back onto
  the hub (within 5 degrees), the power manager follows RobotManager, overdrive holds off while the
  robot shoots and asks for turbo once it has stopped, and every simulated motor takes every write.
  In simulation the hopper's range sensor reads 0 mm, which is "full", so the robot warms up on its
  own; the test turns the sensor off as the pit's `UseCANRange` option does.
- `devtools gradle -- simulateJava` starts the robot program cleanly.
- Nothing has run on Numbers' hardware. Catalyst X1 has run the V8 controller at low speed only; its
  high-speed behaviour is simulated.

## 2026-09-29: the competition fixes

`COMPETITION_PLAN.md` ranks what would break Numbers at its first event; `DRIVE_TEAM.md` is the
drive-team card for the result. What changed in the code:

- **Library:** Numbers moved to FrcCatalyst 2.0.0-rc.2-a6, cut locally (not pushed). It has the
  `resetHeading` fix (180 degrees on Red) and a speed scale without the confidence steps.
- **Localization is no longer stubbed.** RobotManager's two localization questions used to answer true,
  so the FALLBACK pipelines could never run. `LocalizationStatus` answers them: TRUSTED to score,
  HEALTHY to aim and feed. `UseTagLimelights` is a real switch, and a fix at the field's centre (a tag
  the camera cannot place) is never fused.
- **The hub schedule reads the field.** It was inverted after a lost auto, because the port fell back to
  `DefaultWonAuto` (true). The winner is now the FMS message, then the operator's A / B, then unknown,
  which keeps the hub gate open. `DefaultWonAuto` is simulation-only.
- **The shot steadiness gate** (581's 10-loop Pigeon average under 0.35 g) replaces the last aim stub.
- **Controls changed.** The driver's left trigger is one shoot button (score or feed by zone). The force
  shot moved to the operator's right bumper and reset heading to the operator's D-pad up; the operator
  also has Start (take the drive) and Back (driver speed limit), and A / B for who won auto. The
  driver's A no longer forces a shot. `NumbersControls.java` is the list.
- **Physics Core's speed scale no longer reaches the sticks.** It is published only.
- **Autos** start from vision's pose when it is at least HEALTHY, otherwise from their start pose;
  "Shoot and leave" was added.

## 2026-09-30: shared control

Teleop is one drive command under shared control ("Autonomy 2.1", planned in `PROMETHEUS.md`; the
drive-team side is `DRIVE_TEAM.md`). Numbers now builds against FrcCatalyst 2.0.0-rc.3-a6, cut locally
(not pushed).

- **`driveToPose` was wrong on Red.** It sent a field-frame velocity through the operator-perspective
  request, which Phoenix turns 180 degrees on Red. Proven in simulation: on Red, a 1 m move ended
  3.9 m the wrong way. Every Red auto leg, "Leave" and "Shoot and leave" would have driven away from
  its target until the timeout. Fixed in rc.3-a6.
- **Why nothing caught it:** no simulation test set an alliance. **Lesson: every simulation test that
  drives runs on both alliances.** `SharedControlScenario` does, on Blue and on Red.
- **Go shoot is gone,** with its button, pit switch and constants. No pre-programmed drives in teleop.
- **What replaced the four teleop commands:** `Numbers.updateSharedControl` decides once a loop and
  `teleopDrive` sends it on the field through `driveFieldAbsolute`. See `PROMETHEUS.md` for the rules.

## 2026-10-01: speed and Physics Core, before the first drive

A pass over everything that sets the robot's speed, and over Physics Core. Five faults, each with a test.

- **Vision never reached the pose in simulation, and possibly not on the robot.** Cameras stamp frames
  on WPILib's clock; Phoenix's pose estimator needs its own. On the development laptop the two were 20
  minutes apart, and fifty fixes handed over unconverted moved the pose by nothing. Library
  2.0.0-rc.4-a6 converts (`VisionClockSimTest`). **Unmeasured:** what the offset is on Systemcore -
  `/Catalyst/Swerve/PhoenixClockOffsetMs`. Catalyst X1 ran the same path; its "fixes pull the pose
  back 0.1 s of travel" note (shop, 2026-09-18) may be this.
- **Physics Core read every hard launch as wheel slip.** It compared the wheels' smoothed acceleration
  with the IMU's raw one. A perfect robot read "wheel slip 67%" at the end of a 7 m/s^2 launch. Fixed in
  the library; this is the cause of X1's 151 confidence dips, which rc.2 had only kept away from the
  sticks.
- **The speed cap was a cap per axis.** A stick in a corner asked for 1.41 times the cap, so the
  operator's 70% governor was 99% on a diagonal. The cap is now on the speed.
- **Reversing the stick braked softer than letting go** (the launch limit, not the braking limit), and
  the braking limit ignored Physics Core. Braking is now any change against the motion, and is held to
  what the model says the carpet gives (10.8 m/s^2 at mu 1.1), floor 8.
- **The aim's speed cap ended in a step.** While the aim drives it holds 1.5 m/s scoring; the limiter
  kept following the stick, so when the shot ended the robot was sent from 1.5 to the stick's speed in
  one loop. Teleop now picks up from what the aim was sending and climbs at the launch limit.

Also: Physics Core and the speed multiplier are now computed before the shared control reads them, not
after (it was using the previous loop's).

Not changed, and why: the Pigeon's acceleration includes gravity, so on the bump Physics Core will see
a "push" of g times the tilt. It is only read for diagnostics and the shot's steadiness gate, the sign
convention of Phoenix's gravity vector cannot be checked without the robot, and a wrong sign would
double the error.

## 2026-10-04: shoot only while held

The drive team's rule, set by Thomas on 2026-10-04: **the robot shoots only while the shoot button is
pressed.** 581's comp bot latches: one press starts the shot, and it ends only on an idle request. Numbers
used to do the same (one press of the driver's L1 shot every ball taken in until Cross). Outside
autonomous it no longer does. Autonomous is unchanged: a routine has no button, and its requests stay
latched until the routine idles them.

- **Driver L1 is hold-to-shoot.** A press requests score-or-feed (scores in our zone, feeds anywhere else,
  as before) and it runs while L1 stays down. Letting go idles the robot, which keeps the Fuel left in the
  hopper, and the aim gives back the heading and the speed (the 1.5 m/s scoring and 4.0 m/s feeding caps)
  within about two loops (40 ms).
- **Cross is still a stop,** even with L1 down. After Cross (or anything else that ends a shot: the safety
  watchdog, the start of teleop) L1 must be let go and pressed again; a button that is merely still down
  never restarts a shot.
- **Operator R1 (force shot) is held too.** The driver's L1 being down does not keep a force shot going
  after the operator lets go of R1; the driver must press L1 again.
- **Operator Triangle (unjam) is held too. Thomas did not ask for this one and can reverse it.** Unjam runs the
  conveyor and feeder forward under a spinning shooter, so latched it would shoot every ball that reached
  the feeder, and its only exit was the driver's Cross. Now it runs while Triangle is held.
- **How it is built.** `RobotManager.holdShoot`, `holdForceShoot` and `holdUnjam` take the button as a
  level; a press starts the pipeline. A level check, `endUnheldRequest`, runs at the top of
  `RobotManager.periodic` and on every button change, and idles any shot state whose button is not down. It
  is a level and not the falling edge so that a release the bindings never report (an op mode ending, a
  request made from code) cannot leave the robot shooting. `Numbers.endTeleop` releases all three.
  New telemetry: `/Catalyst/RobotManager/ShootHeld`. The Console controls manifest text was changed to match.
- **Open question for Thomas: the warm-up.** The automatic warm-up is unchanged: with a full hopper in
  our zone the robot spins the shooter up by itself (WARMUP_SCORE) and feeds nothing. But the aim also
  turns the robot and the 1.5 m/s cap applies during the warm-up (see "The aim turns the robot during
  WARMUP, PREPARE and the shot"), as it did before any press. So letting go of L1 with the hopper still
  reading full, inside our zone, hands the heading and speed back for one loop and then the warm-up takes
  them again. The driver's turn stick still wins immediately. This is not fixed.
- **The driver-practice simulator** (MoSimBuilder, `NumbersBehaviorConfig.shootOnlyWhileHeld`) already
  behaved this way, except that the simulator still latches unjam.
- **Tests:** new `ShootOnlyWhileHeldSimTest` (the rule in RobotManager) and `ShootButtonSimTest` (the
  whole robot, with L1, Cross, R1 and Triangle pressed on simulated pads); `ShootSequenceSimTest` now lets
  go mid-shot; `NumbersShootingSimTest` checks that the aim and the cap are given back. Nothing here has
  run on the robot.
- **Test run** (`devtools gradle -- test`, 2026-10-04): 242 tests, 240 pass. The two that fail are
  `SharedControlBlueSimTest` and `SharedControlRedSimTest`, both at "the driver turned it away" in the
  intake-and-face part of `SharedControlScenario`. That assertion fails now and then on 9f97b16 without
  this change as well (Red failed and Blue passed there), so it is not this change's, and it is not fixed.

## 2026-10-04: intake and face turns about the intake

Thomas, 2026-10-04: intake and face should turn the robot about the intake. It turned about the robot's
centre, as a swerve does unless told otherwise, which swings the intake sideways off the line the driver
is steering it along.

- **What it does now.** While the facing owns the heading (`Shared/HeadingOwner` reads FACE), the point
  0.64 m ahead of the centre goes where the stick says and the rest of the robot swings round behind it.
  `frc.robot.drive.PivotTurn` adds one velocity to the centre's, the opposite of what the turn alone would
  give that point. The driver's own turn stick, the aim and the bump snap still turn about the centre.
- **0.64 m** is the CAD's: the frame's front edge 0.343 m ahead of the centre, plus the 0.30 m the intake
  slides out. Nothing has measured it on the robot. It is live under
  `/Catalyst/Numbers/Driver/FacePivotForwardM` (0 to 0.9 m); 0 is the turn about the centre again.
  `Numbers/Shared/PivotForwardM` says which pivot the robot is turning about this loop.
- **It is rounded off at speed, on purpose.** The swing goes in before the acceleration limit. At the
  facing's full 4 rad/s the centre goes round a point 0.64 m away at 10 m/s^2, about a g, which is all the
  carpet has; the limit holds it to what the profile and Physics Core allow, and the intake then leaves
  its line a little. At assist level OFF nothing limits it, and the wheels will slip instead.
- **The cost.** The centre moves faster than the stick asked while the robot turns (by up to the turn rate
  times 0.64 m), and the back wheels faster still. A half turn about the intake also carries the centre
  1.28 m, where a half turn about the centre puts the intake 1.28 m further on in the new direction for
  free: for reversing onto a ball behind the robot the old pivot was the quicker one.
- **In simulation** (`IntakePivotSimTest`, the robot facing east and the stick pushed north): about the
  intake, the intake strays 0.20 to 0.22 m from its line and ends about 0.1 m off it; about the centre it
  ends 0.61 to 0.67 m off, which is the whole 0.64 m. `PivotTurnTest` checks the arithmetic. Not driven
  on the robot.
- **Not capped by the driver's speed limit.** The swing is added on top of the capped stick velocity, as
  the facing's turn rate is not scaled by the operator's speed limit either. With the limit at 45% the
  centre can go faster than the limit while the robot swings. Open for Thomas.
- **Test run** (`devtools gradle -- test`, 2026-10-04, with this and the hold-to-shoot change): 248 tests,
  247 pass. The one that fails is `SharedControlBlueSimTest` at "the driver turned it away", the assertion
  noted above that fails on 9f97b16 too; the driver's turn stick turns about the centre, so this change
  does not reach it.

## 2026-10-04: one driver, the driver's own map

Thomas, 2026-10-04: Numbers runs one driver on one pad, with no operator. The driver chose the map (0ab3eba).

- **The pad.** An Xbox-style pad with two back paddles and two small extra bumpers, not a PS5 DualSense
  any more. The paddles send B and X and the small bumpers send D-pad right and left, so the robot
  cannot tell them from those buttons.
- **The map.** Left stick drives, right stick turns. RT shoots at the hub, Y shuttles, LT is intake, LB is
  intake and face, D-pad left is intake overdrive, RB is overdrive, A ejects, B unjams, X is the
  X-brake, View resets the heading, D-pad right forces a shot. `docs/DRIVE_TEAM.md` is the card.
- **Shoot and shuttle are two buttons.** Under RT the state machine's zone guards no longer flip the shot
  into a shuttle: a shot held outside our zone waits and says OUT OF ZONE. Under Y it never flips into a
  hub shot. The autos and the score-or-feed `holdShoot` keep 581's flips.
- **Held, not tapped.** Every shot and every intake runs only while its button is down. There is no
  stop-shooting button; letting go is the stop.
- **No longer buttons.** The stepped speed limit is the driver profile's speed cap,
  `/Catalyst/Numbers/Driver/SpeedCap` (0.2 to 1.0), set from the laptop or Console, or `DriverPreset` in
  code. The assist level is the preset's (every preset starts on LIGHT); changing it means changing
  `DriverPreset`. Hood and deploy home on the first enable of Drive or an auto; the pit's Bring-up
  homing modes remain. Without won/lost auto, when the field does not say who won auto the robot shoots
  whenever shoot is held, and the driver watches the hub.
- **Removed with the second pad.** The operator's takeover of the drive, the operator's heading nudge,
  DriveOwner's governor and four rumble events. All rumble goes to the one pad.
- **Unmeasured.** Shoot and intake are on the triggers, and a DualSense's triggers never reached the
  robot on the alpha-6 Driver Station (Catalyst X1, 2026-09-14). This pad's have not been measured.
  `/Catalyst/Numbers/Driver/TriggersSeen`, `LeftTrigger` and `RightTrigger` say what arrives (-1 when
  the triggers are not delivered). Check them before the robot drives. If they do not arrive, shoot and
  intake are dead until the driver picks two other buttons.
- **Not driven on the robot.** It passes in simulation (247 tests).

## 2026-10-05: the optimize branch merged

Twelve commits from 2026-09-25 and 09-26 on `optimize/systemcore` had never reached `systemcore`, the
branch that is deployed. Commit 90b4f15 merges them.

- **What came with it.** 5805's own CAN ids, from the motor tracking sheet. Five buses and no CANivore
  (`can_s0` to `can_s4`). `docs/WIRING.md`, the wiring plan. Field Lab campaigns and op modes. Shooter
  RPM clamps. Hood and deploy changes. BatteryMonitor and RobotSummary.
- **What was not taken: the branch's two-pad button map.** The driver's own single-pad map of 2026-10-04
  replaces it.
- **What was not taken: the range auto-align as a drive command.** It was on Y, which is shuttle now. The
  driver asked for no pre-programmed driving. It also pointed the robot's front at the hub, and the
  shooter faces backward. `ShotRangeAlign` and its tests remain, used by no button.
- **Not driven on the robot.** The merged tree passes 261 tests in simulation.

## 2026-10-05: the warm-up waits for FULL, and unjam is a tap

Two drive-team decisions, both answering questions the hold-to-shoot work had left open.

- **The automatic warm-up is the assist level's.** 581's robot, with a full hopper in its zone, spins
  the shooter up with no button held, and the aim then turns the robot and caps it at 1.5 m/s. On
  Numbers that happens only at assist level FULL (`RobotManager.setAutoWarmup`). At OFF and LIGHT, which
  is where every driver preset starts, the shooter, the heading and the speed wait for RT.
- **The cameras may get ready early.** When 581's warm-up condition holds (`RobotManager.shotLikelySoon`,
  published as `Numbers/Shot/LikelySoon`), the cameras go to the hub's tags at every level. That moves
  nothing, and the pose the shot is aimed from is already the hub's when RT is pressed. It is new at FULL
  too: before, the hub-tag mode came on only in PREPARE_SCORE and SCORE.
- **Unjam is a tap.** B runs the unjam for `Driver/UnjamTapSeconds` (1.0 s) and it ends by itself; a
  second tap starts the time again. It had been hold-to-run since hold-to-shoot, because a latched
  unjam feeds a spinning shooter. A short timed tap is the drive team's choice, and the one thing on
  the pad that runs with no button down.

In simulation only.

## 2026-10-05: the intake and the hood never drive into a stop

Thomas, 2026-10-05. The intake extension is a Kraken with a 10-tooth pinion on a 50-tooth gear, and on that
shaft a 10-tooth pinion on a 57-tooth rack: two rack teeth per motor turn, two motors, one per side.
Printed (PLA) stops keep it off the ends of the rack, and driving it past either end breaks it. The hood is
the same kind of mechanism. Before this, 581's homing ran both into a stop: the first enable drove the
intake outward at 4 V until both motors drew 35 A against the outer stop, and the hood down at -1 V until
10 A. Team 5805's 2026 robot (Leviticus) ran its hood and its intake pivot without ever homing at
power-on, and this is that scheme.

- **The zero is taken at power-on.** The robot is switched on with the intake fully stowed and the hood
  fully down. A motor controller that has just powered up is given that position. One that kept its power
  through a restart of the robot code keeps its count (`TravelGuard.bootZero`), so a code restart mid-match
  with the intake out does not lose where it is. It is done at start-up and not at the first enable, so
  that a mechanism moved by hand while the robot is disabled is followed, and not mistaken for a kept
  count.
- **The travel is measured by hand, once.** `Setup/MeasureTravel`: robot disabled, motors off, a person
  slides the intake and the hood end to end. The result is stored in `numbers-setup.properties`
  (`Mechanisms.DEPLOY_TRAVEL_MOTOR_ROTATIONS`, `Mechanisms.HOOD_TRAVEL_DEG`). Started stowed and down, the
  way the count runs also checks the motor direction, and a wrong direction or two intake sides that do not
  count alike saves nothing. The intake will not move until it has been measured; the hood, unmeasured,
  runs 581's 11 to 45 degrees.
- **The limits are enforced by the motor controllers.** The code's lengths (5.0 in stowed to 11.8 in out)
  are laid over the measured travel, and each controller is given soft limits it enforces by itself.
- **A stall cuts the push, and then retries with a doubling wait.** A motor that pushes and does not move
  for 0.25 s stops pushing and holds, then tries again after 1 s, then 2, 4, up to 16 s; a move that
  arrives resets it. On the intake it applies to extending only, because retracting squeezes fuel on
  purpose. It does not latch: a latch would let one wedged ball cost the mechanism for the match. It does
  not retry at once either: an immediate retry would hammer a stop that is not where the numbers say.
- **What was removed.** 581's current-spike homing for both mechanisms, and the `HomeDeployInwardInAuto`
  feature flag (it chose which way the deploy homed in auto, and nothing homes now). The Bring-up modes
  "Home hood" and "Home deploy" became "Zero hood here" and "Zero intake here": a person's word that the
  mechanism is stowed or down right now, for when the robot was switched on out of place.
- **Unmeasured / unverified.**
  - None of it has run on the robot. It passes in simulation only.
  - The stall cut-out cannot be exercised in simulation at all: simulated motors draw no current.
  - The soft-limit directions are a first guess, to check on the robot.
  - The stall thresholds are first guesses, to check on the robot: intake 15 A, 0.5 in/s, 0.25 s; hood
    15 A, 2 deg/s, 0.25 s.
  - The hood's travel check assumes 581's 119.35:1 gearing.
## 2026-10-08: live rear Limelight configuration (initial snapshot; later superseded)

Hardware Manager observed the Limelight 4 at `10.58.5.13` (`limelight-right`), OS 2026.0, Systemcore slot 0. It saved hostname `shooter` and static `10.58.5.11/24`, gateway `10.58.5.1`; camera is now connected and healthy at the configured name/address. Pipeline 0 is Classic36h11, 165.1 mm marker, Full 3D on; the welded field map upload returned HTTP 200. Saved classic UI mount: forward -0.32100012 m, right -0.00000508 m, up 0.4103624 m, roll 0°, pitch +20°, yaw 180°. This matches the 581 rear geometry. This initial live snapshot showed `NO_TARGETS`, localization `LOST`, and `Seeded=false`; a later moving-shot recording superseded this status with fresh trusted pose and tag 10 visible in 62 of 67 SCORE samples. That short interval does not establish full competition validation or scoring accuracy. Source/config evidence: `outputs/shop-live/camera-applied-settings.json` and `outputs/camera-setup.md`.

## 2026-10-08: shooter flywheel model update

Thomas supplied a 4 in diameter, 0.98 lb 316 stainless flywheel with reported inertia 2.7 lb·in². It spins three times faster than the shooter drum. The added reflected drum inertia is 0.0071111436 kg·m²; total drum-reflected inertia is 0.0110111436 kg·m². Shooter MOI and simulation model were updated; drum gear ratio, gains and RPM conversion were not changed. See `outputs/shop-live/added-flywheel.json`.

## 2026-10-08: mass, practice wheels and shot-test setup

Thomas reports robot mass including battery and bumpers as 139.8 lb (63.411733326 kg); the source mass value is updated. Chassis MOI remains the uniform-box estimate, and COM height is still a placeholder. The current rubber practice-wheel radius is 1.98 in. Defer slip-current calibration until competition WCP tread wheels are fitted; leave the 120 A placeholder in place until measured. A later telemetry snapshot shows hood homing `IDLE`, superseding the earlier `UNHOMED` report; verify it remains homed before motion. The short moving-score test had fresh trusted pose with tag 10 visible in 62/67 SCORE samples. It did not record FEED or FORCE_SCORE, and observed scoring accuracy plus full competition validation remain incomplete.


## 2026-10-08: reported shuttle test and pending intake changes

Thomas reports the shuttle/moving-shot test succeeded. The 7.5 in command minimum and reverse soft limit nominally leave the intake 2.5 in outward from the former fully-in reference; confirm bumper-flush alignment on the robot; physical minimum/REST/travel mapping remain 5 in / 4.85 in / measured travel. Normal and auto/manual stow stop at the operational minimum; agitation never retracts fully in. Validated source starts one inward agitation sweep during held-shot PREPARE only, with finite positive requested RPM and flywheel speed 95–105% of request; it runs the hopper floor at 2 V with the existing 4 V intake retract assist and feeder at 0, then first SCORE latches and pauses through later interruptions. The default duration is 2.4 s, but the robot tuning file retains 2.7 s and needs a disabled update at the next shop. Source/build/installDist validation passed 25 focused tests, including the final travel-setup and trench-auto regressions. Simulation auto timing was first shot 7.17 s, second 17.07 s, finish 18.50 s; simulation only. The current offline source change has not been deployed. No robot connection/deployment is authorized tonight; the current offline intake change is not deployed and remains unverified on hardware. Run `run-205030.csv` recorded 67 SCORE samples, 60 moving above 0.2 m/s and 55 explicitly SOTF; pose was trusted and tag 10 was visible in 62/67 samples. It had no FEED or FORCE_SCORE samples, and shot accuracy remains unverified.

## 2026-10-10: next disabled match deployment

The next batch uses a 0.05-inch farther full-extension target without rescaling intake calibration,
a 1.2-second single inward agitation stroke, and a +1V collection boost after more than two seconds.
Scoring-only default RPM correction is 1555/1560; existing measured points and other trims remain.
Auto paths tuck before crossing and reserve the full second pass, with higher segment speeds and
shallow turn-in caps. Scoring driver velocity is capped before limiting to remove hidden full-speed
state on reversal. See FIELD_FOLLOWUP_2026-10-10.md for controls and physical acceptance checks.


### October 11 playoff return and shot throughput

An actual autonomous idle-stow request now permits one short paired release before retrying the original 7-inch stow. Both fresh sides must be within 0.10 inch; the common release target is 0.10 inch beyond the farther side, at most 0.20 inch per side. Release is 0.12 s, neutral settle 0.08 s, retry 0.35 s. A later confirmed retraction stall may try again, maximum two attempts per continuous stow. Scoring compaction never borrows this behavior. Existing bump clearance, calibration, current, travel, and freshness guards remain. Already-established 10.5-inch partial clearance cancels an outward pulse. This cannot repair severe carriage racking or a mechanical obstruction; native simulation verifies requests rather than mechanical release effectiveness.

Scoring floor and feeder requests increase from 10 to 10.5 V; staging/intaking/eject remain unchanged. Below-target flywheel assist increases from 4 A/RPS capped 15 A to 5 A/RPS capped 18 A, and still disappears at/above target. Saved shot table, RPM trim, hood angles, feeding readiness gates, and native current limits remain unchanged. This improves unsaturated recovery requests; it cannot accelerate the already current-limited portion of a cold spin-up. Loaded accuracy and battery sag need physical observation.

Both deep collection strips move 2 cm toward our hub (Blue X=6.98 m) to restore the reserved partner corridor in the route-outline simulation. Chooser names, bump speed, two-pass sequence, and scoring deadlines remain.


### Post-event auto bump return

See AUTO_BUMP_RECOVERY_2026-10-11.md. Custom non-shooting auto travel now uses native wheel velocity rather than the library's open-loop field request, with unchanged gains/current limits. Earlier footprint-safe return yaw and bounded in-lane lateral recentering reduce avoidable alignment/route loss. Exact bump blockers are logged. Deep strips are X6.94 with restrained incoming corners; 3.0/3.5 m/s bump caps, 9.3-second reserve, 19.8-second deadline and shot tuning remain. The 3.2 m/s/1.85 m endpoint candidate was rejected by cycle timing checks. The robot is offline for maintenance; hardware validation and deployment remain outstanding.


### Faster bump entry

Added one bounded post-gate run-up (5.0 m/s² command acceleration, existing 3.5 m/s cap, 0.60 s budget) with fresh level IMU, safe lane, square heading and partial intake clearance. No current-limit, shot, endpoint or reserve changes. The burst carries into a legitimate incline and relinquishes the subsequent turn after body clearance. Initial native simulations exposed a second-collection heading handoff deadlock; it was fixed with whole-body clearance and target-matched ownership release, retaining original two-pass and scoring assertions. Software/native verification is recorded separately; robot remains offline and undeployed.


### Two-pass scoring agitation - October 12

See TWO_PASS_AGITATION_2026-10-12.md. The previous one-stroke scoring profile is superseded by halfway-in, a feedback-confirmed quarter-inch reset, and a 1.5x faster inward finish to the same safe endpoint. Existing saved reference time and shot calibration remain. Readiness pauses freeze phase/timers, and actual release/disable/overrides reset. Missing movement or untrusted paired feedback prevents an outward retry. Robot remains offline; target/native verification is separate from physical ball-flow proof.


### Intake-facing response and Catalyst ARES proposal - October 12

Thomas reports LB intake-facing turns too slowly; both possible added cameras are LL4s. The candidate
changes only FACE tracking/default cap and its explicit-request timing, retaining driver/aim priority,
normal passive-assist ramps, the intake pivot and existing physical/shot protections. Native response
traces and regression evidence are saved with the build record; actual loaded turning needs robot checks.
See ARES_PLAN_2026-10-12.md for Autonomous Routing and Environmental Sensing: source-verified
multicamera plumbing, staged perception/navigation, readiness gaps and measurable feasibility checks.
The runtime camera roster stays rear-only, and no ARES motion/perception mode is activated.


### Persistent motion integrity after bump/beach failures - October 14

Thomas reports false travel on a bump or when stuck. The old Physics Core native pose pass-through,
transient-only common-slip detection, two-second wheel-trust restoration and gravity-inclusive
Pigeon input are confirmed source gaps. Numbers opts into the new bounded motion observer and
uses its shared pose/velocity/status for path projection and normal score/shuttle gates. Freshness,
native/IMU epoch alignment, delayed-fix rules, continuous level checks and checkpoint-preserving
bounded repair are regression-tested. Working shot calibration, wheel radius, IDs, current limits,
auto paths and manual driver settings are preserved. See MOTION_INTEGRITY_2026-10-14.md for
source/observability limits and controlled shop checks. Robot is offline; this is not field proof.


### Gyro-wheel consensus and controller-gap bump continuity - October 14

Numbers now supplies matched raw gyro/cumulative module positions to optional Physics Core shadow
odometry. Three-module consensus rejects one wheel outlier; SE(2) travel, persistent correction and
capture-time weighted camera translation complement the separate common-wheelspin observer.
Raw slip/shot protections remain conservative. Bump run-up caps integration dt but preserves actual
elapsed budgets instead of canceling on a long controller interval with otherwise fresh data.
No geometry, current limits or working shot calibration changed. See MOTION_INTEGRITY_2026-10-14.md.
Offline checks and the prepared build are separate from real bump/IMU validation and deployment.


Independent review also caught interval-mean speed substituted for endpoint velocity (corrected),
native-only camera freshness certifying a disagreeing shadow aim pose (same accepted capture and
larger pre-correction residual now required), and a terminal-arrival/HOLD race reporting false Lost
while cancellation unwound (terminal frame guard added). Tests retain actual motion/shot/path gates.


## Qualification status: diagnostic only on Numbers

The new gyro-wheel position model is NOT enabled for autonomous navigation or aiming. Its
constant-translation and constant-yaw native characterization passed, but changing-steering
two-pass scenarios repeatedly rejected clean simulated intervals and missed their shot endpoints.
The ending-angle approximation can exceed its consensus tolerance during rapid steering, and a
native packet timestamp alone does not document identical per-signal latency compensation.
Increasing thresholds to make that pass would weaken slip rejection without measured evidence.

Numbers therefore records the trial estimate while the existing guarded native/IMU observer owns
control. Diagnostic rejection or camera history cannot stop motion or certify its aiming pose.
`ControlsMotion=false` confirms this under `Numbers/Localization/GyroWheel`. To qualify a future
version, reconstruct changing-steering intervals at measured sensor times (or accumulate at native
odometry rate), test reversals/combined translation+yaw and both full routes, then validate measured
Pigeon axes and lever arm on hardware. Library callers must explicitly request
`.withGyroWheelOdometryControl(true)` after qualification; configuring module geometry alone does
not grant control. Same-capture shadow camera certification applies when that control is enabled.

The active snapshot, bump-clock and terminal-arrival fixes remain independent of this trial.
`getStateCopy()` replaces the mutable native cache reference for coherent physics sampling.


### Automatic motion recovery and finite steering intervals — October 15

See LOCALIZATION_RECOVERY_2026-10-15.md. Numbers enables optional camera-trajectory recovery after
latched motion faults. Held-out post-event camera captures must produce a bounded current velocity
estimate and agree with fresh native position/velocity before recovery; normal pose observations,
wheel stopping and timeouts remain insufficient. Invalid intervals, gaps, resets and impacts discard
the evidence window. Native heading/pose remain under their existing ownership. The optional
gyro-wheel model now integrates finite steering intervals but stays diagnostic-only. Working shot
calibration, routes, caps, IDs and Pigeon mount are unchanged. SOCAL_STRATEGY_REVIEW_2026-10-15.md
separates official alliance results from Match13 model estimates. Robot offline; shop qualification
and deployment remain outstanding. This supersedes the earlier statement that recovery necessarily
requires a separately installed physical velocity sensor: a qualified camera sequence can now
provide bounded translation-velocity evidence while cameras are visible.
