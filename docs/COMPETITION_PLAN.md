# Numbers: the competition plan

Written 2026-09-29, about ten days before Numbers' first competition. It replaces `AUTONOMY_IDEAS.md`.
The rest of this page is the plan as written that day; see Status for what has landed since.

## Status, 2026-09-29

Landed (all on the `systemcore` branch; `docs/DRIVE_TEAM.md` is the drive-team card for it):
- **Library:** `2.0.0-rc.2-a6` cut locally from `systemcore-alpha6` with `fieldlab-a6` merged. Not
  pushed. Numbers built against it that day; since 2026-09-30 it builds against `2.0.0-rc.3-a6` (also
  local only).
- **A2.1a, A2.1b, A2.1c:** RobotManager's localization questions and the shot-steadiness gate
  (10-loop Pigeon average under 0.35 g, tunable) are answered for real.
- **A2.2 / B2:** the hub schedule reads the FMS game data, then the operator's won/lost buttons, then
  "unknown", which leaves the hub gate open. `DefaultWonAuto` is simulation-only.
- **A2.3:** both pads are PS5 DualSenses, bound through `CommandGamepad` (the layout X1 measured).
  `CommandNiDsXboxController` read the right stick from axis 4, which a DualSense does not have on the
  2027 Driver Station: the driver could not have turned. Nothing is on L2/R2 except overdrive. The turn
  stick has its own deadband (0.20) for the DualSense's rest drift.
- **A2.7 / B4.3:** Physics Core's speed scale is published and no longer reaches the sticks.
- **A2.8, partly:** the driver has one shoot button (B3.1). Since 2026-10-04 it is held: the robot
  shoots only while it is down (see `DRIVE_TEAM.md`).
- **B1:** `LocalizationStatus`, hub-tag mode, vision standard deviations, `UseTagLimelights` as a real
  pit switch, and the robot-side rejection of an unplaceable field-centre fix.
- **B3.1, B3.2, B3.4, B3.5:** one shoot button, `RobotManager/BlockedBy`, the steadiness gate, and an
  approximate shot count (`Numbers/Shots/ThisMatch`).
- **B4.1 / B4.2:** `DriveOwner`, operator takeover and the driver governor.
- **B4.4 / B4.5, changed to 581's way:** `FieldAssist`. Driving at a bump, the heading snaps square
  to it and the driver keeps the speed (581's comp bot does this; it does not slow down, and its autos
  cross at 4 m/s). Driving at a trench, the direction is bent onto the trench's centre line (581's
  `getTrenchAssistSpeeds`, which their comp bot has but never calls). Both need the pose HEALTHY and
  are pit switches. The earlier plan of a speed cap on the bump was dropped: it could stall the robot
  on the bump.
- **B5:** go shoot was removed on 2026-09-30. Teleop has no pre-programmed drives, and `driveToPose`,
  which it used, was wrong on Red (fixed in the library, now `2.0.0-rc.3-a6`). The shared-control work
  that replaced it is in `PROMETHEUS.md`.
- **B6:** rebound as in `NumbersControls` and `DRIVE_TEAM.md`.
- **B7:** an auto starts from vision's pose when it is at least HEALTHY, otherwise from its start pose
  (`ResetPoseForAuto`); `Numbers/Auto/PoseFrom` says which. "Shoot and leave" exists.

Deliberately not built:
- **B3.3 feed warm-up.** 581 has none. Spinning up to feeding speed whenever the hopper is full outside
  our zone would fight the driver heading home to score, where the scoring warm-up already starts on
  its own.
- **Driver rumble for "moving too fast" / "near trench":** the screen says it; more buzzes than the
  drive team can learn in a week is worse than fewer.
- **The bump gate in autos:** Catalyst's `driveToPose` does not read the speed multiplier, and 581's
  autos do the opposite (they cross fast).

Still open:
- **A1.3, A1.4:** the library has neither the tag filter nor the unplaceable-pose reject; both were done
  robot-side instead.
- Everything that needs the robot: the pad press test, camera IPs, mounts and field maps, all the
  placeholders (A2.5), the C1 taped-spot test and the C2 hand-push test, and a first careful run of
  each assist.

**The situation.** The new driver is inexperienced. Thomas wants the robot to do most of the work, and
wants to be able to take the drivetrain himself. There is little robot time for testing. Reliability
therefore beats features: every change has to be testable in simulation first and need only minutes of
robot time.

**How this document is ordered.**
- **Part A** lists everything that is unfinished, stubbed, placeholder or wrong today, in the library
  and in Numbers. It gets fixed first.
- **Part B** turns the ideas into upgraded versions of the systems Numbers already has. They are not
  new systems.
- **Part C** is the schedule and the tests.

Sources: this branch at bd5edfb and its graph (`graphify-out/`, built at the same commit); the
library's alpha-6 line (`~/dev/_worktrees/FrcCatalyst-alpha6`, branch `fieldlab-a6`); team 581's live
vision code (team581/offseason-2026, `comp-bot/.../vision/`); and the WPILib 2027 alpha-6 jars.

---

## First, the camera coverage: 180–270° is roughly right, but the front is blind

From `Constants.Vision`, the three LL4s point **backward** (shooter, yaw 180°), **left** (+90°) and
**right** (−90°). An LL4 sees about 82° horizontally, so:

| Camera | Sees (0° = the intake/front) |
|---|---|
| Right | −131° … −49° |
| Shooter | 139° … 221° (straight back) |
| Left | 49° … 131° |

That is about **246° of the 360°**. The blind areas are a **98° wedge dead ahead** (the intake side)
and two thin gaps of about 8° at the back corners.

What this means in practice:
- **Shooting is well covered.** The robot shoots out the back, so while it aims, the shooter camera
  faces the hub, and our own hub's tags are the best tags on the field. 581 relies on this (see A2.4).
- **Driving forward into the neutral zone**, the robot sees the side walls and what is behind it.
  That is fine as long as those tags are in range.
- **"Nothing should be blocked" is not true on a real field.** Other robots park next to us, stand
  between us and the hub, and cover a side camera completely. Three cameras make a total blackout
  rare, but a few seconds with one or no camera will happen every match. The design must treat
  "vision went quiet" as normal. The pose then runs on wheels and gyro only and slowly gets worse.
  Every automatic feature below checks how good the pose is before it acts.

---

# Part A — What is unfinished today (fix before adding anything)

Severity: **🔴 breaks us at the event** · **🟠 degrades us / hurts the new driver** · **🟡 cleanup, do if time**.
"Robot time" is the minutes on the real robot each item needs, once the code is ready in simulation.

## A1. The library (FrcCatalyst, alpha-6 line)

The library has **no TODO/FIXME markers** in its source. The problems are in how its releases and
branches stand, not in stubs.

| # | Item | Sev | What to do | Robot time |
|---|---|---|---|---|
| A1.1 | **Numbers runs 2.0.0-alpha.4.** The fixes it needs came after that: the speed-scale lurch fix (`confidenceScale()` split out, slip eased with hysteresis) and `resetHeading` seeding 180° on Red. alpha.5 (tagged) and rc.1-a6 (Maven-local only, untagged) exist too. | 🔴 | Cut **one new version** that has all of them (A1.2), and move Numbers to it with `devtools bump-vendordep`. Never re-publish an existing version. | 0, then covered by A3 |
| A1.2 | **The alpha-6 line is split over two branches.** `fieldlab-a6` (rc.1-a6 + Field Lab + resetHeading fix + lurch fix 9541512, 1 commit unpushed) and `systemcore-alpha6` (lurch fix again as 1f4201a, 1 commit unpushed). **rc.1-a6 in Maven-local was built before both fixes.** | 🔴 | Thomas decides which branch is the line; `fieldlab-a6` is the superset. Cut **`2.0.0-rc.2-a6`** from it with `devtools release`, including A1.3. Build it into Maven-local and **freeze the library after that** until the event. | — |
| A1.3 | **Vision has no AprilTag-ID filter.** 581 switches all three cameras to "our hub's tags only" while scoring (A2.4). Catalyst has no per-camera or global tag filter. | 🟠 | Add a small, general API to `LimelightSource`/`VisionSubsystem`: set a tag filter per camera or for all cameras, sent as Limelight's `fiducial_id_filters_set`. Write the spec first and let a dedicated agent land it, as usual. **Fallback if the release slips:** Numbers writes `fiducial_id_filters_set` on each camera's table itself. | 10 min |
| A1.4 | **The field-centre "unplaceable" rejection only covers the legacy Limelight path.** On the LimelightLib path, a camera without the field map can hand the pose (8.27, 4.03) with `tv = 1`. Catalyst relies on `isValid()` there. | 🟠 | Two parts. (a) Operational: upload the welded 2026 map to every camera. (b) In rc.2-a6, reject a pose within 5 cm of the field centre with the centre-origin array all zeros, on both paths. | 5 min per camera |
| A1.5 | **`driveToPose` ignores `setSpeedMultiplier`** and caps itself at 50% of top speed. It is P-only and **never times out on its own**. | 🟠 | No library change for now. Numbers wraps **every** call in `withTimeout` (the autos already do) and passes its own speed cap. Write it in B5 so nobody forgets. | — |
| A1.6 | **No innovation-based rejection.** Vision's innovation is logged, not used to reject. The TooFar filter (`maxAcceptableDistance`) is the only gate against a jump, and it applies only once seeded. | 🟡 | Leave for after the event. Numbers' `maxAcceptableDistance(2.0)` is the protection; think about lowering it to 1.0 m once the robot is on carpet (A2.4). | — |
| A1.7 | **Nothing has driven a real robot** on the 2.x line except X1 (swerve, vision, aim at low speed). The autonomy cores (`CycleCore` etc.) have **never** run on hardware. | 🟠 | Do **not** bring the autonomy package into Numbers for this event. Everything in Part B uses swerve, vision and driveToPose only, which X1 has run. | — |

## A2. Numbers (this branch)

### A2.1 Stubs in RobotManager's gates
RobotManager ported 581's gates with the terms 581's other subsystems answered stubbed
*shoot-permissive*. Some are now answered by `NumbersAiming`; these still are not:

| # | Stub | Effect today | Sev | Fix (detail in Part B) |
|---|---|---|---|---|
| A2.1a | `localizationHealthy()` → `true` (RobotManager.java:662) | The **FALLBACK** score and feed pipelines can never run. The hood will rise near a trench if the pose is lost. | 🔴 | Answered by the new `LocalizationStatus` (B1) |
| A2.1b | `localizationTrustworthy()` → `true` (:667) | The robot shoots on a pose it should not trust | 🔴 | Same (B1), with a stricter level |
| A2.1c | `imuAccelerationLowEnoughToShoot()` → the stub (NumbersAiming.java:208) | It shoots while being hit or while braking hard | 🟠 | Port 581's threshold on the Pigeon's acceleration (B3.4) |

### A2.2 The hub schedule is wrong half the match (🔴, the worst item found)
`HubActivity.resolveAutoWinner()` returns *empty* on the robot. Its comment says WPILib 2027 alpha-6 has
no accessor for the FMS game-specific message. **That is wrong:** the alpha-6 jar has
`org.wpilib.driverstation.MatchState.getGameData()` returning `Optional<String>`, backed by
`DriverStationJNI.getGameData(String)`. I checked this in the actual `wpilibj-java-2027.0.0-alpha-6.jar`
Numbers builds against.

Because it returns empty, the robot falls back to the DS option **`DefaultWonAuto`, which defaults to
`true`**. If we *lost* auto, the robot believes our hub is inactive exactly when it is active. The shot
gate (`hubActive()`) then **refuses to shoot in our active shifts and allows it in our inactive
ones**: half of teleop inverted.

Fix in B2: read `MatchState.getGameData()`, and give the operator a manual fallback. Also confirm at
the event that the 2027 Driver Station relays the message. That is untested, which is why the
fallback exists.

### A2.3 Controls that may not work on the pad we use (🔴 until checked)
- Numbers binds `CommandNiDsXboxController` accessors: `rightTrigger` = intake, `leftTrigger` =
  prepare-to-score, `start` = reset heading, `x`, `a`, `b`, bumpers.
- **On the 2027 DS alpha-6 with a DualSense**, measured on X1: the triggers arrive as **no axis and no
  button at all**, `start()` is really L3, `leftBumper()` is Create, `rightBumper()` is the PS button,
  and `back()` is Options. With a DualSense, **the driver could neither intake nor shoot.**
- An **Xbox pad on the 2027 DS has not been measured.**
- Fix: decide which pads the driver and operator use. Run X1's labelled press test (one input at a time,
  recorded over NT) on *those pads on the competition laptop*. Bind by measured raw index, kept live on
  NT (X1's pattern). Robot time: 10 min, and the robot does not even need to be enabled.

### A2.4 Vision is half finished (🟠)
`Numbers.visionConfig()`'s own javadoc lists what is missing. Here it is, with 581's actual code:
- **Hub-tag mode** (581 `Vision.hubTagsRequest`): whenever RobotManager enters a scoring state, all
  three cameras switch to `fiducial_id_filters_set` = **our hub's 8 tags only** (red 2,3,4,5,8,9,10,11;
  blue 18,19,20,21,24,25,26,27). They wait (WAITING_FOR_HUB_TAGS) until one is seen, debounced. The
  shot is aimed from the tags nearest the target, and other tags cannot pull the pose away mid-shot.
  They go back to all tags on idle.
- **Standard deviations.** 581: `xy = 0.01 · d^0.8` (+ an optional speed term, tuned to 0),
  heading 999, except MegaTag1 heading when tags are closer than 40 in. Catalyst's default is
  `0.5 · (1 + d²·k) / tags`: **about 30× less trust in vision than 581**. The pose will correct
  itself slowly and the shot will be off after contact. Tune `baseXYStdDev` and the distance scaling
  toward 581's curve, and check the result with the hand-push test (C2).
- **The ground camera** (581's 4th): we do not have one. It stays out.

### A2.5 Placeholders (🔴 for driving; the drive guard already refuses to move with them)
`/Catalyst/Numbers/Placeholders` lists them live. From `Constants` / `TunerConstants`:
- every CAN id and the CANivore name (`MECHANISM_BUS`), and the **four wheel zeros**
- drive ratio, coupling ratio and wheel radius (`calibration`), and slip current (120 A placeholder)
- Pigeon mount yaw (−90° is 581's), Pigeon and Systemcore positions, and the Systemcore mount
- mass (60 kg) and centre-of-mass height (0.25 m), which Physics Core's tip model uses
- bumper thickness, PDH present/bus/id, tower sensor SmartIO port, and hopper CANrange id
- **the three cameras' names, IPs and mounts**, all 581's

**This repo has no commits since 2026-09-19.** If bring-up happened, its measurements live only in the
robot's stored setup file (`Constants`' stored-value mechanism, `SETUP_REVISION`). **Copy them off the
robot into the repo first**, so a re-image or a new Systemcore doesn't lose them.

### A2.6 Things defined and wired to nothing (🟡, but know they are dead)
- DS options: `UseTagLimelights` is read by nothing, so there is **no pit switch to turn vision off**.
  Make it real (B1), because it is a useful escape hatch. `UseBumpAssist` and `ResetPoseForAuto` are
  also read by nothing.
- Feature flags: `ClusterMap`, `UnbeachAutoIRL`/`UnbeachAutoSimOnly` and `TofRegressionModel` are
  unused (581 features never ported). Leave them off.
- `RobotKind` compares against **581's roboRIO serial**, so `IS_COMP_BOT` is always true. On
  Systemcore there is no roboRIO serial. Harmless: it picks the tower sensor on and deploy brake mode,
  which is what we want. Delete the TODO rather than "fix" it.
- `HopperManager` `INTAKE_FILL_DELAY_SECONDS` (0.5 s) is a guess at 581's debounce. It only matters if
  the CANrange is off.
- The hood and the intake no longer home by driving into a stop (2026-10-05, `NOTES.md`): they take
  their zero at power-on, stowed and down. Their stall cut-out thresholds are first guesses to check
  on the robot.

### A2.7 Physics Core scales the sticks (🟠, the X1 "shifting gears" lurch)
`Numbers.periodic()` does `setSpeedMultiplier(constraints.speedScale() * capScale)`. On alpha.4,
`speedScale()` includes the localisation-confidence bands 0.75/0.45/0.25. That means **every time a
camera goes quiet, the driver's top speed drops in a step**. With the partial blackouts described
above, that happens several times a match. Fix both ways, as X1 master (b71f0db) did:
- Move to rc.2-a6 (A1.1).
- Stop sending the scale to the sticks at all: publish it as `Numbers/PhysicsSpeedScale` and keep only
  the driver's cap.

**Pose confidence must decide what the robot may do *by itself*, never how fast the driver goes.**

### A2.8 Things that exist but are unbound
- `prepareFeedRequest`, `prepareScoreOrFeedRequest`, `warmupFeedRequest` and
  `warmupScoreOrFeedRequest` exist, and **no button calls them**. Feeding is still reachable in teleop without them: RobotManager's PREPARE_SCORE flips to PREPARE_FEED by itself outside the alliance zone. (The four requests are still unbound.)
- `setTrenchOverrideRequest` (581's driver "I know I'm near the trench, shoot anyway") is unbound.
- The **smart warm-up for scoring already works on its own**: `warmupScoreCondition` spins up when the
  hopper is full, the robot is in our zone, it is not intaking, and it faces within 90° of the hub.
  Feeding has no equivalent.

## A3. Hardware and event questions (🔴, answer this week)
1. **Is the event running a 2027 / Systemcore-capable FMS?** Everything assumes the 2027 DS talks to
   the field. Confirm with the event before anything else.
2. The Physics Core fix and resetHeading fix are on the robot only after A1.1.
3. LL4s run hot (65–85 °C in free air, and vision warns at 80 °C). Check their airflow inside the robot.
4. **The 2027 DS e-stops on the space bar even when it isn't the focused window.** Nobody types on the
   DS laptop while the robot is enabled. Put that on the drive-team checklist.

---

# Part B — The upgraded systems

Each subsection is an existing system and what it becomes. The principle stays the same: **the driver
says *what*, the robot decides *how*, and Thomas can take over at any time.**

## B1. Localization → one `LocalizationStatus` everyone asks

**Today.** Vision fuses into the drive pose. Physics Core keeps its own confidence, VisionSubsystem has
`health()` (OK/DEGRADED/BLIND), and RobotManager's two questions are stubbed `true`. Nothing combines
these three.

**Upgrade.** A small class in Numbers, `localization/LocalizationStatus`, computed once a loop before
the aim:

| Level | Meaning | Rule (starting values, all NT tunables) |
|---|---|---|
| `TRUSTED` | Good enough to shoot from | a vision fix accepted in the last 0.5 s from ≥1 camera, **and** the fused pose within 0.15 m / 5° of that fix, **and** on the carpet |
| `HEALTHY` | Good enough to feed, aim and assist | a fix in the last 2.0 s, **or** TRUSTED within the last 3 s with the wheels not slipping (Physics Core slip low) |
| `DEGRADED` | Wheels and gyro only, drifting | a fix within 8 s |
| `LOST` | Don't believe it | nothing for 8 s, never seeded, or vision switched off in the pit |

- RobotManager's `localizationTrustworthy()` = `TRUSTED`; `localizationHealthy()` = `HEALTHY` or
  better. That un-stubs A2.1a/b and makes 581's **FALLBACK pipelines** reachable exactly as 581 uses
  them.
- Every assist in B4/B5 requires `HEALTHY`, and "go shoot" requires `TRUSTED`.
- **Publish** `Numbers/Localization/Level`, `/SecondsSinceFix`, `/CamerasSeeing` (0–3) and
  `/Why` (the failing rule, e.g. *"no fix 3.1 s"*). Console shows the level as a coloured badge Thomas
  can read at a glance.
- **`UseTagLimelights` becomes real:** off means vision is not fused and the level is `LOST`, so the
  robot runs 581's fallbacks. It is the pit escape hatch if a camera misbehaves at the event.

**Vision tuning that goes with it (A2.4):**
- **Hub-tag mode:** while RobotManager is in PREPARE_SCORE/SCORE, set all three cameras to our hub's
  8 tags; switch back on leaving. Wait for a debounced hub-tag sighting, as 581 does, before calling the
  pose TRUSTED for a shot.
- **Standard deviations:** move Catalyst's knobs toward 581's `0.01·d^0.8`. Don't copy it blindly,
  because it is very aggressive. Start at about 5× 581's values, then tighten until the hand-push test
  (C2) shows no jitter. Heading from vision stays disabled while enabled (already so; X1 learned this).
- **Pre-match heading from tags is already done.** The sink takes the full pose, heading included,
  while disabled, and Catalyst seeds from MegaTag1 when unseeded. So once cameras see tags on the field,
  **the driver never needs "reset heading"**. Keep that button on the *operator's* pad, not the
  driver's (B6).
- Reject the **field-centre pose** in Numbers' sink until rc.2-a6 does it (A1.4).

**Tests (simulation):** feed the sink scripted fixes and gaps, and assert the level sequence
TRUSTED → HEALTHY → DEGRADED → LOST and back. Assert that RobotManager picks PREPARE_FALLBACK_SCORE
when the level is below HEALTHY.

## B2. Hub schedule → read the field, with a human fallback

**Today.** The FMS answer is always empty on the robot, and the default "we won auto" inverts half the
match (A2.2).

**Upgrade to `HubActivity`:**
1. **Read `MatchState.getGameData()`** at teleop start and whenever it changes; 'R'/'B' as 581 does.
   Delete the "cannot be answered on 2027" comment.
2. **Operator fallback:** two operator buttons (D-pad left/right, or whatever the measured map gives)
   mean *"we won auto"* / *"we lost auto"*. They are used only if the game data is empty 1 s into
   teleop. Rumble the operator once if it is still unknown at teleop +1 s, so Thomas knows to press one.
   The drive coach can see the hub lights and tell him.
3. **When it is unknown, don't gate.** Unknown means "assume active": the robot shoots rather than
   sitting on a full hopper. That beats guessing `true`. `UseHubState` already exists as the pit switch
   to ignore the schedule entirely.
4. **Publish** `HubActivity/Source` = FMS / OPERATOR / UNKNOWN, next to `ActualHubActive` and
   `TimeUntilNextShift`, which already exist. Console shows *"HUB OFF · 12 s"*.

**Tests:** FmsUtilTest already covers the shift table. Add a test that injects game data 'R'/'B' for
each alliance, an operator override, and an unknown case, and asserts the gate.

## B3. Shot pipeline → one button, and it tells you why it isn't shooting

**Today.** The left trigger means prepare-to-*score* only. Feeding is unreachable. When a gate term
fails, the robot just waits, and a new driver has no idea why.

**B3.1 One shoot button.** Bind the driver's shoot button to **`prepareScoreOrFeedRequest`**. It
already exists and picks score or feed by zone, then the normal or FALLBACK pipeline by health. Release
does nothing; `B` (idle) cancels, as now. The driver never decides between scoring and feeding.

**B3.2 The shot blocker readout (the most useful feature for a new driver).** RobotManager already
evaluates the 9-term score gate and the 6-term feed gate. Publish the **first failing term** as
`RobotManager/BlockedBy`, e.g. *HEADING*, *SPIN-UP*, *HOOD*, *HUB OFF*, *NEAR TRENCH*, *POSE NOT
TRUSTED*, *MOVING TOO FAST*, *DEPLOY STOWED*.
- Console shows it big.
- Rumble the driver differently for the two blockers the driver can fix: *moving too fast* (slow down)
  and *near trench* (move away).
- Everything else is the robot's job, and the driver should just keep holding.

**B3.3 Warm-up for feeding.** Mirror `warmupScoreCondition` for feeding: the hopper is full, the robot
is **outside** our zone, it is not intaking, and the feed path is clear. Then call `warmupFeedRequest`.
Leave smart warm-up for scoring as it is. Cancel either when the hopper empties.

**B3.4 IMU acceleration gate.** Port 581's `accelerationLowEnoughToShoot` threshold on the Pigeon's
measured acceleration, debounced about 0.1 s, so the robot doesn't fire during a hit or a hard stop.
Make the threshold a tunable, so if it blocks too often on carpet it can be relaxed without a redeploy.

**B3.5 Shot counting (optional).** Nothing counts balls. A falling edge of the tower sensor while
FEEDer is running is roughly one ball. Publishing `Shots/ThisMatch` lets Thomas see whether the robot
is actually scoring. Do this only if time allows.

**Tests:** NumbersShootingSimTest already drives the full score path. Extend it for feeding from the
neutral zone, and for `BlockedBy` naming the right term when the heading, hub and pose are each made to
fail in turn.

## B4. Drive control → an owner, a governor, and assists

**Today.** The driver's sticks go through `DriverProfile` and then `advancedDrive`. The aim takes the
heading while scoring. The operator pad has no drive at all.

**B4.1 A single `DriveOwner`.** One enum, one place that decides each loop, published as
`Numbers/DriveOwner`:

| Owner | When | Translation from | Rotation from |
|---|---|---|---|
| `DRIVER` | default | driver sticks | driver right stick |
| `DRIVER_AIMED` | RobotManager scoring/feeding (exists today) | driver sticks, capped 1.5 / 4.0 m/s | the aim |
| `OPERATOR` | operator takeover on (B4.2) | **operator** sticks | operator right stick, or the aim when scoring |
| `ASSIST` | trench/bump assist or "go shoot" (B4.4, B5) | the assist, with driver stick speed where noted | the assist |
| `AUTO` | autonomous | the routine | the routine |

- **Priority:** `OPERATOR` > `ASSIST` > `DRIVER_AIMED` > `DRIVER`.
- **Any stick push above 0.35 cancels `ASSIST`** (the pads drift 0.1–0.2 at rest). That applies to the
  current owner's stick, so the driver's sticks cannot cancel an operator takeover.
- Every owner change gives a short **rumble on both pads**, and Console shows the owner.

**B4.2 Operator takeover (Thomas).**
- **Operator Start (measured index): toggle "I have the drive."** The operator's left stick translates
  field-centric and the right stick turns, through the same DriverProfile with its own speed cap. The
  driver's intake, eject and shoot buttons **keep working**, so the driver runs the mechanisms while
  Thomas drives. When the operator presses shoot the aim still takes the heading, but the operator's
  stick translates.
- **Operator Back: "driver governor"** cycles the driver's cap 100% → 70% → 45% (rumble 1/2/3 pulses).
  It replaces the NT `Driver/SpeedCap` knob for in-match use; the knob stays for the pit.
- Before relying on this, confirm in the 2026 manual that Thomas is a legal DRIVER/operator at the
  Driver Station, not the coach.

**B4.3 The Physics Core scale leaves the sticks (A2.7).** The driver's speed comes only from their cap
(and overdrive). Physics Core still **acts** on real danger:
- **tip risk high** → cap acceleration (not speed) and rumble. The `tipRiskHigh` trigger exists; it
  becomes an action, not just a buzz.
- **brownout risk** → overdrive already drops out.

**B4.4 Trench assist (581's zones are already in `RebuiltField`).**
- Entering `inTrenchAssistZone`, with level ≥ HEALTHY and `UseTrenchAssist` on:
  - heading is held square to the trench (0° or 180°, whichever is nearer);
  - a lateral P-controller centres the robot on the trench's centre line, with an 0.8 m/s cap;
  - the driver's stick controls **only speed along the trench**;
  - top speed is capped at about 2.5 m/s.
- It ends when the robot leaves the zone, or on a stick push > 0.35 **sideways**.
- The hood is already kept down near the trench (`smartHoodPrepareScore`).
- Data: the four trench centres and both zone sizes are in `RebuiltField`; only the centre line is new.

**B4.5 Bump gate.**
- `UseBumpAssist` exists and is read by nothing. Make it real: when the Pigeon's pitch or roll passes
  about 6° (tunable), cap speed at about 1.5 m/s, hold the heading square to the bump, and rumble once.
  Release after 0.3 s level.
- The same gate applies in autos (B7).

**Tests:** DriveOwner transitions (driver → operator → assist → cancel) as a pure unit test with no HAL.
Trench assist in `SwerveSimTest`: start misaligned by 0.3 m and 15°, push "forward", and assert it
comes out centred and square.

## B5. Assisted positioning → "go shoot" (only if B1–B4 are solid)

**Today.** Nothing drives the robot to a place in teleop.

**Upgrade.** One driver button, **hold to go**:
1. Refuse unless the level is **TRUSTED** and the hopper is not empty. On refusal, rumble "no" once and
   show why.
2. Choose the nearest **shooting spot** from a short list per alliance side: 2 or 3 points about
   2.4–3.5 m from our hub, where 581's tables are densest. 581's LEFT_SHOOT/RIGHT_SHOOT auto poses are
   good candidates. Skip a spot if the robot would have to cross the hub to reach it.
3. `driveToPose` there with the heading already turned toward the shot, capped at 2.5 m/s, **with
   `withTimeout(4 s)`**. The library's own cap is 50% and it ignores the multiplier (A1.5), so Numbers
   sets the tolerance and cap explicitly.
4. On arrival, `prepareScoreRequest`; the aim and the gates do the rest.
5. When the hopper empties (`!hopperManager.isShooting()` after at least 2 s), or on release, or a
   stick push > 0.35: stop and hand back.

**Why this is safe enough:**
- Nothing new is involved. It reuses driveToPose (X1 has run it), the aim, the gates and LocalizationStatus.
- If the level drops below HEALTHY on the way, it stops where it is.

**Not for this event:** pathing around other robots. If a robot is in the way, the driver takes over
with the stick.

## B6. The driver interface → four inputs

The new driver gets **left stick, right stick, shoot, intake, eject**. Everything else moves to the
operator (Thomas) or the robot.

| Pad | Input | Action |
|---|---|---|
| Driver | Left stick | drive (field-centric) |
| Driver | Right stick | turn (the aim overrides while shooting) |
| Driver | Right trigger* | intake while held |
| Driver | Left trigger* | shoot: score or feed (B3.1) |
| Driver | Left bumper | eject while held |
| Driver | Right bumper | overdrive while held (exists) |
| Driver | B | stop shooting (idle) |
| Driver | Y (hold) | "go shoot" (B5), only if built |
| Operator | Start | take / give back the drive (B4.2) |
| Operator | Back | driver governor 100/70/45% |
| Operator | D-pad L/R | we won / we lost auto (B2) |
| Operator | D-pad Up | reset heading (moved off the driver's pad) |
| Operator | Y | unjam (exists) |
| Operator | X | home hood and deploy (exists) |
| Operator | LB | intake priority (exists) |
| Operator | A | force shot (moved off the driver's pad: it bypasses the interlocks) |

\* If the pad is a DualSense on the 2027 DS, triggers don't exist (A2.3). Move intake and shoot to R1
and L1 by raw index, and move overdrive elsewhere.

**Rumble language.** Keep it small, and teach it on practice day:
- 1 short: the aim took the heading
- double tap: shot fired (exists)
- long: hub turns off in 3 s
- triple: owner changed
- buzz-buzz: "no" (assist refused)

**Console banner.** One line, large type: `AIMING · SHOOTING · FEEDING · BLOCKED: HEADING ·
HUB OFF 12s · OPERATOR DRIVING · POSE LOST`.

Update `NumbersControls` in the same commit as the bindings; its javadoc says why.

## B7. Autos → the ones we have, made safe

**Today.** 581's four autos are on `driveToPose` legs with timeouts and aimed shots. They are sim-only.
Nothing gates the bump, and `ResetPoseForAuto` does nothing.

**Upgrade:**
- **Start pose:**
  - If vision is TRUSTED at auto start, **keep the vision pose.** It catches a robot placed 20 cm off
    its mark.
  - Otherwise reset to the routine's start pose. That is what `ResetPoseForAuto` should mean, so wire
    it to this choice.
- **Bump legs:** gate on the B4.5 pitch/roll signal: slow down while tilted.
- **One fallback auto**, "Shoot preload and leave":
  - aim and shoot the preload from the starting line, then drive about 1.5 m straight out;
  - it uses nothing but the aim and one driveToPose.
  - It is the auto to run whenever anything is doubtful.
- **Validation ladder:** each auto runs in sim, then at 30% speed on carpet with a person walking
  beside it, then at full speed. Don't run an auto at the event that hasn't reached full speed on
  carpet; run the fallback instead.

## B8. Match reliability → switches, checks, and a checklist

- **Every new behaviour gets a pit switch** (NT boolean, default on after testing):
  - `UseTrenchAssist`, `UseBumpAssist`, `UseGoShoot`, `UseHubState` (exists),
    `UseTagLimelights` (made real).
  - A misbehaving feature is turned off in 5 seconds, not fixed with a redeploy in the queue.
- **Pre-match check** (X1's `preflight.py`, already ported): add *cameras 3/3 publishing, field map
  loaded, localization level seen as TRUSTED while disabled on the field, game data source, pad
  indices*.
- **Record every match** with X1's recorder and run-report. The per-wheel command-following check finds
  a jammed module before anyone blames tuning.
- **Drive-team card:** don't type on the DS laptop while the robot is enabled; the operator presses
  won/lost auto when rumbled; what each rumble means.

---

# Part C — The ten days

Robot time is scarce, so the order puts **everything that needs only a laptop first**, batches the
robot sessions, and has a **freeze** at the end.

| Day | Laptop / sim | Robot session (target length) | Done when |
|---|---|---|---|
| 1 (Tue 29) | A3.1 ask the event; A1.2 pick the branch; A1.3 tag filter spec; pull stored measurements off the robot | — | Answers in hand |
| 2 | Cut **rc.2-a6**; Numbers moves to it; 209 tests + new ones green; A2.7 scale out of the sticks | **Session 1 (60 min):** pad press test (A2.3), camera IPs, field maps, measure the mounts (A2.5), taped-spot check (C1) | Three cameras agree within 5 cm |
| 3 | B1 LocalizationStatus, hub-tag mode, std-dev knobs; B2 game data + operator fallback | — | Sim tests pass |
| 4 | B3 one button, BlockedBy, feed warm-up, IMU gate; B6 rebinding | **Session 2 (45 min):** hand-push test (C2); shoot from 3 distances with hub-tag mode; BlockedBy read-out check | No pose jump over 10 cm; shots land |
| 5 | B4 DriveOwner, takeover, governor | — | Unit tests pass |
| 6 | B4.4 trench assist, B4.5 bump gate | **Session 3 (45 min):** takeover drill both ways; trench hands-off at a capped speed | Handoff works blind |
| 7 | fixes from session 3 | **Session 4 (60 min): new-driver practice**, 4-input pad only (C3) | Volunteer test passes |
| 8 | B5 "go shoot" (**only if 1–7 are solid**), else fixes | **Session 5 (45 min):** autos, 30% then full speed; fallback auto | Every auto run used at the event has run on carpet |
| 9 | B8 checklist, preflight additions | **Session 6 (60 min):** full practice matches, recorded | Two clean matches |
| 10 | **Freeze.** Only NT tunables change. Tag the robot commit. | Pit-style check only | Checklist green |

If a session is lost, **drop B5 first, then B4.4/B4.5**. B1, B2, B3.1 and B4.2 are the core and must
not slip.

## The tests that prove each part

- **C1, taped spot:** robot still at a measured spot. Each camera's own pose (`/Catalyst/Vision/<cam>/…`)
  agrees with the others and with the tape within 5 cm and 2°. If one camera is off, its mount is wrong.
- **C2, hand push:** push the robot by hand for 2 minutes all over the half field, including behind the
  hub and in the trench.
  - The Console pose never jumps more than 10 cm.
  - The level is TRUSTED near our hub and at least HEALTHY almost everywhere.
  - Cover a camera with a hand: the level drops, the robot keeps its pose, and the drive speed **does
    not change**.
- **C3, volunteer:** someone who has never driven Numbers plays a 2:20 practice match using only left
  stick, right stick, shoot, intake and eject, and scores. Thomas takes over at least once, then hands
  back.
- **Simulation:** each part B item lands with its own test next to `NumbersShootingSimTest` before it
  touches the robot. `devtools gradle -- test` must be green before every deploy.

## After the event (out of scope now)

- Fuel detection and automatic intake (Catalyst's `driveToPiece` needs a detector, and we don't have a
  ground camera).
- A teleop cycle Autopilot on `CycleCore`, which has never run on hardware (A1.7).
- Innovation-based vision rejection in the library (A1.6).
- Curved auto paths, and choosing a shooting spot based on where the other robots are.
