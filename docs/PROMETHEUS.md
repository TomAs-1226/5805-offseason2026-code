# Project PROMETHEUS

**Internal name. In FrcCatalyst and anything public this is "Autonomy 2.1: shared control".** This
repository is private; the library's is public, so the name PROMETHEUS stays here.

Written 2026-09-30, about nine days before Numbers' first competition. The plan below is as written
that morning; the status section says what has landed since. It follows `COMPETITION_PLAN.md`, which
covers what landed on 2026-09-29. The drive team's side of it is `DRIVE_TEAM.md`.

## Status, 2026-09-30

Landed in commit 4b14e6e on the `systemcore` branch, on FrcCatalyst `2.0.0-rc.3-a6` (cut locally, not
pushed). 239 tests, 0 failures. Item numbers are the plan's own.

**Landed**
- **F1, F2:** `driveToPose` is fixed on Red, and `SharedControlScenario` runs the drive legs and teleop
  on Blue and on Red.
- **F3, F4:** the heading reset clears the hold, and the hold is taken only once the robot has stopped
  rotating. Both are in the library, `2.0.0-rc.3-a6`, which exists only on this laptop (see F11 below).
- **F5, F6:** the driver's turn stick wins over the bump snap, and the assists have hysteresis.
- **F7:** teleop is one command, so nothing is interrupted and nothing has to come back.
- **F8:** go shoot is removed (decision D1), with its button, its pit switch and its constants.
- **F9:** the velocity limiter (T1) and Physics Core's limit on it.
- **F10:** the operator's speed limit goes back to 100% when teleop starts.
- **F12:** a NaN feeder current no longer reaches the shooter feedforward.
- **F13, partly:** `Status/BatteryVolts` is published and the stale comment is fixed. The risk that a
  second flywheel mechanism would overwrite the Console's tunables manifest is not addressed.
- **H1** (heading hold), **H3** (bump snap), **H4** (operator heading nudge).
- **T1** (acceleration limit), **T3** (trench centring).
- **O1** (assist level on the D-pad, with the buzz), **O2** (the nudge).
- **P1** (driver profiles), **P3** (shadow mode, the `AssistShadow` switch).
- **Section 6, items 1 to 3:** the pure cores are unit-tested, the simulation tests run on both
  alliances, and the replay is done. The recorded session of a real driver (8.2 minutes, 50 Hz) was
  replayed through the cores: the stick asks for up to 389 m/s^2 and the limiter sends at most 12; the
  heading that wandered 5.2 degrees on a typical stretch stays within 0.33 with the hold.
- **D2:** the cores are in the library.
- **D3:** every preset starts on LIGHT. This is stricter than the plan's table, which had NEW DRIVER on
  FULL; see section 5.

**Not done**
- **H5**, the auto X-brake while shooting at rest.
- **P2**, the Console line. In progress separately.
- **F11 and D4:** nothing is pushed. The library tag and the branches are on this laptop, so only this
  laptop can build the robot.
- **Sessions A and B on the robot.** Nothing here has driven on the real robot. In particular the bump
  snap and the trench centring (FULL) have not run on it.

## What it is

The driver drives. The software takes over the parts of driving a person does badly under pressure
(holding a heading, not jerking the robot, lining up on an obstacle) and does them quietly. The
operator can turn the help up or down and can steer the heading from the second pad. Nobody presses a
button to make the robot drive itself somewhere.

It is the contingency for a weak driver, and it must not get in a good driver's way. So **how much it
helps is a driver profile**, chosen before the match (section 5). A new driver's habits are one
profile, not the design target.

**The rule above all others: reliability before novelty.** Every item is something a strong team
already runs, or something Numbers already has that is being made safer. Nothing here has moving parts
that cannot be tested on a laptop first.

## What it is not

- Not paths. No "go here" buttons. (Go-shoot on Triangle was one; it was removed, see decision D1.)
- Not perception. There is no forward camera and no accelerator, so the robot cannot see balls or other
  robots. Nothing here pretends to.
- Not the Autonomy 2.0 cycle or task cores (`CycleCore`, `TaskArbiter`, `ChaseCore`). They stay unused
  until after the event.

---

## 1. Phase 0: fix what is wrong first

An audit of the library release (`2.0.0-rc.2-a6`) and of yesterday's robot code found these. They are
ranked by what they would cost in a match. **F1 has to be fixed before the robot drives any auto.**
The evidence column describes the code as it was that morning, before the fixes in the status above.

| # | Problem | Evidence | Fix | Where |
|---|---|---|---|---|
| **F1** | **`driveToPose` drives the wrong way on the Red alliance.** It computes its velocity in field coordinates and sends it through a request Phoenix turns 180° on Red. | Proven in simulation on 2026-09-30: on Red, asked to go from x = 12.0 to 13.0, the robot went to x = 8.09 in 2 s and stopped only at the timeout. Code: `SwerveSubsystem.java:860-882`, request at `:120-122`, perspective at `:1196-1200`. | `driveToPose` sends a Blue-Alliance-perspective request (as `AimedDrive` and `AssistDrive` already do). A Red test asserts the robot arrives. | Library |
| F2 | The same bug reaches **every Red auto, "Shoot and leave", "Leave" and go-shoot.** No test ever set an alliance, so nothing caught it. | `AutoRoutines.java:371-380`, `NumbersAutos.java` (Leave), `Numbers.goShoot`. | Fixed by F1. Add: every sim test that drives runs on **both** alliances. | Robot tests |
| F3 | **Reset heading while driving spins the robot.** The always-on heading hold keeps its old locked heading when the pose heading is reset, then turns the robot by the whole difference at up to ~9.9 rad/s. | `HeadingHold.java:41-57`; `resetHeading()` at `SwerveSubsystem.java:1124-1133` never clears the lock. | Clear the lock on `resetPose` / `resetHeading`. Test: reset while translating, assert no rotation command. | Library |
| F4 | **The heading hold latches too early.** It takes the heading at the instant the turn stick is released, while the robot is still rotating, then drives back to that value. | `SwerveSubsystem.java:760-764`. Size unknown until driven. | Latch only once the turn rate is under a threshold (H1 in section 3 replaces this logic). | Library |
| F5 | **The bump assist ignores the driver's turn stick**, and `stickPushed()` claims to cancel assists but only go-shoot calls it. | `Numbers.java` BUMP branch; javadoc at `stickPushed`. | Rule R1 (section 2): the turn stick always wins. | Robot |
| F6 | **Assists switch on and off at a hard speed threshold**, with no hysteresis. Each flip swaps drive commands and resets the heading hold. | `FieldAssist` thresholds 0.75 and 0.5 m/s. | Rule R3: hysteresis and a ramp. One drive command for all of teleop (section 2), so nothing is swapped. | Robot |
| F7 | **A drive command that is interrupted may not come back.** If X-brake interrupts the aim's drive command mid-shot, the aim may not get the drivetrain back on release. | Depends on commands v3 `whileTrue` behaviour; not yet proven. | Prove in sim. Fixed structurally by having one teleop drive command (section 2). | Robot |
| F8 | **Go-shoot shoots from wherever it is** if its drive leg times out. | `Numbers.goShoot`: the timeout just ends the leg. | Check arrival before shooting, or drop go-shoot (decision D1). | Robot |
| F9 | **No acceleration limit in teleop.** `enableSlewRateLimiting` is never called. The library's own limiter is per-axis and sign-based, so it bends diagonal moves and treats −x acceleration as braking. | `SwerveSubsystem` slew code; unused by Numbers. | T1 in section 3: a magnitude-based limit on the velocity vector. | Library |
| F10 | **The driver's speed limit survives between matches.** A 45% left on from practice carries into the next match. | `DriveOwner.driverHasDrive()` keeps the governor. | It becomes part of the driver profile (section 5) and is shown on Console. | Robot |
| F11 | **`rc.2-a6` exists only on this laptop.** The tag is unpushed and the build is in this machine's local Maven. A pit laptop cannot build the robot. | `~/.m2`, unpushed tag. | Push the library branch and tag, or copy the local Maven folder to the pit laptop. Decide at D4. | Process |
| F12 | A NaN feeder current would reach the shooter feedforward. Low risk: Phoenix reports 0, not NaN. | `RobotManager.java:547`; `InterpolatingTable.get(NaN)` now returns NaN. | Guard with `isFinite`. | Robot |
| F13 | Small: `Status/BatteryVolts` is not published (no `BatteryMonitor.update()`); a stale comment says the driver's Start button resets heading; a second flywheel mechanism built later would overwrite the Console's tunables manifest. | Audit notes. | Fix in passing. | Robot |

Carried over from `COMPETITION_PLAN.md` and still open in the library: the AprilTag ID filter and the
field-centre rejection are done robot-side and belong in the library after the event; CatalystApp and
the test project have not been moved to the new library version.

**What the move from alpha.4 to rc.2-a6 did not break:** only 26 library source files changed and the
dependency list is identical. Vision, motors, logging, health, rumble and the driver profile class are
byte-for-byte the same. The speed-scale change has no effect on driving, because Numbers only logs it.

---

## 2. The design: one drive command, and seven rules

### How it fits Autonomy 2.0

Autonomy 2.0's principle is that a core **decides and never commands**: it reads a snapshot and
returns a record with a reason string. Autonomy 2.1 keeps that. Each assist is a small pure function
that proposes; one blender combines the proposals with the driver's command; the robot sends exactly
one request to the drivetrain.

```
sticks ──> DriverProfile ──> driver command (vx, vy, turn; field frame, Blue origin)
                                   │
   Situation (pose level, speed,   ▼
   tilt, zone, robot state) ──> assists propose ──> SharedControl blends ──> ONE drive request
                                   │                       │
                                   └── each with a reason  └── publishes who owns what, and why
```

- **Library, as Autonomy 2.1** (`frc.lib.catalyst.autonomy`): the `SharedControl` blender, the
  heading-hold and acceleration-limit cores, and the records. All pure, no hardware calls, so they are
  unit-tested without a robot. It reuses 2.0's `Situation` (the snapshot), `AuthorityCore` (the "who
  limited this, and why" attribution) and `AutonomyBoard` (publishing).
- **Numbers**: the field-specific proposals (bump, trench, aim), the operator's controls, the profiles,
  and the one Phoenix request.

**One teleop drive command.** Teleop used to be four commands that swapped in and out (plain drive,
aimed drive, assisted drive, go-shoot), which is where F6 and F7 came from. In 2.1 teleop is a single command
that runs the blender every loop. Nothing is interrupted, so nothing can fail to come back.

### The seven rules of non-intrusion

Every assist obeys these, and each rule has a test.

- **R1. The driver's stick always wins.** Turn stick past its deadband: every heading assist lets go
  within one loop. It comes back only after the stick has rested 0.3 s **and** the robot has stopped
  rotating.
- **R2. An assist never makes the robot go faster** than the driver asked, and never reverses the
  driver's direction of travel.
- **R3. No steps.** An assist's authority ramps in and out (about 0.25 s). Every threshold has
  hysteresis.
- **R4. One owner of the heading at a time**, by a fixed order: operator's stick, then the aim, then the
  bump, then the hold. The owner is published.
- **R5. Everything can be switched off**: per assist in the pit, and all at once by the operator's
  assist level. Level 0 is the raw driver.
- **R6. An assist says what it needs.** The heading hold needs only the gyro. Bump and trench need the
  pose at least HEALTHY. If the need is not met, the assist does nothing.
- **R7. Bounded.** An assist's turn rate and its correction are capped, so a wrong pose can only cost a
  small, slow error.

---

## 3. The feature tree

Status: **exists** (built yesterday), **rework** (exists, changes to fit the rules), **new**.

### H. Heading: the main ask

| # | Feature | What the driver feels | Status |
|---|---|---|---|
| H1 | **Heading hold v2** | Driving without touching the turn stick, the robot keeps pointing where it was. It does not swing back after a turn (F4) or spin on a heading reset (F3). | rework (library) |
| H2 | **Aim** | While shooting, the robot turns itself onto the target. | exists |
| H3 | **Bump snap** | Driving at a bump, the robot squares up. The turn stick overrides it (F5). | rework |
| H4 | **Operator heading nudge** | The operator's right stick steers the heading while the driver keeps driving. This is the "some control over my robot" without taking the whole drive. | new |
| H5 | **Auto X-brake while shooting at rest** | Standing still on target mid-shot, the wheels lock so a defender cannot shove the shot off. 581's comp bot does this. | new |

Left out on purpose: turning the intake toward the direction of travel ("snake mode") and wall snaps.
581 wrote both and their comp bot uses neither.

### T. Translation: smoothing, not steering

| # | Feature | What the driver feels | Status |
|---|---|---|---|
| T1 | **Acceleration limit on the velocity vector** | A slammed stick ramps the robot up and down, no jerk and no wheelspin. It limits the size of the change, not each axis, so diagonals stay straight (F9). The limit comes from the profile. | new (library) |
| T2 | **Speed caps by context** | Slower while shooting (exists: 1.5 m/s scoring, 4.0 feeding). The profile's own cap replaces the stand-alone governor (F10). | rework |
| T3 | **Trench centring** | Driving into a trench, the robot is steered onto the centre line; the speed stays the driver's. Hysteresis added (F6). | rework |

### O. Operator: the dial

| # | Feature | Status |
|---|---|---|
| O1 | **Assist level**: OFF, LIGHT, FULL, on the operator's D-pad left/right, with a buzz. LIGHT is heading hold and the acceleration limit. FULL adds bump and trench. | new |
| O2 | **Heading nudge** (H4). | new |
| O3 | **Take the whole drive** (Options), and the per-assist pit switches. | exists |

### P. Profiles, and what the drive team sees

| # | Feature | Status |
|---|---|---|
| P1 | **Driver profiles** (section 5), chosen before the match. | new |
| P2 | **Console**: one line saying who owns the heading and why ("HOLD", "AIM", "BUMP", "OPERATOR", or the driver), the assist level and the profile name. | new (small) |
| P3 | **Shadow mode**: an assist computes and logs what it *would* do without acting. Used for the first minutes on the real robot. | new |

---

## 4. Why heading hold and smoothing first: the measurements

From the 2026-09-29 recording of the new driver on Catalyst X1 (8.2 minutes at 50 Hz; X1's roboRIO
line, speed capped at 25%). It is one driver on one robot, used here as evidence that the two features
address something real, not as tuning for Numbers.

- The driver moved with the turn stick at rest **93%** of the time they were moving.
- During those stretches the heading still wandered: **5.9° on a typical stretch, 11° at the 90th
  percentile, 35° at worst.** A heading hold acts exactly then, and only then.
- The stick asked for accelerations up to **15 m/s² at the 99th percentile**, at a quarter of top
  speed. On carpet, traction allows about 10.8. At full speed the same habit asks for several times
  that.

The recording is also a test input: the blender can be replayed against it on a laptop (section 6).

---

## 5. Driver profiles

A profile is a named set of numbers. It is selected on the dashboard before the match and published, so
Console shows which one is live.

| Setting | NEUTRAL (default) | NEW DRIVER | VETERAN |
|---|---|---|---|
| Top speed cap | 100% | 70% | 100% |
| Launch limit | 10 m/s^2 | 6 m/s^2 | 12 m/s^2 |
| Stop limit | 12 m/s^2 | 9 m/s^2 | 14 m/s^2 |
| Heading hold gain | 5.0 | 6.0 | 4.0 |
| Default assist level | LIGHT | LIGHT | LIGHT |

These are the numbers in `drive/DriverPreset.java`. Physics Core can lower the launch limit further,
never under 4 m/s^2. The plan first had stick deadband, turn deadband and curve in the profile; they are
not (they stay their own live knobs).

- **NEUTRAL** drives like Numbers did before, plus the smoothing and the hold. It is what runs if nobody
  chooses.
- **NEW DRIVER** comes from the recording: this driver lives at full stick, so the cap sets their speed,
  not the stick. The plan started this profile on FULL. It starts on LIGHT: FULL's bump snap and trench
  centring have not run on the robot, and a new driver is the last person to find out what they do.
  The operator raises the level when it has been tried.
- **VETERAN** is for the old driver if they return: tune it with them in one session.

The numbers in a profile are live-tunable, so a session with a driver adjusts their profile without a
redeploy. Choosing a profile writes its numbers into the live knobs (`Driver/SpeedCap`,
`Driver/AccelLimitMps2`, `Driver/DecelLimitMps2`, `Driver/HoldKp`); it is chosen on the string topic
`/Catalyst/Numbers/Driver/Profile`. The operator's assist level overrides the profile's default during a
match.

---

## 6. How it is made reliable

1. **Pure cores, tested without a robot.** Each rule R1–R7 has a unit test.
2. **Both alliances, always.** Every simulation test that moves the robot runs on Blue and on Red. F1
   went unnoticed because no test set an alliance.
3. **Replay.** The recorded driver session is fed through the blender on a laptop. Measured: the
   heading wander with and without the hold, the peak acceleration with and without the limit, and that
   the output never exceeds the driver's speed (R2).
4. **Shadow mode first on the robot** (P3): 2 minutes of driving with the assists computing and logging
   only, then the log is checked before they are switched on.
5. **A switch for everything** (R5), and the assist level defaults to what the profile says.
6. **Library freeze after one release.** F1, F3, F4, F9 and the 2.1 cores go into one release
   (`2.0.0-rc.3-a6`), and the library is not touched again before the event.

---

## 7. Order of work

Robot time is the scarce thing, so laptop work is batched ahead of each session.

| Step | Work | Robot time |
|---|---|---|
| 1 | **F1, F2, F3**: the Red `driveToPose` fix, the heading-reset fix, both-alliance tests. | none |
| 2 | **One teleop drive command + `SharedControl`** with rules R1–R7; move aim, bump and trench onto it (fixes F5, F6, F7). Behaviour otherwise unchanged. | none |
| 3 | **H1 heading hold v2 and T1 acceleration limit**, with the replay test. Cut `rc.3-a6`; freeze the library. | none |
| 4 | **Profiles (P1), assist level (O1), heading nudge (H4), Console line (P2), shadow mode (P3).** | none |
| 5 | **Session A (45 min):** shadow mode, then heading hold and acceleration limit on, on both alliance settings. Reset heading while driving. | 45 min |
| 6 | **H5 auto X-brake**, and fixes from session A. | none |
| 7 | **Session B (45 min):** bump and trench at FULL, operator nudge and takeover drills, one profile tuned with a driver. | 45 min |
| 8 | Freeze. Only profile numbers change. | pit checks |

If time runs short, steps 1–3 and session A are the core. H5 and trench centring go first.

---

## 8. Decisions for Thomas

- **D1. Go-shoot (Triangle).** It is a pre-programmed drive, which is what this plan avoids, and it was
  broken on Red until F1 landed. Recommendation was to switch it off and remove the binding.
  **Decided and done 2026-09-30:** it is removed, with its button, its option and its constants. The code
  is not kept; it is in the git history.
- **D2. Where the cores live.** Recommendation: in the library as Autonomy 2.1, because a library
  release is needed for F1 anyway and pure cores carry little risk. The alternative is to keep them in
  Numbers until after the event and release nothing but the fixes. **Done: the cores are in the library.**
- **D3. Bump and trench defaults.** Both defaulted on and neither has run on the robot. With the
  assist level, they are on only at FULL. Recommendation: NEUTRAL starts at LIGHT, so they are off
  until someone asks for them. **Done, and stricter: every preset starts on LIGHT** (section 5).
- **D4. Pushing.** The library tag and both branches are unpushed. Until they are pushed, only this
  laptop can build the robot (F11).
