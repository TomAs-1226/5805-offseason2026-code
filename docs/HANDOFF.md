# Numbers: handoff, 2026-10-08

## NI Driver Station compatibility candidate

See [NI Driver Station operation](NI_DRIVER_STATION.md). Deployment now defaults to NI with the
same physical controls and Console auto selection/acknowledgement; NI chooses Auto or Teleop.
The original FIRST 2027 profile remains available through `--driver-station first2027`, including
named bring-up routines. NI Test is neutral. This implementation changes no tuning or route data;
physical NI validation is pending. The prior source baseline is `7b400a0`. Follow the disabled
input check and brief controlled mode-transition checks before using a moving auto.

## October 29: trench second-pass candidate

See [two-pass route revision](AUTO_TRENCH_SECOND_PASS_2026-10-29.md). First return keeps SOTF
then a longer stationary finish; pass two tucks through the trench, collects directly at midfield,
returns over the bump with coarse hub-facing path yaw and warm-up, then aims/feeds stationary. Existing physical
clearance, current and shot-readiness gates remain. Last confirmed deployment before this revision
was `dc51b8b`. Further checks were skipped at Thomas's request; new-route timing and loaded scoring
are unqualified, and no passing-test or hardware-run claim is made for this candidate.


## October 27: startup, heading continuity and auto recovery candidate

Current source is an **offline candidate** for the next deployment; the last deployed build is
`685f5f4`, and the robot is unavailable. The user-reported issue was Red Deep
Right two-pass auto: the shooter faced the wrong way after the bump. The user did not identify
which pass, and no physical log from `685f5f4` was captured, so cause and pass are unconfirmed.

The candidate keeps authored path yaw until the first qualified moving aim, extends the existing
camera-qualified shot eligibility path to auto while preserving its certificate, freshness, gyro
and feed gates, and requires known heading for normal hardware shots. Red heading no longer gets
an extra 180-degree adjustment on every restart. A small atomic disabled deploy checkpoint lets
the next program startup restore the current raw gyro plus offset only on the same OS boot, matching
target commit and within 120 seconds; startup consumes it once. Missing/invalid state is advisory,
never a robot-load or DS-enable block. Full-power cold boots do not guess heading: independently
seed MT1 while disabled, or use the known selected-autostart/driver reset bootstrap. MT2 remains
available after bootstrap. Calibration is unchanged. The first upgrade from old `685f5f4` cannot
preserve an unknown prior field frame; use camera/autostart reference.

Auto updates retain the 4.2 m/s loaded bump request, honor follower braking down to at least
0.8 m/s until full-body/attitude clearance, and remove forced late reverse. First stationary finish
cap is 2.5 s within the existing second-cycle reserve and 19.8 s deadline; if the second minimum
cannot fit, use remaining first-volley time. The loaded minimum counts actual active feeding.
Final Deep X is 7.30 m (moved 4 cm inward, still 6 cm centerward of the prior 7.24 m), with the
ineffective intermediate point removed. Corridor, full outline, plant, shove and deadline bounds
are unchanged and now pass. Across scoped runs, 187 unique targeted checks are verified; this is
not a full repository suite. The combined run had 185 checks pass and two test-contract failures
(crest speed vector norm with lane correction; feasible arrival 9.6 s vs no-fit at 9.7 s). Only
those expectations were corrected; the focused 40 tests then passed, and assembly succeeded.
Eleven Python deploy tests and 13 heading tests (including three post-ack races) pass. Native Red
Right and Blue Left, including the alias, pass. Red Right simulation: first shot 6.24 s, second
16.27 s, finish 19.65 s, actual SCORE 4.686 s. Simulation did not verify loaded scoring with real
balls or all-ball completion.

All three stock maps were restored and read back on October 27. The first upgrade from the old
program cannot preserve an unknown field frame; that first load needs independent disabled MT1 or
a known selected-autostart/driver reset reference. Subsequent `tools/deploy.py --offline` restarts
use the guarded same-OS, target-commit, 120-second checkpoint, consumed once at program startup.
Missing or invalid checkpoint remains advisory and never blocks robot loading or DS enable. No
candidate deployment or physical qualification has occurred. The current one-continuous-pass
agitation at `79b444a` supersedes older October 12 double-pass notes; current floor and feeder
shooting voltages are 13 V and 12 V respectively, with earlier changes retained. See [next shop
checks](SHOP_PLAN.md) before physical testing.

## October 26: startup vision and throughput candidate

See [startup, auto and transport throughput](STARTUP_AUTO_THROUGHPUT_2026-10-26.md) for the offline candidate and shop sequence. Targeted checks, native Blue/Red auto simulations, independent review and offline assembly pass. The robot was offline; this work is not deployed or physically qualified. Preserve existing calibration and complete the temporary practice-map restoration separately.

## October 22: three-camera source preparation

See [three-camera shop preparation](THREE_CAMERA_SHOP_2026-10-22.md) for the LEFT/rear/RIGHT LL4
identities, confirmed same-as-581 starting mounts, shared fusion path, setup previews and hardware
acceptance steps. The new multicamera candidate is not deployed or physically validated.
The last recorded physical deployment is **8cbc66d** on October 20, superseding the older
deployment identifiers below: `outputs/deployment-2026-10-20-8cbc66d.json` records disabled guard,
successful post-restart commit verification and no actuation tests. Installed camera identities,
OS/API, accelerator presence, map selection and new side mounts still require shop verification.

## October 19: shot-only odometry carry candidate

The latest [moving-shot follow-up](SOTF_FOLLOWUP_2026-10-19.md) addresses the camera-only shot
path expiring after 120 ms. A camera/wheel-qualified shot can bridge up to 1.5 s / 1.0 m of
fresh measured native motion, with contradiction, collision, tilt and stale-data revocation.
This includes the radial VETERAN stick fix. Last verified physical deployment is `22153cd`;
the robot is currently unavailable and this candidate has not been deployed or physically verified.

## October 19: earlier moving-shot smoothing candidate

See [moving-shot follow-up](SOTF_FOLLOWUP_2026-10-19.md). Delayed camera poses now use capture-time
wheel velocity, native aiming uses coherent snapshots, and the unchanged 0.75 m/s score drive cap
has bounded measured-speed hysteresis. Shot tuning is unchanged. Last verified physical deployment
is `de1194f`; Thomas reports centered-right-stick translation stutter and the robot is unavailable.
This candidate needs the next disabled deployment and an actual moving-shot check.

## October 15: deployed sideways bump crossings

The latest [auto crossing candidate](AUTO_DEPLOYED_BUMP_2026-10-15.md) supersedes the older
square-heading/tuck-before-bump descriptions below. Sweep bump crossings retain intake extension
and correct position without a mandatory bump-facing turn. Initial trench stow, normal shot
agitation and physical/navigation protections remain. Robot validation/deployment is outstanding.

## October 10: after practice-field tuning

See [field follow-up](FIELD_FOLLOWUP_2026-10-10.md) for the latest recovery, alignment,
midfield target stability, bounded tag-loss carry and persistent measured-point changes. Existing
successful shot settings and physical calibration remain authoritative. The robot reconnected after
source preparation; these changes require a verified disabled deployment before they take effect.
This follow-up supersedes the older active underspeed tolerance and shuttle hood notes below.

## October 10: deeper shot investigation and fixed close-shot backup

See [shot investigation](SHOT_INVESTIGATION_2026-10-10.md) for source comparisons, actual recorded
speed errors and the simulator's limits. Thomas confirms normal RT during practice overshoot.
An October 8 stationary normal-SCORE sample was +262.134 RPM with trusted localization, 0.0081 m/s
motion, and -0.0366-degree hood encoder error. Vision loss is not necessary for the recorded speed errors.
The six downloaded WPILogs still do not contain the actual moving practice-match session.

The focused candidate adds raw +/-50 RPM score entry, asymmetric active scoring tolerance
(+100/-300 RPM with the existing falling debounce), and persistent speed recovery independent of
optional cancellation. Held force-shoot is the user-selected **1.42 m center-to-hub close shot**:
base1350 RPM and12.5-degree hood table, existing13-degree clamp and trims, manual aim, independent
of odometry range. It keeps mechanism readiness and stops on release. Moving-shot ballistic motion
is measured separately from the requested velocity used to shape driving. Native gains, additive
feedforward and measured tables are unchanged; the desktop voltage model omits dynamic current FF
and models stronger feedback, so it cannot establish loaded physical shot accuracy.

Robot is offline: this is a source/build candidate, not a deployed or physically calibrated robot.
Use the latest verification report and game-day guide for the exact resulting build and checks.

## October 9 at home: post-practice candidate

This section supersedes the dated status below. Active checkout remains
`codex/socal-alpha7` / `5805-offseason2026-code-socal-alpha7`, source-including
`../FrcCatalyst-alpha7`. Last physical deployment before this work: `dbc4842`.
The robot is offline tonight; no new physical deployment or calibration is claimed.
Event updates to beta 16 completed earlier. Competition tread wheels are now fitted;
Thomas confirmed **2-inch radius** (not diameter), applied as the nominal value.
Robot mass remains 139.8 lb with battery and bumpers; slip current is still an unmeasured placeholder.

Use [Game-day checks](GAMEDAY_2026-10-10.md) for the current controls, tuning and offline tools,
and [Practice vision review](PRACTICE_VISION_REVIEW.md) for verified defects and unknowns.
The six downloaded practice WPILogs are stationary/pit files with no accepted vision fixes;
the actual moving match log is still needed. Desktop `auto.mp4` and `match.mp4` were reviewed;
inspect `CAEL_P7` recursively on reconnection for synchronized telemetry.
Keep existing hood/intake travel and wheel zeros. Do not treat the normal 7-inch intake park as fully-in zero.

October 10 shuttle follow-up fixes permissive under-speed launches: 100 RPM entry / 300 RPM loaded,
raw speed required on re-entry, and sustained speed loss pauses normal feeding even with optional
cancellation disabled. Both feeding states now allow scoring's 50 A shooter supply. Safe-feed gating
uses the selected backup target. Held Y is shuttle-only; RT retains zone-based selection. The current
581 feed tables were verified unchanged; physical loaded range/TOF and voltage still require the
short pre-first-match acceptance sequence in the game-day guide. No overnight hardware deployment.
The final shuttle-focused run passed **46 tests across nine classes** including physical-button
simulation, speed-loss/re-entry regression, both alliances' safe backups and ordered power writes.
Two independent agents audited the table-to-actuator path and an agent reviewed the changes.
No unit conversion defect was found. kP/feedforward and loaded physical shot accuracy remain unresolved;
do not describe this build as a fully calibrated robot from software tests alone.

The final focused run passed 44 tests across eight classes and built the Systemcore application
distribution. The library's full suite passed 978 tests; Console's frontend passed 447 tests and
33 deterministic native tests. An independent agent reviewed the inclination, auto-power,
localization and cleanup changes without finding a blocker. Full robot verification is being
repeated after the candidate commit: 349 of 350 tests passed, with the documented load-dependent
`NumbersShootingSimTest` failure subsequently passing when run alone. The application distribution
rebuilt successfully. Added shot feedforward/error telemetry preserves finite control behavior;
an experimental high-gain taper was rejected in review. The provisional 5-degree gyro inclination limit
requires a level-floor check before normal shooting. Review nighttime exposure under field lighting.

The October 8 sections below are historical: their unpushed/deployed status, image 15,
practice wheel radius and earlier agitation defaults are superseded.

Pre-push review and the full 317-test Numbers build passed; see [GITHUB_REVIEW.md](GITHUB_REVIEW.md).
Before the next intake enable, confirm its actual power-on reference: fresh zero-count Talons still
assume the original physical fully-in position, while normal powered stow is now bumper-flush.
Do not mark the bumper-flush position as the old fully-in zero. This hardware/reference question
is unresolved; the current offline intake update has not been deployed.

Latest shop instruction from Thomas: skip the separate backup stage and prioritize fast hardware checks. Reuse saved calibration; recalibrate only if missing or wrong. The 1.98 in radius is applied for rubber practice wheels. Slip-current calibration is deferred until competition WCP tread wheels are fitted; leave 120 A as the placeholder. Robot mass with battery and bumpers is 139.8 lb (63.411733326 kg) and is applied in source; chassis MOI remains a uniform-box estimate.

## Later 2026-10-08: alpha-7 preparation branch

This section supersedes the software stack and tower-sensor assumptions in the historical handoff
below. Current local candidate: `codex/socal-alpha7`, based on `fac4c7b`, in
`C:/Users/yu_th/dev/_worktrees/5805-offseason2026-code-socal-alpha7`. It has uncommitted changes and has not been pushed. The last deployed build is unchanged; the current offline intake source changes have not been deployed. Thomas reports a successful short moving-score test, but full competition validation remains incomplete. Tonight is documentation/source work only; no robot connection or deployment is authorized. The intake minimum, near-speed trigger and 2.4 s sweep default are source/build/test validated (25 focused tests passed), but remain unverified on hardware; the prior robot tuning file persisted 2.7 s and needs a disabled update at the next shop. Run `run-205030.csv` had 67 SCORE samples, 60 moving above 0.2 m/s and 55 explicitly SOTF, with fresh trusted pose and tag 10 visible in 62. It had no FEED or FORCE_SCORE samples; separate shuttle/feed operation and observed scoring accuracy are not established. The original `systemcore` checkout remains
available; the measurements below are historical evidence, not fresh robot observations.

- WPILib 2027 alpha-7, Phoenix 26.70.0-alpha-2, PathPlanner 2027.0.0-alpha-4.1, and LimelightLib
  2.0.0-beta9-alpha7. The installed Driver Station is alpha-8. The event's current Systemcore update
  is image 15. Before image/firmware changes, back up `numbers-setup.properties`; verify compatible
  Phoenix 26.70.x device firmware. The old "do not flash 26.70" note below belongs to the a6 stack.
- `settings.gradle` substitutes Catalyst from sibling `../FrcCatalyst-alpha7`. Both source checkouts
  are required locally. No new Catalyst Maven artifact or release has been published; a standalone
  Numbers clone cannot consume these changes until source or a distinct published version is supplied.
- Numbers has CANrange 42, replacing 581's tower beam sensor. No SmartIO DigitalInput is constructed.
  Fresh/connected/valid positive range is required to claim Fuel aboard; the measured thresholds
  remain 0.55 m aboard and 0.090 m full. Individual shot count is explicitly invalid; hopper clears
  are reported separately. Confirm both thresholds with real Fuel.
- Intake compaction now makes one inward target ramp, holds its endpoint, and does not re-arm while
  a held shot pauses at its readiness gate. New default duration is 2.4 s; during PREPARE the hopper floor runs at 2 V with the existing 4 V intake retract assist and feeder off. The minimum command and reverse soft limit are 7.5 in, while physical minimum/REST/travel mapping remain unchanged (5 in / 4.85 in / measured travel). Normal and auto/manual stow no longer command full-zero retraction. Existing robot tuning still holds 2.7 s; update it while disabled at the next shop. Intake/eject/unjam/homing/disable/release reset the sweep.
  Thomas reports the moving-shot test succeeded, but the recording did not include FEED or FORCE_SCORE; separate shuttle/feed behavior and the revised intake controls remain hardware checks. The final focused simulation regressions passed; auto timing measured first shot 7.17 s, second 17.07 s, finish 18.50 s, simulation only.
- Thomas confirms the rear camera mount matches 581 within millimeters. Existing numeric transform
  is the accepted starting configuration; check a known pose and slow spin at the shop. Shooting on
  the move has simulation coverage and still needs today's camera/real-shot validation.

### Live rear-camera configuration (October 8)

Limelight Hardware Manager configured the Limelight 4 on Systemcore slot 0 at `10.58.5.11` (`limelight-shooter`), OS 2026.0; pipeline 0 is Classic36h11, 165.1 mm marker, Full 3D; `FRC2026_WELDED.fmap` upload returned HTTP 200. Saved classic UI mount is `(-0.32100012 m, -0.00000508 m right, 0.4103624 m, roll 0°, pitch +20°, yaw 180°)`. Earlier live snapshot was `NO_TARGETS` / `LOST` / `Seeded=false`; later moving-shot recording had a fresh `TRUSTED` pose, tag 10 visible in 62/67 SCORE samples. This demonstrates a short moving-score interval, not full competition validation or scoring accuracy. Do not claim slot 1 or pipeline 1 configured. Detailed evidence is in `outputs/shop-live/camera-applied-settings.json` and the workspace `outputs/camera-setup.md`.

Thomas supplied the shooter flywheel dimensions: 4 in diameter, 0.98 lb, 316 stainless, reported inertia 2.7 lb·in². It spins 3× faster than the shooter drum. The reflected model adds 0.0071111436 kg·m², giving total drum-reflected inertia 0.0110111436 kg·m². The shooter MOI and simulation model were updated; drum gear ratio, gains and RPM conversion were left unchanged. Evidence: `outputs/shop-live/added-flywheel.json`.
### Final shop preparation additions (October 8)

Thomas confirms the indexer is the existing transport/feeder pair CAN 24/27; hopper floor is
25/26 and shooter 30–33 with leader 33. Intake wiring/directions still require physical confirmation.
Physical auto tests are deferred until October 9; slow moving shots are planned today.

Console now exposes eight bounded shot/intake values saved atomically to `numbers-tuning.properties`
while disabled, separate from physical calibration. RPM multiplier, hood offset and flywheel kP/kS/kV
are adjustable without editing source; sweep duration/endpoint and Fuel threshold also persist.
Gains apply asynchronously only disabled and report native Phoenix acceptance separately from disk
save. See `Numbers/Tuning/{SavePending,SavedFile,Error,File}` and
`Numbers/Shooter/Gains/{Pending,AppliedKnown,Error,AppliedKp,AppliedKs,AppliedKv}`. Driver/DS options,
aim settings and setup requests are not in this persistence list. Focused persistence/application,
manifest and sweep checks pass 28 tests. Final clean full build exits 0: 310 tests across 57 suites,
zero failures/errors/skips in 6m41. Final release assembly, installDist and native-input preparation
exit 0: 37 application jars, 13 Systemcore JNI archives and 36 runtime artifacts resolved.

After that full run, Thomas confirmed today's rubber test-wheel radius as 1.98 in (0.050292 m).
Only `TunerConstants.kWheelRadius` and its attribution comments changed. Post-radius checks pass
15 tests across CanPlanTest, PlaceholderGuardTest, WheelSetupTest and the active IntakePivotSimTest,
with zero failures/errors/skips. Release/application/native-input preparation also exits 0. The
310-test full pass predates this isolated constant change. Remeasure when competition WCP tread
wheels are fitted; slip-current calibration is deferred until then, leaving 120 A as the placeholder.

Actual WPILib alpha7 publishes its control word/alliance under `/DriverStation`, not `/FMSInfo`.
Deployment, preflight and recording helpers now prefer the native namespace, falling back to alpha6
only when native data is absent. Malformed native control state never permits deployment. Python
helper tests pass 10 cases. Legacy ConsoleFeeds integer control/game aliases remain for compatibility.

The event's beta15 full image and OTA update plus matching CTRE 26.70.0.0 device files are downloaded
and verified, not flashed. A separately prepared non-actuator alpha7 bootstrap is available if no
robot program starts after reimaging; its real HAL startup test, release assembly and dependency
preparation pass. No robot connection, deployment or enabled test has occurred here.

Autos use Numbers' own follower and CAD geometry; exported PathPlanner files do not define active robot mass. The mass with battery and bumpers is now reported as 139.8 lb (63.411733326 kg) and applied in source. Chassis MOI remains a uniform-box estimate; centre-of-mass height 0.25 m remains a placeholder. Rubber practice-wheel radius is 1.98 in. Slip-current calibration is deferred until competition WCP tread wheels are fitted; 120 A remains the placeholder. Latest telemetry shows hood homing `IDLE`, superseding the earlier `UNHOMED` snapshot. Verify it remains homed and idle before normal motion. Keep Do Nothing until a selected physical auto is proven.

Earlier validation (before the final tuning additions): a full build/suite passed in 6m21s. A retained later run included a new startup-order
chooser test: 300 tests, 299 passed, one startup publication failure, zero errors/skips. The bridge was
fixed and its two startup cases plus seven NumbersTunables checks then passed (9/9). All 11 real
HopperManager sweep/lifecycle tests passed in that earlier run.
`buildSystemcoreRelease` and `installDist` succeeded; explicit configuration resolution verified
all 13 Systemcore JNI archives (every ELF library AArch64) and 36 Java runtime artifacts. The local
application is `build/install/5805-offseason2026-code-socal-alpha7/` with 37 jars including Numbers;
Systemcore JNI archives remain separate GradleRIO deployment inputs, not part of that application ZIP.

The shop sequence is the current `docs/SHOP_PLAN.md`. Preserve calibration and complete the hardware
checks before enabling this candidate.

---

For the agent that takes this robot over. Written at the end of three days on the robot (2026-10-06 to
2026-10-08) by the agent that did the work. Everything here was read from the repo or the robot unless
it says otherwise. `AGENTS.md` at the root has the rules and the traps; this page is the state.

## Where it stands

| | |
|---|---|
| Branch | `systemcore`, pushed to GitHub at `85dffd9` (2026-10-08). The commit that adds this page follows it. |
| On the robot | `df8a416` (2026-10-07), as last read from it. **Nothing after that has been deployed:** the robot was off the network on 2026-10-08. `python tools/deploy.py` says which commit the robot runs. |
| Tests | the whole suite passed at `85dffd9` (`devtools gradle -- build`, 6 min 11 s) |
| Library | Catalyst `2.0.0-rc.4-a6`, local Maven only. Reviewed on 2026-10-08, nothing found that needed a change. |
| First competition | about 2026-10-09 |

**The next session on the robot follows `docs/SHOP_PLAN.md`, top to bottom.** It is written so that a
person can run it without an agent.

## The robot, as measured

- **CAN, read from the devices** (the ids and names in Tuner X are the truth):
  - `can_s2` drivetrain: FL steer 11 / drive 12 / encoder 19; FR 14 / 15 / 16; BL 20 / 21 / 22;
    BR 17 / 18 / 13; Pigeon 23.
  - `can_s0`: flywheel 30, 31, 32, 33 (33 leads); floor 25, 26 (the conveyor); transport 24, 27 (the
    feeder; read from the device names, not confirmed by Thomas).
  - `can_s3`: intake extension 38, 39. X44 motors **without a Pro licence**, so each runs its own voltage
    position loop (`Deploy.PRO_LICENSED = false`).
  - `can_s1`: hood 29, hopper CANrange 42.
  - Intake roller motors are **not wired**. Their ids in `Constants` are still the plan's.
- **Device firmware is 2026** (Talons 26.3.0.0), which is what Phoenix 26.50.0-alpha-1 wants. Do not
  flash 26.70.
- **Drivetrain:** zeroed with the bevels facing inside; directions passed on blocks. Ratio 7.67 and
  wheel radius 1.97 in are the team's numbers. Slip current is still 581's 120 A. No floor driving has
  been recorded.
- **Intake extension:** 19.27 motor rotations of travel, measured by hand. Lengths cover 85 % of it, so
  "out" stops short of the hard stop on purpose. Stowed is 5.0 in, out is 11.8 in.
- **Hood:** 42.0 degrees of travel above its stop, measured by hand; it stops 2 degrees short of the top.
- **Hopper CANrange:** 0.62 to 0.66 m with the hopper empty.
- **Neither the intake nor the hood homes.** Both take their zero at power-on: hood down, intake in.
- **Shooter Limelight:** not set up. `Constants.Vision.SHOOTER` holds another team's mount numbers,
  marked as a placeholder. The steps are in the shop plan.

## Written but never run on the robot

Everything from `66ef62e` onward. In order of how much it matters:

1. **Flywheel gains.** `KP` 14 to 3, peak current 200 A to 80 A / -40 A (`ShooterConfig`). From a
   recording in which the wheel hunted between 18 and 38 rps and pulled the battery to 9.3 V, and from
   arithmetic, not from a test. At `KP = 3` the feedforward has about 2.5 A of room inside the 50 RPM
   gate, so the wheel is likelier to sit above its speed than below. The cure is `KS`, not the gain.
2. **The intake shuffle while shooting** (`HopperManager.shuffleLengthInches`): in to 7.5 in every
   stroke, out a quarter less each time, one second a stroke. Thomas's design.
3. **A stow that stops short of the Fuel:** with Fuel aboard (CANrange under 0.55 m) the intake comes in
   to 7.5 in, not 5.0. The 0.55 m threshold is a guess.
4. **The fifteen fixes of the game-day review** (`85dffd9`; the commit message lists them). The ones that
   change what a driver sees: no shot is blocked by a stowed intake; before anything has placed the
   pose the robot shoots its fixed 2.79 m shot and counts as inside its own zone; pit and setup switches
   do nothing when the field is attached; the four routines ported from 581 are off the list.
5. **The four sweep autos.** Simulator only. Shallow about 18.2 s, deep about 19.9 s.

## Waiting on Thomas

- Is a Fuel sensor wired in the tower on SmartIO 0? `UseTowerSensor` defaults on. With no sensor it has
  to default off in `config/DSOptions.java`.
- If the camera is not proven by the end of the next session, `UseTagLimelights` defaults off in code
  before the robot leaves. A camera with a wrong mount moves the pose mid-match.
- Which motors turn the intake rollers, and on which bus.
- Is the sweep autos' start pose legal, and where does the Fuel sit in the neutral zone (the paths
  assume x from 7.36 to 9.18 m)?
- Should disabling the robot clear defend mode? Today it does not.

## Decided, and why

These look like oversights and are not. Ask before reversing one.

- **Shooting only while held.** Thomas's rule. Letting go is the stop.
- **One driver, one pad.** The map is `NumbersControls.java` and `docs/controller-map.png`. D-pad up
  and down double the triggers for a pad whose triggers do not arrive.
- **The intake rests in.** 581's rested out, which slid it out on enable.
- **Flywheel idles at 250 RPM** (Thomas, 2026-10-07).
- **Autos:** start sideways in the trench mouth with the intake toward the hub; out through the trench;
  the turn back toward the hub is finished before the centre line; back over the bump sideways; shoot
  while moving to the trench mouth; the second pass goes further toward the middle of the field. Four
  routines: left or right, shallow or deep. Earlier shapes were rejected by the coach from the
  drawings in `docs/autos/`; after changing a path, run `SweepPathsTest` and `TrenchBumpAutoSimTest`,
  regenerate the drawings and show them.
- **An auto that loses its path stops** where it is and waits for teleop (`Numbers/Auto/Lost`).
- **Without a camera fix the second sweep goes over the bump**, not through the trench.
- **The centre-line rule is "enforced loosely"** (Thomas). The shallow sweep's margin was left as it is.
- **The hub-shift clock restarts when teleop is re-enabled.** Left alone on purpose.
- **Physics Core's speed scaling is not applied** on this robot: its confidence bands stepped the sticks.

## Pages that are out of date

- `README.md`: the status paragraph and the op mode table were brought up to date on 2026-10-08. Its
  "Before this drives a real robot" section is the plan from before the first hardware day.
- `docs/BRING_UP.md` and `docs/WIRING.md` were corrected on 2026-10-06 and not since. For CAN ids trust
  `Constants.java` and the device list from the robot.
- `docs/DRIVE_TEAM.md`: its opening paragraph still says the shooter does not work. The button rules
  under it are current.

## Recordings

`recordings/2026-10-07/` has three runs from the robot (flywheel, hood, battery, loop time). The folder
is git-ignored: it exists on this laptop only. Record every session with `tools/record.py`; a recording
is how the flywheel fault was found.
