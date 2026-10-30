# Shop plan: last session before the competition

## NI Driver Station first-use check

Use [NI Driver Station operation](NI_DRIVER_STATION.md): deploy disabled with the default NI
profile, verify controller layout/triggers while disabled, then check brief Teleop/disable and
Do nothing auto/disable transitions on blocks or a clear floor. Choose an auto in Console and wait
for the robot's returned selection before using NI Autonomous. Physical NI validation is pending.
FIRST 2027 remains selectable with `--driver-station first2027`; named bring-up uses that profile.
NI Test is neutral. Calibration, tuning and routes are unchanged by the compatibility adapter.

## October 29: trench second-pass candidate

See [two-pass route revision](AUTO_TRENCH_SECOND_PASS_2026-10-29.md). First return keeps SOTF
then a longer stationary finish; pass two tucks through the trench, collects directly at midfield,
returns over the bump with coarse hub-facing path yaw and warm-up, then aims/feeds stationary. Existing physical
clearance, current and shot-readiness gates remain. Last confirmed deployment before this revision
was `dc51b8b`. Further checks were skipped at Thomas's request; new-route timing and loaded scoring
are unqualified, and no passing-test or hardware-run claim is made for this candidate.


## October 28: selectable auto heading audit

The source audit found no additional production heading error among the eight selectable autos.
See [selectable auto heading audit](AUTO_HEADING_AUDIT_2026-10-28.md) for Blue/Red robot-front
headings and intent. All 47 focused chooser, nested-plan, handoff and native-drive checks passed;
offline assembly succeeded. The native check covered 32 field-translation/rotation requests.
The robot is offline; last deployed code remains `685f5f4`.

At the next authorized disabled shop session, verify stock field-tag visibility, startup heading
bootstrap and guarded restart, and driver-stick direction. On a clear field, check Center retreat
and both Red Deep Right returns with loaded fuel; record heading, aim target and eligibility, drive
response, shot direction after the bump and actual balls scored. Simulation does not establish
physical shot or fuel-plant performance.

## October 27: heading continuity and auto candidate

The robot is currently unavailable; candidate source is prepared offline, with `685f5f4` last
deployed. The report was Red Deep Right two-pass auto with wrong shooter
direction after the bump; the failing pass was not identified and no physical log was captured.
Offline route checks now pass with final Deep X at 7.30 m; the prior intermediate point is removed.
Across scoped runs, 187 unique targeted checks are verified (not a full repository suite), 11
Python deploy tests pass, 13 heading tests pass, and assembly succeeds. There was no deployment or
physical qualification. Native Red Right simulation finished at 19.65 s but does not prove loaded
scoring with real balls or that every ball was scored.

After a disabled deployment is authorized and the robot is available:

1. Preserve calibration. The first upgrade from the old program cannot preserve its unknown field
   frame: establish heading with independent MT1 while disabled or a known selected-autostart/
   explicit driver-reset reference. Then repeat guarded `tools/deploy.py --offline` on the same OS
   boot and target commit to confirm checkpoint restore; confirm it is consumed once and rejected
   after OS reboot, target change or 120-second expiry. Missing/invalid state stays advisory and
   must not block loading or DS enable; disabled/e-stop/disconnect deploy guards remain hard stops.
   All three stock maps were restored and read back October 27; verify the stock field tags are
   visible at their expected positions.
2. Check authored yaw remains until first qualified moving aim. Verify the same camera certificate,
   freshness, gyro and feed eligibility gates in auto and teleop, and that normal hardware shots
   reject unknown heading. Exercise driver stick direction, Blue Left and both physical Red Deep
   Right returns after the bump; record gyro, target, aim eligibility, shot direction and full run
   log.
3. In a clear lane, verify follower braking holds at least 0.8 m/s through the required full-body
   and attitude clearance without late forced reverse; keep the loaded request at 4.2 m/s and stop
   on unsafe tilt, route error or loss of navigation health.
4. Confirm first-volley finish uses remaining time when the second minimum cannot fit, loaded
   minimum counts active feeding, and routines respect the existing reserve and 19.8 s deadline.
   Load real balls and verify transport at the current 13 V floor and 12 V feeder settings, shooting
   and total scored balls with real balls, and both physical returns. Simulation timings do not
   establish loaded scoring.

## October 26: startup vision and throughput candidate

Use [startup, auto and transport throughput](STARTUP_AUTO_THROUGHPUT_2026-10-26.md) for disabled startup-seed, saved-voltage, loaded ball-flow and staged auto geometry checks. Software checks and offline assembly pass; deployment and physical qualification remain pending.

## October 15: deployed sideways bump crossings

The latest [auto crossing candidate](AUTO_DEPLOYED_BUMP_2026-10-15.md) supersedes the older
square-heading/tuck-before-bump descriptions below. Sweep bump crossings retain intake extension
and correct position without a mandatory bump-facing turn. Initial trench stow, normal shot
agitation and physical/navigation protections remain. Robot validation/deployment is outstanding.

October 12 agitation update supersedes all older one-stroke timing notes below.
Use [Two-pass scoring agitation](TWO_PASS_AGITATION_2026-10-12.md): halfway inward,
confirmed 0.25-inch reset, then 1.5x faster inward finish. The saved ShuffleSecondsPerStroke
key is retained as first-pass reference pace (source default 0.65 s); it is not total completion time.
The 7-inch normal safe endpoint remains. Confirm actual paired motion and ball flow after maintenance;
the offline build is not deployed.

October 10 follow-up: use [Game-day checks](GAMEDAY_2026-10-10.md) for the current test order.
Offline changes raise collection to 8 V, restore disabled brake, add separate near/far/shuttle
RPM trims and held Y shuttle, correct dashboard chooser routing in Console, tighten vision
freshness, and improve bounded auto recovery. They require deployment and physical checks.
The event update completed on beta 16; older version and tuning notes below are historical.

October 9 tuning supersedes the earlier intake/agitation values below: one inward sweep starts
at 90% of requested flywheel speed, targets 1.8 seconds, and ends at 7.0 inches (2 inches beyond
the unchanged fully-in reference). Intake/shoot/retract roller outputs were 6.5/3.25/2.75 V on the practice build.
The tighter feeding readiness gate remains unchanged. Duration 1.8 and endpoint 7.0 were saved
and verified on the disabled robot; 21 focused tests and the release build passed. Verify actual
movement and ball flow: the target duration does not measure physical completion.

Written 2026-10-07 after the second day on the robot. Work down the list in order; each step says what
"good" looks like and what to do if it is not. Nothing here needs the next step to be finished first
except where it says so.

## 2026-10-08 software preparation

The `codex/socal-alpha7` checkout uses installed WPILib 2027 alpha-7, the source library in
`../FrcCatalyst-alpha7`, Phoenix 26.70.0-alpha-2, PathPlanner 2027.0.0-alpha-4.1, and
LimelightLib 2.0.0-beta9-alpha7. Build with `devtools gradle -- build` here. SoCal requires
Driver Station alpha-8 and publishes Systemcore image 15 as its current update. An alpha7 build was deployed earlier; the latest offline intake changes are not deployed. Moving-shot testing succeeded, though full competition validation remains incomplete. Thomas waived the separate backup stage for this shop session on October 8.
Reuse existing calibration; redo wheel zeros/travel only if missing or demonstrably wrong.
Verify the matching Phoenix 26.70.x device firmware before enabling. Keep the existing calibrated
CAN IDs, motor directions, and travel measurements.

Thomas confirmed today's rubber practice-wheel radius as 1.98 in (0.050292 m), and it is the current source baseline. Retain it for these practice wheels. Slip-current calibration is deferred until the competition WCP tread wheels are fitted; the 120 A placeholder remains until then. Remeasure rolling radius on the competition wheels and apply both measured values before competition. After this isolated radius change, 15
focused geometry, wheel setup and active drivetrain simulation checks plus release/application/
native-input preparation passed. The preceding 310-test full pass predates the radius change.

Numbers uses the hopper CANrange (42), replacing 581's separate tower sensor. No SmartIO beam
sensor is constructed. The existing 0.090 m full threshold and live 0.55 m Fuel-aboard threshold
are preserved; validate both with actual Fuel. Disconnected, failed, stale, zero, and invalid readings
cannot claim Fuel is present. Bulk occupancy cannot count individual shots: `Numbers/Shots/Valid`
is false, and `Numbers/Hopper/ClearsThisMatch` reports hopper-empty transitions during shooting.
Thomas reports the intake rollers were being wired earlier; confirm their inward direction and loaded operation at the next shop.

## Before power

- A fresh battery. One flywheel spin-up took a tired one to 9.3 V on 2026-10-07.
- The latest telemetry shows hood homing `IDLE`, superseding the earlier `UNHOMED` snapshot. Verify the hood remains homed and idle before normal motion. Intake-in remains the expected zero position.
- Robot square to the field, facing away from the driver station. The heading comes from the gyro alone,
  and this is the direction it calls "forward".

## 1. Connect, deploy and record

Check current software/firmware and update only what does not match the prepared event versions.
No separate backup stage, as Thomas requested. A full reimage may clear stored calibration;
if the setup file is missing, use the existing bring-up modes to restore zeros/travel before driving.
After required software/firmware migration, deploy with the robot disabled:

    python tools/deploy.py
    python tools/record.py

Good: `robot runs <commit>` matches the prepared build, and the recorder says `recording each enable`.
These changes are currently uncommitted, so confirm the build contents as well as the commit identifier.

Do not leave `tools/record.py` running on the laptop that goes to the field.

## 1b. Hopper CANrange (2 min)

Numbers has no separate SmartIO Fuel-at-shooter sensor. CANrange 42 is the occupancy input.
Watch `/Catalyst/Numbers/Hopper/CanRangeMeters` and `RangeValid` with the empty hopper,
then actual Fuel. Empty was measured 0.62–0.66 m; Fuel aboard uses 0.55 m and full uses 0.090 m.
Confirm those thresholds from today's readings. A missing or stale reading must not claim loaded.
`HopperManager/TowerSensorDebounced` is a legacy topic name for this bulk-occupancy input.
It is not an individual-shot beam break; `Numbers/Shots/Valid` is false.

## 1c. Complete the Fuel transport chain (10–15 min, today)

Thomas confirms the indexer is the existing transport/feeder pair, not an extra stage.
Verify the Tuner names and physical wiring for hopper floor/conveyor CAN 25/26,
transport/indexer/feeder CAN 24/27, shooter CAN 30–33 (33 leads), and the newly wired intake rollers.
Use the existing Driver Station **Bring-up > Find motor** mode for an unloaded direction/identity
check: select the ID in Console's Tune sheet, then enable that utility from the Driver Station.
It runs 1.5 V for one second. Observe what physically turns and compare with the wiring plan.
Do not run either intake-extension motor (38/39) alone.

Find motor overrides a follower's request. If a follower was tested individually, restart the robot
program afterward so its normal follower configuration is restored before shooting. A failed
identity/direction check gets fixed before loaded testing.

With the normal Drive mode restored, test intake transport with a small amount of Fuel, then held
stationary shooting: floor moves Fuel toward the indexer, indexer moves it into the shooter while
shooting, all four shooter wheels agree, and release stops feeding. Capture current/velocity and
check for rubbing, jams or a motor that is commanded but stationary. No new motor-control buttons
were added to Console.

## 2. Flywheel (20 min) — the one untested change

The speed loop's gain went from 14 to 3 and its current from 200 A to 80 A, from arithmetic, not from
the robot.

- Enable, nothing held. Good: wheels at 250 RPM, steady.
- Stand still, hold RT for 5 s. Good: the wheels reach the shot speed and stay within 50 RPM of it, the
  state reads `FALLBACK_SCORE` (or `SCORE` once the camera works) without blinking, battery stays
  above 11 V.
- Read `Shooter/VelocityRPS` minus `Shooter/SetpointRPS` while it holds. Within 0.8 (that is 50 RPM)
  either way is good.
- Outside that, the screen says `SPIN-UP` and it will not shoot. It is more likely to sit **above** the
  speed than below. Diagnose steady-state feedforward before increasing the gain. Console's
  **Shot tuning (saved on disable)** supplies RPM trim, hood offset and flywheel kP/kS/kV.
  Adjust one value while disabled; verify the native CAN application and saved-file status before repeating.
  kP/kV are A/rps and kS is A, not voltage gains. Do not apply a formula to transient spin-up error.
- If it hunts again, record first; a trial kP of 2 can be selected in Console while disabled.
- Confirm `Numbers/Tuning/SavePending` false, `SavedFile` true, `Error` empty and
  `Numbers/Shooter/Gains/AppliedKnown` true, `Pending` false, `Error` empty. The eight shot/intake
  settings are saved separately to `numbers-tuning.properties`.

## 3. One inward intake sweep with Fuel (10 min)

Hold RT with Fuel in the hopper. The intake now draws inward once over three seconds, then holds;
before that first shot, update `/Catalyst/Numbers/Hopper/ShuffleSecondsPerStroke` from the robot-persisted 2.7 s to 2.4 s using the prepared disabled update tool. Saved robot tuning overrides boot defaults.
It no longer cycles outward. Shooting gate pauses hold the current target and resume the same sweep.
The readiness delay holds the measured position; the existing 4 V inward roller assist runs during
the sweep and stops when the sweep finishes. Intake/eject overrides, unjam, homing, disable, and
ending the shot cancel the previous sweep.
Release RT to end that sweep; a new press allows a new one. These entries under
`/Catalyst/Numbers/Hopper/` retain their existing names; sweep length and duration are sampled at
the start, so live edits take effect on the next shot:

| Number | Now | Meaning |
|---|---|---|
| `ShuffleInInches` | 7.5 | inward endpoint; Console allows 7.5–11.8 to avoid loaded full stow |
| `ShuffleSecondsPerStroke` | 2.4 | duration of the single inward sweep; 0 commands its endpoint immediately |
| `FuelAboardBelowMeters` | 0.55 | the hopper sensor reading under which there is Fuel aboard |

Good: the API target decreases smoothly to 7.5 in, then stays there for the rest of the held shot. The new command minimum and reverse soft limit are both 7.5 in; with the unchanged 5 in calibrated zero this leaves the intake 2.5 in out from its former fully-in reference, nominally at the bumper-flush position; verify physical bumper alignment before relying on it. Physical minimum, REST, and travel mapping remain 5 in, 4.85 in, and the existing measured travel. Normal and auto/manual stow stop at this operational minimum rather than the full-zero position.
`ShuffleShrinkPerStroke` is no longer read. The source/build/installDist validation passed 25 focused tests, including the final travel-setup and trench-auto regression checks. Simulation timing was first shot 7.17 s, second 17.07 s, finish 18.50 s; these are simulation results only. The robot tuning file retains 2.7 s and needs a disabled update to 2.4 s at the next shop. This offline source change has not been deployed.

With Fuel in the hopper, press D-pad up. Good: the intake stops at 7.5 in and
`HopperManager/StowHeldOffFuel` reads true. If it goes all the way in, read
`Numbers/Hopper/CanRangeMeters` and set `FuelAboardBelowMeters` just above it.

## 4. Shooter Limelight (45-60 min)

Everything about scoring on the move and the autos' moving shot waits on this. Without a pose the robot
only shoots the fixed-distance fallback shot, standing still.

1. **Camera setup (October 8; earlier snapshot superseded).** The Limelight 4 was configured as `limelight-shooter` at `10.58.5.11` on Systemcore slot 0, Limelight OS 2026.0. An earlier snapshot showed `NO_TARGETS` / `LOST` / `Seeded=false`; later moving-shot telemetry had a fresh `TRUSTED` pose with tag 10 visible in 62 of 67 SCORE samples. The robot achieved a short moving-score interval; full field/tag geometry, observed scoring accuracy and competition-range validation remain incomplete.
2. **Field map and pipeline.** `FRC2026_WELDED.fmap` upload returned HTTP 200. Pipeline 0 is Classic36h11 AprilTags, marker size 165.1 mm, Full 3D enabled. The successful moving run used tag 10; detection/accepted pose is not a measurement of target placement or shot accuracy. Do not report pipeline 1 as configured.
3. **Mount and API convention.** The applied classic UI mount is forward -0.32100012 m, right -0.00000508 m, up 0.4103624 m, roll 0°, pitch +20°, yaw 180°. This is the same physical transform as 581's source values (-12.6378 in back, -0.0002 in right, 16.156 in high, +20° up, backward). The robot stores the canonical NWU transform and Catalyst selects its classic or 2027 conversion after detecting the camera API. Do not paste NWU pitch/lateral signs into the classic camera UI.
4. **Prove pose on the robot.** The saved camera profile is not proof of live vision. After the new program is running, confirm the camera returns on slot 0, robot yaw reaches MegaTag2, and frames/tags are fresh. At a taped known spot, pose should be within 10 cm; spin in place and confirm pose stays put. If not proven, disable its pose contribution before competition.
5. Record `/Catalyst/Swerve/PhoenixClockOffsetMs` in `docs/NOTES.md` once the camera is connected and the deployed program is running.
6. Use the read-only System check utility under Driver Station **Bring-up > System check** for advisory device/battery/camera findings after its updated build is deployed. It does not move motors or gate load/enable. For the actual drive direction check, use **Bring-up > Wheel directions (on blocks)** separately.

The current short successful moving run used a single printed-to-spec red tag 10. Full competition validation remains incomplete: repeat with the actual hub-like frame geometry, verify field-frame pose and observed shot results, then test speed/direction reversals and loaded Fuel operation.

**If the camera is not proven by the end of the session, it gets switched off in code before the
robot leaves** (`UseTagLimelights`; a Driver Station switch does not survive a restart). A camera with a
wrong mount moves the robot's idea of where it is to the wrong place, mid-match, and the aim and the
autos follow it. Without a camera the robot still plays: see "No camera" below.

## 5. Shots with a pose (30 min)

From about 2 m, 3 m and 4 m in front of the hub, hold RT. One number to adjust:
`/Catalyst/Numbers/Shooter/RpmTrim` (1.0 = the tables as they are; 1.05 = 5 % faster). If one distance is
right and another is not, it is the table and not the trim: note the distances and what happened.

## 6. Slow moving shots (today, after stationary shots and camera checks)

Thomas reports a successful moving-shot test. Run `run-205030.csv` recorded 67 SCORE samples, 60 above 0.2 m/s and 55 explicitly SOTF; pose was TRUSTED and tag 10 was visible in 62/67 samples, with speed up to 1.045 m/s. This short interval does not establish observed scoring accuracy or separate shuttle/feed operation. The validated source starts one inward agitation sweep only during a held-shot PREPARE phase when requested RPM is finite and positive and measured flywheel speed is 95–105% of request. The hopper floor runs at 2 V with the existing 4 V intake retract assist and feeder at zero; the first SCORE latches the sweep and pauses it through later interruptions. The 2.4 s default is validated in source/tests, but the old persisted 2.7 s tuning value still needs a disabled update at the next shop. The 25 focused tests pass; the offline source change is not deployed, and hardware verification of these revised behaviors remains pending.

For slow moving-shot checks, hold the existing RT score control and move along one axis first, then reverse direction. Remain inside the existing 1.5 m/s scoring cap. Record pose quality, gate blockers, heading error,
aim point/time of flight, shooter setpoint versus measured speed, and shot results. Stop and inspect
the recording if the pose jumps, a wheel fails to follow its target, or shot tracking degrades.
The existing shooting and localization gates remain in force.

## 6b. Autos (competition day, after inspection and weigh-in)

Thomas deferred physical autonomous tests until October 9. The robot mass including battery and bumpers is reported as 139.8 lb (63.411733326 kg), applied in source, rebuilt with 15 focused tests passing, and deployed with helper exit 0; the live placeholder list no longer contains mass. The chassis MOI remains a uniform-box estimate and centre-of-mass height remains a placeholder; verify these before relying on high-accuracy simulation. Active sweep routines use Numbers' own
path follower and robot drivetrain constants; PathPlanner files are their editor/visualization export.
Do not expect a PathPlanner GUI robot-weight setting to change this active follower.

Run stationary shots first, then slow moving shots after camera/drive checks. Physical autonomous runs remain deferred until October 9 and inspection. Order then: **Left shallow** on Blue, then Right shallow, then a deep one.

- Set the robot on its mark: sideways in the trench mouth, bumper on the starting line, intake toward
  the hub side. Someone on the disable key.
- After each run, `Numbers/Auto/PoseFrom` says whether it started from the camera or the mark.
- Without a camera fix the second pass goes over the bump instead of through the trench. That is by
  design.
- Shallow takes about 18 s. Deep takes about 20 s: its last second of shooting is cut off.

## No camera: what the robot does

- **RT** is one fixed shot, standing still: 2.79 m from the centre of the hub to the centre of the
  robot. Find that spot on the practice field and give the driver a landmark for it. After a sweep
  auto it uses the distance the wheels have kept instead, which drifts as the match goes on.
- **Sweep autos** start from their mark, so set the robot down exactly, square to the trench. They make
  each shot standing at the end of the leg (1.5 to 3 s) instead of on the move, the second pass goes
  over the bump, and it is dropped if the first took too long.
- **D-pad right**, held, is the shot that ignores every check.

## 7. Driver time

Whatever is left. The pad map is `docs/controller-map.png`.

## At the event

- Before power or motion, verify the hood physical position/reference; Thomas reports it is back, but sensor/home state has not been verified. The expected intake zero is in. Start the robot where it will begin.
- **Use the current catalog in AUTO_ROUTES.md.** Only deep one/two-pass sweeps, both trench disruptors,
  Center back-and-shoot and Do nothing are offered; Leave/Shoot and leave and shallows are removed.
- An auto that is held up (a path takes over 7 s) stops where it is and waits for teleop.
- Before each match, use `python tools/preflight.py` and Driver Station Bring-up > System check (once the advisory utility build is deployed) as read-only diagnostics. Findings are advisory: they do not gate field loading, robot startup, or DS enable. Review and address them when practical without treating the report as a readiness interlock. Bring-up > Wheel directions (on blocks) is a separate actual motor test. E-stop, calibration/travel/current protections and the disabled-only deployment guard remain in force.

## Still to settle

- October 9 scoring slowdown: SCORE is capped at 0.75 m/s; FEED stays at 4.0 m/s. The shallow
  two-sweep HAL simulation completed in 19.44 s. Deep sweep paper timing is 19.88 s including
  moving-shot finish, exceeding the existing 19-second reserve budget; deep auto timing work was
  deferred at Thomas's request to deploy the scoring change immediately. This is not a hardware
  validation of any auto. CANrange distance is live, but its requested detection adjustment still
  needs the desired ball distance/indicator identified (Fuel present 0.55 m, hopper full 0.09 m).

- Is the start pose legal as drawn?
- Where the Fuel sits in the neutral zone (the paths assume x 7.36 to 9.18 m).
- Intake roller wiring is being completed today; confirm its final IDs, bus and direction before Fuel tests.
- The Systemcore's team number read 0 on 2026-10-06.
- Drive slip current remains the 120 A placeholder; calibration is deferred until competition WCP tread wheels are installed.
