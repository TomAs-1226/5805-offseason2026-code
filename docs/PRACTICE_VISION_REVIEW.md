# Practice vision and shot review

Reviewed October 9 at home, robot offline. A matching shot table is a starting point, not evidence that camera pose, hood angle, launch speed or heading matches the robot on which it was measured.

## Confirmed software defects

1. Catalyst `VisionSubsystem.filterEstimate` applied its timestamp-age check only to non-prefiltered cameras. The modern Limelight accepted-results queue is geometry-filtered, but LimelightLib beta9 explicitly leaves timestamp suitability to the consuming estimator. Delayed modern frames could reach the pose sink. The fix applies the existing configured age limit (default 0.5 s), finite-time and future-time checks to both API paths. Regression tests cover fusion and initial seeding.
2. Numbers marked an accepted fix with its arrival time rather than frame capture time. That could extend pose confidence after transport delay, even if Phoenix rejected a frame outside its history. Both ordinary fusion and seeding now record capture time.
3. Numbers' custom `VisionPoseSink` inherited wheel-derived angular velocity. Its camera spin gate and MT2 orientation rate now use `drive.getYawRateRadPerSec()`, which reads the Pigeon on the physical robot. Wheel slip can otherwise distort this rejection decision.
4. Normal held shooting previously selected a fallback when localization became unhealthy. Scoring fallback still used the unhealthy odometry range for RPM/hood while bypassing pose trust and automatic aim; only feed fallback used a fixed preset distance. It now waits for a usable pose; a recently agreeing fix carries scoring for up to 1.5 s without impact/slip. Explicit held force-shot is retained. Unusable field pose stops normal automatic aiming.
5. The auto's clear-shot region was determined only from estimated XY progress, and readiness lacked a static inclination check. Wheel-spin odometry can therefore reach the shot region while the chassis is still physically on the bump. A provisional 5-degree combined gyro inclination gate now blocks normal transport/feeding; the auto postpones its scoring request and retains traversal power until level. This threshold requires checking on the physical level floor and bump; it cannot independently detect a robot balanced level but incorrectly localized.

These are concrete code findings. The saved practice data does not prove any caused a particular missed shot. The timestamp defect concerns the modern results API; a classic per-key camera uses the already-filtered legacy path.

## Checks that were consistent

- Blue-origin field coordinates, alliance hub locations, rear shooter facing 180 degrees, and absolute field drive perspective are consistent through the aiming chain.
- Distance tables are read at robot-center range, matching 581; the shooter exit offset is used for aim geometry without silently subtracting it from table distance.
- Drum target units convert RPM to RPS once. The 4-inch reference and Numbers drum diameters cancel. The extra steel flywheel's 3-times speed changes reflected inertia, not the drum RPM conversion.
- Hood stop/minimum angle and gear ratio match 581's source. This does not verify the physical angle on Numbers.
- Re-fetched 581 score, shuttle and hood tables match Numbers' starting tables at commit `6a50549734a574086d401e7206c92166d9b21488`. Near/far/shuttle correction defaults remain 1.0; no shot outcome fit was fabricated.

Source: [581 shooter configuration](https://github.com/team581/offseason-2026/blob/6a50549734a574086d401e7206c92166d9b21488/comp-bot/src/main/java/frc/robot/shooter/ShooterConfig.java).

## Hardware checks still required

Thomas reports that the AprilTag pipeline used high exposure for outdoor nighttime testing. Leaving that setting for brighter field lighting is a plausible additional source of lost detections: excessive exposure can wash out tag contrast and increase motion blur. The actual active pipeline exposure and before/after detection rate have not been inspected. Tomorrow's first camera check is to lower exposure under field lighting, preserve clear tag detail, check stationary and slow-turn tracking, and save/recheck the active pipeline. [Limelight recommends the lowest exposure that still tracks tags](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltags). Exposure affects detection; it cannot widen FOV or establish correct calibration.

The initial disabled vision seed can set heading from MT1. Later enabled vision corrections deliberately leave heading to the gyro. A bad initial heading therefore persists: 5 degrees at 3 m is about 26 cm of lateral error. Check the physical front heading against the Console pose before shots and auto; use known-position captures at multiple headings.

The rear mount uses 581's extrinsic transform, confirmed mechanically similar by Thomas. Lens intrinsics are separate and were not supplied by 581's mount constants. Verify physical lens position/pitch, field map/tag identity/dimensions and any camera calibration after the firmware update. A matching chassis cannot establish lens calibration or exact hood zero.

Check actual hood angle and target/actual flywheel RPM before altering range trims. Compression, Fuel slip, belt losses and speed sag during a volley can change range even with identical table values. Single rear-camera FOV is a physical limitation; allowing all mapped tags and bounded odometry carry improves opportunities without inventing observations.

The original scoring lookup clamps below 1.42 m at 1350 RPM and beyond 4.92 m at 1900 RPM; hood commands clamp to the corresponding endpoints too. A shot outside that measured interval can therefore overshoot up close or undershoot far away without a vision-package defect. Actual practice ranges are unavailable, so this remains a candidate explanation. Additional range samples require physical calibration; simulation or unsynchronized video cannot establish the launch losses needed to fit them.

## Evidence limitation

Separate October 8 shop CSVs provide speed-tracking evidence, not synchronized practice-match shot outcomes. `run-204525.csv` has 825 SCORE samples with actual-minus-native-target RPM from -76.75 to +262.13 (55 samples above +150 RPM). `run-205030.csv` has 67 SCORE samples from -479.50 to +69.50 RPM (43 below -150 RPM). The moving run therefore shows significant underspeed, while another shop run shows overspeed; both deserve a loaded-volley check. These runs did not record the applied shot feedforward or feeder current, so a correlation with ball load cannot be established.

All six downloaded pit logs report loaded global RpmTrim 1.0 and HoodOffsetDeg 0.0; the saved tuning file was reported present with no load error. No 3-times RPM conversion was found: the added steel wheel's ratio affects reflected inertia only, while motor-to-drum ratio remains 1:1. Near hood-table 12.5 degrees is clamped to 13 degrees on both Numbers and 581; that maximum 0.5-degree difference is restricted to the lowest range and cannot explain the far miss pattern by itself.

An additional suspect is shooting feedforward: Numbers uses kP 3 A/RPS while the reference uses 14, but retains the reference's additive 15/20 A initial boosts and feeder-current table. Positive boost can support a loaded volley or raise speed above target when load is absent. A proposed 50-RPM feedback taper was rejected during independent review because it would introduce a much stronger sampled gain, and the desktop voltage simulation ignores this additive current. The candidate leaves finite feedforward behavior unchanged and adds `RobotManager/ShotFeedforwardRequestedAmps`, `ShotFeedforwardAppliedAmps`, and `ShotSpeedErrorRpm` (actual minus final commanded RPM). Menu 13 records these automatically. First compare target/actual speed and boost through a loaded stationary volley before changing gains, feedforward or range trims. Simulation verifies sequencing, not real launch accuracy or loaded current-control stability.

## October 10: table-to-actuator and shuttle audit

Two independent agents checked current 581 main `649dae6fc80779b1bc2dac7d0db4b810ca5ba6ee`, the
deployed Numbers `dbc4842`, and the overnight candidate. Matching lookup entries alone does not
establish matched output: controller gains, measured speed, field-pose acceptance and request mode matter.

- No demonstrated factor-of-60, extra-11-degree, alliance mirror or stationary center-distance bug:
  RPM is divided by 60 once for native RPS, measured RPS is multiplied by 60 once; the hood's
  119.35:1 native ratio uses absolute angles / 360, seeded at 11 degrees. The steel flywheel's
  3x belt speed affects reflected simulation inertia, not drum RPM commands.
- 581 has polynomial RPM/hood/TOF models, but its published regression flags default false.
  Default interpolation and table values therefore still match. Its actual saved runtime flags are unknown.
- Deployed Numbers automatically entered a blind fallback feed with zero-distance lookup:
  **1500 RPM / 35 degrees anywhere**, even when a real feed target would require 2300–2500 RPM.
  With the inherited 500 RPM tolerance it could start feeding at 1000 RPM. Normal held requests
  now wait for usable pose rather than selecting this fallback. Blind scoring also bypassed normal
  localization trust; it is no longer selected by normal score requests.
- FEED preparation now requires 100 RPM hardware readiness, with raw readiness required so a
  300-RPM active-state debounce cannot leak into re-entry. Loaded FEED retains a 300 RPM tolerance
  and 1/15-second falling debounce; sustained loss pauses transport even when optional cancellation
  is disabled. Both feed states allow the same 50 A shooter supply as scoring. These are available
  recovery current and launch-readiness changes, not numerical shot-range calibration.
- A confirmed port error checked obstruction against a primary landing target after aiming chose
  a backup. The gate now checks the selected target and still rejects any intersected hub clearance.
- A separate feedforward divergence remains: 581 applies its early 20 A floor when Fuel is present
  at the tower; Numbers applies it only for a full hopper. Partial loads can lose the floor after 0.1 s.
  Extending that floor without matching the weaker Numbers speed controller could also worsen
  the already recorded overspeed. This audit does not silently change that behavior or copy kP 14,
  which previously hunted on this robot. The supplied simulation ignores additive FOC feedforward,
  so a passing simulation cannot select those loaded control gains.

Physics Core does not provide an independent absolute field fix. Wheel/gyro odometry continues
through a camera gap, with the bounded agreeing-fix carry described above; slip/collision or a bad
initial pose can invalidate it. Neither video nor the available pit logs establish the actual commanded
range, actual flywheel speed and hood angle during the practice misses. The video supports the
observed misses, but does not make a numerical table refit or a guaranteed first-match calibration possible.

Primary comparison: [581 shooter](https://github.com/team581/offseason-2026/blob/649dae6fc80779b1bc2dac7d0db4b810ca5ba6ee/comp-bot/src/main/java/frc/robot/shooter/Shooter.java)
and [regression flags](https://github.com/team581/offseason-2026/blob/649dae6fc80779b1bc2dac7d0db4b810ca5ba6ee/comp-bot/src/main/java/frc/robot/config/FeatureFlags.java).

Six downloaded WPILogs contain stationary/pit activity and no accepted vision fixes, not the moving match. They cannot identify the miss distance, tag visibility, collision recovery or feed failure in that match. When reconnected, inspect the separate `CAEL_P7` log directory recursively and save the actual enabled driving session plus video. The field kit's read-only enabled-run recorder provides additional local evidence without internet.

Thomas subsequently supplied Desktop `auto.mp4` and `match.mp4`. Auto enables around 18.4–18.8 s into its video, collects after exiting the trench, then remains beside the return bump approximately 26.5–37.5 s. Airborne Fuel appears during the stalled interval, consistent with his report of shooting while stuck. The match video shows a near volley around 29–31 s with broad flight paths and later bump traversals; the hub/launch point are partly obscured. These images support investigating physical clearance and shot geometry, but do not give synchronized RPM, camera-reported range, exact landing positions or a numerical shot-table correction.

Follow [Game-day checks](GAMEDAY_2026-10-10.md) for the short operator procedure.
