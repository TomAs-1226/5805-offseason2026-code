# Practice vision and shot review

Reviewed October 9 at home, robot offline. A matching shot table is a starting point, not evidence that camera pose, hood angle, launch speed or heading matches the robot on which it was measured.

## Confirmed software defects

1. Catalyst `VisionSubsystem.filterEstimate` applied its timestamp-age check only to non-prefiltered cameras. The modern Limelight accepted-results queue is geometry-filtered, but LimelightLib beta9 explicitly leaves timestamp suitability to the consuming estimator. Delayed modern frames could reach the pose sink. The fix applies the existing configured age limit (default 0.5 s), finite-time and future-time checks to both API paths. Regression tests cover fusion and initial seeding.
2. Numbers marked an accepted fix with its arrival time rather than frame capture time. That could extend pose confidence after transport delay, even if Phoenix rejected a frame outside its history. Both ordinary fusion and seeding now record capture time.
3. Numbers' custom `VisionPoseSink` inherited wheel-derived angular velocity. Its camera spin gate and MT2 orientation rate now use `drive.getYawRateRadPerSec()`, which reads the Pigeon on the physical robot. Wheel slip can otherwise distort this rejection decision.
4. Normal held shooting previously selected a preset fallback when localization became unhealthy. It now waits for a usable pose; a recently agreeing fix carries scoring for up to 1.5 s without impact/slip. Explicit held force-shot is retained. Unusable field pose stops normal automatic aiming.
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

The original scoring lookup clamps beyond its 4.92 m upper sample at 1900 RPM. A shot outside that measured interval can undershoot without a vision-package defect. Additional range samples require physical calibration; simulation or unsynchronized video cannot establish the launch losses needed to fit them.

## Evidence limitation

Six downloaded WPILogs contain stationary/pit activity and no accepted vision fixes, not the moving match. They cannot identify the miss distance, tag visibility, collision recovery or feed failure in that match. When reconnected, inspect the separate `CAEL_P7` log directory recursively and save the actual enabled driving session plus video. The field kit's read-only enabled-run recorder provides additional local evidence without internet.

Thomas subsequently supplied Desktop `auto.mp4` and `match.mp4`. Auto enables around 18.4–18.8 s into its video, collects after exiting the trench, then remains beside the return bump approximately 26.5–37.5 s. Airborne Fuel appears during the stalled interval, consistent with his report of shooting while stuck. The match video shows a near volley around 29–31 s with broad flight paths and later bump traversals; the hub/launch point are partly obscured. These images support investigating physical clearance and shot geometry, but do not give synchronized RPM, camera-reported range, exact landing positions or a numerical shot-table correction.

Follow [Game-day checks](GAMEDAY_2026-10-10.md) for the short operator procedure.
