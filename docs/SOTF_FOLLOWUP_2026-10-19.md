# Moving-shot follow-up, October 19

## Tag-loss carry follow-up

This section supersedes the older no-tag limitation below. Last verified robot deployment is
`22153cd`; the later radial-stick correction `46e02a2` is saved on GitHub but was not deployed.
Thomas reports feeding stops as soon as tags disappear. Robot is unavailable; this follow-up is
an offline candidate and includes the radial-stick correction.

The camera-supported shot path previously expired **120 ms after image capture**. A frame arriving
100 ms late therefore left only about 20 ms of extra time. If the independent Physics motion observer
was uncertain, both aiming and scoring trust disappeared together and SCORE returned to PREPARE.

A shot-only carry anchor is now earned by the existing camera/wheel trajectory checks (three real
captures spanning at least 0.20 s, bounded quality/agreement and 0.10 m trajectory residual). It can
continue using the **current coherent native pose, wheel velocity and gyro** through a brief dropout.
It never freezes the aim at the last tag pose or uses the commanded stick velocity as measured motion.

- Carry expires at **1.5 s from the actual qualifying capture**, or **1.0 m cumulative measured
  wheel path since capture**, whichever comes first. Image latency consumes these budgets.
- Wheel updates and duplicate camera frames cannot refresh the absolute-fix clock. Out-and-back
  travel still consumes the distance budget. Native history is bounded and gaps over 50 ms revoke it.
- A good camera return does not interrupt a still-valid carry while a new camera window builds.
  Contradictory/poor-quality returns revoke it; an old token cannot reappear after that tag is lost.
- Invalid/stale native data, newer collision/fault evidence, disturbed analysis, tilt/unknown
  attitude, vision-off and explicit heading/pose resets revoke prior evidence. Existing healthy
  Physics carry remains available under its existing checks. This does not certify autonomous
  path progress, recover an uncertain Physics observer or guess the Pigeon acceleration mounting.
- RT remains held-only. RPM recovery, hood, heading, speed, zone/trench and manual-turn guards
  still apply. A right-stick turn still needs a real post-turn camera capture before feeding.
  Releasing RT stops transport; the time-limited localization evidence can remain for another hold.

These are bounded engineering assumptions for short wheel/gyro dead reckoning, not proof of physical
accuracy or a way to detect every uniform wheelspin. Shot tables, saved trims and native gains are
unchanged. Continuous flow is expected while pose and mechanism readiness remain valid; an exhausted
carry or actual readiness fault still pauses feeding.

Final validation: **36 focused tests passed** (`FreshVisionShotTest` and `PoseShotWaitTest`),
and offline `assemble` succeeded. Coverage includes continuous normal-RT transport through moving
tag loss, good/contradictory reacquisition, unchanged fractional-velocity regression, real-capture
clock expiry, out-and-back travel, faults, freshness, manual steering, RPM/hood/tilt and release.
Independent source review found no remaining blocker. The real manager test injects the pose gate;
it does not establish Numbers' native sensor timing or loaded physical accuracy.
Disturbed model analysis revokes camera-free carry while preserving qualified fresh-camera shots.

Telemetry adds `Numbers/Shot/CameraCarryAgeSeconds`, `CameraCarryTravelMeters`, and PoseSource
`CAMERA_ODOMETRY`. `FreshVisionBlocker` uses the same fresh gyro check as scoring. Existing local
recording captures these keys. Next shop check: record normal RT with the right stick centred,
move slowly across a tag-visibility edge, and verify feeding continues through a short dropout,
returns cleanly with tags and stops on release. Do not deliberately exceed a visibility budget
with a loaded, firing robot to test the timeout; the automated tests exercise that boundary.

Status: offline candidate. Last verified physical deployment is `de1194f`, with included
Catalyst source at `909029b`. Thomas reports stuttering while translating with the **left stick
only**, right stick centered. The robot is unavailable; this candidate has not been deployed or
tested with moving physical shots.

## Fixed code paths

- Camera/wheel consistency previously paired a delayed camera pose with the wheel velocity at
  arrival time. Acceleration/reversal can then look like disagreement. Record coherent native
  field velocity on the robot clock, bracket the actual camera capture time, and interpolate.
  Wait for a bracket instead of extrapolating. Missing, invalid or more than 50 ms-gapped native
  history cannot certify a frame. History and pending captures are bounded.
- Tiny speed feedback excursions above the commanded 0.75 m/s scoring cap previously stopped
  feeding immediately. The measured-speed gate now trips above cap + 0.05 m/s, and clears at or
  below cap + 0.02 m/s. The commanded cap remains **0.75 m/s**. Unknown measured speed blocks.
- Fresh qualified vision uses a coherent native pose/velocity snapshot for shot lead. Healthy
  Physics Core motion remains available for the existing bounded tag-loss carry. This change
  does not repair an uncertain motion observer or allow blind shots after that carry expires.

Shot tables, saved RPM/hood trims, flywheel gains, acceleration limits and calibration are unchanged.
The held-button requirement, heading, tilt, hood, RPM recovery, real overspeed and freshness guards
remain. Right-stick manual steering still keeps prespin and pauses feed until the required new fix.
Since the reported failure used a centered right stick, that behavior is not its explanation.

## Verification and next robot check

Focused tests cover camera/wheel displacement, capture timing through repeated reversals, fractional
capture interpolation with failing endpoint counterexamples, missing history, stale frames,
post-fault/reacquisition windows, speed-gate hysteresis and measured-motion aiming on both alliances.
The existing complete robot shooting simulation checks aiming, manual steering ownership,
translation release, held-button release and scoring drive limits. Independent source review found
no concrete regression. Both offline Gradle invocations exited successfully:

```text
devtools gradle -- --offline test --tests '*FreshVisionShotTest' --tests '*ShotAimTest' --tests '*NumbersAimingTest' assemble
36 tests passed; BUILD SUCCESSFUL (2m 43s).

devtools gradle -- --offline test --tests '*FreshVisionShotTest' --tests '*NumbersShootingSimTest' assemble
13 tests passed, including the additional fractional-capture regression; BUILD SUCCESSFUL (3m 7s).
```

The second run repeats 11 tests from the first. These checks do not establish loaded physical
accuracy or prove which gate interrupted the reported run. The AST knowledge graph was refreshed;
its existing Groovy parser warnings do not indicate Java/Gradle compilation failures.

At the next connection:

1. Keep the robot disabled and deploy from this checkout with `python tools/deploy.py --offline`.
   Wait for its runtime commit verification.
2. Start `python tools/record.py --seconds 60` to record telemetry without enabling or actuating.
3. The driver checks normal RT stationary, then slow left-stick strafe, stop and reversal with the
   right stick centered. Watch for steady feeding while actual aim/hood/RPM/pose readiness holds.
   Releasing RT must stop shooting. Separately verify the intended manual-turn feed pause.
4. If feeding pauses, inspect `/Catalyst/RobotManager/` readiness plus
   `/Catalyst/Numbers/Shot/FreshVisionCapture`, `FreshVisionBlocker`, and `PoseSource` in that capture.
   The recorder already captures these prefixes. This distinguishes timestamp/history, tag loss,
   speed, heading and mechanism recovery instead of altering tuning without evidence.

The camera still has the temporary Red practice map (ID 1 left, ID 4 at the hub centerline) from
the previous session. Restore the saved official map before returning to an actual field.
