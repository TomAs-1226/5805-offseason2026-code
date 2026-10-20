# Moving-shot follow-up, October 19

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
