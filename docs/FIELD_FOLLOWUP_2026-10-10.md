# October 10 field follow-up

## Q7 follow-up and current controls

The closed `WPILIB_20261010_174917_CAEL_Q7.wpilog` is saved on this laptop under this Codex chat's
`outputs/latest-match-2026-10-10/` directory. Q7 ran `f5049c9`, selecting **Right deep 2-sweep**.
The return stopped collection at 608.91 seconds; no SCORE state occurred in auto. The chassis-level
check stayed false from approximately 611.35 through 647.75 seconds, consistent with being stuck
on the bump. Sustained auto travel power was already 70 A, so increasing that limit is not the fix.
Every attempted tracked shuttle waited mainly on POSE LOST: some estimates were outside the field;
others had slip/impact invalidation without an agreeing repair. Hood readiness was not the blocker.

Autonomous OUT now arms collection immediately, including a loaded hopper. Full-hopper floor and
feeder protection still apply. STOW, auto finish, cancellation and idle disarm that collection request.
Shot preparation takes precedence; a loaded-shot recovery cannot restart the intake's agitation.
The return keeps the full chassis square until it clears the bump and delays braking until clear.
Bump travel rises from 2.2 to 2.5 m/s, collection from 2.0 to 2.2 m/s, with faster open segments where
geometry permits. Standard sweeps finish with a bounded stationary volley at the clear return pose
(Blue left: 2.55 m, 5.464 m), lasting 2.2–3 seconds. Hood/RPM preparation begins at the earlier clear
point; an explicit scoring request follows arrival. Custom moving-shot paths
retain the 0.75 m/s scoring cap. Existing current, slip and level limits remain.
This does not prove the chassis can physically clear the bump; check for underside contact if it
still beaches. Wheel odometry can advance while a stuck robot's wheels spin.

- **RT held:** existing normal tracked scoring/zone behavior, using the successful saved tune.
- **Y held:** existing tracked shuttle; it waits for usable position and alignment.
- **Y + D-pad right held:** explicit manual shuttle. Stop, aim the rear shooter toward a clear
  receiving area in our zone, then hold both. It uses the existing 8.71 m feed point (2300 RPM before
  saved feed trim) and calibrated maximum hood; it does not autoaim or infer an unknown distance.
  Feeding requires speed at most 0.2 m/s, turn rate at most 0.35 rad/s, level/fresh attitude,
  ready homed hood and ready flywheel.
  Release either button to end manual feeding. Releasing D-pad right with Y still held resumes
  tracked shuttle. Releasing Y with D-pad right still held stops; release and freshly press D-pad
  right before a close force shot can start.
- **D-pad right alone, fresh press and held:** existing fixed 1.42 m close, manually aimed force shot.
- **LT held:** intake; **D-pad up:** retract; **D-pad left held:** eject; **B tap:** timed unjam;
  **X held:** X-brake; **A press:** defend toggle; **RB held:** drive/intake current priority.

Normal shooting calibration, roller motor IDs and buses, measured intake stops, flywheel gains,
and persistent setup/tuning files are preserved. The existing velocity limiter already applies
braking to a reversal; Q7's effective launch limit was about 9.17 m/s squared. No unmeasured global
current or reversal-limit increase was applied.

Deferred to the next batch at Thomas's request: boost collection after three continuous seconds,
investigate intake startup acceleration, and a small scoring RPM reduction. None of these is active
in this batch; the successful scoring settings are retained.

## Earlier practice-slot changes

The robot was disconnected after the earlier practice slot. Source changes and desktop tests do not change
the robot until a disabled deployment is verified. Preserve `numbers-tuning.properties` and
`numbers-setup.properties`; existing saved shot settings take precedence at startup. The recorded
77-inch made volley has manual RPM 0, RPM multipliers 1 and hood offset 0. No new physical table values
have been inferred from that record or substituted into the existing successful table.

Shooter recovery adds only positive RPM-shortfall assistance: 3 A per RPS, capped at 10 A, during preparation
and loaded shooting. Assistance is zero at/above target. Existing native gains and current limits
remain, and scoring transport pauses during sustained 100 RPM underspeed. The desktop voltage plant
omits additive current feedforward; tests establish bounds and sequencing, not loaded shot accuracy.

Shuttle preparation and active feeding request 45 degrees, limited by the existing measured hood
travel. Warmup keeps the hood down. Scoring hood settings are preserved. Shuttle time-of-flight data
was measured with the older 35/40-degree settings, so moving shuttle lead at 45 degrees is provisional;
validate a stationary shuttle before relying on moving lead.

Normal shooting can bridge tag loss for up to 6 seconds from a real agreeing camera capture, or
5 meters cumulative travel, whichever comes first. Drivetrain odometry remains the pose source;
fresh Physics Core and accelerometer data must pass health, uncertainty and disturbance checks.
An impact or slip revokes carry until a newer agreeing vision fix. These bounds are guards, not a
promise of shot accuracy. Unknown or stale acceleration is no longer treated as zero acceleration.
Normal commanded acceleration still pauses unsteady shots but does not permanently discard pose.

Shuttle target selection holds its side through midfield noise with a 0.25-meter hysteresis band.
Default alignment turn-rate limit increases from 3 to 3.5 rad/s; proportional gain remains 6.
Reference bandwidth and acceleration remain at the established 7 rad/s and 12 rad/s squared:
the trial 8/16 settings failed the full robot's settling test and were removed. Existing deadbands
and driver override are preserved.
Aim gain, turn rate and shooter-exit offset now save with existing tuning on disable.

The offline tuner saves up to four successful measured distance/RPM points, including 77 inches,
after a recorded volley marked made. Persisted base points interpolate through the measured span;
original knots remain outside. Global and near/far multipliers apply exactly once. Saving turns off
temporary manual RPM, checks disabled atomic-save completion, and journals the point locally. It
does not rewrite the native gains, hood offset or existing multipliers. Option 5 explicitly restores
the original baseline and clears measured points; use it only when you want that reset.
Only normal scoring volleys qualify; fixed-distance force shots cannot become normal table points.
Changes to shot trims or hood offset after a successful volley require another test before saving.

Camera exposure is a separate on-device pipeline setting. Official Limelight documentation describes
fixed exposure and recommends the shortest exposure that still tracks tags, with gain balancing and
additional exposure in dim venues. The Limelight 4 camera configured here cannot be inspected while
offline. A supported native auto-exposure control has not been verified; do not enable an invented
pipeline field or a controller that changes brightness solely because tags leave view.

When connected, inspect the current camera input settings and save a stable event-lighting pipeline.
Use the shortest reliable exposure, correct 165.1 mm tags and full 3D field map. If bright/dim lighting
requires different settings, use saved pipelines with the same calibration/map. Changes through
the REST API require `flush=1` to save; the web interface saves pipeline changes automatically.

Validation: the full regression run completed 385 tests with one alignment-settling failure.
Restoring the established reference settings resolved that failure without weakening its assertion.
Final affected-class reruns validate the review fixes; Python tools completed 51 checks, 3 skipped.
Simulation does not replace physical acceptance of loaded flywheel recovery and shuttle range.

Sources:
- https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltags
- https://docs.limelightvision.io/docs/docs-limelight/apis/rest-http-api
- https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-4
