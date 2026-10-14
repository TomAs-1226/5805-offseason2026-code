# Motion integrity after the bump failures - October 14, 2026

Numbers now opts into a bounded Physics Core motion observer. The working shot calibration,
wheel radius, motor IDs, current limits, auto geometry and driver speed settings are preserved.
This is an offline software candidate; it has not been verified on the maintenance-offline robot.

## What was wrong

The native Phoenix pose was always passed through Physics Core unchanged. Its velocity fusion
could reduce a transient slip, but every auto projection and ballistic lead still used native
wheel-derived position/speed. Four equally spinning wheels agree with one another. Acceleration
disagreement fades once their speed becomes constant, and the old velocity estimator's two-second
slip budget eventually restored wheel trust. That could turn a beached robot into an apparent
completed crossing. Existing incline checks covered a tilted chassis, not every flat stall.

Pigeon acceleration also includes gravity. Connecting raw XY to an interface requiring linear
acceleration can interpret a tilted stationary chassis as moving. CTRE explicitly documents
[removing the gravity-vector contribution](https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/hardware/core/CorePigeon2.html).
WPILib likewise documents that
[encoder/gyro odometry drifts after contact](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/swerve-drive-odometry.html).

## Implemented behavior

- Fresh acceleration and gravity XYZ are copied without waiting for CAN frames. Subtraction and
  tilt leveling produce horizontal acceleration, rejecting invalid, stale or misaligned inputs.
  Numbers also checks their timestamps against the same native wheel frame and deduplicates
  repeated native frames. Unknown data are not replaced with invented zero acceleration.
- Clean travel follows native odometry, including true constant-speed travel without tags.
  A short independent inertial velocity reference detects accumulated wheel/IMU disagreement.
  While suspect, a shadow pose integrates actual acceleration for at most 0.60 seconds, then holds
  translation and marks motion unknown. It never writes Phoenix's pose or invents camera readings.
- A confirmed fault stays latched through steady wheelspin, wheel stopping and position-only
  camera resets. Independent recent agreement is needed to repair the position/motion anchor;
  a camera position reset alone does not certify the wheel velocity. The deliberately stationary
  authored auto-start seed is a separate operation.
- Normal score/shuttle feeding and path projection/arrival use the shared motion status. Unknown
  motion cannot declare the bump cleared or authorize a shot. Manual driving, DS enable, advisory
  checks and the existing manual fixed-shot protections remain available.
- A fresh repaired pose within the follower's existing 1.2 m rejoin window can resume retained
  path checkpoints without skipping clearance gates. Existing gyro-square and actual intake
  clearance checks still apply. Resumed speed starts from zero with the existing acceleration
  limits; original leg/bump timeouts remain on real time and level confirmation starts fresh.
  Larger repairs stop that leg within its existing timeout. This candidate does not claim to
  automatically free every beached robot.

## Practical limits and next hardware checks

Zero acceleration means both stationary and constant velocity. A gyro and accelerometer cannot
prove absolute translation indefinitely, particularly if a slip begins too slowly to exceed the
noise thresholds. The 0.20/0.35 m/s disagreement thresholds, 0.06 s confirmation and 0.60 s bridge
are engineering starting values, not measured field accuracy. Keep logs and verify them on carpet.

1. Verify the Pigeon mount axes and flat/tilted gravity-removed acceleration at rest. Thomas recalls
   a possible 90-degree mounting rotation; it is unresolved until the next shop visit. Measure its
   position relative to chassis center; the current placeholder offset is not a measured calibration.
   Rotation-induced acceleration at an offset sensor must be compensated before aggressive turning
   is claimed as fully validated motion estimation.
2. Drive straight and reverse normally with tags deliberately out of view. Confirm ROLLING and
   compare true travel with both native and shadow pose. Test strong yaw separately for false alarms.
3. On a controlled rig, compare a blocked wheelspin trace with a real bump traversal. Confirm the
   shadow estimate rejects false distance and normal feed/arrival never unlock while motion is unknown.
4. Reacquire tags after a fault; test both small repair and large validated native reanchor. Check
   continuing wheelspin stays untrusted even if vision corrects position. After the inertial bridge
   expires, its zero velocity is explicitly unknown: a single position-only camera fix cannot prove
   standstill. Recovery then needs an independently measured velocity plus agreeing position, or a
   deliberately verified stationary authored start. Numbers currently has no physical independent
   ground-velocity sensor; do not assume an expired fault will clear just by seeing one tag.
   Do not use motor power alone as proof of crossing.

Telemetry: /Catalyst/Physics/Motion/{Pose,Mode,Usable,NeedsAbsoluteFix,DisagreementMps,
RejectedWheelTravelM,Why}, plus Numbers/Localization/NativeFrameAgeSeconds and
Numbers/Auto/{NavigationMotion,NavigationMotionWhy}. Read mode/usable first; raw native pose can
still show wheelspin.

For genuinely camera-independent sustained motion, the next useful sensor is an independent ground
velocity measurement (qualified optical flow or non-driven odometry wheels), not another copy of
the drive-wheel estimate. Physics Core already accepts VelocityObservation as an integration seam;
timestamp, uncertainty and freshness handling must be validated before a physical source is enabled.
Additional LL4s improve recovery and view coverage, but do not remove that observability limit.
