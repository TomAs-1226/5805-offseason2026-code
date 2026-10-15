# Motion integrity after the bump failures - October 14, 2026

Update: see LOCALIZATION_RECOVERY_2026-10-15.md. Finite steering integration now replaces the
ending-angle approximation below. Camera-sequence recovery is implemented; a single pose remains
insufficient. This document retains the earlier diagnosis/qualification record.

Numbers now opts into a bounded Physics Core motion observer. The working shot calibration,
wheel radius, motor IDs, current limits, auto geometry and driver speed settings are preserved.
The gyro-wheel position model described below is diagnostic-only; the bounded native/IMU observer
continues to own control. This is an offline software candidate; it has not been verified on the maintenance-offline robot.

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
- With the encoder/gyro option below, clean travel follows its shadow odometry; without it,
  the observer follows native odometry, including true constant-speed travel without tags.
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


## Gyro-constrained encoder odometry and uninterrupted bump run-up

The source candidate now adds `.withGyroWheelOdometry(drivetrain.getModuleLocations())` alongside
the motion observer. Numbers supplies cumulative module positions and raw gyro heading from the
same Phoenix frame as its velocity and timestamp. The configured native geometry supplies the
module order; no camera mount, Pigeon yaw, wheel radius or field dimension is guessed.

For each module, its wheel-distance vector is corrected for the gyro-measured rotational travel:
`centerDelta_i = wheelDelta_i - deltaYaw * (-moduleY, moduleX)`. A unique pairwise-agreeing set of
at least three modules estimates chassis-center displacement. One outlying module can be excluded;
ambiguous sets hold position and latch uncertainty. A rigid-body SE(2) exponential integrates each
translation/rotation interval, retaining curved travel instead of applying field-axis Euler steps.
Steering uses each interval's ending measured angle; motion between frames is not reconstructed.

The shadow pose retains its correction when the bad wheel recovers. Accepted camera translation
fixes use their capture-time innovation from a bounded 0.5-second history, then carry that correction
forward. The starting correction weight is `0.10 / (0.10 + cameraStdDevMeters)`, with one-meter
innovation and 0.5-meter uncertainty gates. The assumed 0.10 m is an engineering starting value,
not measured accuracy or a propagated covariance. Camera corrections do not change gyro heading.
Native pose remains read-only; legacy library clients remain opted out.

Wheel consensus is not independent ground truth. The existing acceleration-based observer still
rejects common wheelspin and retains its fault through an uncertain interval. Raw slip diagnostics
also remain conservative: excluding one module does not automatically restore every shooting or
assist gate. Camera-independent performance still depends on verified IMU axes and lever arm,
and no physical independent ground-velocity sensor has been added. The initial wheel baseline
does not claim a measured zero velocity; known-rest seeding remains an explicit separate operation.

The bump run-up previously canceled itself after a controller interval over 100 ms even with fresh
pose and IMU data. It now caps acceleration integration at 100 ms while counting the actual elapsed
time against the existing run-up, crossing and recovery budgets. Freshness, heading, lane, incline
and partial intake-clearance checks still apply. Invalid/backward clocks stop motion. This removes
a false zero command; it does not add motor power, bypass a stuck carriage or prove a real crossing.

Additional telemetry: `Numbers/Localization/GyroWheel/{Valid,Inliers,RejectedModule,ResidualMeters,Why}`.
At the shop, compare true travel to native and guarded pose through straight driving, turning,
one-module slip and a controlled bump traversal. Verify Pigeon mounting before trusting inertial
fallback during aggressive turns. Robot hardware validation and deployment remain outstanding.


### Camera evidence and terminal path arrival

Native camera fusion still runs normally. A camera fix refreshes shot/localization evidence only
when the shadow estimator also accepts that same capture. The reported disagreement is the larger
of native capture-time error and the shadow's pre-correction capture-time innovation. A weighted
correction cannot hide the original discrepancy, and a rejected/duplicate frame cannot reuse an
older certificate. Explicit validated position resets remain separate; motion faults still persist.
Current instantaneous chassis speed remains the IMU residual and shot-lead input. Wheel distance
divided by interval duration is only an average; substituting it could falsely latch slip on a
legitimate 80 ms hard launch. That case has a dedicated regression.

An endpoint reached from valid motion is terminal while its command race unwinds. A subsequent
short navigation HOLD cannot erase that completion and falsely report Lost. The drive sends zero
on the unwind frame; a new leg resets completion and must pass its own motion/gate checks. No
unusable frame can establish arrival. Route coordinates, caps and timeouts are unchanged.


## Qualification status: diagnostic only on Numbers

The new gyro-wheel position model is NOT enabled for autonomous navigation or aiming. Its
constant-translation and constant-yaw native characterization passed, but changing-steering
two-pass scenarios repeatedly rejected clean simulated intervals and missed their shot endpoints.
The ending-angle approximation can exceed its consensus tolerance during rapid steering, and a
native packet timestamp alone does not document identical per-signal latency compensation.
Increasing thresholds to make that pass would weaken slip rejection without measured evidence.

Numbers therefore records the trial estimate while the existing guarded native/IMU observer owns
control. Diagnostic rejection or camera history cannot stop motion or certify its aiming pose.
`ControlsMotion=false` confirms this under `Numbers/Localization/GyroWheel`. To qualify a future
version, reconstruct changing-steering intervals at measured sensor times (or accumulate at native
odometry rate), test reversals/combined translation+yaw and both full routes, then validate measured
Pigeon axes and lever arm on hardware. Library callers must explicitly request
`.withGyroWheelOdometryControl(true)` after qualification; configuring module geometry alone does
not grant control. Same-capture shadow camera certification applies when that control is enabled.

The active snapshot, bump-clock and terminal-arrival fixes remain independent of this trial.
`getStateCopy()` replaces the mutable native cache reference for coherent physics sampling.
