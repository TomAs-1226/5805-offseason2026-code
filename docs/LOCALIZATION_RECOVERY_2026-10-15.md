# Automatic localization recovery and turning integration — October 15, 2026

This is an offline source candidate. The robot is unavailable for maintenance; no deployment or
hardware qualification is implied. Shot tables, saved tuning, wheel radius, Pigeon mount/yaw,
device IDs, motor limits, route coordinates and drive speed caps are unchanged.

## Active recovery on Numbers

Numbers opts into `withVisionRecovery(true)` alongside the existing bounded native/IMU motion
observer. Other Catalyst clients default off. A single camera pose, wheel stopping, zero
acceleration, or a timeout cannot clear a latched motion fault.

Only the real camera sink, after normal camera/field/spin checks and native translation fusion,
supplies `observeRecoveryPose`. Ordinary confidence observations and the simulator's ideal
pose/velocity adapter do not populate its evidence window. Invalid native/acceleration samples,
sampling gaps, explicit pose resets and detected impacts invalidate preceding captures. Their
cutoff persists even when the older fault epoch is still latched.

The bounded local camera trajectory uses a normalized-time quadratic fit, not an average-speed
estimate. It estimates current endpoint velocity, including deceleration. The newest capture is
held out of fitting and must agree with the predicted trajectory. Time, source, spacing, residual,
model acceleration/speed and uncertainty checks apply. At most 48 captures over two seconds are
retained; effective information is capped at 16 samples and measurement noise has a 2 cm floor.
These are conservative engineering assumptions, not measured statistical guarantees. Clean
low-noise sequences generally need roughly two seconds; weak or inconsistent captures may never
qualify. More FPS does not manufacture confidence. No fixed recovery-time guarantee is claimed.

Position, endpoint velocity and uncertainty are evaluated at the same native capture time.
The current native sample must be at most 35 ms old on the owner's clock. Camera/native position
error plus twice the model position uncertainty must be <=0.25 m; current wheel/estimated ground
velocity error plus twice velocity uncertainty must be <=0.20 m/s. The velocity uncertainty
itself is limited to 0.08 m/s. All checks pass before either anchor or reference is changed.

Recovery adopts the already corrected native translation and retains native gyro heading. It
never resets Phoenix pose, changes yaw, or injects a standstill. A moving robot can recover to its
measured current velocity. Continuing wheelspin, stale/mismatched native position, a single tag,
or inconsistent camera data keep motion untrusted. Native consistency is a consistency check:
its fused pose shares camera evidence and is not a second independent absolute sensor.

After recovery, existing shot guards, post-manual-turn tag policy and bounded path rejoin rules
still apply. Original auto deadlines, physical carriage clearance and bump gates remain.
There is no forced drive or feed to clear a fault. Driver control, DS enable and advisory-only
preflight behavior are preserved. Recovery cannot guarantee finishing both passes or emptying
the hopper; the original finite auto time budget still decides what can finish.

Telemetry: `/Catalyst/Numbers/Localization/Recovery/{Enabled,Count,Samples,Why}` alongside
`Physics/Motion/{Mode,Usable,Why}`. Read the recovery reason when a good-looking tag does not
immediately restore a shot. Use recorded capture times and the actual deployed SHA in reviews.

## Turning model: fixed, still diagnostic

The optional gyro-wheel estimator previously used each wheel's ending azimuth for an entire
interval. It now integrates signed travel across the measured steering and gyro changes.
For start azimuth a, signed travel ds, steering change da and raw gyro change dyaw:

```
wheelChord = ds * sinc((da + dyaw)/2) * unit(a + (da + dyaw)/2)
centerChord_i = wheelChord_i - (R(dyaw)-I) * moduleLocation_i
```

A unique set of at least three pairwise-agreeing modules supplies translation. The existing
agreement thresholds remain. The resulting finite transform is composed once; it is not
exponentiated as if it were a second body twist. Diagnostic interval velocity comes from its
SE(2) logarithm, while control/shot lead retain instantaneous native speed.

This interval model assumes smooth angular sweep and adequately sampled signed travel. Exact
half-turn aliasing fails closed. Mixed forward/reverse wheel travel inside a sparse interval
cannot be reconstructed from endpoints and net distance. A single native packet timestamp does
not prove identical per-signal capture times. High-rate synchronized acquisition is the next
qualification step if these remaining aliases matter; no CAN rate, licensing or latency value
was guessed here. The model remains `ControlsMotion=false` on Numbers, so diagnostic failures
cannot change the working autonomous/aiming control pose.

## Research: what applies here

- [WPILib alpha-7 odometry](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-7/wpimath/src/main/java/org/wpilib/math/kinematics/Odometry.java)
  anchors the installed SE(2)/gyro API review. The finite interval implementation above is original.
- [6328 high-frequency testing](https://docs.advantagekit.org/theory/high-frequency-odometry/)
  shows improved repeated-route consistency with higher sample rates. Its ceiling-camera endpoint
  measurements are independent of wheel estimates. This does not make uniform wheelspin observable.
  The [pinned acquisition reference](https://github.com/Mechanical-Advantage/AdvantageKit/blob/v4.1.2/template_projects/sources/talonfx_swerve/src/main/java/frc/robot/subsystems/drive/PhoenixOdometryThread.java)
  informs future bounded timestamped capture design; no source was copied.
- [CTRE status-signal timing](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/api-usage/status-signals.html)
  supports checking signal timing and validity rather than assuming polling aligns captures.
- [WPILib pose estimation](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html)
  supports delayed uncertainty-weighted absolute corrections. Native Phoenix fusion remains the
  pose writer; this change adds guarded recovery evidence rather than a second competing writer.
- [Limelight MegaTag2](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2)
  uses supplied orientation. Camera-derived translation/velocity can be independent of drive-wheel
  spin, but not of every gyro or camera-calibration error. More cameras improve coverage, not
  indefinite inertial accuracy.
- Slip-aware visual/inertial research, including
  [velocity-aided invariant filtering](https://arxiv.org/abs/2104.04238), supports using additional
  motion evidence. A legged-robot result is not direct validation of FRC carpet performance and
  no research filter, foreign robot library or new dependency was imported.

## Next shop qualification

1. Verify Pigeon mounting yaw, axes and lever arm physically. The inherited -90 degree setting is
   unchanged and unverified. Check flat/tilted standstill and real acceleration before hard turns.
2. Measure straight/reverse and combined yaw travel without tags; compare real marks, native and
   diagnostic poses. Check for false faults before any experimental estimator control opt-in.
3. On a controlled rig compare true blocked wheelspin with rolling travel. Reacquire tags while
   wheels still spin: recovery must stay blocked. Stop spin, allow a fresh coherent sequence,
   then verify recovery/count and actual pose. Also test while coasting at known low speed.
4. Verify dropouts, large native disagreement, fresh tag after manual steering, deliberate reanchor,
   bump clearance and remaining auto deadline. A recovered estimate does not prove real ground
   clearance or made shots. Keep logs synchronized to video/field marks.
5. Additional cameras need unique addresses, real source identities and measured transforms before
   activation. Current runtime remains rear-only. The sink's shared `vision` source label is valid
   only for today's one-camera recovery path; do not claim future multicamera isolation from it.

No odometry system can promise never to lose absolute position. Sustained camera-independent
translation still needs qualified independent ground motion (for example optical flow or non-driven
tracking wheels), verified IMU geometry and realistic uncertainty. A high-rate wheel/gyro estimate
alone cannot distinguish every slip from real motion.

See SOCAL_STRATEGY_REVIEW_2026-10-15.md for the separate Match13/FIRST/TBA analysis. Public alliance
scores and model estimates do not identify individual Fuel, actual shot misses or a software cause.
