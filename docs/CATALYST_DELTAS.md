# Deltas, defects, and deliberate divergences

## October 27 heading and auto candidate

Numbers-only offline source candidate for the next deployment; last deployed build is `685f5f4`.
It adds guarded, one-shot same-OS/target heading continuity, camera-qualified auto shot eligibility,
Red restart heading correction, and changes to autonomous volley completion and bump braking. Deep
X is 7.30 m; the ineffective intermediate point was removed. Corridor/full-outline/plant/shove/
deadline checks now pass without changing their bounds. Across scoped runs, 187 unique targeted
checks are verified, but the full repository suite was not run; 11 Python deploy tests, 13 heading
tests, focused 40 tests and offline assembly pass. Two initial combined-run failures were test
expectation corrections only. Current continuous-pass agitation at `79b444a` supersedes the older
October 12 double-pass notes; shooting floor/feeder voltage is 13/12 V. No Catalyst library or
calibration change, robot deployment or physical qualification occurred.

## October 26 startup and throughput candidate

The Numbers-only offline candidate verifies startup vision seeding while disabled, increases selected auto pace, and adds bounded, saved floor/indexer shooting voltage controls. See [startup, auto and transport throughput](STARTUP_AUTO_THROUGHPUT_2026-10-26.md) for source scope and shop checks. No Catalyst library behavior changed. Targeted software checks, independent review and offline assembly pass; deployment and physical qualification remain pending.

## October 15: deployed sideways bump crossings

The latest [auto crossing candidate](AUTO_DEPLOYED_BUMP_2026-10-15.md) supersedes the older
square-heading/tuck-before-bump descriptions below. Sweep bump crossings retain intake extension
and correct position without a mandatory bump-facing turn. Initial trench stow, normal shot
agitation and physical/navigation protections remain. Robot validation/deployment is outstanding.

## October 12 two-pass scoring agitation

The older one-stroke agitation descriptions below are superseded by
[the two-pass profile](TWO_PASS_AGITATION_2026-10-12.md): halfway inward, one confirmed
0.25-inch outward reset, then a 1.5x faster finish to the same saved safe endpoint.
The existing persistent duration key now sets first-pass reference pace (source default 0.65 s);
saved values remain. Readiness pauses hold progress. No library, shot-calibration or motor-limit change.
Robot remains offline and this prepared change requires deployment and actual loaded-motion checks.

## October 10 Q7 follow-up

- Q7 saved locally; tracked shuttle blocked by lost pose, auto by persistent chassis inclination.
  Travel already retained 70 A. Return geometry now accounts for the whole bumper footprint before
  turning/braking, with 3.0 m/s bump and up to 3.2 m/s collection requests (2.6 m/s through the first
  0.5 m of each strip). Returns explicitly tuck and
  verify retraction before crossing. The second pass uses a shorter bump route with a complete-cycle
  reserve; the final-point speed cap no longer slows the preceding ramp segment.
- Explicit autonomous OUT collection starts without another INTAKE marker, while STOW/idle/cleanup
  disarm its latch. Shot preparation remains dominant over this implicit collection.
- Explicit held Y + D-pad-right manual shuttle uses the existing 8.71 m feed target and saved trim,
  maximum measured hood, and finite stationary/level/hood/RPM guards. No automatic blind fallback.
  Releasing Y cannot reinterpret the remaining D-pad press as a close force shot.
- The subsequent batch adds a bounded +1 V collection boost after two continuous seconds and a
  separate scoring-only multiplier of 1555/1560. Other calibration and shuttling are preserved.
  Full deployment gains a separate 11.85-inch operational target; calibrated geometry stays unchanged.
  Agitation defaults to one 1.2-second inward stroke, retaining the 7-inch endpoint and recovery pauses.
  Driver input is capped before velocity limiting during scoring to avoid retaining phantom full speed.
  Outward carriage voltage is capped at 4 V; reverse remains 3 V with the original protections.
  No Catalyst library edit. Current controls and physical limitations are
  recorded in [Field follow-up](FIELD_FOLLOWUP_2026-10-10.md).

## October 10 practice follow-up

- Shuttle investigation: the last deployed build automatically selected the zero-distance fallback
  (1500 RPM / 35 degrees) on unhealthy localization; its 500 RPM tolerance could feed at 1000 RPM.
  Normal held requests now wait for valid pose. FEED entry uses 100 RPM, loaded FEED uses 300 RPM
  with the existing falling debounce; a sustained loss pauses transport independently of the optional
  cancellation flag. Raw speed must also qualify entry, avoiding carry from the looser active tolerance.
- Near/far feeding now allows the same 50 A shooter supply as scoring instead of 35 A, preserving
  existing peak torque, stator and feeder limits. This is available recovery power, not proof that
  the old limit caused the practice miss. No blind RPM/PID increase or TOF change was made.
- The safe-feed-path gate now checks the selected backup target, matching aiming and current 581,
  instead of vetoing a clear backup because its primary route crosses a hub. Both alliances are tested.
- 581 main `649dae6fc80779b1bc2dac7d0db4b810ca5ba6ee` was checked directly October 10:
  feed RPM remains 1500/2300/2500 at 6/8.71/13.6 m, with the same hood and TOF tables.
  The inherited 500 RPM gate is intentionally tightened on Numbers. Current 581 reference:
  https://github.com/team581/offseason-2026/blob/649dae6fc80779b1bc2dac7d0db4b810ca5ba6ee/comp-bot/src/main/java/frc/robot/shooter/ShooterConfig.java
  CTRE documents the interaction of supply, stator and torque limits:
  https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/talonfx/improving-performance-with-current-limits.html

Current behavior and field checks: [Game-day checks](GAMEDAY_2026-10-10.md).
Vision findings and evidence limitations: [Practice vision review](PRACTICE_VISION_REVIEW.md).
- Collection uses bounded live 8 V (4–10 V); hopper floor assists through bulk occupancy, with full/stowed guards.
- Normal score/feed waits for usable pose; no automatic preset fallback. Explicit held force remains.
- Scoring can carry an agreeing fix for 1.5 s without slip/impact; disagreement invalidates it until a fresh agreeing fix.
- Separate persisted near/far scoring and shuttle RPM corrections default to 1.0. Published 581 tables were rechecked at commit 6a50549734a574086d401e7206c92166d9b21488 and match; no empirical refit is justified by the stationary downloaded logs.
- Auto drive supply is deliberately 70 A in AUTO_FIRST_SEGMENT (stator/slip limit unchanged), returning to 40 A for scoring. Path progress reacquisition/gate rearming and 19.8 s routine cleanup are tested; real bump crossing is unverified.
- Disabled drive motors use brake; explicit calibration hold uses coast. Native acceptance is published.
- Competition tread radius is nominal 2 inches, confirmed by Thomas; loaded rolling radius/slip calibration remain outstanding.

The older sections below describe historical port findings, not the current branch in every detail.

Three lists, kept current as the port proceeds:

1. **Catalyst gaps and bugs** — things wrong or missing in FrcCatalyst v1.0.0.
2. **581 defects** — bugs in the source we are cloning. Policy: **port verbatim, flag here, fix
   deliberately after bringup** so the clone matches the robot it is copying and behavior changes
   are attributable.
3. **Deliberate divergences** — where this port knowingly differs from 581.

Findings came from a 25-agent read of both codebases (2026-07-15). Full analysis in
[PORT_SPEC.md](PORT_SPEC.md).

---

## 1. FrcCatalyst v1.0.0 — gaps and bugs

### Confirmed by running the code

- **`SwerveSubsystem` has no built-in simulation — by design.** It has no `simulationPeriodic()`
  override and nothing in Catalyst calls `updateSimState()`. This is **not a bug**: Catalyst
  delegates swerve physics to [maple-sim](https://shenzhen-robotics-alliance.github.io/maple-sim/)
  and gives you `setSimPose()` as the seam, deliberately not bundling maple-sim because it is a
  fast-moving sim-only package. See Catalyst's `docs/advanced/simulation.md`.

  **We took that path**: maple-sim is wired up in
  [`MapleSimSwerve`](../src/main/java/frc/robot/sim/MapleSimSwerve.java), and the Phoenix sim thread
  that used to live in `TunerConstants` is gone (the two would both drive the pose and fight). See
  [SIMULATION.md](SIMULATION.md) for what that took and the traps in it.

  The friction worth naming: Catalyst's seam is **pose-in only**. `setSimPose()` pushes a pose in,
  but there is no matching way to get the commanded speeds *out*, so a physics engine cannot be
  driven from `SwerveSubsystem`'s output. We bridge at the motor level instead, underneath Catalyst
  entirely. A `getCommandedSpeeds()` or a settable output consumer would make the documented
  maple-sim path much shorter.

  *Caveat on the v1.0.0 notes: "verified in the simulator" is true for swerve only with maple-sim
  wired up — which the notes do not mention, and which is ~200 lines of hand-written bridge.*
- **Test coverage is 16 tests in 3 files** (`TurretMathTest` 4, `AimingSolverTest` 8,
  `AllianceFlipUtilTest` 4). All pass. The release notes claim mechanisms, swerve, the behavior
  framework, logging, and `SimDashboard` are "covered by a real unit test suite" — none of them are.
  A green build against Catalyst is not evidence of correctness; verify in sim.
- **The advertised Maven coordinate does not exist.** Release notes say
  `com.frccatalyst:FrcCatalyst:1.0.0`; Maven Central 404s. The vendordep resolves via JitPack as
  `com.github.TomAs-1226:FrcCatalyst:v1.0.0`. Trust the vendordep.
- **Catalyst's `api` dependencies leak.** WPILib/Phoenix/PhotonVision/PathPlanner arrive as
  compile-scope transitives, so consumers must declare the PhotonVision and PathPlanner repos or
  resolution fails, and Phoenix resolves to `26.1.1 -> 26.3.0` against the vendordep. Consider
  `implementation` over `api`, or documenting the required repos.

### Verified against v1.0.0 source (file:line checked by hand)

Filed upstream as **[FrcCatalyst#17](https://github.com/TomAs-1226/FrcCatalyst/issues/17)**.

- **`CatalystGyro`'s constructor applies a default `Pigeon2Configuration`**
  (`CatalystGyro.java:23-27`), silently wiping the mount pose and every other Tuner X setting. Real
  hazard. *Not hit here: the port takes heading from the drivetrain pose, not `CatalystGyro`.*
- **`LinearMechanism.zero()` never sets `hasBeenZeroed = true`** (`LinearMechanism.java:466-472`).
  It zeroes the encoder and sets state, but the `!hasBeenZeroed` interlock at line 195 still blocks
  afterwards. The only writers are the limit-switch auto-zero paths in `updateTelemetry()`.
- **`RotationalMechanism` has no public `hasBeenZeroed()` getter** — the field exists and is written
  (`:441`, `:495`) and exposed via `inputs`, but there is no getter. `LinearMechanism` has one
  (`:269`). Inconsistent.
- **`xBrake()` is `runOnce`** (`SwerveSubsystem.java:791-793`) — it requires the subsystem but ends
  after one loop, so the default drive command resumes and un-brakes immediately. Even `whileTrue`
  will not hold it. *Worked around in `RobotContainer` with `drive.run(drive::setBrake)`.*
- **`idle()` overrides WPILib's `Subsystem.idle()` with `runOnce`** (`:807-809`), breaking the
  contract that `idle()` holds the requirement.
- **`pathfindToPose()` calls `targetPose.get()` eagerly** (`:632`), inside the factory body — the
  long-range leg freezes the pose at construction while the `driveToPose` hand-off stays lazy. The
  `Supplier<Pose2d>` signature implies live evaluation; half of it isn't.
- **`configurePathPlanner()` swallows errors** (`:160-162`) — a missing PathPlanner GUI settings
  file leaves AutoBuilder unconfigured with only a `DriverStation.reportError(msg, false)`, and
  construction still succeeds.
- **PathPlanner output is open-loop** — the AutoBuilder consumer is
  `(speeds, feedforwards) -> driveRobotCentric(speeds)` (`:150`); feedforwards are discarded and
  both requests use `DriveRequestType.OpenLoopVoltage`. Measured: commanding 2.0 m/s settles at
  ~1.695 m/s (85%).
- **`goTo()` is `runOnce`** on both `LinearMechanism` (`:306`) and `RotationalMechanism` (`:254`),
  so `SuperstructureCoordinator`'s default transition (`alongWith(mech.goTo(...))`, `:307-319`)
  completes in ~1 tick and never waits for the mechanisms to arrive. Arguably by design — Motion
  Magic runs on the controller and the javadoc example composes its own `waitUntil` — but it is a
  footgun for anyone who `andThen`s off a transition.
- **Max angular rate is not configurable** — derived as `maxSpeedMPS / moduleLocation.getNorm()`,
  wrong for asymmetric modules, with no setter.
- **Feature flags apply only to `advancedDrive()`** — skew correction, slew limiting, and
  snap-to-angle are ignored by every other drive command.
- **One shared heading PID** backs `headingLockDrive`, `driveWithHeading`, `pointAtTarget`,
  `autoAlignDrive`, `driveToPose`, and `advancedDrive`; `setHeadingPIDGains()` retunes all at once.

### Checked and NOT a bug

- **`SuperstructureCoordinator` is not dead code.** An early pass claimed nothing referenced it;
  that is false. `GoalDirector` holds it as a field (`:60`), takes it in its constructor (`:67`),
  and exposes a `coordinator(...)` builder method (`:205`). Recorded here so the claim does not get
  re-raised.
- **Swerve simulation is not broken.** An early pass called it a P1 bug. It is a deliberate
  architecture — maple-sim owns the physics, `setSimPose()` is the seam — and it now works here.
  See [SIMULATION.md](SIMULATION.md).
- **Mechanisms self-simulate.** All eight have real `simulationPeriodic()` implementations
  (`setInput(getMotorVoltage())` → `sim.update(0.02)` → `setRotorVelocity(...)`), and `SimDashboard`
  drives them from a browser with no setup. Only swerve needs the external wiring.

### Additions the port needs (step 4 — upstream into Catalyst)

- `CatalystMotor.setSupplyCurrentLimit(double)` — limits are written only in `build()`; there is no
  runtime setter, and 581's power manager rewrites them on every state change. Phoenix's
  `apply(CurrentLimitsConfigs)` overwrites the whole group, so the stator limit must be stashed and
  re-sent or thermal protection is silently dropped.
- **Current-spike homing** on `RotationalMechanism`/`LinearMechanism` — only DIO limit-switch homing
  exists today, and none of the three mechanisms that need homing has a switch.
- **Torque-current velocity requests** on `CatalystMotor` + `TorqueCurrentConfigs` — without these
  the shooter cannot be ported at all (see PORT_SPEC gap 1).

---

## 2. Team 581 defects — ported verbatim, fix deliberately

- **`Swerve.applyCurrentLimits` ternary precedence bug** (`Swerve.java:665-674`): on the comp bot the
  `supplyCurrentLimit` argument is discarded. Their entire swerve power column (20–70 A) has never
  taken effect and is therefore **unvalidated**. Applying it correctly will change drive behavior.
- **`CompTunerConstants` module positions are half the practice bot's** (5.5 / 5.875 in vs 11 /
  11.75 in). An 11 × 11.75 in wheelbase is not physically plausible — almost certainly a Tuner X
  regeneration error. **This port uses the practice values.** 5805 must re-run Tuner X regardless.
- **`SubsystemExecutionSequencer` iterates a `PriorityQueue` with for-each**, which does not iterate
  in priority order. Their documented "managers before actuators" guarantee is only partly
  delivered. Expect a real (probably beneficial) behavior delta once ordering is correct.
- **`SCORE_COMPACTION` is declared at 1.0 in but clamped to 5.0 in when commanded**, while `atGoal`
  compares against the unclamped 1.0 — so `atGoal(SCORE_COMPACTION)` can never be true. Latent;
  nothing waits on it today.
- **`Deploy.homingRequest()` has no return/else** — it always ends in `HOME_OUTWARD` regardless of
  match phase.
- **ClusterMap's deploy interlock is inverted** (`&&` where `||` was meant) — it has never fired.
- **`TrustFactor.ingestTagResult` weights by `std/total`**, so higher-std (worse) estimates are
  weighted *more*. The comment says `1 - std/total`.
- **`Shooter`'s "top left motor is the leader" comment is wrong** — topRight (CAN 26) leads.
- **`Shooter.turboMode` / `setTurboMode()` are dead** (never read). Real turbo is a current-limit
  change only.
- **`Localization.ingestTagResult` divides by zero on an empty result list** (NaN timestamp);
  harmless only by luck.
- **`TunablePid` MaxAccel tunable is seeded from `MotionMagicCruiseVelocity`.**
- **`CROSS_BUMP_TO_SHOOT_3` sets `crossBumpToShootTwo`** — harmless, identical geometry.

---

## 3. Deliberate divergences

- **Java 17, not 21.** Matches WPILib 2026's bundled JDK (17.0.16) and Catalyst's compile target.
  581's 21 is their own override.
- **Phoenix 26.3.0, not 26.1.0.** Catalyst compiles against 26.1.1; the current vendordep is 26.3.0.
  Gradle resolves to the highest, which keeps the Java API aligned with the JNI natives.
- **Practice `TunerConstants`, not comp.** See the module-position defect above.
- **Tunables are live on a real robot.** 581's `FeatureFlag` collapses to a constant off-simulation
  (`GlobalConfig.IS_DEVELOPMENT = RobotBase.isSimulation()`), so their tunables are dead on the
  field by construction. Catalyst's `TunableNumber` reads live unless disabled. `Robot` calls
  `TunableNumber.disableTuning()` at boot; re-enable deliberately, per mechanism, while tuning.
  `FeatureFlag`'s asymmetric semantics are ported verbatim; `DSOption` stays live either way.
- **No DogLog.** `CatalystLog` + `WpilogSink` instead. `WpilogSink()` mirrors to NetworkTables
  internally, so it must not be wrapped in a `CompoundSink` with a `NetworkTablesSink` — that
  double-publishes.
- **`FeatureFlag` uses NetworkTables directly** rather than `DogLog.tunable`. Same observable
  behavior.

---

## 4. Open questions for 5805

- **Phoenix Pro license?** 581's shooter is entirely torque-current FOC, which requires Pro per
  device. Without it the shooter control scheme must be redesigned and PORT_SPEC step 8 changes
  fundamentally. (Swerve is fine either way — `FusedCANcoder` degrades to `RemoteCANcoder`
  automatically.)
- **The cluster-map SnapScript is not in the repo.** ClusterMap reads a custom Limelight Python
  SnapScript via the `llpython` NT array. That script lives on 581's physical camera. Cloning the
  code will not reproduce ball detection — we need the script off their camera, or a rewrite.
- **Is our robot a true physical clone?** If yes, the CAN IDs in `Constants.java` carry over. If
  not, that file is the single edit point.
