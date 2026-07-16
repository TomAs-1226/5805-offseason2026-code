# Port Spec — team581 comp-bot -> FrcCatalyst v1.0.0

Team 5805 offseason 2026. Generated 2026-07-15 from a 25-agent analysis of
FrcCatalyst v1.0.0 (commit 6e705bf) and team581/frc-2026 (commit 5037ac42).

## Overview

Port of FRC Team 581's 2026 comp-bot (a dumper/shooter: 4-motor flywheel, current-homed hood, differential linear deploy, 3 roller stages, CTRE swerve, 4 Limelights, 3-cycle bump-crossing auto) onto FrcCatalyst v1.0.0 for Team 5805's offseason clone, package frc.robot, at C:/Users/thomas/Desktop/5805-offseason2026-code.

HEADLINE ASSESSMENT — what actually maps and what does not:

CLEAN FITS (roughly 40% of the robot):
- Intake / Conveyor / Feeder -> RollerMechanism. These are open-loop VoltageOut state->voltage tables; Catalyst's roller is exactly this shape. Only real friction is dual-motor-same-voltage-opposite-inversion (roller's follower(canId, oppose) covers it) and the Feeder's Brake neutral mode (roller has brakeMode(boolean)).
- ShooterHood -> RotationalMechanism. Degrees, single TalonFX, PositionVoltage, gearRatio 119.35, range [13,45]. Catalyst's rotational is a near-1:1 shape match; only current-spike homing is missing.
- Swerve -> SwerveSubsystem. Both wrap the same CTRE Phoenix 6 SwerveDrivetrain from Tuner X. team581's Swerve is ~95% Phoenix API + a thin FieldCentricFacingAngle snap; Catalyst's SwerveSubsystem is the same idea with more built in.
- Limelight AprilTag fusion -> VisionSubsystem + LimelightSource. Same MegaTag2-into-CTRE-Kalman architecture.
- InterpolatingDoubleTreeMap -> InterpolatingTable. Same clamp-don't-extrapolate semantics, chainable .add().
- ShootOnTheMove + AimParameterUtil -> AimingSolver + ShotCompensation + TurretMechanism.track()'s Solution consumer. Catalyst's SOTF solver is more capable than team581's (analytic bearing rate, virtual-goal fixed point) — but this robot has NO turret, so only the solver half is reusable and the turret half is dead weight.
- StateMachineSubsystem -> needs a shim, but a 130-line one. See gaps.

HARD GAPS (must be hand-written — do not paper over these):
1. FLYWHEEL TORQUE-CURRENT FOC + PER-LOOP FEEDFORWARD. This is the single highest-risk item in the entire port. team581's shooter lives or dies on VelocityTorqueCurrentFOC.withFeedForward(amps) updated every loop from feeder stator current, with a 20A/0.7s and 15A/0.1s floor after entering SCORE/FEED. Catalyst's FlywheelMechanism is VelocityVoltage/Command-based with no per-loop FF input, no TorqueCurrentConfigs, and CatalystMotor has no torque-current velocity request. Without this the shooter sags on every ball and the tuned kP=14/kS=6.4/kV=0.13 (which are AMPS-per-RPS, not volts) are meaningless. Requires new code in CatalystMotor + a FlywheelMechanism subclass or a bespoke ShooterMechanism.
2. PHOENIX 6 DifferentialMechanism DEPLOY. Two opposed TalonFX (15/30) driven through CTRE's native DifferentialMechanism with an AVERAGE axis carrying inches-of-extension and a DIFFERENCE axis pinned to 0.0 in Slot 1 to prevent racking, plus a Slot-2 kP=200 desync-recovery mode. Catalyst's DifferentialWristMechanism is the nearest relative but is ROTATIONAL (pitch/roll in degrees), sums/differences to two independent axes, has no gravity/soft-limits, hardcodes brake, has no per-request slot selection, and no MotionMagic-vs-Position-vs-Voltage mode switching per state. LinearMechanism is single-axis and cannot express the difference loop at all. Hand-write DifferentialLinearMechanism.
3. RUNTIME SUPPLY-CURRENT LIMITS (PowerManaged). VERIFIED against CatalystMotor source: supply/stator limits are written ONLY inside build() from Builder.currentLimit()/statorCurrentLimit(). There is no runtime setter. team581's entire 9-state x 7-mechanism amp budget table depends on rewriting supply limits on every state change, off-thread. Requires adding CatalystMotor.setSupplyCurrentLimit(double) (CurrentLimitsConfigs is already imported at CatalystMotor.java:5, so it's additive) + a PowerManaged interface + a single-thread ExecutorService dispatcher.
4. CLUSTER MAP. Custom Limelight Python SnapScript reading the llpython NT array, pinhole ground-plane projection, inverse-square ball-count estimation, 2s nearest-neighbour memory map with health-weighted blending, lane classification, balls-per-second scoring. Catalyst's vision package has no game-piece detection of any kind, no llpython reader, and no CameraHealth/heartbeat concept. 100% hand-written.
5. TRAILBLAZER + BumpCrossingFollower + BumpCrossingTracker. Catalyst has PathPlanner/Choreo via SwerveSubsystem; team581 uses none of it. Trailblazer's load-bearing features (sticky index-based markers, .forever() segments that never atGoal, supplier-backed dynamic waypoints, point-overrides-segment constraint resolution, resume-at-arbitrary-index) have no PathPlanner equivalent and the whole 3-cycle auto is built on them. The bump-crossing pose reset (drive a fixed 4 m/s vx through the bump while the IMU tilt profile runs flat->uphill->downhill->flat, then snap translation to a surveyed landing point) is the most valuable IP in the codebase and has zero library support anywhere.
6. CURRENT-SPIKE HOMING. Three mechanisms home by driving into a hard stop until stator current spikes (hood: -1V/10A -> seed 11deg; deploy inward: -2V/20A-both-motors -> seed 0in; deploy outward: +4V/35A-both -> seed 11.9in). Catalyst's RotationalMechanism/LinearMechanism only support DIO hard-stop/limit-switch homing. Neither of these mechanisms has a switch.
7. HUB ACTIVITY. Pure 2026 game rules (shift schedule from FMS clock + game-specific message). No library anywhere should have this. Hand-written, but trivially unit-testable and worth testing first.
8. ROBOT MANAGER. 13-state coordinator with 9-term shoot gates. Catalyst's GoalDirector/BehaviorEngine/Strategist are all structurally wrong for it (see mappings). Port as a literal state machine.

RECOMMENDED STRATEGY: use Catalyst idiomatically where the mechanism shape genuinely matches (rollers, hood, swerve, vision, tables, solver), extend Catalyst where the gap is small and generic (setSupplyCurrentLimit, current-spike homing, torque-current requests — all of these belong upstream in Catalyst anyway and Thomas owns the library), and hand-write frc/robot/lib/ for the things that are genuinely 581-specific (differential linear, Trailblazer, cluster map, bump crossing).

DEFECTS FOUND IN team581 SOURCE — decide deliberately, do not port blindly:
- Swerve.applyCurrentLimits ternary precedence bug: on COMP_BOT the supplyCurrentLimit arg is discarded. The entire swerve column of the power table (20-70A) has NEVER taken effect on the competition robot. Those numbers are UNVALIDATED. Applying them correctly in the port WILL change drive behavior.
- Comp module positions are exactly half the practice bot's (5.5/5.875 in vs 11/11.75 in). An 11x11.75in wheelbase is not physically plausible. Almost certainly a Tuner X regeneration error. Team 5805 must re-run Tuner X on their own chassis regardless, so this resolves itself — but do not copy CompTunerConstants.
- SubsystemExecutionSequencer for-each's a PriorityQueue, which does not iterate in priority order. The documented "managers before actuators" guarantee is only partially delivered today. Catalyst's scheduler will deliver it correctly -> expect a real (probably beneficial) behavior delta at bringup.
- Shooter's "// Top left motor is the leader" comment is wrong; topRight/CAN 26 is the leader.
- Shooter.turboMode field + setTurboMode() are dead (never read). Real turbo is a current-limit change only.
- SCORE_COMPACTION is declared at 1.0in but clamped to 5.0in when commanded, while atGoal compares against the unclamped 1.0 -> atGoal(SCORE_COMPACTION) can never be true. Latent (nothing waits on it).
- Deploy.homingRequest() has no return/else: it ALWAYS ends in HOME_OUTWARD regardless of match phase.
- CROSS_BUMP_TO_SHOOT_3 sets crossBumpToShootTwo (harmless, identical geometry).
- ClusterMap deploy interlock is inverted (&& where || was meant) -> the interlock has never fired.
- TrustFactor.ingestTagResult weights by std/total (higher-std = worse estimates weighted MORE); the comment says 1 - std/total. Port verbatim, flag, re-tune deliberately.
- TunablePid MaxAccel tunable seeded from MotionMagicCruiseVelocity.
- Localization.ingestTagResult divides by zero on an empty result list (NaN timestamp); harmless only by luck.

TEAM 5805 REALITY CHECK: every CAN ID, every camera extrinsic, every module offset, and both TunerConstants files are 581-hardware-specific. If 5805's offseason robot is a physical clone, IDs carry over; if not, Constants.java is the single edit point. All PID gains, all interpolation tables, and all voltages are tuned to 581's specific mechanisms and MUST be re-validated on 5805's robot — treat them as starting points, not truth. The shooter tables in particular (distance->RPM, distance->TOF) are measured field data and will be wrong for any mechanical difference.

## Mappings

| Fit | team581 | FrcCatalyst target |
|---|---|---|
| adapted | Shooter (4x TalonFX 23/24/25/26 on 581CANivore; topRight=26 is the ONLY commanded motor, other 3 are Phoenix Followers; VelocityTorqueCurrentFOC; kP=14.0/kS=6.4/kV=0.13 in AMPS; 5 states IDLE/PREPARE_SCORE/SCORE/PREPARE_FEED/FEED) | frc.lib.catalyst.mechanisms.FlywheelMechanism — one-shaft + primaryFollower shape (NOT secondMotor) |
| adapted | ShooterHood (TalonFX 22 on CANivore; PositionVoltage FOC-off; kP=300; SensorToMechanismRatio=119.35; DEGREES from horizontal; 5 states UNHOMED/HOMING/IDLE/SCORING/FEEDING) | frc.lib.catalyst.mechanisms.RotationalMechanism |
| gap | Deploy (2x TalonFX 15/30 opposed via CTRE DifferentialMechanism<TalonFX>; AVERAGE axis = inches of extension, DIFFERENCE axis pinned to 0.0; Slot0 kP=8 avg, Slot1 kP=8 diff, Slot2 kP=200 desync-fix; 12 states; 5-inch min clamp) | NO EQUIVALENT — hand-write frc.robot.lib.mechanisms.DifferentialLinearMechanism (DifferentialWristMechanism is the nearest relative but is not usable) |
| direct | Intake (TalonFX 16/17 on rio bus; opposed inversions; Coast; 75A stator / 25A supply; 4 states INTAKE=12V/EJECT=-12V/IDLE=NeutralOut/SHOOT=5V) | frc.lib.catalyst.mechanisms.RollerMechanism |
| direct | Conveyor (TalonFX 18/19 on CANivore; both Clockwise_Positive; Coast; 50A stator / 10A supply; 6 states SHOOT=10V/INITIAL_SHOT=10V/BALL_FILLING=1V/EJECT=-12V/IDLE=NeutralOut/INTAKE=2V) | frc.lib.catalyst.mechanisms.RollerMechanism |
| adapted | Feeder (TalonFX 20/21 on CANivore; both Clockwise_Positive; BRAKE; 50A stator / 10A supply; 5 states SHOOT=10V/BALL_FILLING=1V/INTAKING=-1V/EJECT=-6V/IDLE=NeutralOut) + getAverageCurrent() | frc.lib.catalyst.mechanisms.RollerMechanism + a hand-added stator-current accessor |
| adapted | Swerve (CTRE TunerSwerveDrivetrain, Pigeon2 CAN 2 yaw -90; 6 states MANUAL/WARMUP_SCORE/SCORE/WARMUP_FEED/FEED/CLIMB_ASSIST; FieldCentricFacingAngle heading snap PID 7.5/0/0 + targetRateFeedforward; slew-limited speed caps; X-swerve lock) | frc.lib.catalyst.subsystems.swerve.SwerveSubsystem |
| gap | Imu (Pigeon2 via drivetrain; heading from drivetrain POSE not raw gyro; 25-tap flat-gated pitch/roll offset auto-calibration; collisionDetected via jerk; accelerationLowEnoughToShoot) | NO EQUIVALENT — hand-write frc.robot.subsystems.imu.Imu (CatalystGyro is a thin Pigeon2 wrapper, not this) |
| gap | BumpCrossingTracker (4-state tilt FSM; directional-tilt projection; 3 independent pose-reset paths) | NO EQUIVALENT — hand-write frc.robot.lib.imu.BumpCrossingTracker |
| adapted | Localization + TrustFactor (Limelight MegaTag2 -> CTRE Kalman via addVisionMeasurement; scalar 'how lost am I' in meters) | frc.lib.catalyst.subsystems.vision.VisionSubsystem + VisionConfig + LimelightSource, plus hand-written TrustFactor |
| gap | Vision (coordinator; TAGS/HUB_TAGS/WAITING_FOR_HUB_TAGS; fans heading to 3 tag Limelights) | partially VisionSubsystem; the state machine is a gap |
| gap | ClusterMap + LaneSystem + AlignmentCostUtil (llpython SnapScript -> ground-plane projection -> inverse-square ball count -> 2s memory map -> lane/pose decisions) | NO EQUIVALENT — 100% hand-written |
| gap | Trailblazer + AutoSegment/AutoPoint + HeuristicPathTracker + PidPathFollower + BumpCrossingFollower | NO EQUIVALENT — hand-write frc/robot/lib/trailblazer/ (Catalyst's PathPlanner/Choreo/pathfindToPose are NOT substitutes) |
| gap | RobotManager (13 states; 4 parallel pipelines SCORE/FEED/FALLBACK/FORCE; 9-term shoot gate; PREPARE_X -> X handshake with continuous re-check) | NO CLEAN FIT — hand-write frc.robot.robot_manager.RobotManager on a CatalystStateMachine shim |
| gap | HopperManager (10 states; owns Deploy/Intake/Conveyor/Feeder + CANrange 27 + tower DIO 9; ball-fill logic; compaction sequence) | NO CLEAN FIT — hand-write on the same CatalystStateMachine shim |
| gap | PowerManager + PowerManagerState (9 states x 7 mechanisms of SUPPLY current limits, applied off-thread on state change) + PowerManaged interface | NO EQUIVALENT — requires a CatalystMotor LIBRARY CHANGE plus a hand-written manager |
| adapted | HealthManager (4 Limelights -> 3 booleans; isLocalizationHealthy() gates FALLBACK routing) | frc.lib.catalyst.util.HealthMonitor + HealthCheck for the ALERTING half; the interlock half is hand-written |
| gap | HubActivity (2026 hub shift schedule from FMS clock + game-specific message; TOF-lookahead gating; beast mode) | NO EQUIVALENT (correctly so — pure game rules) |
| adapted | Autos (AutoSelection chooser; LeftNormalAuto/RightNormalAuto 3-cycle; StuckOnBallRecovery) | frc.lib.catalyst.util.AutoSelector for the chooser; the routines are hand-written on Trailblazer |
| adapted | AimParameterUtil + ShootOnTheMove (5-iteration fixed-point SOTM solve; drag-adjusted TOF; goal-centric tolerance; heading feedforward) | frc.lib.catalyst.util.AimingSolver + InterpolatingTable + ShotCompensation |
| direct | InterpolatingDoubleTreeMap tables (shooter distance->RPM/TOF, hood distance->angle, feeder current->FF) | frc.lib.catalyst.util.InterpolatingTable |
| adapted | DogLog (log, forceNt, tunable, logFault/clearFault, time/timeEnd, timestamp) | frc.lib.catalyst.logging.CatalystLog + LogSink/NetworkTablesSink/WpilogSink + TunableNumber + AlertManager |
| gap | StateMachine / StateMachineSubsystem / SubsystemExecutionSequencer / SubsystemPriority / StateMachineSubsystemInputManager / Signals | WPILib CommandScheduler + CatalystMechanism (SubsystemBase) lifecycle + a hand-written CatalystStateMachine shim |
| gap | RobotKind (roboRIO serial -> comp/practice) | NO EQUIVALENT |
| adapted | DSOptions / FeatureFlags (NT-backed driver-station toggles) | partially TunableNumber; no boolean equivalent |
| adapted | VelocityDetector (latching arm-then-stall game-piece detection) | RollerMechanism stallDetection(currentAmps, timeSeconds) — different algorithm |
| direct | MechanismVisualizer (AdvantageScope 3D component poses) | CatalystLog struct overloads (+ optionally MechanismView/SimDashboard) |
| gap | CameraHealth (GOOD/OFFLINE/NO_TARGETS + combine) | NO EQUIVALENT |
| adapted | TalonFXUtil.getAbsolutePosition | CatalystMotor.getPosition() (a utility, not a mapping) |
| adapted | RumbleController | CatalystMechanism.bindRumble(RumbleEvents, Trigger, Pattern, Channel) |

### Detail

#### [adapted] Shooter (4x TalonFX 23/24/25/26 on 581CANivore; topRight=26 is the ONLY commanded motor, other 3 are Phoenix Followers; VelocityTorqueCurrentFOC; kP=14.0/kS=6.4/kV=0.13 in AMPS; 5 states IDLE/PREPARE_SCORE/SCORE/PREPARE_FEED/FEED)
**Target:** frc.lib.catalyst.mechanisms.FlywheelMechanism — one-shaft + primaryFollower shape (NOT secondMotor)

**Approach:** FlywheelMechanism.Config.builder().name("Shooter").canBus("581CANivore").motor(26).primaryInverted(false).primaryFollower(25,true).primaryFollower(23,true).primaryFollower(24,false).motorType(MotorType.KRAKEN_X60).gearRatio(1.0).currentLimit(25).statorCurrentLimit(150).velocityTolerance(50.0/60.0).pid(14.0,0,0).feedforward(6.4,0.13).build().

CRITICAL: use primaryFollower, NOT secondMotor. Physically there are top and bottom wheel pairs, but bottom motors are Phoenix Followers of topRight, so there is exactly ONE closed loop and ONE setpoint. secondMotor() would wrongly create a second velocity loop with its own PID.

Follower oppose maps 1:1 to MotorAlignmentValue: topLeft(25)=Opposed->oppose=true, bottomLeft(23)=Opposed->true, bottomRight(24)=Aligned->false.

UNIT CHANGE AT EVERY BOUNDARY: Catalyst is RPS, team581 is RPM. Keep the tables in RPM (they're measured field data — do not rescale them) and divide by 60 at the mechanism call. velocityTolerance(50.0/60.0)=0.833 rps.

Subclass FlywheelMechanism (or hand-write ShooterMechanism) to add: (a) the torque-current FOC request + per-loop setFeedForward(amps), (b) per-state tolerance switching 50/300/500 RPM (Catalyst has one config-level velocityTolerance), (c) a Debouncer(1.0/15.0, kFalling) wrapping atSpeed() for atGoalDebounced(), (d) IDLE at 750 RPM with FF forced to 0.0.

Call TunableNumber.disableTuning() in robotInit or FlywheelMechanism's internal TunableGains.checkAndApply() will overwrite kP=14/kS=6.4/kV=0.13 from NT every loop.

DELETE: turboMode field + setTurboMode (dead), TURBO_MODE_FF_CURRENT, GP_DETECT_CURRENT_THRESHOLD, TEST_VOLTAGE, MotionMagicConfigs, and the 6 collected-but-unused voltage/torque-current StatusSignals (drop their registrations to reclaim CAN bandwidth).

**Risks:** HIGHEST-RISK ITEM IN THE PORT. Catalyst's spinUp/track are Command factories with no per-loop FF hook, and every run-style factory has a finallyDo that stops the motor and zeroes the setpoint. Consequences from the API gotchas: atSpeed() returns FALSE whenever setpoint==0, and since every command zeroes the setpoint on end, atSpeed() is false whenever no spin command is scheduled. spinUpAndWait() is spinUp().until(atSpeed) and its finallyDo KILLS the flywheel the instant it reaches speed — never use it. The gains are in torque-current units (A/rps, A, A/rps) and are NOT transferable to a voltage loop; feeding kP=14 to VelocityVoltage would be violent and wrong. TorqueCurrentConfigs peak +/-200A must be applied or the FF is clamped. If torque-current cannot be added to CatalystMotor, the shooter must be hand-written against raw TalonFX and the FlywheelMechanism mapping is abandoned.

#### [adapted] ShooterHood (TalonFX 22 on CANivore; PositionVoltage FOC-off; kP=300; SensorToMechanismRatio=119.35; DEGREES from horizontal; 5 states UNHOMED/HOMING/IDLE/SCORING/FEEDING)
**Target:** frc.lib.catalyst.mechanisms.RotationalMechanism

**Approach:** RotationalMechanism.Config.builder().name("ShooterHood").motor(22).canBus("581CANivore").inverted(true /*Clockwise_Positive*/).brakeMode(false /*Coast*/).gearRatio(1.0/((8.0/62.0)*(10.0/154.0)) /*=119.35, keep the stage arithmetic visible*/).range(13,45).currentLimit(40).statorCurrentLimit(40).pid(300,0,0).useCosineGravity(false).gravityGain(0).tolerance(3.0).position("IDLE",13).build().

RotationalMechanism's own javadoc names hoods as a target. range(13,45) replaces the hand-written clamp() AND pushes soft limits at deg/360 rotations. gearRatio maps directly (Catalyst's ratio is motor-rot-per-mechanism-rot, same as SensorToMechanismRatio).

SCORING/FEEDING -> RotationalMechanism.track(DoubleSupplier) — its javadoc literally calls out "a hood whose angle is interpolated from the live distance to the goal". Feed it () -> DISTANCE_TO_SCORE.get(scoringParams.distance()).

FEEDING's looser 5deg tolerance: use the explicit-tolerance overload atAngle(deg, 5.0) rather than the config tolerance (Catalyst's RotationalMechanism.atSetpoint REQUIRES an argument — there is no no-arg overload).

DO NOT use motionMagic() or goToProfiled(). team581 runs raw PositionVoltage with no profile; the +/-10V peak clamp is doing the job Motion Magic would. Keeping kP=300 while adding a profile, or dropping the voltage clamp, makes the hood violent. Verify the port can express PeakForward/ReverseVoltage=+/-10 — if CatalystMotor.voltageCompensation(10.0) is the peak clamp (per the API note it sets Voltage.PeakForwardVoltage/PeakReverseVoltage, despite the misleading name), that is exactly the right knob.

gravityGain(0) + useCosineGravity(false) reproduces team581's no-kG design.

**Risks:** Catalyst's RotationalMechanism defaults to Motion Magic + Arm_Cosine gravity; both must be explicitly disabled. UNHOMED/HOMING has no Catalyst equivalent (see gaps — current-spike homing). ANGLE CONVENTION TRAP: limits are written as 11+offset (ANGLE_FROM_HORIZONTAL=11) but the interpolation tables contain bare numbers (12.5..33.0 scoring, 35.0..40.0 feeding) that do NOT get 11 added — 12.5 clamps up to 13, 40.0 lands inside range. Both tables carry '// TODO: Update interpolating map numbers later'. Preserve the numbers verbatim; do NOT 'fix' by adding 11. RotationalMechanism has no public hasBeenZeroed() getter (LinearMechanism does) — the UNHOMED interlock needs a hand-tracked flag. Homing voltage/threshold carry '// TODO: Update Homing numbers' — unfinalized.

#### [gap] Deploy (2x TalonFX 15/30 opposed via CTRE DifferentialMechanism<TalonFX>; AVERAGE axis = inches of extension, DIFFERENCE axis pinned to 0.0; Slot0 kP=8 avg, Slot1 kP=8 diff, Slot2 kP=200 desync-fix; 12 states; 5-inch min clamp)
**Target:** NO EQUIVALENT — hand-write frc.robot.lib.mechanisms.DifferentialLinearMechanism (DifferentialWristMechanism is the nearest relative but is not usable)

**Approach:** Hand-write, modelled on DifferentialWristMechanism's internals (which DO wrap CTRE's native differential control: left master running DifferentialMotionMagicVoltage + right as DifferentialFollower, Slot0=average, Slot1=difference). Reuse that structure, change units to INCHES and pin the difference axis to 0.0 instead of exposing it as roll.

Required API surface the wrapper must expose that Catalyst cannot:
- DifferentialMechanism<TalonFX> constructed with DifferentialMotorConstants: leaderId 15, followerId 30, MotorAlignmentValue.Opposed, withFollowerUsesCommonLeaderConfigs(true), canBus 581CANivore.
- setControl(averageRequest, differenceRequest) — TWO requests every call; difference is ALWAYS PositionTorqueCurrentFOC(0.0).withSlot(1).
- Per-request slot selection: average axis uses Slot 0 normally, Slot 2 (kP=200) in FIX_DIFFERENTIAL_DESYNC.
- Mixed control modes per state: PositionTorqueCurrentFOC (most), MotionMagicTorqueCurrentFOC (SCORE_COMPACTION + SCORE_COMPACTION_WAITING only), VoltageOut (homing), NeutralOut (UNHOMED).
- setPosition(seed) on the differential mechanism.
- getAveragePosition() with the sim fallback (firmware's DifferentialAveragePosition is unreliable in sim -> average the two motor positions manually).

SensorToMechanismRatio = (40.0/8.0)*(1/(PI*(2*0.5))) = 5.0/PI = 1.591549, identical on both motors, so positions read directly in INCHES.

PRESERVE VERBATIM: the 5-inch MIN_LENGTH clamp AND its STOW carve-out (commit 1bedf069 deliberately exempts STOW so the tunable can go below 5 at the bench); the asymmetric TorqueCurrentConfigs +100A forward / -35A reverse (a second safety layer limiting inward crush); both-motors-AND current homing (one side spiking alone means racking, not a hard stop); atGoal checking BOTH motor positions independently within 0.25in (a desynced mechanism must never report atGoal); the UNHOMED/HOME_INWARD/HOME_OUTWARD request-rejection guard on every non-homing request method.

**Risks:** Cannot be approximated with a plain follower or two independent position loops — the entire point of the difference axis (plus the Slot-2 kP=200 recovery, the both-motors atGoal, the both-motors homing) is that the sides are rigidly coupled and racking is the failure mode this design exists to prevent. LinearMechanism is single-axis and structurally cannot express it. DifferentialWristMechanism is rotational, has no follower/slot-selection/mode-switching, hardcodes brake and DCMotor.getKrakenX60(1) in sim, and its sysId throws UnsupportedOperationException. Check whether DifferentialWristMechanism's CTRE plumbing can be generalized before writing from scratch — the wiring is likely 80% reusable. Also note HOMING_END_POSITION_INWARD=0 seeds BELOW the 5in clamp floor, and HOMING_END_POSITION_OUTWARD=11.9 is 0.1in ABOVE MAX_LENGTH — both deliberate, both must survive.

#### [direct] Intake (TalonFX 16/17 on rio bus; opposed inversions; Coast; 75A stator / 25A supply; 4 states INTAKE=12V/EJECT=-12V/IDLE=NeutralOut/SHOOT=5V)
**Target:** frc.lib.catalyst.mechanisms.RollerMechanism

**Approach:** RollerMechanism.Config.builder().name("Intake").motor(16).follower(17,true).canBus("" /*rio*/).inverted(false /*CounterClockwise_Positive*/).brakeMode(false /*Coast*/).currentLimit(25).statorCurrentLimit(75).intakeSpeed(1.0).ejectSpeed(-1.0).build().

follower(17, true) reproduces the opposed inversion (left=CounterClockwise_Positive, right=Clockwise_Positive) — Catalyst's oppose flag maps to MotorAlignmentValue.Opposed. NOTE team581 does NOT use a follower here (both motors get the same VoltageOut independently), but the electrical result is identical and Catalyst's follower is cleaner.

States map to Catalyst command factories: INTAKE -> runAtVoltage(12.0), EJECT -> runAtVoltage(-12.0), SHOOT -> runAtVoltage(5.0), IDLE -> stopCommand(). Do NOT use intake()/intakeWithRamp() — those are .until(hasPiece) and with no beamBreak/stallDetection configured hasPiece stays false forever, so intake() would run forever with no detection.

DO NOT configure beamBreak or stallDetection on the Intake — team581 has no intake sensor; piece detection is HopperManager's CANrange + tower sensor, which live outside the roller.

PRESERVE: hasBeenIntaking() = state==INTAKE && timeout(3.0) (the CANrange-less fallback for 'hopper probably has fuel'). Any transition away from and back to INTAKE restarts the 3s clock. Not expressible in Catalyst's roller — track it in the wrapper.

PRESERVE: stopShootingRequest() only IDLEs if currently in SHOOT (guards against a stale call yanking the intake out of INTAKE/EJECT).

BUG TO DECIDE ON: Intake.afterTransition uses newState.voltage (STATIC field) while Conveyor and Feeder use newState.getVoltage() (LIVE NT tunable) — so intake voltages are silently NOT tunable despite publishing a tunable. Fix or preserve deliberately.

**Risks:** IDLE must be a true NeutralOut (coast), not runAtVoltage(0). Catalyst's stopCommand() is runOnce -> instantly finished; do NOT setDefaultCommand(stopCommand()) (WPILib rejects default commands that end). Verify RollerMechanism's stop() emits NeutralOut and not DutyCycleOut(0). Roller sim hardcodes Kraken X60 direct-drive MOI 0.0008 ratio 1.0 — not configurable, fine here.

#### [direct] Conveyor (TalonFX 18/19 on CANivore; both Clockwise_Positive; Coast; 50A stator / 10A supply; 6 states SHOOT=10V/INITIAL_SHOT=10V/BALL_FILLING=1V/EJECT=-12V/IDLE=NeutralOut/INTAKE=2V)
**Target:** frc.lib.catalyst.mechanisms.RollerMechanism

**Approach:** RollerMechanism.Config.builder().name("Conveyor").motor(18).follower(19,false /*same direction*/).canBus("581CANivore").inverted(true /*Clockwise_Positive*/).brakeMode(false).currentLimit(10).statorCurrentLimit(50).build().

follower(19,false) — top/bottom run the SAME direction (both Clockwise_Positive), unlike the intake.

All six states -> runAtVoltage(v). KEEP INITIAL_SHOT AS A SEPARATE STATE even though it is 10V, identical to SHOOT today — commit 95b0c9aa created it specifically so the first shot can be tuned independently. Collapsing them loses that affordance.

INTAKE=2V is marked '// ;TBD' — never finalized. Flag to the team.

**Risks:** Conveyor logs nothing and its supply-current StatusSignals are registered and refreshed but never read (dead after commit eddf620b). Drop those registrations. Same NeutralOut-vs-0V concern as Intake.

#### [adapted] Feeder (TalonFX 20/21 on CANivore; both Clockwise_Positive; BRAKE; 50A stator / 10A supply; 5 states SHOOT=10V/BALL_FILLING=1V/INTAKING=-1V/EJECT=-6V/IDLE=NeutralOut) + getAverageCurrent()
**Target:** frc.lib.catalyst.mechanisms.RollerMechanism + a hand-added stator-current accessor

**Approach:** RollerMechanism.Config.builder().name("Feeder").motor(20).follower(21,false).canBus("581CANivore").inverted(true).brakeMode(TRUE /*the only roller in brake — holds fuel at IDLE instead of letting it roll back*/).currentLimit(10).statorCurrentLimit(50).build().

States -> runAtVoltage. NOTE INTAKING = -1V (NEGATIVE): the feeder runs BACKWARD while intaking, actively holding fuel below the tower sensor so it doesn't prematurely reach the shooter. EJECT = -6V, not -12 like intake/conveyor.

LOAD-BEARING: getAverageCurrent() = MathHelpers.average(topStator, bottomStator) is the SOLE input to the shooter's feed-forward table. RollerMechanism.getCurrent() returns the PRIMARY motor's stator amps only — it does NOT average with followers. CatalystMotor has getFollowerStatorCurrents() (returns an array ordered by configuration order), so implement: (motor.getStatorCurrent() + motor.getFollowerStatorCurrents()[0]) / 2.0 via roller.getMotor(). Verify the follower array is non-empty (getFollowerTalonFX() returns NULL with no followers; the array form returns empty).

Wire it in the manager each loop: shooter.updateHopperState(feeder.getAverageCurrent(), hopper.isFull()).

**Risks:** If feeder stator sensing is dropped, the shooter loses its load compensation entirely and sags on every ball — the 20A/15A FF floors become meaningless. brakeMode(true) is deliberate and must not be defaulted away. Do NOT confuse RollerMechanism.getSpeed() (appliedVoltage/12.0, a fraction) with actual velocity.

#### [adapted] Swerve (CTRE TunerSwerveDrivetrain, Pigeon2 CAN 2 yaw -90; 6 states MANUAL/WARMUP_SCORE/SCORE/WARMUP_FEED/FEED/CLIMB_ASSIST; FieldCentricFacingAngle heading snap PID 7.5/0/0 + targetRateFeedforward; slew-limited speed caps; X-swerve lock)
**Target:** frc.lib.catalyst.subsystems.swerve.SwerveSubsystem

**Approach:** new SwerveSubsystem(TunerConstants.createDrivetrain(), TunerConstants.kSpeedAt12Volts.in(MetersPerSecond), null /*NO PathPlannerConfig — Trailblazer replaces AutoBuilder*/).

Both wrap the same raw com.ctre.phoenix6.swerve.SwerveDrivetrain, so Tuner X output passes with no cast. team581's Swerve is ~95% Phoenix API surface + a thin snap layer; Catalyst's SwerveSubsystem already reimplements the operator-perspective logic in periodic() (Red -> Rotation2d.k180deg) so do NOT also register the generated CommandSwerveDrivetrain as a second subsystem.

MAPS CLEANLY:
- drive.setHeadingPIDGains(7.5, 0, 0) — Catalyst's shared headingPID defaults to exactly 5.0/0/0; set 7.5 to match team581. NOTE this is ONE shared instance backing headingLockDrive/driveWithHeading/pointAtTarget/autoAlignDrive/driveToPose/advancedDrive.
- MANUAL teleop -> advancedDrive(x, y, rot, 0.07) — the ONLY factory honoring slew + snap + skew + speedMultiplier.
- drive.enableSlewRateLimiting(...) and drive.setSpeedMultiplier(...) for the speed caps.
- addVisionMeasurement passthrough for Localization.

MUST BE HAND-WRITTEN ON TOP:
- The SwerveState machine itself (6 states with per-state speed caps and snap targets).
- SCORE/FEED heading snap with targetRateFeedforward (Catalyst's driveWithHeading has no rate-FF param) -> reach through getDrivetrain() to build a FieldCentricFacingAngle with .withTargetRateFeedforward(), or extend SwerveSubsystem.
- withFieldRelativeTargetDirection's red-alliance adapter (+getOperatorForwardDirection() when the request is OperatorPerspective) — HIGHEST-RISK LINE IN THE AREA; wrong = robot aims 180deg off on red only.
- atGoal(lookaheadTime) — the predictive 'will I be aimed by the time the ball leaves' check. Catalyst has nothing like it.
- X-swerve hold: Catalyst's xBrake() is runOnce and ends after one loop, so the default command instantly resumes and un-brakes. Use drive.run(drive::setBrake) instead.
- driverWantsSotm / driverStillDecidingSotm (0.3s intent window).
- isMovingBeyondSafeSpeed() against the slew-limited cap.
- The asymmetric SlewRateLimiter(100.0, -10.0, 4.75) — caps drop slowly (10 m/s^2, ~0.33s from 4.75 to 1.5) entering SCORE so the driver isn't jolted, but restore instantly.

DO NOT PORT: CompTunerConstants/PracticeTunerConstants — 5805 must run Tuner X on their own chassis. (581's comp module positions are exactly half the practice bot's and are almost certainly a regeneration error.)

**Risks:** Catalyst's maxAngularRate is DERIVED (maxSpeedMPS / moduleLocations[0].getNorm()) with no setter — team581 uses an explicit 4.0 rot/s. Catalyst's PathPlanner output is open-loop (feedforwards discarded, OpenLoopVoltage request) which is irrelevant here since we're not using AutoBuilder, but note both Catalyst drive requests are OpenLoopVoltage while team581 uses DriveRequestType.Velocity (closed loop) for snaps and auto — a real behavioral difference. Catalyst's idle() override is runOnce and breaks the WPILib contract. Catalyst's heading lock engages on ANY exactly-zero rot input with no dwell. Skew correction hardcodes dt=0.02.

#### [gap] Imu (Pigeon2 via drivetrain; heading from drivetrain POSE not raw gyro; 25-tap flat-gated pitch/roll offset auto-calibration; collisionDetected via jerk; accelerationLowEnoughToShoot)
**Target:** NO EQUIVALENT — hand-write frc.robot.subsystems.imu.Imu (CatalystGyro is a thin Pigeon2 wrapper, not this)

**Approach:** Hand-write. CatalystGyro exists (getYaw/getPitch/getRoll/getYawRate/getHeading, all degrees) and could back the raw signal reads, BUT: (a) CatalystGyro's constructor applies a DEFAULT unmodified Pigeon2Configuration, WIPING the yaw -90 mount pose — you must reconfigure via getPigeon() after construction, or skip CatalystGyro and use the drivetrain's Pigeon2 directly (which is what team581 does: drivetrain.getPigeon2()); (b) heading must come from drive.getPose().getRotation(), not the gyro, so vision corrections propagate into everything reading getRobotHeading(); (c) none of the filtering/calibration exists in Catalyst.

PORT VERBATIM (genuinely hard-won):
- 25-tap moving-average pitch/roll offset, updated ONLY while isFlatDebounced (Debouncer(0.5, kRising) on |pitch|<5 && |roll|<5, with pitch wrapped [-90,90] and roll wrapped [-180,180]). The gate is the whole point: during/after a bump the IMU is noisy, so freeze the offset and slowly reabsorb. Note the deliberate one-loop lag (isFlat computed from the PREVIOUS loop's offsets, then offsets update).
- pigeonGForce = jerk/9.81 — a MISNOMER (it's jerk/g, units 1/s, not g-force). The 0.8 threshold is tuned against that exact quantity. Port the formula literally; do not 'fix' the naming into a real g-force.
- accelerationLowEnoughToShoot() = hypot(10-tap-filtered accelX, accelY) < 0.35.
- dt = lastUpdateTime==0 ? 0.02 : now-last; jerk=0 if dt==0.

Resolve the setDriveStateSupplier() circular-dependency workaround properly rather than porting it.

**Risks:** CatalystGyro's constructor RESETS mount pose — the Pigeon2 yaw -90 config would be silently wiped, rotating the entire robot's frame 90 degrees. Simplest safe path: don't use CatalystGyro at all here; the Pigeon2 already belongs to the CTRE drivetrain.

#### [gap] BumpCrossingTracker (4-state tilt FSM; directional-tilt projection; 3 independent pose-reset paths)
**Target:** NO EQUIVALENT — hand-write frc.robot.lib.imu.BumpCrossingTracker

**Approach:** Port near-verbatim; it is pure logic over three DoubleSuppliers + one Consumer<Translation2d>, with zero framework coupling. Easiest and highest-value piece to move.

calculateDirectionalTilt is static and PURE — unit-test it first: build Rotation3d(toRadians(roll), toRadians(pitch), toRadians(heading)); rotate body-up (0,0,1) by it; rotate by Rotation3d(0,0,-crossingDirection); return toDegrees(asin(result.getX())). Positive = tilted up toward the crossing direction. This projection is what makes detection heading-agnostic — the robot can approach the bump at any angle.

PRESERVE ALL THREE RESET PATHS (design intent: 'always resolve, never hang armed'), each with its distinct DogLog/CatalystLog timestamp so a log tells you which fired:
1. NORMAL — beforeTransition(CROSSING_DOWNHILL -> FLAT_NOT_CROSSING).
2. FALLBACK — from CROSSING_UPHILL only, when isFlatFallbackDebounced (0.75s). Catches 'we never saw the downhill' (crossed too fast / shallow bump).
3. STUCK TIMEOUT — any active state, timeout(2.5s) per state (re-arms on every transition).
All three reset to the same landingPoint. Losing any one lets the tracker wedge, permanently holding vx at 4 m/s and permanently blocking the SHOOT transition.

Only the TRANSLATION is reset (landingPoint.getTranslation()) — heading is never touched (the gyro is trustworthy across the bump; the wheels are not).

ADD A GUARD: landingPoint defaults to Point(Pose2d.kZero, Pose2d.kZero) — if a timeout somehow fired before any bumpCrossRequest, the pose would reset to the ORIGIN. Guarded today only because FLAT_NOT_CROSSING never times out.

Note the double-reset hazard: the stuck/fallback paths call the consumer directly AND return FLAT_NOT_CROSSING; if that came from CROSSING_DOWNHILL, beforeTransition fires the consumer too. Idempotent (same translation), but keep it so.

**Risks:** None from Catalyst — it has no opinion here. Risk is purely fidelity: the thresholds (flat 5.0, uphill +5.0, downhill -5.0, with a deliberate 5deg deadband) and debounces (0.1s normal, 0.75s fallback, 2.5s stuck) are tuned to 581's bump and chassis and must be re-validated on 5805's field element.

#### [adapted] Localization + TrustFactor (Limelight MegaTag2 -> CTRE Kalman via addVisionMeasurement; scalar 'how lost am I' in meters)
**Target:** frc.lib.catalyst.subsystems.vision.VisionSubsystem + VisionConfig + LimelightSource, plus hand-written TrustFactor

**Approach:** VisionConfig.builder().driveSubsystem(drive).addLimelight("limelight-shooter", SHOOTER_TRANSFORM).addLimelight("limelight-left", LEFT_TRANSFORM).addLimelight("limelight-right", RIGHT_TRANSFORM).rejectDuringSpin(Math.toRadians(100.0) /*=1.745 rad/s — team581's threshold is 100 DEG/s; Catalyst takes RAD/s. DO NOT paste 100.0*/).maxHeadingDivergence(45.0 /*degrees*/).build().

Both use the same architecture: each camera's estimate fed independently and unfused into a Kalman estimator with per-camera std devs. No manual averaging in either. Catalyst's VisionSubsystem.periodic() does the fusion itself and preserves the load-bearing call order (read drive pose once -> setRobotOrientation on every camera -> getEstimatedPose), which is exactly what MegaTag2 requires.

Camera transforms: convert CameraConfigs (forward, right, up, pitch, yaw, roll in DEGREES) -> new Transform3d(new Translation3d(forward, right, up), new Rotation3d(toRadians(roll), toRadians(pitch), toRadians(yaw))).

MUST OVERRIDE / EXTEND:
- STD-DEV CURVES. Catalyst hardcodes xyStd = baseXYStdDev*(1 + d^2*scaling) then divides by tagCount. team581 uses 0.01*d^0.8 with NO tag-count division and a flat thetaDev=999.0. Different curve SHAPE (0.8 power vs quadratic) — you cannot approximate one with the other's base/scaling knobs. Add a std-dev strategy hook or subclass VisionSubsystem.
- FIDUCIAL FILTERING. Catalyst's LimelightSource has no SetFiducialIDFiltersOverride, no pipeline switching, no throttle, no IMU-mode. The TAGS/HUB_TAGS/WAITING_FOR_HUB_TAGS state machine (with its 0.5s falling debouncer and the hubTagsRequest() re-entry guard) is essential behavior with zero Catalyst support.
- AMBIGUITY. Catalyst's LimelightSource HARDCODES ambiguity=0.0, so maxAmbiguity and ambiguity std-dev scaling never fire for a Limelight. team581's 0.7 single-tag ambiguity filter cannot work until LimelightSource reads rawFiducials ambiguity.
- MT1/MT2 HYBRID + duplicate-frame rejection (separate previousTimestamp per source) — no Catalyst equivalent.
- CAMERA HEALTH. Catalyst has no heartbeat/OFFLINE concept anywhere in the vision package (its maxLatency is per-measurement rejection, not liveness). Add 3-state health + 3s heartbeat staleness + the RobotBase.isReal() guard.

TrustFactor: port wholesale (~110 lines, no deps beyond a TagResult shape). It NEVER touches the pose — it only gates shooting.

**Risks:** CHICKEN-AND-EGG: Catalyst's maxAcceptableDistance defaults to 5.0m and rejects any vision pose >5m from the CURRENT estimate. If the robot boots with a wrong pose, every measurement is TooFar forever and vision can never recover it — nothing in the package calls resetPose. team581 has no such filter; leave it disabled/generous or you will reject measurements 581 accepted. Catalyst's addVisionMeasurement is a bare passthrough — verify the Utils.fpgaToCurrentTime() conversion happens somewhere (feeding raw FPGA timestamps to a CTRE drivetrain is a classic silent-drift bug). team581 also clamps with min(now-latency, resultTimestamp-latency) to guard against a camera reporting a FUTURE timestamp. TrustFactor's weighting is inverted vs its own comment (weights worse estimates MORE) — port verbatim, flag, re-tune deliberately.

#### [gap] Vision (coordinator; TAGS/HUB_TAGS/WAITING_FOR_HUB_TAGS; fans heading to 3 tag Limelights)
**Target:** partially VisionSubsystem; the state machine is a gap

**Approach:** Catalyst's VisionSubsystem handles the setRobotOrientation fan-out and fusion. The fiducial-filter state machine must be hand-written on top, with LimelightSource extended to expose setFiducialFilter(int[]), setPipeline(int), setThrottle(int), setIMUMode(int), getRawFiducials().

PRESERVE: the hubTagsRequest() re-entry guard (no-op if already WAITING_FOR_HUB_TAGS or HUB_TAGS) — RobotManager calls hubTagsRequest() on every afterTransition into IDLE/PREPARE_SCORE/SCORE/WARMUP_SCORE, and without the guard you'd thrash the fiducial filter every re-entry. Preserve the 0.5s FALLING debounce on hub-tag visibility (rises instantly, must be lost for 0.5s to drop) and the WAITING->HUB_TAGS logic (only narrow the filter once a hub tag is CONFIRMED using the full tag set).

Alliance-conditional hub tags: RED {2,3,4,5,8,9,10,11}, BLUE {18,19,20,21,24,25,26,27}, re-evaluated every loop so a mid-session alliance change is picked up.

Ground Limelight: do NOT register it as a Catalyst vision camera — it must never feed pose. Own it in ClusterMap as a bare NT wrapper.

**Risks:** Camera pose upload: Catalyst's LimelightSource pushes camerapose_robotspace_set unconditionally in its constructor; team581 only uploads while DISABLED and only when the camera is online, latching once. Accept the difference or add a gated re-push.

#### [gap] ClusterMap + LaneSystem + AlignmentCostUtil (llpython SnapScript -> ground-plane projection -> inverse-square ball count -> 2s memory map -> lane/pose decisions)
**Target:** NO EQUIVALENT — 100% hand-written

**Approach:** Catalyst's vision package has no game-piece detection, no llpython reader, no pinhole projection helper. Write frc/robot/subsystems/cluster_map/ from scratch.

NOT a CatalystMechanism (commands no actuators). Implement as a plain periodic subsystem publishing Optional<Pose2d> + Lane; consumers read it.

Must port: GamePieceDetectionCalculator (pinhole ground-plane projection, ~30 lines, self-contained), the llpython array read (length>=5, index[2]=rawArea, index[4]=score), latency compensation (now - (captureLatency+pipelineLatency)/1000), the inverse-square ball estimate with REFERENCE_BALL_AREA_AT_1M, the 2s nearest-neighbour map with health-capped blending, LaneSystem (alliance-normalized to RED via pathflip), and the two decisions (best lane by summed count excluding NONE/TRENCH; best pose by immediateScore with the ballsPerSecond>=10 and +/-45deg front-cone gates).

DROP the 1000-tick JIT warmup harness (~40% of the file) unless 5805 reproduces the same midline HotSpot lag spike on their RIO. Dropping it collapses getRawClusterPoses() to sim-branch + real-branch.

DROP AlignmentCostUtil (dumper-bot only, unreferenced in comp-bot) and getClusterShiftedPoint (defined in all 4 autos, called by none).

Drop the ReusableOptional/VisionClusterData zero-alloc classes; use Optional<record>.

**Risks:** Requires the custom Limelight Python SnapScript on pipeline 2 — that is a Limelight-side artifact NOT in the Java repo. 5805 must obtain/rewrite it or ClusterMap produces nothing. Two bugs to decide on: (a) safeToTrack() uses SIGNED comparisons (vx<4.0 && vy<4.0 && omega<toRadians(150)) — reverse/CW motion of any magnitude passes; 'fixing' it to abs() makes tracking stricter than what was competed. (b) The deploy interlock is inverted (&& where || was meant) so it has never fired — porting as-written silently keeps it disabled. Lanes 2-4 are unreachable at numLanes=2. bestLane initializes to LANE_0 not NONE.

#### [gap] Trailblazer + AutoSegment/AutoPoint + HeuristicPathTracker + PidPathFollower + BumpCrossingFollower
**Target:** NO EQUIVALENT — hand-write frc/robot/lib/trailblazer/ (Catalyst's PathPlanner/Choreo/pathfindToPose are NOT substitutes)

**Approach:** Port Trailblazer wholesale. Catalyst's SwerveSubsystem offers followPath/pathfindToPose/followChoreoPath via PathPlanner AutoBuilder — team581 uses NONE of it, and the entire 3-cycle auto depends on five Trailblazer capabilities PathPlanner cannot express:
1. STICKY INDEX-BASED MARKERS. AutoSegment precomputes a cumulative marker set per point index; passedMarker() is true forever once the tracker's index reaches a marked point. Every state transition in the normal auto is marker-driven. PathPlanner event markers are one-shot triggers, not sticky queryable state.
2. .forever() SEGMENTS that ALWAYS return atGoal()==false. The crossBumpToShoot* segments are exited purely by marker + bump-tracker state, never by arrival.
3. SUPPLIER-BACKED DYNAMIC WAYPOINTS re-evaluated every loop — this is how collision-adjusted intake points work (getCollisionPoint shifts 3 waypoints +0.13m in red-X after a collision).
4. POINT-OVERRIDES-SEGMENT constraint resolution. The trench crawl uses a 0.5 rad/s point cap under a 25.13 rad/s segment cap — a 50x tightening.
5. RESUME-AT-ARBITRARY-INDEX (setActiveSegment(segment, index)) — the whole stuck-on-ball recovery.

Wire exactly as team581 does: new Trailblazer(new HeuristicPathTracker(new PoseErrorTolerance(0.5, 10)), new BumpCrossingFollower(new PidPathFollower(new PIDController(3.5,0,0), new PIDController(7.5,0,0)), imu.bumpCrossingTracker)).

BumpCrossingFollower is a ~60-line decorator: pass-through in FLAT_NOT_CROSSING; otherwise force vx to +/-4 m/s (sign by alliance) while PRESERVING vy and omega from the wrapped follower so the robot stays centered in the bump lane and holds heading.

UNIT TRAP: point-level angular constraints in defaultIntakeSecondCycle/intakeThirdCycle are RAW radians (4.0, 3.0 / 2.0, 1.0 / 0.5, 0.5) while segment-level use Units.rotationsToRadians(4.0)=25.13. Mixed units in the same file — do not 'normalize'.

Point (red/blue pair, blue = red rotated 180deg about field center via FieldUtil.pathflip) must be ported. A MIRROR-based flip breaks every path.

**Risks:** Largest single hand-written subsystem in the port (~8 small classes + the follower/tracker). Catalyst's PathCorrection mutates PathPlanner GLOBAL static state and is irrelevant here. Note Catalyst's DynamicAutoBuilder.mirrorForRed uses MIRRORED symmetry while AllianceFlipUtil defaults to ROTATIONAL — team581 is ROTATIONAL; use AllianceFlipUtil.apply() semantics or port pathflip directly. Catalyst's AllianceFlipUtil.apply() is a NO-OP until the DS connects (RobotState.alliance() defaults Blue) — never snapshot into a static final.

#### [gap] RobotManager (13 states; 4 parallel pipelines SCORE/FEED/FALLBACK/FORCE; 9-term shoot gate; PREPARE_X -> X handshake with continuous re-check)
**Target:** NO CLEAN FIT — hand-write frc.robot.robot_manager.RobotManager on a CatalystStateMachine shim

**Approach:** Explicitly REJECT the obvious-looking Catalyst targets:
- SuperstructureCoordinator: WRONG despite the name. Its 'states' are named maps of mechanism POSITIONS with collision-ordering rules. RobotManager's states are match-phase modes whose transitions are continuously re-evaluated sensor/field predicates (hub active, alliance zone, IMU accel, localization trust), and it must DROP OUT of SCORE mid-shot. Also SuperstructureCoordinator is DEAD CODE in Catalyst (grep finds no other file referencing it), its javadoc example doesn't compile, its default transition doesn't wait for anything (goTo is runOnce), and its rule lookup happens at command-CONSTRUCTION time so non-wildcard rules never fire in normal usage.
- BehaviorEngine: WRONG. It's a reactive SEQUENCER for autos — an ordered list of Actions with fallbacks and a bail. RobotManager is a cyclic mode machine running the whole match.
- GoalDirector/Goal: closest in spirit (Goal replaces a RobotManager state constant) but pursue() is EAGER (calls transitionTo at bind time), returns a command that never finishes, and its NT table is hardcoded to /Catalyst/Goal so two directors collide. The 9-term gate with mid-shot cancellation doesn't fit its readiness model.

PORT AS A LITERAL STATE MACHINE on a ~130-line CatalystStateMachine<S extends Enum<S>> shim reproducing team581's exact hook contract. Preserve: the boot-time synthetic transition into initialState (afterTransition fires once on first tick, beforeTransition does not); the no-self-transition rule (PowerManager's afterTransition-only design silently depends on it); getNextState BEFORE whileInState (no one-loop lag); one hop per loop.

NAME COLLISION: Catalyst already has frc.lib.catalyst.util.RobotState (a match-time/DS utility). team581's frc.robot.robot_manager.RobotState must be renamed or packaged apart; never import both in one file.

PRESERVE the 9-term SCORE gate exactly, including that !nearTrench sits OUTSIDE the CANCEL_IN_PROGRESS_SHOT toggle (trench proximity ALWAYS aborts a shot even with the flag off), and the zone guards (teleop: leaving the alliance zone flips SCORE->PREPARE_FEED; auto: just wait). Preserve smartHoodPrepareScoreRequest's interlock (hood idles when !localizationHealthy || nearTrench).

**Risks:** Catalyst has no equivalent to team581's two-phase loop (a dedicated collectInputs phase before ANY subsystem periodic, so every subsystem sees a consistent same-loop snapshot). RobotManager reads hopperManager/swerve/localization state that MUST be same-loop. If Catalyst's scheduling doesn't guarantee this, either add a two-phase scheduler or make every collectInputs re-entrant/order-independent. Also note Catalyst's WPILib CommandScheduler ordering does not obviously give managers-before-actuators.

#### [gap] HopperManager (10 states; owns Deploy/Intake/Conveyor/Feeder + CANrange 27 + tower DIO 9; ball-fill logic; compaction sequence)
**Target:** NO CLEAN FIT — hand-write on the same CatalystStateMachine shim

**Approach:** Port as a literal state machine mirroring the original — same rationale as RobotManager. The ball-fill/interlock logic is subtle, ordering-sensitive, and much easier to validate against the source as a state machine than as an Action graph.

Sensors live HERE, not in any mechanism: CANrange 27 (bus is RobotKind-dependent: rio on comp, canivore on practice) and DigitalInput DIO 9. Catalyst's mechanism IO is per-mechanism, so these stay in the manager, matching the original.

PRESERVE the load-bearing interlocks:
- shouldFillBalls(): return false if towerSensorDebounced; return false if !deploy.isFullyExtended() (THE key gate — fuel is never driven up the tower unless the deploy is fully out; port this first, it protects two states); then CANrange-healthy branch (capacity MEDIUM||HIGH) else intake.hasBeenIntaking() fallback. Note the inverted-looking !canRangeUpdateTimer.hasElapsed(3.0) — the CANrange is HEALTHY only while the timer has NOT reached 3s.
- IDLE_STOWED idles conveyor+feeder in BOTH afterTransition AND whileInState (commit 5037ac42) — a continuous latch, not an edge action. Reproduce both halves.
- SCORE/FEED 'don't yank the deploy back to INTAKE mid-compaction' guard.
- The compaction sequence: SCORE -> hold at SCORE_COMPACTION_WAITING (8.3in) for 0.7s while the shot spins up, then SCORE_COMPACTION (5.0in effective, MotionMagic) while the intake IDLES. Beast mode skips the wait entirely.
- smartIntakeBallFillRequest's third branch: conveyor FORWARD at +2V while feeder BACKWARD at -1V, holding fuel below the tower sensor while the hopper loads.
- resolveIdleState priority ladder: eject > intake > operatorStow > safeStow > IDLE_DEPLOYED. setDriverWantsIntake() clears wantsSafeStow as a side effect but NOT operatorWantsStow.
- Tower sensor: Debouncer(0.25, kFalling) — rises instantly, must be false 0.25s to clear. Biased toward 'we have fuel'.
- CANrange: LinearFilter.movingAverage(50) (~1.0s at 50Hz); <=6.0in HIGH, <=8.0in MEDIUM, else LOW (closer = fuller).

CARRY FORWARD THE NAMING TRAP: isShooting() returns TRUE when NOT in a shooting state. !isShooting() means 'done dumping'. Preserve the meaning; consider renaming.

**Risks:** Requires manager-before-actuator execution ordering or the continuous re-assert lands a loop late. Verify Catalyst provides it. The 0.7s HOPPER_COMPACTION_DELAY and all voltages are 581-mechanism-specific.

#### [gap] PowerManager + PowerManagerState (9 states x 7 mechanisms of SUPPLY current limits, applied off-thread on state change) + PowerManaged interface
**Target:** NO EQUIVALENT — requires a CatalystMotor LIBRARY CHANGE plus a hand-written manager

**Approach:** VERIFIED BLOCKER: CatalystMotor writes supply/stator limits ONLY inside build() (leader lines 112-115, followers 215-218) from Builder.currentLimit()/statorCurrentLimit() (lines 586-587). The public method list has no runtime limit setter.

Step 1 — ADD TO CatalystMotor, following the exact existing hot-reload pattern of updateSlot0 (line 400) / updateMotionMagic (line 427):
  public void setSupplyCurrentLimit(double amps) {
    CurrentLimitsConfigs c = new CurrentLimitsConfigs();
    c.SupplyCurrentLimitEnable = true;
    c.SupplyCurrentLimit = amps;
    c.StatorCurrentLimitEnable = true;
    c.StatorCurrentLimit = <stashed stator limit>;
    motor.getConfigurator().apply(c);
    // mirror to getFollowerTalonFXs()
  }
CurrentLimitsConfigs is ALREADY imported at CatalystMotor.java:5 (used only inside build()), so this is purely additive.

CRITICAL: Phoenix apply(CurrentLimitsConfigs) overwrites the WHOLE CurrentLimits group. You MUST stash builder.statorCurrentLimit in a field at build() and re-send it here — exactly as updateSlot0 stashes and re-sends gravityType. Forgetting this silently drops the stator limit to the Phoenix default and removes the motor's real thermal protection.

Step 2 — add a Catalyst PowerManaged interface (void applyCurrentLimits(double supplyCurrentLimit)) implemented by FlywheelMechanism, RollerMechanism, RotationalMechanism, the hand-written DifferentialLinearMechanism, and SwerveSubsystem (fan out to the 4 DRIVE motors only; steer motors are untouched).

Step 3 — port PowerManagerState verbatim as a plain enum + a coordinator. PRESERVE BOTH mechanics: (a) the same-state early-return guard (StateMachine.setStateFromRequest no-ops on identity), which is the ONLY thing stopping a CAN config flood every 20ms since callers fire requests every loop; (b) the single-thread ExecutorService — each applyCurrentLimits does multiple BLOCKING Phoenix apply() round-trips (Shooter alone does 4, Swerve 4 more, ~20 blocking calls at ~50ms default timeout each). Inline would blow the 20ms loop. Single-thread (not a pool) is deliberate: it serializes writes so out-of-order state changes can't interleave a stale limit.

**Risks:** If Catalyst's config API stays synchronous-only, this port introduces loop overruns. Limits apply ASYNCHRONOUSLY — there is a multi-loop lag between request and motors honoring the budget, and nothing waits for or verifies completion (no Future is checked; exceptions are silently swallowed). THE SWERVE COLUMN (20-70A) HAS NEVER TAKEN EFFECT ON 581's COMP BOT due to their ternary precedence bug — applying it correctly WILL change drive behavior and those numbers are UNVALIDATED. Also note team581's turbo is TWO paired calls (powerManager.turboRequest() + shooter.setTurboMode()); setTurboMode is dead, so port turbo as a current-limit change ONLY. Every held-button mode releases to idleRequest() — a dropped onRelease leaves the robot stuck in TURBO_MODE (intake 5A, hood 10A) for the rest of the match. Biggest silent-failure risk in the port.

#### [adapted] HealthManager (4 Limelights -> 3 booleans; isLocalizationHealthy() gates FALLBACK routing)
**Target:** frc.lib.catalyst.util.HealthMonitor + HealthCheck for the ALERTING half; the interlock half is hand-written

**Approach:** IMPEDANCE MISMATCH: Catalyst's HealthMonitor is ALERT-oriented (fires/clears operator alerts, runs onFire side effects). team581's HealthManager is INTERLOCK-oriented — it exports booleans the state machine reads synchronously every loop to pick FALLBACK vs normal. Catalyst has no 'query aggregated health as a boolean' API.

So: keep a thin HealthManager class owning the OR/AND aggregation and exposing isLocalizationHealthy(), and use HealthMonitor/HealthCheck underneath for the alerting/dashboard half only. Don't dissolve HealthManager into HealthChecks — you'd lose the interlock.

HealthCheck.builder("Vision","FrontLimelightOffline").severity(ERROR).when(() -> front.isStale()).debounce(3.0)... reproduces IS_OFFLINE_TIMEOUT=3s natively, no manual heartbeat Timer needed. NOTE HealthCheck.builder takes (String subsystem, String id) — the class javadoc showing builder(this, "...") does not compile.

PRESERVE the OR/AND asymmetry: localizationHealthy = ANY ONE tag camera alive (OR); allCamerasHealthy = all four (AND, dashboard only). And preserve that the DS-option gating lives in the GETTER, not the field — so the logged raw value can read true while the getter returns false in pit mode. Anyone debugging from logs must know this.

DO NOT use Catalyst's RobotSafety here. It's a global trip/latch that shuts things down on error thresholds. HealthManager never disables anything — it degrades gracefully to fallback modes. Wiring camera-offline into RobotSafety would KILL the robot on a Limelight brownout, which is exactly what FALLBACK_SCORE/FALLBACK_FEED exist to survive. Also RobotSafety defaults to maxConcurrentErrors(1), so a single ERROR check trips it.

**Risks:** Catalyst's vision package has NO CameraHealth/heartbeat concept — you must add 3-state health + heartbeat staleness + the RobotBase.isReal() guard to LimelightSource first. AlertManager keys alerts by the exact string '[subsystem] message' and clears by exact match, so an alert embedding a live value can never be cleared, and there is no clearInfo() at all (an INFO check that fires once stays forever).

#### [gap] HubActivity (2026 hub shift schedule from FMS clock + game-specific message; TOF-lookahead gating; beast mode)
**Target:** NO EQUIVALENT (correctly so — pure game rules)

**Approach:** Hand-write, but split cleanly: (a) a pure static FmsUtil (isHubActive, currentShift, timeUntilNextShift, isAutoWinner, isRedAlliance) — pure functions of (time, autoWinner), trivially unit-testable and the HIGHEST-VALUE thing to test in the whole port; (b) a small periodic class holding the two Timers, the TOF input, and the derived booleans.

DROP StateMachineSubsystem and HubActivityState — one state, zero transitions.

Subtleties to preserve:
- TWO parallel booleans: actualHubActive (LED only) vs tofBasedHubActive (all shot gating).
- calculateTOFBasedHubActive uses OR of two probes at +/-2.0s around (now + shooterTOF). The OR is INTENTIONALLY PERMISSIVE — it WIDENS the firing window by ~2s on both sides of every boundary. Do NOT 'fix' to AND. It's a deliberate bet that the field's shift edge is fuzzy/laggy.
- getTOFBasedHubActive() = PIT_FUNCTIONALITY || tofBasedHubActive — a hard bypass so you can bench-test with no FMS. getActualHubActive() has NO pit override.
- Timebase: autoTimer from auto start; teleop path = teleopTimer + 23.0. hasStartedMatch is set ONLY in autonomousInit and NEVER reset, so disabling mid-match doesn't rewind the clock.
- Beast mode = teleop && USE_HUB_STATE && t > 158.0 (last 5s).
- In SIM isAutoWinner is ALWAYS empty, so sim hub behavior is entirely driven by the DEFAULT_WON_AUTO toggle.
- timeUntilNextShift's t<=133 branch depends on isAutoWinner (if you WON auto you're active through shift4 AND endgame contiguously, so the next CHANGE is match end at 163, not 133).

**Risks:** Zero library risk. Pure fidelity risk — the OR-permissiveness and the isAutoWinner-dependent branch are both easy to 'correct' into bugs. Unit-test these first; they're free to test and expensive to get wrong on the field. Also: the shift schedule is 2026 game rules; verify it against the actual manual before trusting 581's numbers.

#### [adapted] Autos (AutoSelection chooser; LeftNormalAuto/RightNormalAuto 3-cycle; StuckOnBallRecovery)
**Target:** frc.lib.catalyst.util.AutoSelector for the chooser; the routines are hand-written on Trailblazer

**Approach:** AutoSelector: Catalyst's AutoSelector is a SendableChooser<String> wrapper with addCustom(name, Supplier<Command>) — usable, but team581's routines are NOT Commands, they're imperative state machines driven by beforePeriodic()/periodic(). Either wrap each routine in a thin Command, or write a 30-line chooser mirroring team581's Autos.

PRESERVE from team581's Autos: the enabled-lock (selection frozen once DriverStation.isEnabled()); recreate-on-selection-change (a fresh auto object per chooser change, resetting all latched state); the staged-pose-reset loop with its three guards (!hasEnabledAuto latch, RESET_POSE_FOR_AUTO option, and (sim || isAutonomous || isFMSAttached)); the drive-source handoff.

CATALYST AutoSelector GOTCHA: the FIRST addPathPlannerAuto/addCustom call STEALS the default from 'Do Nothing' via setDefaultOption. Order your adds deliberately. Also getSelected() builds a FRESH Command each call — call it in autonomousInit, never cache.

Routines: hand-written state machines on Trailblazer. Do NOT express as WPILib command compositions — they depend on whileInState running EVERY loop to re-evaluate markers (if (passedMarker(START_INTAKE_2)) intakeAutoRequest()) and to record storedStuckOnBallIndex. A sequential-command port loses stuck-on-ball resume AND live collision-adjusted waypoints.

StuckOnBallRecovery: stuckOnBall(pitch, roll) = debounced(|hypot(pitch,roll)| > 5.0). Recovery drives 1.5m in the downhill direction (atan2(pitch, roll)) holding heading, then resumes the exact segment AND point index. FIX ON PORT: the Debouncer is a STATIC field shared across all callers — make it per-instance.

Only 3 routines are selectable: DO_NOTHING, LEFT, RIGHT. LeftSpecialAuto/RightSpecialAuto/TestAuto/IntegrationTest are unregistered dead code.

CAUTION: DoNothingAuto.getStartingPoint() is Pose2d.kZero; combined with the staged pose-reset loop, leaving the chooser on DO_NOTHING in autonomous mode SLAMS the pose to origin. Real shipped behavior — decide deliberately.

**Risks:** Every waypoint is 581-field-and-robot-specific. All paths must be re-drawn for 5805's robot and field. The 3-cycle auto is the LAST thing to port and should be treated as a from-scratch design informed by 581's structure, not a coordinate copy. DONE is unreachable in NormalAutoState (SHOOT_3 has no exit). The unbeach preemption covers only INTAKE_FIRST_CYCLE/INTAKE_THIRD_CYCLE, not the second-cycle states — likely an oversight.

#### [adapted] AimParameterUtil + ShootOnTheMove (5-iteration fixed-point SOTM solve; drag-adjusted TOF; goal-centric tolerance; heading feedforward)
**Target:** frc.lib.catalyst.util.AimingSolver + InterpolatingTable + ShotCompensation

**Approach:** Catalyst's AimingSolver is a genuine upgrade and STRUCTURALLY does the same job: virtual-goal fixed-point iteration (target - v_field*tof), converged then re-pinned so an ideal shot is exact by construction, plus an ANALYTIC bearing rate (turretFieldRateDps computed as toDegrees((aim.getY()*vx - aim.getX()*vy)/|aim|^2), no finite differencing, so no lag/noise) that directly replaces team581's tangential-velocity heading feedforward.

AimingSolver.builder().target(GOAL).shotTime(DISTANCE_TO_SCORE_TOF_TABLE).shooterRpm(DISTANCE_TO_SCORE_RPM_TABLE).hoodAngle(DISTANCE_TO_SCORE_HOOD_TABLE).maxRange(...).compensation(shotComp).build(). Then solve(drive.getPose(), drive.getFieldRelativeSpeeds()) every loop.

InterpolatingTable replaces InterpolatingDoubleTreeMap 1:1 — same clamp-don't-extrapolate semantics (which Catalyst's javadoc notes is load-bearing for the virtual-goal map to be a contraction so the fixed point converges), chainable .add(k,v), duplicate keys overwrite.

MUST HAND-WRITE ON TOP:
- goal-centric tolerance: toDegrees(atan2(linearToleranceMeters, distanceToGoal)) — converts a meters-at-the-goal miss budget into an allowable heading error that tightens automatically with distance. FEEDING_GOAL_CENTRIC_TOLERANCE = 20in, SCORING = 5in. No Catalyst equivalent; this is one of the two ideas most likely lost in a naive port.
- The MIN_AIMED_TOLERANCE = 2.0deg clamp (never demand tighter than 2deg regardless of geometry — prevents a never-satisfiable tolerance at long range).
- SHOOTER_TO_ROBOT = Transform2d(0,0,Rotation2d.k180deg) — the robot shoots out its BACK; aiming angle = getDriveDirection(shooter, goal).plus(180deg).

NO TURRET ON THIS ROBOT: TurretMechanism and its track(Supplier<Solution>) are dead weight. Consume Solution.turretFieldAngleDeg() as the SWERVE heading setpoint and turretFieldRateDps() as the swerve rate FF.

DROP: ShootOnTheMove's drag model (DRAG_CONSTANT=0.465, effective tof = (1-e^(-k*tof))/k, NT key has a typo 'ShootOnTheMoove') UNLESS 5805 validates it — Catalyst's solver has no drag term. Decide deliberately.

**Risks:** Catalyst's AimingSolver is DEGREES/METERS while the rest of Catalyst is ROTATIONS — a deliberate break. Solution.distanceMeters() is the LOOKUP distance (geometric + comp.distanceBiasMeters()), NOT the geometric distance. feasible() is checked against the UN-biased distance, so a distance bias can push the RPM/hood lookup past maxRange while feasible() still reports true. turretFieldAngleDeg() ALREADY includes turretBiasDeg — don't add it twice; and when infeasible the raw angle is forced to 0.0 but the bias is STILL added, so gate on feasible() before trusting it. solve() requires FIELD-frame speeds (use drive.getFieldRelativeSpeeds(); passing robot-relative compiles fine and silently gives a wrong lead). .iterations(n) is effectively a NO-OP (maxIters = max(iterations, 20)). The AimingSolver class javadoc example does NOT compile. Non-finite velocity is silently coerced to 0 per-axis and feasible() stays true. ShotCompensation's constructor TOUCHES NetworkTables (unlike the pure solver).

#### [direct] InterpolatingDoubleTreeMap tables (shooter distance->RPM/TOF, hood distance->angle, feeder current->FF)
**Target:** frc.lib.catalyst.util.InterpolatingTable

**Approach:** 1:1. new InterpolatingTable().add(k,v).add(k,v)... Both clamp at endpoints rather than extrapolate, both are TreeMap-backed, both overwrite on duplicate keys.

Port ALL table values VERBATIM — these are measured field data, including the non-monotonic entries which are real:
- DISTANCE_TO_SCORE_RPM: 1.42->1350, 2.79->1560, 3.46->1610, 4.92->1900
- DISTANCE_TO_FEEDING_RPM: 6.0->1500, 8.71->2500, 13.6->2500 (flat plateau)
- DISTANCE_TO_SCORE_TOF: 1.36->1.017 (near), 2.42->1.233 (tower), 3.54->1.148 (trench), 5.5->1.348 (corner) — NON-MONOTONIC, TOF DROPS from 2.42 to 3.54. Keep exactly.
- DISTANCE_TO_FEED_TOF: 6.0->1.305555556, 8.71->1.275555556, 13.6->1.530952381 — also non-monotonic, preserve full precision.
- DISTANCE_TO_SCORE (hood): 1.42->12.5, 2.38->20.0, 3.46->29.0, 4.92->33.0
- DISTANCE_TO_FEED (hood): 6.0->35.0, 8.71->40.0, 13.6->40.0
- FEEDER_CURRENT_TO_SHOOTER_FEED_FORWARD: 0->0, 20->0, 30->15, 50->22 (note the deliberate 0-20A deadband — no FF until the feeder is actually loaded)

DROP the PolynomialRegression quadratic path entirely — both REGRESSION_MODEL and TOF_REGRESSION_MODEL feature flags default FALSE, so tables are the shipped path. The regression is also unclamped and can go NEGATIVE outside the fit range (the tables cannot). Dropping it also drops the hipparchus dependency.

**Risks:** InterpolatingTable is NOT thread-safe (bare TreeMap) — populate at construction, treat as read-only. These tables are 581-mechanism-specific measured data; they WILL be wrong for any mechanical difference on 5805's robot. Treat as starting points and re-measure.

#### [adapted] DogLog (log, forceNt, tunable, logFault/clearFault, time/timeEnd, timestamp)
**Target:** frc.lib.catalyst.logging.CatalystLog + LogSink/NetworkTablesSink/WpilogSink + TunableNumber + AlertManager

**Approach:** Direct-ish but with real API-shape differences to bridge:
- DogLog.log -> CatalystLog.log. Keys are plain slash paths with NO leading slash and NO 'Catalyst/' prefix (the NetworkTablesSink root table supplies it). Passing 'Catalyst/X' yields /Catalyst/Catalyst/X.
- DogLog.tunable(key, default) returning a live DoubleSubscriber -> TunableNumber(key, default).get(). NOTE: TunableNumber publishes under the HARDCODED table 'Catalyst/Tuning', so 'Elevator/kP' lands at Catalyst/Tuning/Elevator/kP. Different path shape from DogLog.
- DogLog.logFault/clearFault -> AlertManager.getInstance().error/warning/clearError/clearWarning, or HealthCheck for debounced conditions.
- DogLog.time/timeEnd/timestamp -> no direct equivalent. Hand-roll or drop.
- Recording: CatalystLog.setSink(new WpilogSink()) — but note WpilogSink() ALREADY mirrors to its own internal NetworkTablesSink (alsoToNt defaults TRUE), so wrapping it in a CompoundSink alongside another NetworkTablesSink DOUBLE-PUBLISHES to NT. Use new WpilogSink(false) for file-only.

CRITICAL BEHAVIORAL DIFFERENCE: team581's GlobalConfig.IS_DEVELOPMENT = RobotBase.isSimulation(), so ALL their tunables are SIMULATION-ONLY and dead on a real robot — they tune in sim then hardcode and redeploy. Catalyst's TunableNumber defaults to ENABLED everywhere including on a real field, and TunableNumber's dead RobotBase import means there is NO auto-disable. You MUST call TunableNumber.disableTuning() in robotInit() for competition builds, or FlywheelMechanism/RotationalMechanism's internal TunableGains.checkAndApply() will let NT edits override your configured gains every loop.

Also: TunableNumber's constructor UNCONDITIONALLY writes the default to NT (even when tuning is disabled), so dashboard edits are wiped on every code restart, and two TunableNumbers sharing a key silently share the entry and clobber each other. hasChanged() is DESTRUCTIVE (consumes the change) — never call it from two places.

**Risks:** Log-key naming is a CONTRACT: team581's AdvantageScope/Elastic layouts depend on exact paths ('<Name>/State', 'Scheduler/Subsystems/<Name>.periodic()'). Catalyst's key shapes differ, so layouts must be regenerated. Catalyst's LogSink struct overloads DEFAULT TO NO-OPS — a custom sink that forgets them silently drops every Pose2d. CatalystLog has NO int/float/Enum overload; an int literal resolves to the LONG overload (NT integer topic), so mixing log(k, 42) and log(k, 42.0) on the same key produces an NT type conflict. NetworkTablesSink caches struct publishers BY KEY ONLY — reusing one key for two struct types risks ClassCastException.

#### [gap] StateMachine / StateMachineSubsystem / SubsystemExecutionSequencer / SubsystemPriority / StateMachineSubsystemInputManager / Signals
**Target:** WPILib CommandScheduler + CatalystMechanism (SubsystemBase) lifecycle + a hand-written CatalystStateMachine shim

**Approach:** Catalyst's mechanisms extend SubsystemBase, so they participate in WPILib's CommandScheduler and their periodic() calls updateTelemetry() automatically. That replaces most of the sequencer.

STILL NEEDED: a ~130-line CatalystStateMachine<S extends Enum<S>> shim for the managers (RobotManager, HopperManager, PowerManager, Vision, HubActivity, autos), reproducing team581's hook contract exactly: collectInputs / getNextState / beforeTransition / afterTransition / whileInState / timeout(sec) / resetTimeout / setStateFromRequest. Deps are only a Timer and a logger.

DO NOT migrate the FSMs to Catalyst Actions in the same change as the hardware port. team581 moved OFF Commands in 2024 after being 'repeatedly burned by command related bugs'; their whole thesis is that Commands hide control flow. Doing both migrations at once makes bringup bugs unattributable. Port the shim first; consider Actions later.

DROP: Subsystem, RegisteredSubsystem, SubsystemPriorityBase, SubsystemExecutionSequencer, RobotMatchState, StateMachineSubsystemInputManager, ImuState.

CONTRACTS Catalyst must still provide or the port silently loses guarantees:
(a) A two-phase loop — batched sensor refresh + collectInputs for ALL subsystems BEFORE any acts. Catalyst's AdvantageKit-style IO layer is a natural fit and arguably an upgrade (it already enforces read-once-into-a-struct-then-act), but it must be a GLOBAL pre-phase, not per-subsystem lazy reads.
(b) Deterministic manager-before-actuator ordering. NOTE: team581's own sequencer FAILS to deliver this — it for-each's a PriorityQueue, which does not iterate in priority order. Only the root (999, the input manager) is reliably first. If Catalyst orders correctly, EXPECT A REAL BEHAVIORAL DELTA at bringup (probably beneficial: setpoints land a loop earlier).
(c) Per-CAN-bus signal grouping (StatusSignalCollection.refreshAll() requires one network per collection).
(d) The boot-time synthetic transition into initialState.
(e) The no-self-transition rule.

**Risks:** NAME COLLISION: frc.lib.catalyst.util.RobotState vs frc.robot.robot_manager.RobotState — never import both in one file. Catalyst's mechanisms call HealthMonitor.getInstance().update() from updateTelemetry(), i.e. once per mechanism per loop (the global monitor is ticked N times per cycle for N mechanisms — self-throttled to 5ms so it's cheap, but be aware).

#### [gap] RobotKind (roboRIO serial -> comp/practice)
**Target:** NO EQUIVALENT

**Approach:** Trivial hand-write: an enum + RobotController.getSerialNumber() switch. Preserve the fail-toward-COMP default (unknown/sim serial -> COMP_BOT). 5805 must substitute their own serials. Selects the CANrange bus (rio vs canivore) and swerve constants.

**Risks:** None.

#### [adapted] DSOptions / FeatureFlags (NT-backed driver-station toggles)
**Target:** partially TunableNumber; no boolean equivalent

**Approach:** Hand-write a thin DSOption/FeatureFlag helper over NetworkTableInstance BooleanSubscriber (team581's is ~20 lines). The force-set(default)-on-boot behavior is load-bearing.

NOT optional polish: DEFAULT_WON_AUTO is the ONLY thing driving hub behavior in simulation (isAutoWinner is always empty in sim); PIT_FUNCTIONALITY is load-bearing for bench testing (forces hub ACTIVE so you can shoot with no FMS, and forces localization UNHEALTHY — opposite polarities, deliberate).

DSOptions (live at comp, table 'DSOptions'): USE_TAG_LIMELIGHTS=true, USE_HUB_STATE=true, USE_BUMP_ASSIST=false, USE_CANRANGE=true, USE_TOWER_SENSOR=IS_COMP_BOT, DEFAULT_WON_AUTO=true, RESET_POSE_FOR_AUTO=true, USE_TELEOP_TIMER=true, PIT_FUNCTIONALITY=false.
FeatureFlags (dev-only, compile to a constant on the real robot): CANCEL_IN_PROGRESS_SHOT=true, SMART_WARMUP=true, CLUSTER_MAP=true, UNBEACH_AUTO_IRL=true, REGRESSION_MODEL=false, TOF_REGRESSION_MODEL=false, BRING_UP=false, INTEGRATION_TEST=false.

Keep the sim-only/const-on-robot split for FeatureFlags — on the real robot these MUST compile to constants so no one can flip robot behavior from a dashboard.

**Risks:** If Catalyst's tunables are live on real hardware (they are, by default), that's a capability gain but a new risk surface. Gate feature flags so they can't be edited while enabled.

#### [adapted] VelocityDetector (latching arm-then-stall game-piece detection)
**Target:** RollerMechanism stallDetection(currentAmps, timeSeconds) — different algorithm

**Approach:** NOT USED by comp-bot's intake/conveyor/feeder (they have no piece detection; the hopper's CANrange + tower sensor do that job). Port only if 5805 wants it.

If ported: preserve the two-phase LATCHING design — phase 1 arms only after the motor spins UP past minVelocity (proving it actually started, so a not-yet-spun-up motor at 0 isn't misread as 'stalled by a game piece'); phase 2 reports true when |velocity| drops to <= maxVelocity, debounced. minVelocityTimeout = -1.0 is the sentinel DISABLING the auto-arm escape hatch (the >= 0.0 guard is what makes -1 mean 'never'). reset() MUST be called between pieces or it stays armed.

Catalyst's roller stallDetection is CURRENT-based, not velocity-based, and has no arm phase — a different algorithm, not a port target. Also note Catalyst's stall detection ONLY runs inside intake() and intakeWithRamp(), never from periodic().

**Risks:** Low — it's unused on comp-bot.

#### [direct] MechanismVisualizer (AdvantageScope 3D component poses)
**Target:** CatalystLog struct overloads (+ optionally MechanismView/SimDashboard)

**Approach:** Port verbatim (44 lines, static, no framework dep beyond logging + WPILib geometry). Swap DogLog.log for CatalystLog.log(key, Pose3d.struct, poses).

NOTE CatalystMechanism has NO protected struct-log helper — call CatalystLog.log(logPrefix + "/Key", Pose3d.struct, pose) directly.

Geometry: SHOOTER_HOOD_PIVOT_POINT = Translation3d(-11.35, 13.85, 18.85) INCHES; DEPLOY_ANGLE_FROM_HORIZONTAL = 6.55 deg. The robotPose parameter is accepted but UNUSED (components are logged robot-relative).

Separately, Catalyst's MechanismView/describe() gives free SimDashboard rendering per mechanism — a bonus, not a replacement.

**Risks:** None.

#### [gap] CameraHealth (GOOD/OFFLINE/NO_TARGETS + combine)
**Target:** NO EQUIVALENT

**Approach:** Hand-write; add to LimelightSource. PRESERVE the OFFLINE-absorption combine() semantics VERBATIM: if a==b return a; if either is GOOD return GOOD; else return NO_TARGETS. Consequence: combine(OFFLINE, NO_TARGETS) == NO_TARGETS — OFFLINE only survives when ALL inputs are OFFLINE.

**Risks:** None.

#### [adapted] TalonFXUtil.getAbsolutePosition
**Target:** CatalystMotor.getPosition() (a utility, not a mapping)

**Approach:** Trivial: rotorPosition % 1.0. FIX ON PORT: Java's % keeps the sign of the dividend, so a negative rotor position yields a NEGATIVE result in (-1,0], not a wrapped [0,1). Use Math.floorMod-style wrapping. Only valid before any setPosition() call.

**Risks:** None.

#### [adapted] RumbleController
**Target:** CatalystMechanism.bindRumble(RumbleEvents, Trigger, Pattern, Channel)

**Approach:** Catalyst has first-class rumble binding on every mechanism (and RollerMechanism/FlywheelMechanism override the 3-arg form to fire on hasPieceTrigger()/atSpeedTrigger()). Likely a straight upgrade. Map team581's rumble events onto Catalyst triggers.

**Risks:** The 3-arg bindRumble throws UnsupportedOperationException on the base CatalystMechanism — only Roller and Flywheel override it.

## Gaps — must be hand-written

### Gap 1

FLYWHEEL TORQUE-CURRENT FOC + PER-LOOP FEEDFORWARD (highest risk in the port). team581's shooter is built on VelocityTorqueCurrentFOC.withFeedForward(amps) recomputed EVERY loop from the feeder's averaged stator current, with a state-and-time-gated floor (20A for the first 0.7s of SCORE/FEED when the hopper is full; 15A for the first 0.1s otherwise; raw table lookup after). Catalyst's FlywheelMechanism is Command-based (spinUp/track) with no per-loop FF input, and CatalystMotor has no torque-current velocity request and does not configure TorqueCurrentConfigs (needs PeakForward +200A / PeakReverse -200A). The gains kP=14.0/kS=6.4/kV=0.13 are in TORQUE-CURRENT units (A/rps, A, A/rps) and are NOT transferable to a voltage loop — feeding them to VelocityVoltage would be violent and wrong. Without this the shooter sags on every ball and the FF floors are meaningless. Requires: (a) a torque-current velocity request + per-loop setFeedForward on CatalystMotor, (b) TorqueCurrentConfigs support, (c) a FlywheelMechanism subclass or a bespoke ShooterMechanism. If (a) is not feasible, the shooter must be hand-written against a raw TalonFX and the FlywheelMechanism mapping is abandoned entirely.

### Gap 2

PHOENIX 6 DifferentialMechanism DEPLOY. Two opposed TalonFX (15 leader / 30 follower, MotorAlignmentValue.Opposed) driven through CTRE's native DifferentialMechanism with TWO simultaneous control requests every call: an AVERAGE axis carrying the extension setpoint in INCHES, and a DIFFERENCE axis pinned to 0.0 in Slot 1 to prevent the two sides racking. Plus a Slot-2 (kP=200) desync-recovery mode selectable per-request, and per-state control-mode switching (PositionTorqueCurrentFOC / MotionMagicTorqueCurrentFOC / VoltageOut / NeutralOut). Catalyst has NOTHING for this: LinearMechanism is single-axis and structurally cannot express a difference loop; DifferentialWristMechanism is the nearest relative (it DOES wrap CTRE native differential control with Slot0=average/Slot1=difference) but is rotational (pitch/roll degrees), exposes both axes independently rather than pinning one to zero, has no per-request slot selection, no control-mode switching, no followers, no soft limits (software clamp only), hardcodes brakeMode=true and DCMotor.getKrakenX60(1) in sim, and throws UnsupportedOperationException on sysId. Hand-write DifferentialLinearMechanism — but read DifferentialWristMechanism first, its CTRE plumbing is likely ~80% reusable. Cannot be approximated with a plain follower or two independent position loops: the difference axis + the Slot-2 kP=200 recovery + both-motors-must-agree atGoal + both-motors-must-spike homing exist precisely BECAUSE racking is the failure mode this design prevents.

### Gap 3

RUNTIME SUPPLY-CURRENT LIMITS (PowerManaged). VERIFIED BLOCKER against CatalystMotor source: supply/stator limits are written ONLY inside build() (leader lines 112-115, followers 215-218) from Builder.currentLimit()/statorCurrentLimit() (lines 586-587). There is NO runtime setter anywhere in the public API. team581's entire 9-state x 7-mechanism amp budget table depends on rewriting supply limits on every state change. Requires: (a) CatalystMotor.setSupplyCurrentLimit(double) following the existing updateSlot0/updateMotionMagic hot-reload pattern — CurrentLimitsConfigs is already imported at CatalystMotor.java:5 so it's purely additive, BUT Phoenix's apply(CurrentLimitsConfigs) overwrites the WHOLE group so you must stash and re-send the stator limit exactly as updateSlot0 stashes gravityType, or you silently drop thermal protection; (b) a PowerManaged interface on the mechanisms + SwerveSubsystem; (c) an ASYNC single-thread ExecutorService dispatcher — ~20 blocking Phoenix apply() round-trips at ~50ms default timeout each cannot run inline in a 20ms loop. Additional finding: 581's swerve current limiting has NEVER actually worked on their comp bot (ternary precedence bug at Swerve.java:665-674 binds .withSupplyCurrentLimit() only to the practice branch), so the swerve column (20-70A) is UNVALIDATED and applying it correctly will change drive behavior.

### Gap 4

CURRENT-SPIKE HOMING (3 mechanisms, no limit switches anywhere). ShooterHood: drive -1V until stator >= 10A, seed encoder to 11deg, go IDLE (which backs off 2deg to 13). Deploy inward: -2V until BOTH motors' stator > 20A, seed 0in. Deploy outward: +4V until BOTH motors' stator > 35A, seed 11.9in. Catalyst's RotationalMechanism supports only hardStop(dioPort, autoZero, homeAngle) and LinearMechanism only forward/reverseLimitSwitch(dioPort, autoZero) — DIO-based, and neither mechanism has a switch. Also note RotationalMechanism has no public hasBeenZeroed() getter (LinearMechanism does), and LinearMechanism.zero() never sets hasBeenZeroed=true (a Catalyst bug). The UNHOMED interlock — refuse EVERY position request until zeroed, sit in NeutralOut/coast, and reject requests that would exit a homing routine — is the central safety property of both mechanisms and must be hand-enforced. Current-spike homing is generic enough to belong upstream in Catalyst; recommend adding it to RotationalMechanism/LinearMechanism (jogCCW at volts until getCurrent() >= threshold, then seed + set hasBeenZeroed) rather than wrapping.

### Gap 5

TRAILBLAZER PATH FOLLOWER (entire auto layer). Catalyst offers PathPlanner (followPath, pathfindToPose, pathfindThenFollowPath) and Choreo via SwerveSubsystem. team581 uses NONE of it. The 3-cycle auto depends on five Trailblazer capabilities PathPlanner cannot express: (1) STICKY INDEX-BASED MARKERS — passedMarker() stays true forever once the tracker's index reaches a marked point; every transition in the normal auto is marker-driven; PathPlanner event markers are one-shot triggers, not queryable sticky state. (2) .forever() SEGMENTS that ALWAYS return atGoal()==false — the crossBumpToShoot* segments are exited purely by marker + bump-tracker state. (3) SUPPLIER-BACKED DYNAMIC WAYPOINTS re-evaluated every loop — how collision-adjusted intake points work. (4) POINT-OVERRIDES-SEGMENT constraint resolution — the trench crawl uses a 0.5 rad/s point cap under a 25.13 rad/s segment cap. (5) RESUME-AT-ARBITRARY-INDEX — the entire stuck-on-ball recovery. Port Trailblazer wholesale (~8 small classes: Trailblazer, AutoPoint, AutoSegment + Forever/CustomEnd/LastPointEnd variants, LinearConstraintOptions, AngularConstraintOptions, HeuristicPathTracker, PidPathFollower, ConstraintsCalculator) plus Point (red/blue pair with 180deg ROTATIONAL pathflip — a mirror-based flip breaks every path).

### Gap 6

BUMP CROSSING AS A LOCALIZATION RESET (the most valuable IP in the codebase; zero library support anywhere). Vision/odometry are garbage while the robot is airborne on the field bump, so the auto declares a surveyed landing point, arms BumpCrossingTracker, and BumpCrossingFollower hijacks vx to a constant 4 m/s (sign by alliance) while PRESERVING vy/omega from the PID follower so the robot stays centered in the lane and holds heading. The IMU tilt profile drives FLAT_ABOUT_TO_CROSS -> CROSSING_UPHILL -> CROSSING_DOWNHILL -> FLAT_NOT_CROSSING, and on completion the pose TRANSLATION (not heading — the gyro is trustworthy across the bump, the wheels are not) snaps to the landing point. Shooting is INTERLOCKED on it: SHOOT_n requires passedMarker(START_SHOOT_RQ) AND tracker state == FLAT_NOT_CROSSING. Three independent reset paths (normal downhill->flat, 0.75s flat-fallback from uphill, 2.5s per-state stuck timeout) each with a distinct log timestamp — the design intent is 'always resolve, never hang armed', and losing any one lets the tracker wedge, permanently holding vx at 4 m/s and permanently blocking the shot. calculateDirectionalTilt is pure and static (project body-up through Rotation3d onto the field-frame crossing axis, asin the X component) so the crossing is heading-agnostic — unit-test it first.

### Gap 7

CLUSTER MAP GAME-PIECE STRATEGY LAYER. A downward Limelight 3 runs a CUSTOM PYTHON SnapScript (pipeline 2) publishing to the llpython NT array. ClusterMap projects the blob onto the field via pinhole ground-plane math, estimates ball count by inverse-square area (rawArea * d^2 / REFERENCE_BALL_AREA_AT_1M, clamped 1-50), maintains a 2s-lifetime nearest-neighbour memory map with health-weighted position blending, and produces two decisions: best lane by summed ball count (drives the auto's ONE binary branch to a 'FAR' intake path) and best pose by balls-per-second-of-travel. Catalyst's vision package has NO game-piece detection of any kind, no llpython reader, no pinhole projection helper, no CameraHealth. 100% hand-written. CRITICAL EXTERNAL DEPENDENCY: the Limelight Python SnapScript is a camera-side artifact NOT in the Java repo — 5805 must obtain or rewrite it or ClusterMap produces nothing at all.

### Gap 8

ROBOT MANAGER / HOPPER MANAGER COORDINATORS. Catalyst's three candidate abstractions are all structurally wrong: SuperstructureCoordinator's states are position maps with collision ordering (and it is DEAD CODE in Catalyst — nothing references it, its javadoc example doesn't compile, its default transition composes runOnce goTo so it completes in ~1 tick and never waits, and its rule lookup happens at command-CONSTRUCTION time so non-wildcard rules never fire in normal binding); BehaviorEngine is a reactive sequencer for autos, not a cyclic match-long mode machine; GoalDirector/Goal is closest in spirit but pursue() is eager, returns a never-finishing command, and its NT table is hardcoded so two directors collide. RobotManager's 13 states are match-phase modes gated by 9 continuously-re-evaluated sensor/field predicates that must be able to DROP OUT of SCORE mid-shot. Port both managers as literal state machines on a ~130-line CatalystStateMachine shim. Do NOT migrate FSMs to Actions in the same change as the hardware port — team581 abandoned Commands in 2024 after 'repeatedly being burned by command related bugs', and doing both migrations at once makes bringup bugs unattributable.

### Gap 9

TWO-PHASE LOOP / EXECUTION ORDERING CONTRACT. team581 runs a dedicated collectInputs phase (batched CTRE signal refresh + every subsystem's input collection) BEFORE any subsystem's periodic, so all subsystems see a consistent same-loop snapshot and no CAN signal is read twice. Then subsystems run managers-before-actuators so setpoints reach motors the same loop. Catalyst's AdvantageKit-style IO layer is a natural fit for the first half and arguably an upgrade, but it must be a GLOBAL pre-phase, not per-subsystem lazy reads. Catalyst's WPILib CommandScheduler does not obviously give managers-before-actuators. FINDING: team581's own sequencer FAILS to deliver its documented ordering — it for-each's a PriorityQueue, which does not iterate in priority order (only the root is reliably first). So Catalyst ordering correctly is an IMPROVEMENT, but it IS a real behavioral delta — budget bringup time rather than assuming a no-op refactor. Also required: per-CAN-bus signal grouping (StatusSignalCollection.refreshAll() requires one network per collection), which means CatalystMotor must expose its bus name.

### Gap 10

HUB ACTIVITY (2026 game rules). The hub alternates active/inactive on a fixed shift schedule (33/58/83/108/133s) with the auto winner determining which alliance gets which window, read from the FMS game-specific message. No library should have this. Hand-write as a pure static FmsUtil (isHubActive, currentShift, timeUntilNextShift, isAutoWinner) + a small periodic class. The TOF-lookahead gate (probe hub state at now + shooterTOF +/- 2.0s and OR the results) is deliberately PERMISSIVE — it WIDENS the firing window ~2s on both sides of every boundary; do not 'fix' it to AND. Verify the schedule against the actual game manual before trusting 581's numbers.

### Gap 11

CAMERA HEALTH / HEARTBEAT LIVENESS. Catalyst's vision package has no CameraHealth enum and no heartbeat/OFFLINE concept — a grep for isConnected/heartbeat/stale returns nothing relevant. VisionConfig.maxLatency (default 0.5s) is per-MEASUREMENT rejection, not camera liveness. team581 restarts a Timer whenever the NT heartbeat value changes and declares OFFLINE after 3s (guarded by RobotBase.isReal() so sim never reports OFFLINE). This drives isLocalizationHealthy(), which is a REAL interlock: false diverts RobotManager to FALLBACK score/feed, idles the shooter hood, and changes Swerve behavior. Must be added to CameraSource/LimelightSource.

### Gap 12

LIMELIGHT FIDUCIAL FILTERING / PIPELINE CONTROL. Catalyst's LimelightSource has no SetFiducialIDFiltersOverride, no setPipelineIndex, no SetThrottle, no SetIMUMode, and no getRawFiducials(). The TAGS/HUB_TAGS/WAITING_FOR_HUB_TAGS state machine (alliance-conditional hub tag sets, 0.5s falling debounce, the hubTagsRequest re-entry guard that prevents fiducial-filter thrash) is essential behavior with zero support. RELATED: Catalyst's LimelightSource HARDCODES ambiguity=0.0, which means maxAmbiguity and ambiguity std-dev scaling NEVER fire for a Limelight — team581's 0.7 single-tag ambiguity filter cannot work until LimelightSource reads rawFiducials ambiguity.

### Gap 13

VISION STD-DEV CURVE SHAPE. Catalyst hardcodes xyStd = baseXYStdDev*(1 + d^2*scaling) then divides by tagCount. team581 uses xyDev = 0.01*d^0.8 with NO tag-count division and a flat thetaDev = 999.0 (vision heading deliberately ignored; the gyro owns rotation). These are different curve SHAPES (0.8 power vs quadratic) — you cannot approximate one with the other's base/scaling knobs. Requires a std-dev strategy hook or a VisionSubsystem subclass. ALSO: Catalyst's maxAcceptableDistance (default 5.0m) rejects any vision pose >5m from the CURRENT estimate, creating a chicken-and-egg — boot with a wrong pose and every measurement is TooFar forever, and nothing in the package calls resetPose. team581 has no such filter. Leave it disabled/generous or you reject measurements 581 accepted.

### Gap 14

TRUST FACTOR. A scalar 'how lost am I' in meters that accumulates with distance driven (0.01/m) and collisions (+2.0m), is fully re-anchored by vision (trustFactor = |odometry - weighted vision avg| + weighted std devs), starts at POSITIVE_INFINITY, and NEVER touches the pose — it only gates shooting (isTrustworthy() <= 0.127m, isLost() >= 1.0m). No Catalyst equivalent; ~110 lines, worth porting into Catalyst's health layer. Two things to carry: reset() (called on zeroGyro) deliberately INCREASES the factor, making the robot MORE lost — because manually zeroing the gyro means vision and the new heading now disagree; do not 'fix' it to zero. And the weighting is INVERTED vs its own comment (weight = std/total, so higher-std/worse estimates are weighted MORE; the comment says 1 - std/total) — port verbatim, flag, re-tune deliberately.

### Gap 15

IMU FILTERING + AUTO-CALIBRATION. Catalyst's CatalystGyro is a thin Pigeon2 wrapper with a real hazard: its constructor applies a DEFAULT unmodified Pigeon2Configuration, WIPING the yaw -90 mount pose. It has none of the filtering. Must hand-write: the 25-tap moving-average pitch/roll offset auto-calibration GATED on isFlatDebounced (Debouncer(0.5, kRising)) — the gate is the whole point, freezing the level reference while the IMU is noisy during/after a bump; the jerk-based collisionDetected (pigeonGForce = jerk/9.81, a MISNOMER — units are 1/s, not g — with the 0.8 threshold tuned against that exact quantity, so port the formula literally); accelerationLowEnoughToShoot (10-tap filtered accel magnitude < 0.35). Also: heading must come from the drivetrain POSE, not the raw gyro, so vision corrections propagate.

### Gap 16

DOGLOG SEMANTIC DIFFERENCES. No CatalystLog equivalent for time/timeEnd/timestamp. TunableNumber publishes under a HARDCODED 'Catalyst/Tuning' table (different path shape from DogLog). Most importantly a BEHAVIORAL INVERSION: team581's GlobalConfig.IS_DEVELOPMENT = RobotBase.isSimulation(), so ALL their tunables are SIMULATION-ONLY and dead on a real robot (they tune in sim, hardcode, redeploy). Catalyst's TunableNumber defaults to ENABLED everywhere including on a real field, and its dead RobotBase import means there is NO auto-disable — so FlywheelMechanism/RotationalMechanism's internal TunableGains.checkAndApply() will let NT edits override your configured gains every single loop. TunableNumber.disableTuning() MUST be called in robotInit() for competition builds. Log-key naming is also a contract: 581's AdvantageScope/Elastic layouts depend on exact paths and must be regenerated.

### Gap 17

MISCELLANEOUS SMALL GAPS: RobotKind (roboRIO serial -> comp/practice; trivial). DSOptions/FeatureFlags (NT boolean toggles; ~20 lines; NOT optional — DEFAULT_WON_AUTO is the only thing driving hub behavior in sim, PIT_FUNCTIONALITY is load-bearing for bench testing). CameraHealth.combine() OFFLINE-absorption semantics. TalonFXUtil.getAbsolutePosition (fix the negative-modulo sign bug while porting). Signals batched refresh (Catalyst's IO layer covers it IF it groups per-bus). StuckOnBallRecovery's static shared Debouncer (make per-instance). PolynomialRegression + hipparchus (droppable — both regression flags ship FALSE).

### Gap 18

TEAM 5805 HARDWARE REALITY. Every CAN ID, camera extrinsic, module offset, encoder offset, and both TunerConstants files are 581-hardware-specific. If 5805's offseason robot is a true physical clone the IDs carry over; otherwise Constants.java is the single edit point. ALL PID gains, ALL interpolation tables (measured field data), and ALL voltages are tuned to 581's specific mechanisms and MUST be re-validated — treat as starting points, not truth. Specifically re-measure: the shooter distance->RPM and distance->TOF tables (any mechanical difference invalidates them), the feeder-current->FF table, the hood distance->angle tables (both carry TODOs upstream), and every homing voltage/threshold (the hood's carry '// TODO: Update Homing numbers'). Do NOT copy CompTunerConstants — 5805 must run Tuner X on their own chassis (and 581's comp module positions are exactly half their practice bot's, almost certainly a regeneration error). Every auto waypoint is 581-field-and-robot-specific; the 3-cycle auto should be treated as a from-scratch design informed by 581's structure, not a coordinate copy.

## Build plan

GRADLE / VENDORDEP SETUP for C:/Users/thomas/Desktop/5805-offseason2026-code

=== 1. BOOTSTRAP ===
Do NOT hand-write the Gradle scaffolding. Generate a fresh project from the WPILib 2026 VS Code extension: "WPILib: Create a new project" -> Template -> Java -> Timed Skeleton (Advanced) -> team 5805 -> package frc.robot -> destination C:/Users/thomas/Desktop/5805-offseason2026-code. This produces a correct GradleRIO 2026 build.gradle, gradlew/gradlew.bat, the wrapper jar, .wpilib/wpilib_preferences.json with teamNumber 5805, and the deploy dir. Then apply the edits below.

RATIONALE for Timed Skeleton over Command Robot: team581's architecture is explicitly NOT command-based (they abandoned Commands in 2024), and the port keeps that. Catalyst's mechanisms ARE SubsystemBase and DO use CommandScheduler for their command factories, so Robot.robotPeriodic() must still call CommandScheduler.getInstance().run(). The skeleton makes that an explicit, visible line rather than a hidden TimedRobot base behavior.

=== 2. build.gradle ===

plugins {
    id "java"
    id "edu.wpi.first.GradleRIO" version "2026.1.1"   // pin to the actual 2026 release; check the WPILib release notes
}

java {
    sourceCompatibility = JavaVersion.VERSION_17
    targetCompatibility = JavaVersion.VERSION_17
}

def ROBOT_MAIN_CLASS = "frc.robot.Main"

deploy {
    targets {
        roborio(getTargetTypeClass('RoboRIO')) {
            team = project.frc.getTeamOrDefault(5805)
            debug = project.frc.getDebugOrDefault(false)
            artifacts {
                frcJava(getArtifactTypeClass('FRCJavaArtifact')) {
                    // JVM args tuned for a 20ms loop. team581 runs synchronous logging
                    // (DogLog withUseLogThread(false)) for determinism; if the port keeps
                    // that discipline, GC pauses matter. Start with the WPILib defaults
                    // and only tune after seeing real loop-overrun data.
                }
                frcStaticFileDeploy(getArtifactTypeClass('FileTreeArtifact')) {
                    files = project.fileTree('src/main/deploy')
                    directory = '/home/lvuser/deploy'
                    deleteOldFiles = false
                }
            }
        }
    }
}

def deployArtifact = deploy.targets.roborio.artifacts.frcJava
def includeDesktopSupport = true   // REQUIRED: sim + JUnit tests. FmsUtil/BumpCrossingTracker/
                                   // AimParameterUtil/LaneSystem are pure functions and are the
                                   // highest-value things to unit test in this whole port.

repositories {
    mavenLocal()
    // Only needed if consuming Catalyst as a plain Maven artifact instead of a vendordep.
    // maven { url "https://tomas-1226.github.io/FrcCatalyst/maven" }   // VERIFY the real URL
}

dependencies {
    implementation wpi.java.deps.wpilib()
    implementation wpi.java.vendor.java()

    roborioDebug wpi.java.deps.wpilibJniDebug(wpi.platforms.roborio)
    roborioDebug wpi.java.vendor.jniDebug(wpi.platforms.roborio)
    roborioRelease wpi.java.deps.wpilibJniRelease(wpi.platforms.roborio)
    roborioRelease wpi.java.vendor.jniRelease(wpi.platforms.roborio)

    nativeDebug wpi.java.deps.wpilibJniDebug(wpi.platforms.desktop)
    nativeDebug wpi.java.vendor.jniDebug(wpi.platforms.desktop)
    simulationDebug wpi.sim.enableDebug()
    nativeRelease wpi.java.deps.wpilibJniRelease(wpi.platforms.desktop)
    nativeRelease wpi.java.vendor.jniRelease(wpi.platforms.desktop)
    simulationRelease wpi.sim.enableRelease()

    // OPTION B ONLY (see section 4) — Catalyst as a Maven artifact.
    // Prefer OPTION A (vendordep). Do NOT do both.
    // implementation 'com.frccatalyst:FrcCatalyst:1.0.0'

    testImplementation platform('org.junit:junit-bom:5.10.1')
    testImplementation 'org.junit.jupiter:junit-jupiter'
    testRuntimeOnly   'org.junit.platform:junit-platform-launcher'
}

test {
    useJUnitPlatform()
    systemProperty 'junit.jupiter.execution.parallel.enabled', 'true'
}

wpi.sim.addGui().defaultEnabled = true
wpi.sim.addDriverstation()

jar {
    from { configurations.runtimeClasspath.collect { it.isDirectory() ? it : zipTree(it) } }
    from sourceSets.main.allSource
    manifest edu.wpi.first.gradlerio.GradleRIOPlugin.javaManifest(ROBOT_MAIN_CLASS)
    duplicatesStrategy = DuplicatesStrategy.INCLUDE
}

deployArtifact.jarTask = jar
wpi.java.configureExecutableTasks(jar)
wpi.java.configureTestTasks(test)

tasks.withType(JavaCompile) {
    options.compilerArgs.add '-XDstringConcat=inline'
}

=== 3. settings.gradle ===
Leave exactly as WPILib generates it (it wires the GradleRIO plugin repositories in pluginManagement). Do not edit.

=== 4. FrcCatalyst — TWO OPTIONS, PICK ONE ===

OPTION A (RECOMMENDED) — vendordep:
  Run: ./gradlew vendordep --url=https://tomas-1226.github.io/FrcCatalyst/vendordep/FrcCatalyst.json
  (or VS Code -> WPILib: Manage Vendor Libraries -> Install new library (online) -> paste the URL)
  This writes vendordeps/FrcCatalyst.json and `implementation wpi.java.vendor.java()` picks it up automatically.
  WHY A: matches how the rest of the FRC ecosystem consumes libraries, is what the WPILib extension expects,
  survives `./gradlew vendordep --update`, and lets a teammate clone-and-build with zero extra repo config.

OPTION B — plain Maven artifact:
  Add the Catalyst maven repo to `repositories` and `implementation 'com.frccatalyst:FrcCatalyst:1.0.0'`.
  WHY B: useful ONLY if you need to build against a locally-modified Catalyst. Then instead do:
    cd C:/Users/thomas/Desktop/FrcCatalyst && ./gradlew publishToMavenLocal
  and rely on the `mavenLocal()` repo already declared above.

NOTE ON B AND THE LIBRARY CHANGES: this port REQUIRES additions to Catalyst itself (setSupplyCurrentLimit,
torque-current velocity requests, current-spike homing, LimelightSource fiducial/pipeline/health). Thomas owns
FrcCatalyst, so the clean workflow is: make the change in C:/Users/thomas/Desktop/FrcCatalyst -> bump to
1.0.1-SNAPSHOT -> publishToMavenLocal -> consume via mavenLocal during development -> cut a real 1.0.1 and
regenerate the vendordep once stable. Do NOT vendor a copy of Catalyst source into this repo; that forks the
library and loses every future fix.

=== 5. Phoenix 6 ===
  ./gradlew vendordep --url=https://maven.ctr-electronics.com/release/com/ctre/phoenix6/latest/Phoenix6-frc2026-latest.json
NON-NEGOTIABLE for this port. Required for: TalonFX, CANBus, CANrange, Pigeon2, SwerveDrivetrain + Tuner X
output, DifferentialMechanism (the deploy), VelocityTorqueCurrentFOC / PositionTorqueCurrentFOC /
MotionMagicTorqueCurrentFOC (shooter + deploy), Follower/MotorAlignmentValue, SignalLogger, and
Utils.fpgaToCurrentTime (mandatory for vision timestamps).

PHOENIX PRO LICENSE: 581 uses FOC everywhere (VelocityTorqueCurrentFOC on the shooter, PositionTorqueCurrentFOC
on the deploy, withEnableFOC(true) on all three rollers) and fused CANcoders on swerve steer. FOC and
FusedCANcoder require Pro per-device. Confirm 5805 has Pro on every TalonFX/CANcoder, or the shooter's entire
torque-current control scheme is unavailable and steer silently degrades to RemoteCANcoder.

=== 6. PhotonVision vendordep ===
  ./gradlew vendordep --url=https://maven.photonvision.org/repository/internal/org/photonvision/photonlib-json/1.0/photonlib-json-1.0.json
REQUIRED ONLY IF Catalyst's frc.lib.catalyst.subsystems.vision package has a hard compile-time dependency on
org.photonvision (PhotonSource imports PhotonCamera/PhotonPoseEstimator). Since Catalyst ships PhotonSource in
the same package as LimelightSource, using ANY of that package likely drags in the Photon classes at link time
even though this robot is Limelight-only. VERIFY FIRST: try building without it; add only if you get a
NoClassDefFoundError or a compile failure. If it is required, it is dead weight at runtime — no Photon camera
is ever constructed.

=== 7. DEPENDENCIES NOT NEEDED ===
- DogLog: replaced by frc.lib.catalyst.logging.CatalystLog. Do not add.
- hipparchus / PolynomialRegression: droppable. Both REGRESSION_MODEL and TOF_REGRESSION_MODEL feature flags
  ship FALSE, so the interpolating tables are the shipped path. The regression path is also unclamped and can
  go negative outside the fit range. Dropping it removes the only hipparchus usage.
- PathPlannerLib / ChoreoLib: Trailblazer replaces them entirely. HOWEVER — check whether Catalyst's
  SwerveSubsystem has a hard compile-time dependency on com.pathplanner (it imports PathConstraints,
  AutoBuilder, PPHolonomicDriveController, RobotConfig). If SwerveSubsystem won't link without PathPlannerLib
  on the classpath, add the vendordep purely to satisfy the compiler and pass `null` as PathPlannerConfig so
  AutoBuilder is never configured. Note Catalyst's configurePathPlanner() swallows failures with
  DriverStation.reportError, so a missing GUI settings file degrades silently — passing null avoids that path.
- Guava: team581 uses ImmutableSet/ImmutableMap in a few places (hub tag sets, cluster lane grouping).
  Replace with java.util.Set.of / Map.of / a plain HashMap. Do not add a dependency for this.
- AdvantageKit: Catalyst has no AdvantageKit dependency and provides its own LogSink seam. Do not add.

=== 8. .gitignore additions ===
Append to the WPILib-generated file:
  /logs/
  /ctre_sim/
  *.hoot
  /simgui*.json
(581's CANBus is declared as new CANBus("581CANivore", "./logs/example.hoot") — a Phoenix sim log path. If the
port keeps a hoot path, ignore it.)

=== 9. VERIFY THE BASE BUILDS BEFORE WRITING ANY ROBOT CODE ===
  ./gradlew build
  ./gradlew simulateJava
Then, and only then, add TunerConstants.java (see order step 2). A green build with all four vendordeps
resolved is the gate for everything else.

=== 10. TunerConstants ===
Generated by Phoenix Tuner X against 5805's ACTUAL chassis and dropped into
src/main/java/frc/robot/generated/TunerConstants.java. Do NOT copy 581's CompTunerConstants or
PracticeTunerConstants: every CANcoder offset, module position, and kSpeedAt12Volts is chassis-specific, and
581's comp module positions are exactly half their practice bot's (5.5/5.875 in vs 11/11.75 in), which is not
physically plausible and is almost certainly a Tuner X regeneration error. Only ONE TunerConstants file is
needed unless 5805 has two robots; if they do, mirror 581's RobotKind serial-number switch.

## Proposed file tree

```
C:/Users/thomas/Desktop/5805-offseason2026-code/build.gradle
C:/Users/thomas/Desktop/5805-offseason2026-code/settings.gradle
C:/Users/thomas/Desktop/5805-offseason2026-code/gradle.properties
C:/Users/thomas/Desktop/5805-offseason2026-code/gradlew
C:/Users/thomas/Desktop/5805-offseason2026-code/gradlew.bat
C:/Users/thomas/Desktop/5805-offseason2026-code/gradle/wrapper/gradle-wrapper.properties
C:/Users/thomas/Desktop/5805-offseason2026-code/gradle/wrapper/gradle-wrapper.jar
C:/Users/thomas/Desktop/5805-offseason2026-code/.gitignore
C:/Users/thomas/Desktop/5805-offseason2026-code/.wpilib/wpilib_preferences.json
C:/Users/thomas/Desktop/5805-offseason2026-code/README.md
C:/Users/thomas/Desktop/5805-offseason2026-code/vendordeps/Phoenix6-frc2026-latest.json
C:/Users/thomas/Desktop/5805-offseason2026-code/vendordeps/FrcCatalyst.json
C:/Users/thomas/Desktop/5805-offseason2026-code/vendordeps/photonlib.json
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/Main.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/Robot.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/RobotContainer.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/Hardware.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/Constants.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/config/RobotKind.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/config/DSOption.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/config/DSOptions.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/config/FeatureFlag.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/config/FeatureFlags.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/generated/TunerConstants.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/statemachine/CatalystStateMachine.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/statemachine/CatalystStateMachineSubsystem.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/power/PowerManaged.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/mechanisms/DifferentialLinearMechanism.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/mechanisms/CurrentHomingHelper.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/mechanisms/TorqueCurrentFlywheel.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/util/FmsUtil.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/util/FieldUtil.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/util/MathHelpers.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/util/ControllerHelpers.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/util/TalonFXUtil.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/util/Signals.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/Trailblazer.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/AutoPoint.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/Point.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/segments/AutoSegment.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/segments/AutoSegmentForever.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/segments/AutoSegmentCustomEnd.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/segments/AutoSegmentLastPointEnd.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/constraints/LinearConstraintOptions.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/constraints/AngularConstraintOptions.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/constraints/ConstraintsCalculator.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/trackers/PathTracker.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/trackers/HeuristicPathTracker.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/followers/PathFollower.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/followers/PidPathFollower.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/trailblazer/PoseErrorTolerance.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/vision/CameraHealth.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/vision/CameraConfig.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/vision/LimelightModel.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/vision/LimelightHelpers.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/vision/PoseEstimateValidator.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/vision/GamePieceDetectionCalculator.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/lib/localization/TrustFactor.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/shooter/Shooter.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/shooter/ShooterState.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/shooter/ShooterConfig.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/shooter_hood/ShooterHood.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/shooter_hood/ShooterHoodState.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/shooter_hood/ShooterHoodConfig.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/deploy/Deploy.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/deploy/DeployState.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/deploy/DeployConfig.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/intake/Intake.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/intake/IntakeState.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/intake/IntakeConfig.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/conveyor/Conveyor.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/conveyor/ConveyorState.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/conveyor/ConveyorConfig.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/feeder/Feeder.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/feeder/FeederState.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/feeder/FeederConfig.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/swerve/SwerveDrive.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/swerve/SwerveState.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/swerve/SwerveConfig.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/swerve/DriveSource.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/swerve/DriveSourceType.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/swerve/XboxControllerDriveSource.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/swerve/TrailblazerDriveSource.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/imu/Imu.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/imu/BumpCrossingTracker.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/imu/BumpCrossingState.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/localization/Localization.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/vision/Vision.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/vision/VisionState.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/vision/CameraConfigs.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/vision/limelight/Limelight.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/vision/limelight/LimelightState.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/cluster_map/ClusterMap.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/cluster_map/ClusterMapElement.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/cluster_map/Lane.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/cluster_map/LaneSystem.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/health/HealthManager.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/hub_activity/HubActivity.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/power_manager/PowerManager.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/subsystems/power_manager/PowerManagerState.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/robot_manager/RobotManager.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/robot_manager/RobotMode.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/robot_manager/MechanismVisualizer.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/robot_manager/hopper_manager/HopperManager.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/robot_manager/hopper_manager/HopperState.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/robot_manager/hopper_manager/HopperCapacity.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/robot_manager/hopper_manager/HopperManagerConfig.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/aiming/AimParameterUtil.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/aiming/AimingParameters.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/aiming/FeedLocation.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/autos/Autos.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/autos/AutoSelection.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/autos/BaseImperativeAuto.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/autos/BumpCrossingFollower.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/autos/StuckOnBallRecovery.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/autos/state_machines/DoNothingAuto.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/autos/state_machines/LeftNormalAuto.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/autos/state_machines/RightNormalAuto.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/java/frc/robot/autos/state_machines/NormalAutoState.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/test/java/frc/robot/lib/util/FmsUtilTest.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/test/java/frc/robot/subsystems/imu/BumpCrossingTrackerTest.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/test/java/frc/robot/aiming/AimParameterUtilTest.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/test/java/frc/robot/subsystems/cluster_map/LaneSystemTest.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/test/java/frc/robot/subsystems/shooter/ShooterConfigTest.java
C:/Users/thomas/Desktop/5805-offseason2026-code/src/main/deploy/.gitkeep
C:/Users/thomas/Desktop/5805-offseason2026-code/docs/PORTING_NOTES.md
C:/Users/thomas/Desktop/5805-offseason2026-code/docs/UNITS.md
C:/Users/thomas/Desktop/5805-offseason2026-code/docs/CATALYST_DELTAS.md
```

## Implementation order

1. STEP 0 — GATE: BUILD SKELETON. Generate the WPILib 2026 Timed Skeleton project, add the Phoenix 6 + FrcCatalyst vendordeps, and confirm `./gradlew build` and `./gradlew simulateJava` are both green with an empty Robot.java. Do not write a line of robot code until this passes. Also decide the Catalyst consumption model NOW (vendordep vs mavenLocal) — the port requires library changes, so mavenLocal + publishToMavenLocal from C:/Users/thomas/Desktop/FrcCatalyst is the likely dev workflow. VERIFY the Phoenix Pro license situation before anything else: 581's shooter is entirely torque-current FOC and their swerve steer uses FusedCANcoder; both require Pro per-device. If 5805 lacks Pro, the shooter control scheme must be redesigned and that changes step 8 fundamentally.
2. STEP 1 — PURE FUNCTIONS + UNIT TESTS (no hardware, no Catalyst, maximum value per hour). Write and test, in this order: (a) FmsUtil — the hub shift ladder, isAutoWinner, currentShift, timeUntilNextShift. Pure functions of (time, autoWinner). The OR-permissiveness in the TOF probe and the isAutoWinner-dependent t<=133 branch are both easy to 'correct' into bugs; tests are free and field bugs are not. (b) BumpCrossingTracker.calculateDirectionalTilt — static and pure; verify the projection is heading-agnostic. (c) LaneSystem.getLane — pure given (target, robot). (d) MathHelpers (angleModulus, getDriveDirection, getLinearVelocity, average). (e) FieldUtil.pathflip — MUST be a 180deg ROTATION about field center, not a mirror; a wrong flip breaks every path and every alliance-conditional decision. Doing this first means the highest-risk logic is validated before any hardware exists, and it costs nothing to run.
3. STEP 2 — DRIVEABLE BASE (the first real milestone). Run Phoenix Tuner X on 5805's chassis -> TunerConstants.java. Write Constants.java (all CAN IDs, bus names, DIO ports, controller ports in ONE place). Write RobotKind. Write Main/Robot/RobotContainer/Hardware. Construct SwerveSubsystem(TunerConstants.createDrivetrain(), kSpeedAt12Volts, null /*no PathPlannerConfig*/) and bind drive.advancedDrive(x, y, rot, 0.07) as the default command. Call TunableNumber.disableTuning() in robotInit for now (turn it back on deliberately per-mechanism during tuning). Call SignalLogger.start() if you want SysId later. GATE: the robot drives field-centric with correct red/blue operator perspective. This is the earliest point at which anything is real, and every later step depends on it.
4. STEP 3 — LOGGING + CONFIG PLUMBING (cheap, unblocks debugging everything after). CatalystLog sink selection (WpilogSink() already mirrors to NT internally — do NOT wrap it in a CompoundSink with another NetworkTablesSink or you double-publish). Write the DSOption/FeatureFlag NT boolean helpers with the force-set-default-on-boot behavior — these are NOT optional polish: DEFAULT_WON_AUTO is the only thing driving hub behavior in sim, and PIT_FUNCTIONALITY is load-bearing for bench testing. Write MechanismVisualizer (44 lines, straight port). Establish the key-naming convention now (plain slash paths, no leading slash, no 'Catalyst/' prefix) because retrofitting it later means regenerating every dashboard layout.
5. STEP 4 — CATALYST LIBRARY CHANGES (do these BEFORE the mechanisms that need them, or you'll write throwaway wrappers). In C:/Users/thomas/Desktop/FrcCatalyst, following the existing updateSlot0/updateMotionMagic hot-reload pattern: (a) CatalystMotor.setSupplyCurrentLimit(double) — stash builder.statorCurrentLimit in a field at build() and re-send it, exactly as updateSlot0 stashes gravityType, or Phoenix's whole-group apply silently drops thermal protection; mirror to getFollowerTalonFXs(). (b) A torque-current velocity request + per-loop setFeedForward(amps) + TorqueCurrentConfigs (peak +/-200A). This is the shooter blocker — if it can't be done, find out NOW, not at step 8. (c) Current-spike homing on RotationalMechanism/LinearMechanism (jog at volts until getCurrent() >= threshold, seed, set hasBeenZeroed) — also fix LinearMechanism.zero() not setting hasBeenZeroed, and add a public hasBeenZeroed() to RotationalMechanism. (d) LimelightSource: setFiducialFilter(int[]), setPipeline(int), setThrottle(int), setIMUMode(int), getRawFiducials(), plus 3-state CameraHealth + 3s heartbeat staleness with a RobotBase.isReal() guard. (e) A PowerManaged interface. Publish 1.0.1-SNAPSHOT to mavenLocal.
6. STEP 5 — STATE MACHINE SHIM. Write CatalystStateMachine<S extends Enum<S>> + CatalystStateMachineSubsystem (~130 lines total). Reproduce team581's contract EXACTLY: the boot-time synthetic transition into initialState (afterTransition fires once on first tick; beforeTransition does not); the no-self-transition rule (PowerManager's afterTransition-only design silently depends on it and will flood the CAN bus without it); getNextState BEFORE whileInState (no one-loop lag); one transition hop per loop; timeout(sec) keyed off lastTransitionTimestamp, reset on EVERY transition. Also decide the two-phase-loop story here: does Catalyst give you a global collectInputs pre-phase and manager-before-actuator ordering? If not, add an explicit ordered list. NAME COLLISION: frc.lib.catalyst.util.RobotState already exists — name yours RobotMode or package it apart.
7. STEP 6 — ROLLERS (three near-identical, easiest real mechanisms, immediate physical validation). Intake -> RollerMechanism(motor 16, follower 17 OPPOSED, rio bus, Coast, 25A/75A). Conveyor -> (motor 18, follower 19 SAME direction, canivore, Coast, 10A/50A). Feeder -> (motor 20, follower 21 SAME direction, canivore, BRAKE, 10A/50A). All states -> runAtVoltage(v). Do NOT configure beamBreak/stallDetection (no intake sensors on this robot; the hopper's CANrange + tower sensor do that job) and do NOT use intake()/intakeWithRamp() (they're .until(hasPiece) and would run forever). Verify RollerMechanism.stop() emits a true NeutralOut, not DutyCycleOut(0) — the Feeder's brake-at-IDLE holds fuel in place and is deliberate. Add feeder.getAverageCurrent() = (motor.getStatorCurrent() + motor.getFollowerStatorCurrents()[0]) / 2.0 — this is the SOLE input to the shooter's feed-forward and is load-bearing. GATE: all three spin the right directions at the right voltages.
8. STEP 7 — SHOOTER HOOD (first closed-loop mechanism; exercises the current-spike homing added in step 4). RotationalMechanism(motor 22, canivore, inverted, Coast, gearRatio 119.35, range 13-45, kP=300, no gravity, no Motion Magic, tolerance 3). Verify the +/-10V peak clamp is expressible (CatalystMotor.voltageCompensation(10.0) sets PeakForward/ReverseVoltage despite the misleading name) — that clamp is doing the job Motion Magic would, and dropping it while keeping kP=300 makes the hood violent. Implement the UNHOMED/HOMING interlock: refuse EVERY position request until zeroed. Port the distance->angle tables VERBATIM (12.5..33 scoring, 35..40 feeding) — do NOT 'fix' the 11-offset mismatch. Use track(DoubleSupplier) for SCORING/FEEDING. GATE: homes reliably against the hard stop, holds a commanded angle, tracks a swept distance input. RE-TUNE kP and re-measure the tables on 5805's hood — 581's carry TODOs.
9. STEP 8 — SHOOTER (highest risk; do it right after the hood so you can test the pair). Build on the torque-current work from step 4. FlywheelMechanism-shaped config: motor 26 (topRight IS the leader despite 581's wrong comment), primaryFollower(25, true), primaryFollower(23, true), primaryFollower(24, false), gearRatio 1.0, 25A/150A, kP=14/kS=6.4/kV=0.13 in AMPS. Port the tables in RPM and divide by 60 at the mechanism boundary. Implement: the feeder-current FF with its 20A/0.7s and 15A/0.1s floors (and hopperFull ||= !USE_CANRANGE — a deliberate fail-loud fallback, preserve the OR); the 50/300/500 RPM tolerance ladder with the Debouncer(1.0/15.0, kFalling); IDLE at 750 RPM with FF forced to 0. NEVER use spinUpAndWait (its finallyDo kills the flywheel the instant it reaches speed). Remember atSpeed() is false whenever setpoint==0. Call TunableNumber.disableTuning() or TunableGains will overwrite your gains every loop. DELETE: turboMode, TURBO_MODE_FF_CURRENT, GP_DETECT_CURRENT_THRESHOLD, TEST_VOLTAGE, MotionMagic, the 6 unused signals. GATE: holds RPM within 50 under load with balls actually fed through it. If the torque-current work from step 4 failed, STOP and redesign — do not ship a voltage-loop shooter with amp-unit gains.
10. STEP 9 — DEPLOY (largest hand-written mechanism). Write DifferentialLinearMechanism, modelled on DifferentialWristMechanism's CTRE plumbing (which is likely ~80% reusable) but linear/inches with the difference axis pinned to 0.0. DifferentialMechanism<TalonFX>(leader 15, follower 30, Opposed, followerUsesCommonLeaderConfigs, canivore). SensorToMechanismRatio = 5.0/PI = 1.591549 so positions read in inches. Required: dual setControl(average, difference), per-request slot selection (0 normal / 2 desync-fix kP=200), per-state mode switching (Position / MotionMagic / Voltage / Neutral). PRESERVE: the 5-inch min clamp AND its STOW carve-out; the asymmetric +100A/-35A torque current; both-motors-AND homing (20A inward at -2V seeding 0in; 35A outward at +4V seeding 11.9in); atGoal checking BOTH motors within 0.25in; the UNHOMED/HOMING request-rejection guard. Fix on port: homingRequest()'s missing return/else (it always ends HOME_OUTWARD). GATE: homes both directions, holds extension without racking, and the hold-to-fix desync recovery on Slot 2 actually re-syncs a deliberately racked mechanism.
11. STEP 10 — POWER MANAGER (needs all mechanisms to exist). PowerManaged on every mechanism + SwerveSubsystem (drive motors only). Port PowerManagerState's 9x7 table verbatim. Preserve the same-state early-return guard (the ONLY thing stopping a CAN config flood every 20ms) and the single-thread ExecutorService (~20 blocking Phoenix apply() calls at ~50ms each cannot run inline). FLAG TO THE TEAM: the swerve column (20-70A) has NEVER taken effect on 581's comp bot due to their ternary precedence bug, so those numbers are UNVALIDATED — applying them correctly WILL change drive behavior. Verify every held-button mode has an onRelease -> idleRequest; a dropped release leaves the robot stuck in TURBO_MODE (intake 5A, hood 10A) for the rest of the match. Port turbo as a current-limit change ONLY (setTurboMode is dead code).
12. STEP 11 — IMU + BUMP CROSSING (pure logic, unit-tested in step 1, now wired to real hardware). Imu: heading from drive.getPose().getRotation() (NOT the raw gyro — vision corrections must propagate); the 25-tap flat-gated pitch/roll offset auto-calibration (Debouncer(0.5, kRising), pitch wrapped [-90,90] and roll wrapped [-180,180]); jerk-based collisionDetected (port jerk/9.81 literally, misnomer and all — the 0.8 threshold is tuned against that exact quantity); accelerationLowEnoughToShoot < 0.35. Do NOT use CatalystGyro — its constructor applies a default Pigeon2Configuration that WIPES the yaw -90 mount pose; use the drivetrain's Pigeon2 directly as 581 does. BumpCrossingTracker: port near-verbatim, ALL THREE reset paths (normal / 0.75s fallback from uphill / 2.5s per-state stuck), each with a distinct log timestamp. ADD a guard for the zero-landingPoint default. Re-validate every threshold against 5805's actual bump element.
13. STEP 12 — VISION + LOCALIZATION. VisionConfig with the three tag Limelights (convert extrinsics to Transform3d; rejectDuringSpin takes RAD/s — 581's 100 deg/s = 1.745 rad/s, do NOT paste 100.0). Override the std-dev curve to 0.01*d^0.8 with thetaDev=999 and NO tag-count division (Catalyst's quadratic cannot approximate it). DISABLE or heavily loosen maxAcceptableDistance — Catalyst's 5.0m default creates a chicken-and-egg where a wrong boot pose means every measurement is TooFar forever and nothing calls resetPose. Port PoseEstimateValidator verbatim (the per-source MT1/MT2 duplicate-timestamp filter, and the validate-once-cache-the-verdict discipline that seeingHubTag depends on). Build the TAGS/HUB_TAGS/WAITING_FOR_HUB_TAGS state machine with its 0.5s falling debounce and the hubTagsRequest re-entry guard. Port TrustFactor wholesale (flag the inverted weighting; port verbatim, re-tune later). Verify Utils.fpgaToCurrentTime happens somewhere in the addVisionMeasurement path — feeding raw FPGA timestamps to a CTRE drivetrain is a classic silent-drift bug. HealthManager last (it just aggregates camera health into isLocalizationHealthy).
14. STEP 13 — AIMING. AimingSolver.builder() with the TOF/RPM/hood tables (port VERBATIM including the non-monotonic entries — they're measured field data). Hand-write on top: the goal-centric tolerance (toDegrees(atan2(linearTolerance, distance)); 5in scoring, 20in feeding) and the MIN_AIMED_TOLERANCE=2.0deg clamp — these are the two ideas most likely lost in a naive port. SHOOTER_TO_ROBOT = Transform2d(0,0,180deg): the robot shoots out its BACK. NO TURRET on this robot — consume Solution.turretFieldAngleDeg() as the SWERVE heading setpoint and turretFieldRateDps() as the swerve rate FF; TurretMechanism is dead weight. Use drive.getFieldRelativeSpeeds() (robot-relative compiles fine and silently gives a wrong lead). Gate on feasible() before trusting the angle (when infeasible the raw angle is forced to 0 but the bias is still added). Decide deliberately whether to keep 581's drag model — Catalyst's solver has no drag term.
15. STEP 14 — SWERVE STATE MACHINE. Now that aiming exists, build the 6-state SwerveState machine on top of SwerveSubsystem. drive.setHeadingPIDGains(7.5, 0, 0) (Catalyst defaults to 5.0). Hand-write: the FieldCentricFacingAngle snap with targetRateFeedforward (reach through getDrivetrain(); Catalyst's driveWithHeading has no rate-FF param); the red-alliance target-direction adapter (HIGHEST-RISK LINE — wrong = robot aims 180deg off on red ONLY, which you will not catch on a blue-only practice field); atGoal(lookaheadTime); the asymmetric SlewRateLimiter(100.0, -10.0, 4.75); driverWantsSotm/driverStillDecidingSotm; X-swerve as drive.run(drive::setBrake) (Catalyst's xBrake() is runOnce and the default command instantly un-brakes it). Port the DriveSource abstraction — it's the cleanest idea in 581's swerve and is the teleop/auto seam. TEST ON BOTH ALLIANCES.
16. STEP 15 — HOPPER MANAGER. The 10-state coordinator owning Deploy/Intake/Conveyor/Feeder + CANrange 27 + tower DIO 9. Port the interlocks in dependency order: shouldFillBalls()'s !deploy.isFullyExtended() gate FIRST (it protects two states and is the load-bearing one), then the tower-sensor short-circuit, then the CANrange-healthy branch with its intake.hasBeenIntaking() fallback. Then IDLE_STOWED's double idle (both afterTransition AND whileInState — a continuous latch, not an edge action). Then the compaction sequence (8.3in hold -> 0.7s -> 5.0in MotionMagic squeeze with the intake idling; beast mode skips the wait). Then the don't-yank-the-deploy-mid-compaction guard. Carry the isShooting() naming trap forward with a comment (it returns TRUE when NOT shooting; !isShooting() means 'done dumping'). GATE: a full intake -> fill -> compact -> shoot cycle by hand on blocks.
17. STEP 16 — HUB ACTIVITY (unit-tested in step 1; now wire the timers and the TOF feed). The two Timers with the 23.0s teleop re-base; hasStartedMatch set ONLY in autonomousInit and never reset; the actualHubActive vs tofBasedHubActive split; the PIT_FUNCTIONALITY bypass on the TOF one only; beast mode at t > 158. Feed shooter.getScoreTimeOfFlight(distance) in every loop. Verify the shift schedule against the ACTUAL 2026 game manual before trusting 581's numbers.
18. STEP 17 — ROBOT MANAGER. The 13-state coordinator on the step-5 shim. Port the 9-term SCORE gate EXACTLY, including that !nearTrench sits OUTSIDE the CANCEL_IN_PROGRESS_SHOT toggle (trench proximity ALWAYS aborts a shot even with the flag off). Port the zone guards (teleop: leaving the alliance zone flips SCORE->PREPARE_FEED; auto: just wait — autos must not surprise-flip). Port smartHoodPrepareScoreRequest (hood idles when !localizationHealthy || nearTrench — a real collision interlock). Port the FALLBACK routing (health picks the pipeline; the guards prevent interrupting an in-progress shot). Note feeding checks health.isLocalizationHealthy() while scoring checks localization.isTrustworthy() — deliberately different bars, preserve both. GATE: full teleop scoring and feeding on a real field with real tags. THIS IS THE 'ROBOT WORKS' MILESTONE — everything after is auto.
19. STEP 18 — TRAILBLAZER. Port the ~8 classes + PidPathFollower + HeuristicPathTracker(PoseErrorTolerance(0.5, 10)) + translation PID(3.5,0,0) + rotation PID(7.5,0,0, continuous input). Then BumpCrossingFollower (the ~60-line decorator forcing vx to +/-4 m/s while preserving vy/omega). Preserve all five load-bearing capabilities: sticky index-based markers, .forever() segments that never atGoal, supplier-backed dynamic waypoints, point-overrides-segment constraint resolution, resume-at-arbitrary-index. Preserve the mixed-unit quirk (point-level angular constraints are RAW radians while segment-level use rotationsToRadians) — do not 'normalize'. Port Point with ROTATIONAL pathflip. Validate with a TestAuto-style straight-line/turn/circle smoke test before any real routine.
20. STEP 19 — AUTOS. AutoSelector/Autos with the enabled-lock, recreate-on-change, and the staged pose-reset loop (three guards: !hasEnabledAuto latch, RESET_POSE_FOR_AUTO, and (sim || isAutonomous || isFMSAttached)). DoNothingAuto FIRST (it still homes the deploy and hood — essential, since the default selection must leave mechanisms homed for teleop; and note its Pose2d.kZero starting point will slam the pose to origin while staged in autonomous). Then StuckOnBallRecovery (fix the static shared Debouncer). Then LEFT/RIGHT NormalAuto. TREAT THE 3-CYCLE AUTO AS A FROM-SCRATCH DESIGN informed by 581's structure — every waypoint is 581-field-and-robot specific and copying coordinates will not work. What you ARE porting is the STRUCTURE: the marker-driven state machine, the bump-crossing-as-pose-reset interlock (SHOOT_n requires passedMarker(START_SHOOT_RQ) AND tracker == FLAT_NOT_CROSSING), the collision-adaptive waypoints, and the shoot-exit condition ((timeout(2.0) && !isShooting()) || timeout(3.25)).
21. STEP 20 — CLUSTER MAP (LAST — it is a strategy optimization and the auto works without it). Blocked on obtaining or rewriting the Limelight Python SnapScript, which is a camera-side artifact NOT in the Java repo — without it ClusterMap produces literally nothing. Port GamePieceDetectionCalculator, the llpython read, latency compensation, the inverse-square ball estimate, the 2s memory map, LaneSystem (unit-tested in step 1), and the two decisions. DROP the 1000-tick JIT warmup harness (~40% of the file) unless 5805 reproduces the same midline lag spike. DROP AlignmentCostUtil and getClusterShiftedPoint (both dead). Decide deliberately on the two bugs: safeToTrack's signed comparisons (fixing to abs() makes tracking stricter than what was competed) and the inverted deploy interlock (which has never fired). Wire the ONE binary auto branch (bestLane == LANE_1 -> INTAKE_SECOND_CYCLE_FAR) last.
22. CROSS-CUTTING, THROUGHOUT: (1) Write docs/CATALYST_DELTAS.md as you go — every place the port deliberately differs from 581 (executive ordering, tunables-live-on-robot, applied swerve current limits, fixed bugs). Bringup will be confusing without it. (2) Every PID gain, every table, every voltage, and every homing threshold is 581-hardware-specific. Re-validate on 5805's robot; treat them as starting points. (3) Preserve the DEFECT LIST from the overview as explicit code comments at each site, so the next person knows a behavior is deliberate-and-inherited rather than a new bug. (4) TunableNumber.disableTuning() must be in the competition build path or Catalyst's TunableGains silently overwrites shooter and hood gains from NetworkTables every loop.
