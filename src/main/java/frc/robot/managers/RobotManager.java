package frc.robot.managers;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.system.Timer;
import frc.lib.catalyst.logging.CatalystLog;
import frc.robot.config.DSOptions;
import frc.robot.config.FeatureFlags;
import frc.robot.hood.Hood;
import frc.robot.hood.HoodConfig;
import frc.robot.hub.HubActivity;
import frc.robot.power.PowerManager;
import frc.robot.power.PowerState;
import frc.robot.shooter.Shooter;
import frc.robot.shooter.ShooterConfig;
import org.wpilib.driverstation.RobotState;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.Objects;

/**
 * The robot's brain: the top-level coordinator, ported from team581's {@code
 * frc.robot.robot_manager.RobotManager} (comp-bot, 2026).
 *
 * <p>Plain class, not command-based: {@link #periodic()} runs every loop from {@code
 * Robot.robotPeriodic()} and hand-rolls 581's {@code StateMachineSubsystem} contract —
 * {@code collectInputs()} then {@code getNextState()} then {@code whileInState()}, with {@link
 * #setStateFromRequest} firing {@code afterTransition} once per real transition. Call this
 * <b>before</b> {@link HopperManager#periodic()} each loop: this manager issues the hopper's
 * score/feed/idle request inside {@code whileInState}, and the hopper should act on it the same loop.
 *
 * <p><b>Scope of this port.</b> This is the state machine + interlocks + shoot handshake. The
 * subsystems it owns are {@link Hood} and {@link Shooter}; it reads the {@link HubActivity} shift
 * clock and reaches the deploy/feeder through the injected {@link HopperManager}. Everything 581's
 * RobotManager did with the swerve, localization, vision, power manager, health manager, and field
 * geometry is <b>not injected here</b> (those land with the aiming/localization tasks) — so each of
 * those inputs is a clearly-marked stub method returning the shoot-permissive value, and every
 * swerve/vision/power actuation call from 581 is dropped. The four portable shoot-gate terms —
 * hood at goal, shooter at speed, hub active, deploy not stowed — are real.
 *
 * <p><b>Aiming distance.</b> 581 computed a target distance from the pose estimate and passed it to
 * {@code shooter.scoreRequest(distance)} / {@code hood.scoreRequest(distance)}, which did the table
 * lookups internally. The ported Shooter/Hood take a raw RPS / angle, so this manager does the
 * lookups itself from {@link ShooterConfig} and {@link HoodConfig} (581's ShooterHoodConfig tables)
 * at the distances the robot sets every loop through {@link #setScoringDistanceMeters} and {@link
 * #setFeedingDistanceMeters}; until it does, mid-range defaults are used.
 */
public class RobotManager {

  /** Conservative candidate for normal shots; requires validation on the physical robot. */
  public static final double MAX_NORMAL_SHOT_INCLINATION_DEG = 5.0;

  private DoubleSupplier chassisPitchDeg = () -> 0.0;
  private DoubleSupplier chassisRollDeg = () -> 0.0;
  private double chassisInclinationDeg = Double.NaN;

  /** Live gyro angles in degrees. Missing/nonfinite readings prevent normal shots. */
  public void setChassisInclination(DoubleSupplier pitchDeg, DoubleSupplier rollDeg) {
    chassisPitchDeg = Objects.requireNonNull(pitchDeg);
    chassisRollDeg = Objects.requireNonNull(rollDeg);
  }

  /** Inclination of the chassis up axis from vertical, including simultaneous pitch and roll. */
  static double inclinationDegrees(double pitchDeg, double rollDeg) {
    if (!Double.isFinite(pitchDeg) || !Double.isFinite(rollDeg)) return Double.NaN;
    double vertical = Math.cos(Math.toRadians(pitchDeg)) * Math.cos(Math.toRadians(rollDeg));
    return Math.toDegrees(Math.acos(Math.clamp(vertical, -1.0, 1.0)));
  }

  /** Last per-loop gyro inclination, for shot-blocker telemetry. */
  public double chassisInclinationDeg() { return chassisInclinationDeg; }

  public boolean chassisLevelForShot() {
    return Double.isFinite(chassisInclinationDeg)
        && chassisInclinationDeg <= MAX_NORMAL_SHOT_INCLINATION_DEG;
  }

  /** Explicit stationary manual shuttle: the existing measured feed-table knot, not a pose guess. */
  public static final double MANUAL_FEED_DISTANCE_METERS = 8.71;
  private static final double PRESET_FEED_DISTANCE = MANUAL_FEED_DISTANCE_METERS;
  public static final double MAX_MANUAL_FEED_SPEED_MPS = 0.2;
  public static final double MAX_MANUAL_FEED_TURN_RATE_RADPS = 0.35;
  /** Loaded dips have a wider allowance; overspeed cannot borrow that impact tolerance. */
  static final double RPM_TOLERANCE_FEEDING_OVERSPEED = 150.0;
  private boolean manualShuttleHeld;
  private DoubleSupplier measuredChassisSpeedMps = () -> Double.NaN;
  private double observedChassisSpeedMps = Double.NaN;
  private DoubleSupplier measuredChassisTurnRateRadps = () -> Double.NaN;
  private double observedChassisTurnRateRadps = Double.NaN;

  /** Independent measured motion for stationary manual shuttle; unknown motion prevents feeding. */
  public void setMeasuredChassisSpeedMps(DoubleSupplier speedMps) {
    measuredChassisSpeedMps = Objects.requireNonNull(speedMps);
  }

  /** Translation alone cannot prove stationary: a rapidly spinning robot cannot manual-shuttle. */
  public void setMeasuredChassisTurnRateRadps(DoubleSupplier turnRateRadps) {
    measuredChassisTurnRateRadps = Objects.requireNonNull(turnRateRadps);
  }

  // Default aiming distances (meters), used until the aiming task pushes live pose-derived values.
  // Both are mid-range keys of the ShooterConfig tables so the defaults land on real tuned points.
  private static final double DEFAULT_SCORING_DISTANCE_METERS = 2.79; // DISTANCE_TO_SCORE_RPM key
  private static final double DEFAULT_FEEDING_DISTANCE_METERS = 8.71; // DISTANCE_TO_FEEDING_RPM key

  // 581 isMoving threshold (velocity > 0.2 m/s). No swerve here, so isMoving() is stubbed false.
  private static final double UNJAM_SHOT_DISTANCE_METERS = 3.0; // 581 UNJAM: shooter/hood at literal 3 m.

  private final HopperManager hopperManager;
  private final Hood hood;
  private final Shooter shooter;
  private final HubActivity hubActivity;

  // Replicates 581 shooter.atGoalDebounced(): a falling-edge debounce over the RPM-tolerance check,
  // sized (1/15 s) so a passing ball's momentary RPM dip doesn't read as "not at goal".
  private final Debouncer shooterAtSpeedDebouncer =
      new Debouncer(ShooterConfig.AT_GOAL_DEBOUNCE_SECONDS, DebounceType.FALLING);

  private RobotManagerState state = RobotManagerState.IDLE;
  private double lastTransitionTimestamp = Timer.getTimestamp();

  /** When the flywheel was last asked for a different speed (by more than the shooting tolerance). */
  private double commandedRpmChangedAt = Double.NEGATIVE_INFINITY;

  private double scoringDistanceMeters = DEFAULT_SCORING_DISTANCE_METERS;
  private double feedingDistanceMeters = DEFAULT_FEEDING_DISTANCE_METERS;

  // 581 trenchOverride: driver force to treat "near trench" as false. nearTrench() itself is stubbed
  // (no field geometry/swerve here), so this currently only documents the intended wiring.
  private boolean trenchOverride = false;

  // The RPM we last commanded the shooter (for the manager-side tolerance ladder — see Shooter.java,
  // which fixes atSpeed() at the tight 50 RPM tolerance and delegates the 50/300/500 ladder here).
  private double commandedRpm = 0.0;
  private double autoWarmupDistanceMeters = Double.NaN;
  private boolean autoWarmupClearForHood;
  private double requestedShotFeedforwardAmps;
  private double appliedShotFeedforwardAmps;
  private double shotRecoveryAssistAmps;
  private double shotSpeedErrorRpm = Double.NaN;
  private double shotFeedforwardSourceFeederAmps = Double.NaN;
  private double shotFeedforwardStateSeconds = Double.NaN;
  // Debounced result of the state-appropriate RPM tolerance check, recomputed each loop.
  private boolean shooterAtSpeedDebounced = false;
  private boolean shooterAtSpeedNow = false;

  // Hood homing is driven to completion once armed (Hood.home() must be called every loop until
  // Hood.hasHomed()). Set by homeShooterHoodRequest().
  private boolean hoodHoming = false;
  private boolean defending;

  // The drive team's rule (2026-10-04): the robot shoots only while a shoot button is pressed. These
  // are the buttons as levels - the driver's shoot, the operator's force shot, the operator's unjam.
  // A press starts its pipeline (holdShoot and the others); endUnheldRequest ends it once the button
  // is no longer down. 581 latches all three; an autonomous routine, which has no button, still does.
  private boolean shootHeld = false;
  /** Explicit hub-only and shuttle-only controls, alongside normal RT's zone-aware shootHeld. */
  private boolean scoreHeld = false;
  private boolean shuttleHeld = false;
  private boolean forceShootHeld = false;
  /** The force shot's distance: the driver's fixed one, or an auto preset shot's. */
  private double forceScoreDistanceMeters = ShooterConfig.FORCE_SCORING_DISTANCE_METERS;
  /** When a tapped unjam ends, on Timer.getTimestamp(); NaN when none is running. */
  private double unjamUntil = Double.NaN;
  /** Whether the robot may warm up for a shot by itself; see {@link #setAutoWarmup}. */
  private BooleanSupplier autoWarmup = () -> true;

  /**
   * Builds the coordinator.
   *
   * @param hopperManager the fuel-path coordinator (also the path to the deploy and feeder)
   * @param hood the shooter hood (owned here)
   * @param shooter the flywheel shooter (owned here)
   * @param hubActivity the hub shift clock (read-only)
   */
  public RobotManager(
      HopperManager hopperManager, Hood hood, Shooter shooter, HubActivity hubActivity) {
    this.hopperManager = hopperManager;
    this.hood = hood;
    this.shooter = shooter;
    this.hubActivity = hubActivity;
  }

  // ==========================================================================================
  // Per-loop entry point
  // ==========================================================================================

  /**
   * Runs one loop of the coordinator. Call once per loop from {@code Robot.robotPeriodic()}, before
   * {@link HopperManager#periodic()}.
   */
  public void periodic() {
    if (RobotState.isAutonomous()) ShooterConfig.clearManualScoringRpm();
    if (!RobotState.isTeleop() || !RobotState.isEnabled()) manualShuttleHeld = false;
    collectInputs();
    // A disabled mode ends a shot even when its button was held when the mode stopped.
    if (!RobotState.isEnabled()) {
      idleRequest();
    }
    // Before the state machine: a request nobody holds any more never reaches whileInState.
    endUnheldRequest();
    setStateFromRequest(defending ? RobotManagerState.IDLE : getNextState(state));
    whileInState(state);
    requestPowerWhileIn(state);
    driveHoodHoming();
    logTelemetry();
  }

  private void collectInputs() {
    chassisInclinationDeg = inclinationDegrees(chassisPitchDeg.getAsDouble(), chassisRollDeg.getAsDouble());
    observedChassisSpeedMps = measuredChassisSpeedMps.getAsDouble();
    observedChassisTurnRateRadps = measuredChassisTurnRateRadps.getAsDouble();
    // Recompute the debounced "shooter at speed" against the state-appropriate RPM tolerance. Uses
    // last loop's commandedRpm — matching 581's collectInputs-before-actuation ordering.
    //
    // The voltage simulation needs a wider preparation floor and omits additive shot feedforward.
    // It verifies sequencing, not hardware tracking. Active scoring keeps the same asymmetric window.
    boolean rawAtSpeed = shooterSpeedInWindow(shooter.getVelocityRps() * 60.0, commandedRpm,
        state, org.wpilib.framework.RobotBase.isSimulation());
    // Keep the driver's established teleop window. Authored auto volleys must not keep feeding
    // above their normal entry-speed allowance after a recovery/load transition.
    if (RobotState.isAutonomous() && (state == RobotManagerState.SCORE
        || state == RobotManagerState.FALLBACK_SCORE || state == RobotManagerState.FORCE_SCORE)) {
      rawAtSpeed &= shooter.getVelocityRps() * 60.0 <= commandedRpm + ShooterConfig.RPM_TOLERANCE;
    }
    shooterAtSpeedNow = rawAtSpeed;
    // The debounce rides through a ball's dip at one speed. Across a change of speed it would carry
    // the old speed's answer - "at 250 RPM" for three loops after the shot asks for 1700 - and a
    // gate with nothing else to wait for fed Fuel into an idling wheel.
    boolean sameSpeedLongEnough =
        Timer.getTimestamp() - commandedRpmChangedAt >= ShooterConfig.AT_GOAL_DEBOUNCE_SECONDS;
    shooterAtSpeedDebounced =
        shooterAtSpeedDebouncer.calculate(rawAtSpeed) && (rawAtSpeed || sameSpeedLongEnough);
  }

  // ==========================================================================================
  // State machine core (hand-rolled StateMachineSubsystem contract)
  // ==========================================================================================

  private void setStateFromRequest(RobotManagerState newState) {
    if (defending) newState = RobotManagerState.IDLE;
    // Self-request is a no-op so afterTransition does not re-fire while parked (581 semantics).
    if (state == newState) {
      return;
    }
    state = newState;
    lastTransitionTimestamp = Timer.getTimestamp();
    afterTransition(newState);
  }

  private RobotManagerState getNextState(RobotManagerState currentState) {
    return switch (currentState) {
      // UNJAM holds for its tap's time; warmup holds until requested out (endUnheldRequest).
      case UNJAM, WARMUP_FEED -> currentState;

      // Manual aim bypasses pose/heading, but cannot keep transporting at a persistently bad speed.
      case FORCE_SCORE -> shooterAtSpeedDebounced
          ? currentState : RobotManagerState.PREPARE_FORCE_SCORE;

      case PREPARE_FORCE_SCORE -> {
        // Tuning path: only raw mechanism readiness, no pose/hub/trench/swerve checks.
        if (shooterAtSpeedNow && shooterAtSpeedDebounced && hood.atGoal()) {
          yield RobotManagerState.FORCE_SCORE;
        }
        yield currentState;
      }

      case IDLE -> autoWarmupCondition() ? RobotManagerState.WARMUP_SCORE : currentState;

      // Perfectly symmetric with the IDLE rule — no hysteresis (581). In auto a warm-up is the
      // routine's own request and stands until the routine asks for something else: the driver's
      // assist level, which autoWarmupCondition answers with, has nothing to say about it.
      case WARMUP_SCORE ->
          (autoWarmupCondition() || RobotState.isAutonomous()) ? currentState : RobotManagerState.IDLE;

      case PREPARE_FALLBACK_SCORE, FALLBACK_SCORE -> {
        // In pit functionality we don't care about anything but raw mechanism state.
        if (DSOptions.PIT_FUNCTIONALITY.getAsBoolean()) {
          yield (shooterAtSpeedDebounced && hood.atGoal())
              ? RobotManagerState.FALLBACK_SCORE
              : RobotManagerState.PREPARE_FALLBACK_SCORE;
        }
        // Note !isMoving() is REQUIRED — no shoot-on-the-move when blind. This arm is bidirectional:
        // FALLBACK_SCORE drops back the instant any term fails, regardless of CANCEL_IN_PROGRESS_SHOT.
        yield (!isMoving() && swerveAtGoal() && shooterAtSpeedDebounced && hood.atGoal())
            ? RobotManagerState.FALLBACK_SCORE
            : RobotManagerState.PREPARE_FALLBACK_SCORE;
      }

      case PREPARE_FALLBACK_FEED, FALLBACK_FEED -> {
        // Y recovers live distance/aim without a re-press. The explicit manual chord stays manual.
        if (shuttleHeld && !manualShuttleHeld && shuttleTrackingUsable()) {
          yield RobotManagerState.PREPARE_FEED;
        }
        // A blind fallback is driver-aimed and stationary, with normal wheel/hood readiness.
        yield manualFeedBlocker() == null ? RobotManagerState.FALLBACK_FEED
            : RobotManagerState.PREPARE_FALLBACK_FEED;
      }

      case PREPARE_SCORE -> {
        logScoringTransition();
        if (!localizationHealthy() || !localizationTrustworthy()) yield currentState;
        // ZONE GUARD: in teleop, leaving the alliance zone auto-flips scoring into feeding; in AUTO
        // it just waits (autos must not surprise-flip). So does the driver's hub-only button
        // (zoneFlipsToFeed): the robot does not choose for it.
        if (!isInAllianceZone()) {
          if (zoneFlipsToFeed()) {
            yield RobotManagerState.PREPARE_FEED;
          }
          yield currentState;
        }
        yield scoreGate() ? RobotManagerState.SCORE : currentState;
      }

      case SCORE -> {
        logScoringTransition();
        // Driver yaw ownership and post-turn vision reacquisition are mandatory, even when the
        // optional in-progress heading cancellation is off. PREPARE keeps the same wheel goal.
        if (normalScoreSteeringBlocker() != null) yield RobotManagerState.PREPARE_SCORE;
        // Losing the pose or tilting always stops transport, including with cancellation disabled.
        if (!localizationHealthy() || !localizationTrustworthy() || !chassisLevelForShot()) {
          yield RobotManagerState.PREPARE_SCORE;
        }
        // Wheel readiness is mandatory. The optional cancellation flag controls aiming/path terms,
        // not a sustained fast or slow wheel; the falling debounce still bridges brief ball impacts.
        if (!shooterAtSpeedDebounced || !hubActive()) yield RobotManagerState.PREPARE_SCORE;
        if (!isInAllianceZone()) {
          if (zoneFlipsToFeed()) {
            yield RobotManagerState.PREPARE_FEED;
          }
          // A hub-only shot that has left the zone stops feeding and waits to come back.
          yield scoreHeld ? RobotManagerState.PREPARE_SCORE : currentState;
        }
        // Continuous re-check: stay in SCORE only while the re-check holds (or the cancel flag is
        // off), AND never near the trench - which is OUTSIDE the CANCEL_IN_PROGRESS_SHOT toggle
        // and always aborts a shot, even with the flag off.
        boolean stay =
            (!FeatureFlags.CANCEL_IN_PROGRESS_SHOT.getAsBoolean() || scoreRecheck())
                && !nearTrench();
        yield stay ? currentState : RobotManagerState.PREPARE_SCORE;
      }

      case PREPARE_FEED -> {
        if (shuttleHeld && manualFeedHeld() && !manualShuttleHeld && !shuttleTrackingUsable()) {
          yield RobotManagerState.PREPARE_FALLBACK_FEED;
        }
        logFeedTransition();
        if (!localizationHealthy() || (shootHeld && !localizationTrustworthy())) yield currentState;
        // Inverse zone guard: entering the alliance zone flips feeding back to scoring, unconditional
        // in both auto and teleop (581) - except under the driver's shuttle-only button.
        if (isInAllianceZone() && zoneFlipsToScore()) {
          yield RobotManagerState.PREPARE_SCORE;
        }
        yield feedGate() ? RobotManagerState.FEED : currentState;
      }

      case FEED -> {
        if (shuttleHeld && manualFeedHeld() && !manualShuttleHeld && !shuttleTrackingUsable()) {
          yield RobotManagerState.PREPARE_FALLBACK_FEED;
        }
        if (!localizationHealthy() || !validFeedingDistance() || !chassisLevelForShot()
            || (shootHeld && !localizationTrustworthy())) yield RobotManagerState.PREPARE_FEED;
        // 581 defect, kept deliberately: the zone guard runs BEFORE logFeedTransition() here (the
        // reverse of PREPARE_FEED), so the log is skipped on the frame it flips to scoring.
        if (isInAllianceZone() && zoneFlipsToScore()) {
          yield RobotManagerState.PREPARE_SCORE;
        }
        logFeedTransition();
        // A sustained speed loss launches short even if optional heading/path cancellation is off.
        // The existing falling-edge debounce rides through individual ball impacts; PREPARE then
        // waits for the tighter entry tolerance before resuming the same held shuttle request.
        if (!shooterAtSpeedDebounced) yield RobotManagerState.PREPARE_FEED;
        boolean stay = !FeatureFlags.CANCEL_IN_PROGRESS_SHOT.getAsBoolean() || feedRecheck();
        yield stay ? currentState : RobotManagerState.PREPARE_FEED;
      }

      default -> currentState;
    };
  }

  private void afterTransition(RobotManagerState newState) {
    // NOTE: 581 also commanded vision / swerve here. Those are not injected in this port (the aim
    // answers through AimingStatus instead), so the shooter + hood actuations and the power request
    // survive. The hopper is "controlled separately" — never touched in afterTransition, only in
    // whileInState — exactly as 581 does.
    requestPower(newState);
    // The feeder-current feedforward belongs to the shooting states, which set it every loop. Left
    // standing when a shot drops back to PREPARE it holds the wheel above its speed - 10 to 27 A is
    // 200 to 540 RPM at this robot's gain - and the 50 RPM gate then never opens again while the
    // button is held.
    shooter.setFeedforwardAmps(0.0);
    requestedShotFeedforwardAmps = 0.0;
    appliedShotFeedforwardAmps = 0.0;
    shotSpeedErrorRpm = Double.NaN;
    shotFeedforwardSourceFeederAmps = Double.NaN;
    shotFeedforwardStateSeconds = Double.NaN;
    switch (newState) {
      case IDLE -> {
        idleShooterAndHood();
      }
      case PREPARE_FORCE_SCORE -> {
        commandShooter(scoreRpm(forceScoreDistanceMeters));
        hood.setAngleDeg(hoodDeg());
      }
      case FORCE_SCORE -> {
        commandShooter(scoreRpm(forceScoreDistanceMeters));
        hood.setAngleDeg(hoodDeg());
      }
      case WARMUP_SCORE -> {
        commandShooter(warmupScoreRpm()); // prepare-spin at the upcoming auto shot distance
        prepareWarmupHood();
      }
      case PREPARE_SCORE -> {
        commandShooter(scoreRpm());
        // 581 does NOT command the hood in afterTransition(PREPARE_SCORE) — only whileInState, via
        // the smart (trench/health-gated) hood request. Matched here.
      }
      case SCORE -> {
        commandShooter(scoreRpm());
        hood.setAngleDeg(hoodDeg());
      }
      case WARMUP_FEED -> {
        commandShooter(feedRpm());
        hood.idle();
      }
      case PREPARE_FEED -> {
        commandShooter(feedRpm());
        hood.setAngleDeg(hoodDeg());
      }
      case FEED -> {
        commandShooter(feedRpm());
        hood.setAngleDeg(hoodDeg());
      }
      case PREPARE_FALLBACK_SCORE -> {
        commandShooter(scoreRpm());
        hood.setAngleDeg(hoodDeg());
      }
      case FALLBACK_SCORE -> {
        commandShooter(scoreRpm());
        hood.setAngleDeg(hoodDeg());
      }
      case PREPARE_FALLBACK_FEED -> {
        commandShooter(feedRpm(PRESET_FEED_DISTANCE));
        hood.setAngleDeg(hoodDeg());
      }
      case FALLBACK_FEED -> {
        commandShooter(feedRpm(PRESET_FEED_DISTANCE));
        hood.setAngleDeg(hoodDeg());
      }
      case UNJAM -> {
        hopperManager.unjamRequest();
        commandShooter(scoreRpm(UNJAM_SHOT_DISTANCE_METERS)); // 581: shooter/hood at a literal 3 m.
        hood.setAngleDeg(hoodDeg());
      }
    }
  }

  private void whileInState(RobotManagerState currentState) {
    switch (currentState) {
      case IDLE -> {
        idleShooterAndHood();
        hopperManager.idleRequest();
      }
      case PREPARE_SCORE -> {
        commandShooter(scoreRpm());
        smartHoodPrepareScore();
        hopperManager.prepareScoreRequest(nearShotSpeed(shooter.getVelocityRps() * 60.0, commandedRpm));
      }
      case SCORE -> {
        commandShooter(scoreRpm());
        applyShootingFeedforward();
        hood.setAngleDeg(hoodDeg());
        hopperManager.scoreRequest(shouldBeastMode());
      }
      case FORCE_SCORE -> {
        commandShooter(scoreRpm(forceScoreDistanceMeters));
        applyShootingFeedforward();
        hood.setAngleDeg(hoodDeg());
        hopperManager.scoreRequest(shouldBeastMode());
      }
      case PREPARE_FEED -> {
        commandShooter(feedRpm());
        hood.setAngleDeg(hoodDeg());
        hopperManager.idleRequest();
      }
      case FEED -> {
        commandShooter(feedRpm());
        applyShootingFeedforward();
        hood.setAngleDeg(hoodDeg());
        hopperManager.feedRequest();
      }
      case PREPARE_FALLBACK_SCORE -> {
        commandShooter(scoreRpm());
        // 581 smart-gates the hood on motion here: down while moving, up while stopped.
        if (isMoving()) {
          hood.idle();
        } else {
          hood.setAngleDeg(hoodDeg());
        }
        hopperManager.prepareScoreRequest(nearShotSpeed(shooter.getVelocityRps() * 60.0, commandedRpm));
      }
      case FALLBACK_SCORE -> {
        commandShooter(scoreRpm());
        applyShootingFeedforward();
        hood.setAngleDeg(hoodDeg());
        hopperManager.scoreRequest(shouldBeastMode());
      }
      case PREPARE_FALLBACK_FEED -> {
        commandShooter(feedRpm(PRESET_FEED_DISTANCE));
        hood.setAngleDeg(hoodDeg());
        hopperManager.idleRequest(); // 581 leaves the hopper untouched here; idled for safety.
      }
      case FALLBACK_FEED -> {
        commandShooter(feedRpm(PRESET_FEED_DISTANCE));
        applyShootingFeedforward();
        hood.setAngleDeg(hoodDeg());
        hopperManager.feedRequest();
      }
      case WARMUP_SCORE -> {
        commandShooter(warmupScoreRpm());
        prepareWarmupHood();
        hopperManager.idleRequest();
      }
      case WARMUP_FEED -> {
        commandShooter(feedRpm());
        hood.idle();
        hopperManager.idleRequest();
      }
      case PREPARE_FORCE_SCORE -> {
        commandShooter(scoreRpm(forceScoreDistanceMeters));
        hood.setAngleDeg(hoodDeg());
        hopperManager.prepareScoreRequest(nearShotSpeed(shooter.getVelocityRps() * 60.0, commandedRpm));
      }
      case UNJAM -> {
        // 581 has no whileInState for UNJAM; the hopper unjam was latched in afterTransition.
      }
      default -> {}
    }
  }

  // ==========================================================================================
  // Shoot gate + warmup condition
  // ==========================================================================================

  /** Begin compaction at 90% of shot speed; the tighter feeding readiness gate is separate. */
  static boolean nearShotSpeed(double measuredRpm, double targetRpm) {
    return Double.isFinite(measuredRpm) && Double.isFinite(targetRpm) && targetRpm > 0.0
        && measuredRpm >= 0.90 * targetRpm && measuredRpm <= 1.05 * targetRpm;
  }

  /**
   * The 9-term shoot gate (PREPARE_SCORE -> SCORE). Four terms are real and portable now: shooter at
   * speed, hood at goal, hub active, deploy not stowed. The swerve/localization/IMU/trench terms are
   * stubbed shoot-permissive until those subsystems are injected (see the stub methods below).
   */
  private boolean scoreGate() {
    return scoreBlocker() == null;
  }

  /**
   * The first of the score gate's terms that fails, named the way the driver's screen shows it, or
   * null when the gate is open. The order is 581's, so the first failing term is the one their gate
   * would have stopped on.
   */
  private String scoreBlocker() {
    String steering = normalScoreSteeringBlocker();
    if (steering != null) return steering;
    if (!localizationHealthy()) return "POSE LOST";
    if (!Double.isFinite(chassisInclinationDeg)) return "IMU NOT READY";
    if (!chassisLevelForShot()) return "ROBOT TILTED";
    if (!swerveAtGoal()) return "HEADING";
    if (swerveMovingBeyondSafeSpeed()) return "MOVING TOO FAST";
    if (swerveDriverStillDecidingSotm()) return "STEADY THE STICK";
    if (!imuAccelerationLowEnoughToShoot()) return "ROBOT BUMPED";
    if (!shooterAtSpeedNow || !shooterAtSpeedDebounced) return "SPIN-UP";
    if (!hood.atGoal()) return "HOOD";
    if (!localizationTrustworthy()) return "POSE NOT TRUSTED";
    if (!hubActive()) return "HUB OFF";
    if (nearTrench()) return "NEAR TRENCH";
    // No "deploy stowed" term. There was one, from when the intake rested out; since it rests in
    // (2026-10-06) it could never clear: PREPARE leaves the hopper idle, the idle hopper keeps the
    // intake in, and only SCORE - which this gate was holding - brings it out.
    return null;
  }

  /** The first of the feed gate's terms that fails, or null when it is open. */
  private String feedBlocker() {
    if (!localizationHealthy()) return "POSE LOST";
    if (!validFeedingDistance()) return "FEED RANGE UNKNOWN";
    if (shootHeld && !localizationTrustworthy()) return "POSE NOT TRUSTED";
    if (!Double.isFinite(chassisInclinationDeg)) return "IMU NOT READY";
    if (!chassisLevelForShot()) return "ROBOT TILTED";
    if (!swerveAtGoal()) return "HEADING";
    if (swerveMovingBeyondSafeSpeed()) return "MOVING TOO FAST";
    // Entry may not borrow a true falling-edge debounce from the looser active-shot tolerance.
    if (!shooterAtSpeedNow || !shooterAtSpeedDebounced) return "SPIN-UP";
    if (!isInSafeFeedingLocation()) return "FEED PATH BLOCKED";
    if (!hood.atGoal(Hood.FEEDING_TOLERANCE_DEG)) return "HOOD";
    return null;
  }

  private String manualFeedBlocker() {
    if (!manualFeedHeld()) return "HOLD MANUAL SHUTTLE";
    if (!Double.isFinite(observedChassisSpeedMps) || observedChassisSpeedMps < 0.0) return "DRIVE SPEED UNKNOWN";
    if (!Double.isFinite(observedChassisTurnRateRadps)) return "DRIVE SPEED UNKNOWN";
    if (observedChassisSpeedMps > MAX_MANUAL_FEED_SPEED_MPS
        || Math.abs(observedChassisTurnRateRadps) > MAX_MANUAL_FEED_TURN_RATE_RADPS) return "STOP TO SHUTTLE";
    if (!Double.isFinite(chassisInclinationDeg)) return "IMU NOT READY";
    if (!chassisLevelForShot()) return "ROBOT TILTED";
    if (!shooterAtSpeedNow || !shooterAtSpeedDebounced) return "SPIN-UP";
    if (!hood.atGoal(Hood.FEEDING_TOLERANCE_DEG)) return "HOOD";
    return null;
  }

  /** What is holding the current state back from shooting, for the driver's screen; "" when nothing is. */
  public String blockedBy() {
    String blocker = switch (state) {
      case PREPARE_FORCE_SCORE -> !shooterAtSpeedNow || !shooterAtSpeedDebounced
          ? "SPIN-UP" : hood.atGoal() ? null : "HOOD";
      case PREPARE_SCORE -> normalScoreSteeringBlocker() != null ? normalScoreSteeringBlocker()
          : !localizationHealthy() ? "POSE LOST"
          : isInAllianceZone() ? scoreBlocker() : "OUT OF ZONE";
      case PREPARE_FEED -> feedBlocker();
      case PREPARE_FALLBACK_SCORE -> {
        if (isMoving()) yield "STOP TO SHOOT (NO POSE)";
        if (!swerveAtGoal()) yield "HEADING";
        if (!shooterAtSpeedDebounced) yield "SPIN-UP";
        yield hood.atGoal() ? null : "HOOD";
      }
      case PREPARE_FALLBACK_FEED -> {
        yield manualFeedBlocker();
      }
      default -> null;
    };
    return blocker == null ? "" : blocker;
  }

  /**
   * The SCORE-stay re-check: the 8 gate terms that live inside the CANCEL_IN_PROGRESS_SHOT toggle
   * (581). {@code !nearTrench()} is checked by the caller OUTSIDE the toggle, so it always aborts.
   */
  private boolean scoreRecheck() {
    return swerveAtGoal()
        && !swerveMovingBeyondSafeSpeed()
        && !swerveDriverStillDecidingSotm()
        && imuAccelerationLowEnoughToShoot()
        && shooterAtSpeedDebounced
        && localizationTrustworthy()
        && hood.atGoal()
        && hubActive();
  }

  /**
   * The 6-term feed gate (PREPARE_FEED -> FEED). Feeding uses {@code health.isLocalizationHealthy()}
   * rather than scoring's {@code isTrustworthy()}, checks a safe-feed-location term, and does NOT
   * check IMU acceleration, SOTM, hub activity, or the trench (581).
   */
  private boolean feedGate() {
    return feedBlocker() == null;
  }

  /** The FEED-stay re-check (581). */
  private boolean feedRecheck() {
    return shooterAtSpeedDebounced
        && !swerveMovingBeyondSafeSpeed()
        && isInSafeFeedingLocation()
        && swerveAtGoal()
        && hood.atGoal(Hood.FEEDING_TOLERANCE_DEG)
        && localizationHealthy();
  }

  /**
   * Whether the robot warms up by itself now: 581's condition, and only where the drive team has
   * asked for it ({@link #setAutoWarmup}). The warm-up spins the shooter with no button held, and the
   * aim turns the robot and caps its speed for it, so it is something the robot does to the driver.
   */
  private boolean autoWarmupCondition() {
    return !defending && autoWarmup.getAsBoolean() && warmupScoreCondition();
  }

  /**
   * A shot is likely soon: the hopper is full, the robot is in our zone and roughly facing the hub -
   * 581's warm-up condition, whether or not the robot is allowed to act on it. Nothing here moves the
   * robot or spins anything; it is for what may get ready quietly (the cameras' hub-tag solve).
   */
  public boolean shotLikelySoon() {
    return warmupScoreCondition();
  }

  /**
   * Whether the robot may warm up for a shot by itself. True by default, which is 581's robot.
   * Numbers answers with its assist level: at FULL it warms up as 581's does; below that the shooter,
   * the heading and the speed wait for the driver's shoot button.
   */
  public void setAutoWarmup(BooleanSupplier allowed) {
    autoWarmup = allowed;
  }

  /** The 6-term IDLE -> WARMUP_SCORE condition (581), symmetric with the WARMUP_SCORE-stay rule. */
  private boolean warmupScoreCondition() {
    return RobotState.isTeleopEnabled()
        && hopperManager.isFull()
        && isInAllianceZone()
        && !hopperManager.isIntaking()
        && FeatureFlags.SMART_WARMUP.getAsBoolean()
        && swerveNearGoalAngle(); // TODO(aiming): swerve.isNear(scoringParameters.goalAngle(), 90)
  }

  /**
   * 581 smartHoodPrepareScoreRequest(): a safety interlock — keep the hood DOWN near the trench (it
   * would hit the trench structure) or when blind, otherwise raise it to the scoring angle.
   */
  private void smartHoodPrepareScore() {
    if (nearTrench()) {
      hood.idle();
    } else if (localizationHealthy()) {
      hood.setAngleDeg(hoodDeg());
    } else if (RobotState.isAutonomous() && autoWarmupClearForHood
        && Double.isFinite(autoWarmupDistanceMeters)) {
      // Preparation is not permission to feed. A physically clear autonomous return can raise
      // to its planned shot angle while camera-qualified aiming is still being acquired.
      hood.setAngleDeg(HoodConfig.DISTANCE_TO_SCORE_DEG.get(autoWarmupDistanceMeters)
          + ShooterConfig.hoodOffsetDeg());
    } else {
      hood.idle();
    }
  }

  // ==========================================================================================
  // Shooter setpoint + feedforward helpers
  // ==========================================================================================

  /**
   * The one place a shooter speed is commanded, and therefore the one place the two bounds 581
   * declared can actually be applied.
   *
   * <p>Both existed as constants and neither was ever read. {@code MAX_SAFE_RPM} is described in its
   * own javadoc as "hard clamp applied to both shooting and feeding RPM", and nothing clamped: a bad
   * table entry or a units slip reached the flywheel unbounded. Today's tables top out at 2500 RPM so
   * 6000 was never in reach, which is exactly why nobody noticed the backstop was not there — a safety
   * bound that is only tested by the thing it guards against is not a bound.
   *
   * <p>{@code PIT_FUNCTIONALITY} is the DS switch for spinning the shooter on a cart, and
   * {@code PIT_FUNCTIONALITY_RPM} is the speed it is meant to be limited to. Without it, pit-mode
   * testing ran at whatever the distance table asked for, next to whoever was standing there.
   */
  private void commandShooter(double rpm) {
    // Shot helpers apply the roller conversion and their trims once; idle keeps its exact speed.
    double commanded = rpm;
    // Never on a field: left on from the pit it is an 800 RPM shot all match.
    if (DSOptions.PIT_FUNCTIONALITY.get() && !RobotState.isFMSAttached()) {
      // A cap, not an override: a state that wants the wheels stopped still gets them stopped.
      commanded = Math.min(commanded, ShooterConfig.PIT_FUNCTIONALITY_RPM);
    }
    commanded = Math.min(commanded, ShooterConfig.MAX_SAFE_RPM);
    if (Math.abs(commanded - commandedRpm) > ShooterConfig.TARGET_CHANGE_RESET_RPM) {
      commandedRpmChangedAt = Timer.getTimestamp();
    }
    commandedRpm = commanded;
    shooter.setTarget(commanded / 60.0);
    // Clear the previous volley load floor during readiness pauses. Additional torque is bounded,
    // only requested below target, and still subject to unchanged native/current safeguards.
    shotRecoveryAssistAmps = state == RobotManagerState.IDLE || state == RobotManagerState.UNJAM
        ? 0.0 : ShooterConfig.recoveryAssistAmps(shooter.getVelocityRps() * 60.0, commandedRpm);
    requestedShotFeedforwardAmps = shotRecoveryAssistAmps;
    appliedShotFeedforwardAmps = shotRecoveryAssistAmps;
    shooter.setFeedforwardAmps(shotRecoveryAssistAmps);
  }

  private void idleShooterAndHood() {
    // Normal idle retains the recorded idle RPM. Defense explicitly stops the underlying shooter
    // target/feedforward; merely returning to the IDLE state would keep warm-idle spinning.
    commandShooter(defending ? 0.0 : ShooterConfig.IDLE_RPM);
    if (defending) shooter.idle();
    shooter.setFeedforwardAmps(0.0);
    hood.idle();
  }

  /**
   * The shooter torque-current feedforward floor (581 Shooter.collectInputs / updateHopperState),
   * applied only in the actively-shooting states. Base = feeder-current table lookup; a
   * time-limited floor is raised over it for the first moments after entering the state. Branch order
   * is load-bearing: once past the 0.7 s window the 0.1 s branch is also false, so it degrades to
   * the raw table. A separate bounded shortfall assist vanishes at or above the requested speed.
   */
  private void applyShootingFeedforward() {
    // A feeder current that is not a number would come back from the table as NaN (InterpolatingTable
    // answers NaN for NaN since Catalyst 2.0.0-alpha.5) and reach the shooter as a feedforward; read as 0.
    double feederAmps = hopperManager.feeder.getAverageCurrentAmps();
    double base = ShooterConfig.FEEDER_CURRENT_TO_SHOOTER_FEED_FORWARD.get(
        Double.isFinite(feederAmps) ? feederAmps : 0.0);
    double sec = timeInState();
    shotFeedforwardSourceFeederAmps = feederAmps;
    shotFeedforwardStateSeconds = sec;
    double ff;
    if (sec <= ShooterConfig.FULL_HOPPER_FF_WINDOW_SECONDS && hopperManager.isFull()) {
      ff = Math.max(base, ShooterConfig.FULL_HOPPER_INITIAL_FF);
    } else if (sec <= ShooterConfig.LOW_HOPPER_FF_WINDOW_SECONDS) {
      ff = Math.max(base, ShooterConfig.LOW_HOPPER_INITIAL_FF);
    } else {
      ff = base;
    }
    double measuredRpm = shooter.getVelocityRps() * 60.0;
    shotSpeedErrorRpm = measuredRpm - commandedRpm;
    shotRecoveryAssistAmps = ShooterConfig.recoveryAssistAmps(measuredRpm, commandedRpm);
    requestedShotFeedforwardAmps = (Double.isFinite(ff) ? ff : 0.0) + shotRecoveryAssistAmps;
    appliedShotFeedforwardAmps = RobotState.isAutonomous()
        ? ShooterConfig.limitShotFeedforwardAmps(requestedShotFeedforwardAmps, measuredRpm, commandedRpm)
        : requestedShotFeedforwardAmps;
    shooter.setFeedforwardAmps(appliedShotFeedforwardAmps);
  }

  private double scoreRpm() {
    return scoreRpm(scoringDistanceMeters);
  }

  /** Upcoming autonomous shot only: prespin never requests feed, hood motion or a drive cap. */
  public void setAutoWarmupDistanceMeters(double distanceMeters) {
    autoWarmupDistanceMeters = Double.isFinite(distanceMeters) && distanceMeters > 0
        ? distanceMeters : Double.NaN;
    autoWarmupClearForHood = false;
  }

  /** Only the path's measured full-body/level clearance opens anticipatory hood preparation. */
  public void setAutoWarmupClearForHood(boolean clear) {
    autoWarmupClearForHood = clear;
  }

  /** Authored return has passed its full-body and measured level clearance checkpoint. */
  public boolean autonomousReturnClear() {
    return RobotState.isAutonomous() && autoWarmupClearForHood;
  }

  private void prepareWarmupHood() {
    if (RobotState.isAutonomous() && autoWarmupClearForHood) smartHoodPrepareScore();
    else hood.idle();
  }

  private double warmupScoreRpm() {
    return RobotState.isAutonomous() && Double.isFinite(autoWarmupDistanceMeters)
        ? scoreRpm(autoWarmupDistanceMeters) : scoreRpm();
  }

  private double scoreRpm(double distanceMeters) {
    double baseline = ShooterConfig.scoringRpm(distanceMeters);
    if (state == RobotManagerState.UNJAM) return baseline;
    return ShooterConfig.manualScoringRpm(baseline,
        RobotState.isAutonomous());
  }

  private boolean validFeedingDistance() {
    return Double.isFinite(feedingDistanceMeters) && feedingDistanceMeters > 0;
  }

  private boolean shuttleTrackingUsable() {
    return localizationHealthy() && validFeedingDistance();
  }

  private boolean manualFeedHeld() {
    return (manualShuttleHeld || shuttleHeld) && RobotState.isTeleop() && RobotState.isEnabled();
  }

  private double effectiveFeedingDistanceMeters() {
    return Double.isFinite(feedingDistanceMeters) && feedingDistanceMeters > 0
        ? feedingDistanceMeters : PRESET_FEED_DISTANCE;
  }

  private double feedRpm() {
    return feedRpm(effectiveFeedingDistanceMeters());
  }

  private double feedRpm(double distanceMeters) {
    return ShooterConfig.feedingRpm(distanceMeters);
  }

  /** Scoring time of flight for the hub-active gate, from the (real) ShooterConfig table. */
  private double scoreTimeOfFlight() {
    return Double.isFinite(scoringDistanceMeters) && scoringDistanceMeters > 0.0
        ? ShooterConfig.DISTANCE_TO_SCORE_TOF.get(scoringDistanceMeters) : Double.NaN;
  }

  /** Hardware window: tight entry, wider impact dip, and a smaller active-scoring overspeed limit. */
  static boolean shooterSpeedInWindow(double measuredRpm, double targetRpm,
      RobotManagerState state, boolean simulation) {
    if (!Double.isFinite(measuredRpm) || !Double.isFinite(targetRpm) || targetRpm <= 0.0) return false;
    boolean activeScoring = switch (state) {
      case SCORE, FALLBACK_SCORE, FORCE_SCORE -> true;
      default -> false;
    };
    double underspeedTolerance = switch (state) {
      case SCORE, FALLBACK_SCORE, FORCE_SCORE -> ShooterConfig.RPM_TOLERANCE_ACTIVELY_SHOOTING;
      case PREPARE_FEED, PREPARE_FALLBACK_FEED, WARMUP_FEED ->
          ShooterConfig.RPM_TOLERANCE_PREPARING_FEED;
      case FEED, FALLBACK_FEED ->
          ShooterConfig.RPM_TOLERANCE_FEEDING;
      default -> ShooterConfig.RPM_TOLERANCE;
    };
    double overspeedTolerance = activeScoring
        ? ShooterConfig.RPM_TOLERANCE_SCORING_OVERSPEED : underspeedTolerance;
    if (state == RobotManagerState.FEED || state == RobotManagerState.FALLBACK_FEED) {
      overspeedTolerance = RPM_TOLERANCE_FEEDING_OVERSPEED;
    }
    if (simulation && !activeScoring) {
      underspeedTolerance = Math.max(underspeedTolerance, 180.0);
      overspeedTolerance = Math.max(overspeedTolerance, 180.0);
    }
    double error = measuredRpm - targetRpm;
    return error >= -underspeedTolerance && error <= overspeedTolerance;
  }

  private boolean hubActive() {
    return hubActivity.willBeActiveIn(
        scoreTimeOfFlight() + ShooterConfig.FEEDER_TO_SHOOTER_TRAVEL_TIME);
  }

  private boolean shouldBeastMode() {
    return hubActivity.shouldBeastMode();
  }

  // ---- The power manager: 581's afterTransition requests, state by state.

  /**
   * 581 RobotManager "RobotManager/FarScoreThreshold": separates close scoring (about 2.38 m) from
   * next-to-the-trench scoring (about 2.90 m), m from the hub.
   */
  static final double FAR_SCORE_THRESHOLD_M = 3.0;

  /** 581 RobotManager "RobotManager/FarFeedThreshold", m from the feed location. */
  static final double FAR_FEED_THRESHOLD_M = 8.5;

  private PowerManager powerManager;

  /** Where the power requests go; none is set in tests that do not need one. */
  public void setPowerManager(PowerManager powerManager) {
    this.powerManager = powerManager;
  }

  private void requestPower(RobotManagerState newState) {
    if (powerManager == null) {
      return;
    }
    powerManager.request(
        powerFor(
            newState, shouldBeastMode(), aiming.distanceToHubM(), powerFeedDistance(newState)));
  }

  private double powerFeedDistance(RobotManagerState state) {
    return state == RobotManagerState.PREPARE_FALLBACK_FEED || state == RobotManagerState.FALLBACK_FEED
        ? MANUAL_FEED_DISTANCE_METERS : aiming.distanceToFeedTargetM();
  }

  /**
   * The power state 581 requests on entering {@code state}. Scoring asks for beast mode first, then
   * far or near by the hub distance (581 smartScoringPowerManagerRequest); feeding far or near by the
   * feed location's (smartFeedingPowerManagerRequest). An unknown distance (NaN) compares false and
   * gets the near state.
   */
  static PowerState powerFor(
      RobotManagerState state,
      boolean beastMode,
      double distanceToHubM,
      double distanceToFeedTargetM) {
    return switch (state) {
      case IDLE, UNJAM -> PowerState.IDLE;
      case PREPARE_FORCE_SCORE,
          FORCE_SCORE,
          PREPARE_FALLBACK_SCORE,
          FALLBACK_SCORE,
          WARMUP_SCORE -> PowerState.SCORING;
      case PREPARE_SCORE, SCORE -> smartScoring(beastMode, distanceToHubM);
      case PREPARE_FALLBACK_FEED -> PowerState.FEEDING;
      case PREPARE_FEED, FEED, FALLBACK_FEED, WARMUP_FEED -> smartFeeding(distanceToFeedTargetM);
    };
  }

  /**
   * What 581 asks again every loop in {@code state} (its whileInState), or null where it asks only
   * on entering: the scoring and feeding states re-ask, so beast mode and the far or near choice
   * follow the robot through a long shot.
   */
  static PowerState powerWhileIn(
      RobotManagerState state,
      boolean beastMode,
      double distanceToHubM,
      double distanceToFeedTargetM) {
    return switch (state) {
      case PREPARE_SCORE, SCORE -> smartScoring(beastMode, distanceToHubM);
      case PREPARE_FEED, FEED, PREPARE_FALLBACK_FEED, FALLBACK_FEED, WARMUP_FEED ->
          smartFeeding(distanceToFeedTargetM);
      default -> null;
    };
  }

  private static PowerState smartScoring(boolean beastMode, double distanceToHubM) {
    if (beastMode) {
      return PowerState.BEAST_MODE;
    }
    return distanceToHubM > FAR_SCORE_THRESHOLD_M ? PowerState.SCORING_FAR : PowerState.SCORING;
  }

  private static PowerState smartFeeding(double distanceToFeedTargetM) {
    return distanceToFeedTargetM > FAR_FEED_THRESHOLD_M ? PowerState.FEEDING_FAR : PowerState.FEEDING;
  }

  private void requestPowerWhileIn(RobotManagerState currentState) {
    if (powerManager == null) {
      return;
    }
    PowerState again =
        powerWhileIn(
            currentState, shouldBeastMode(), aiming.distanceToHubM(), powerFeedDistance(currentState));
    if (again != null) {
      powerManager.request(again);
    }
  }

  // ==========================================================================================
  // Localization: 581's HealthManager.isLocalizationHealthy() and Localization.isTrustworthy(),
  // answered by the robot's LocalizationStatus (setLocalization). Until one is given - the unit
  // tests that exercise the machine alone - both answer true, the old stubbed value.
  // ==========================================================================================

  private BooleanSupplier localizationHealthy = () -> true;
  private BooleanSupplier localizationTrustworthy = () -> true;
  private BooleanSupplier manualScoreTurning = () -> false;
  private BooleanSupplier manualScoreNeedsFix = () -> false;

  /** Team-local teleop yaw/reacquisition guards; autonomous and explicit manual shots are unchanged. */
  public void setNormalScoreSteeringGuards(BooleanSupplier turning, BooleanSupplier needsFix) {
    manualScoreTurning = Objects.requireNonNull(turning);
    manualScoreNeedsFix = Objects.requireNonNull(needsFix);
  }

  /** Only the normal held hub pipeline participates in manual-yaw reacquisition. */
  public boolean normalScoreHeld() {
    return (shootHeld || scoreHeld)
        && (state == RobotManagerState.PREPARE_SCORE || state == RobotManagerState.SCORE);
  }

  /** Operator hub request survives pose/readiness fallback; button arbitration owns these flags. */
  public boolean hubRequestHeld() {
    return shootHeld || scoreHeld;
  }

  private String normalScoreSteeringBlocker() {
    if (!RobotState.isTeleop() || !normalScoreHeld()) return null;
    if (manualScoreTurning.getAsBoolean()) return "MANUAL TURN";
    return manualScoreNeedsFix.getAsBoolean() ? "NEW TAG FIX" : null;
  }

  /**
   * Where the two localization questions are answered.
   *
   * @param healthy good enough to aim and feed from (false holds normal shots in PREPARE)
   * @param trustworthy good enough to score from
   */
  public void setLocalization(BooleanSupplier healthy, BooleanSupplier trustworthy) {
    this.localizationHealthy = healthy;
    this.localizationTrustworthy = trustworthy;
  }

  private boolean localizationHealthy() {
    return localizationHealthy.getAsBoolean();
  }

  private boolean localizationTrustworthy() {
    return localizationTrustworthy.getAsBoolean();
  }

  // ---- The aim and the field, through AimingStatus (the questions 581's RobotManager asks its Swerve, Localization
  // ---- and FieldUtil). Until the robot answers them (setAimingStatus), the stubs give what the placeholders gave.

  private AimingStatus aiming = AimingStatus.STUBS;

  /** Where RobotManager's aim and field questions are answered; see AimingStatus. */
  public void setAimingStatus(AimingStatus status) {
    aiming = status == null ? AimingStatus.STUBS : status;
  }

  private boolean imuAccelerationLowEnoughToShoot() {
    return aiming.imuAccelerationLowEnoughToShoot();
  }

  /** The heading will be on the shot by the time the ball has gone from the feeder to the shooter. */
  private boolean swerveAtGoal() {
    return aiming.atGoal(ShooterConfig.FEEDER_TO_SHOOTER_TRAVEL_TIME);
  }

  private boolean swerveMovingBeyondSafeSpeed() {
    return aiming.movingBeyondSafeSpeed();
  }

  private boolean swerveDriverStillDecidingSotm() {
    return aiming.driverStillDecidingSotm();
  }

  /** 581's isNear(scoringParameters.goalAngle(), 90): the front within 90 degrees of the shot's heading. */
  private boolean swerveNearGoalAngle() {
    return aiming.nearGoalAngle(90.0);
  }

  private boolean isInAllianceZone() {
    return aiming.inAllianceZone();
  }

  private boolean isInSafeFeedingLocation() {
    return aiming.inSafeFeedingLocation();
  }

  private boolean nearTrench() {
    if (trenchOverride) {
      return false;
    }
    return aiming.nearTrench();
  }

  private boolean isMoving() {
    return aiming.isMoving();
  }

  // ==========================================================================================
  // Public request API (driver / operator bindings). Task-named methods alias the 581-faithful ones.
  // ==========================================================================================

  /** Defense suppresses idle/warmup and every shot request; exit restores the normal idle goal. */
  public void setDefending(boolean defending) {
    if (this.defending == defending) return;
    this.defending = defending;
    shootHeld = scoreHeld = shuttleHeld = forceShootHeld = manualShuttleHeld = false;
    unjamUntil = Double.NaN;
    idleRequest();
    // IDLE can be a self-transition; command the zero/normal idle target immediately either way.
    idleShooterAndHood();
    hopperManager.idleRequest();
  }

  public boolean isDefending() { return defending; }

  /** Drops the robot to IDLE. Also the teleop-init default. */
  public void idleRequest() {
    hopperManager.setAutoIntakeRollerPrespin(false);
    autoWarmupClearForHood = false;
    hopperManager.setAutonomousCollectionRequested(false);
    hopperManager.resetScoreCompaction();
    setStateFromRequest(RobotManagerState.IDLE);
  }

  // ---- The shoot buttons, held (the drive team's rule, 2026-10-04) ----------------------------

  /**
   * The driver's shoot button, as a level. The press requests score-or-feed ({@link
   * #prepareScoreOrFeedRequest()}); the pipeline it starts runs only while the button stays down, and
   * letting go idles the robot with whatever Fuel is left in the hopper. Anything else that ends the
   * shot - {@link #idleRequest()} (the driver's stop, the safety watchdog, the start of teleop), or
   * another button's request - ends it for good: it starts again on the next press, never because the
   * button is still down.
   */
  public void holdShoot(boolean held) {
    boolean pressed = held && !shootHeld;
    shootHeld = held;
    if (pressed) {
      prepareScoreOrFeedRequest();
    }
    endUnheldRequest();
  }

  /**
   * The driver's shoot button, as a level: the hub, and only the hub. As {@link #holdShoot}, for
   * {@link #prepareScoreRequest()} - and while this button is what holds the request the robot does
   * not flip to feeding when it is outside the alliance zone (see getNextState): it waits, and {@link
   * #blockedBy()} says OUT OF ZONE. The driver chose "the robot never chooses" (2026-10-04): shuttling
   * is {@link #holdShuttle}'s button.
   */
  public void holdScore(boolean held) {
    boolean pressed = held && !scoreHeld;
    scoreHeld = held;
    if (pressed) {
      if (FeatureFlags.BRING_UP.getAsBoolean()) {
        forceShootRequest();
      } else {
        prepareScoreRequest();
      }
    }
    endUnheldRequest();
  }

  /**
   * The driver's shuttle button, as a level: feeding toward our zone, and only that. As {@link
   * #holdShoot}, for {@link #prepareFeedRequest()}; held inside the alliance zone it does not flip
   * to scoring. Lost pose/range selects the existing stationary driver-aimed preset until live
   * tracking becomes available again.
   */
  public void holdShuttle(boolean held) {
    boolean pressed = held && !shuttleHeld;
    shuttleHeld = held;
    if (pressed) {
      if (!shuttleTrackingUsable() && manualFeedHeld()) prepareManualFeedRequest();
      else prepareFeedRequest();
    }
    endUnheldRequest();
  }

  /** The force shot, as a level: as {@link #holdShoot}, for {@link #forceShootRequest()}. */
  /**
   * The force shot's distance for an autonomous preset shot, m; NaN restores the driver's fixed
   * {@link ShooterConfig#FORCE_SCORING_DISTANCE_METERS}. Only an auto routine sets it.
   */
  public void setForceScoreDistanceMeters(double meters) {
    forceScoreDistanceMeters = Double.isFinite(meters) && meters > 0
        ? meters : ShooterConfig.FORCE_SCORING_DISTANCE_METERS;
  }

  public void holdForceShoot(boolean held) {
    boolean pressed = held && !forceShootHeld;
    forceShootHeld = held;
    if (pressed) {
      forceShootRequest();
    }
    endUnheldRequest();
  }

  /**
   * The driver's unjam, as a tap: {@link #unjamRequest()} for {@code seconds}, then idle. Unjam runs
   * the conveyor and the feeder forward under a spinning shooter, so latched it would shoot every
   * ball that reached the feeder; a tap is the one thing on the pad that runs with no button down,
   * and it is short and ends by itself (the drive team's choice, 2026-10-05). A second tap while it
   * runs starts the time again. Anything else that takes the robot out of UNJAM ends it.
   */
  public void tapUnjam(double seconds) {
    unjamUntil = Timer.getTimestamp() + (Double.isFinite(seconds) && seconds > 0.0 ? seconds : 0.0);
    unjamRequest();
    endUnheldRequest();
  }

  /** Ends a tapped unjam now: the Drive mode is over. */
  public void endUnjam() {
    unjamUntil = Double.NaN;
    endUnheldRequest();
  }

  /**
   * The rule itself, as a level check every loop and on every change of a button: outside autonomous,
   * a state that shoots - or prepares to - goes to IDLE unless its button is down. A level and not the
   * button's falling edge, so a release the bindings never reported (the op mode ended, a request
   * made from code) cannot leave the robot shooting. The automatic warm-up is not a shot: it feeds
   * nothing, and no button holds it.
   */
  private void endUnheldRequest() {
    boolean manualFeedUnheld = (state == RobotManagerState.PREPARE_FALLBACK_FEED
        || state == RobotManagerState.FALLBACK_FEED) && !manualFeedHeld();
    if (manualFeedUnheld || (!RobotState.isAutonomous() && !heldFor(state))) {
      idleRequest();
    }
  }

  /**
   * Whether a score outside the alliance zone turns into a feed by itself: 581's rule in teleop, but
   * not while the driver's hub-only button is what holds the request.
   */
  private boolean zoneFlipsToFeed() {
    return RobotState.isTeleop() && !scoreHeld;
  }

  /** The mirror: a feed inside the zone turns into a score, unless the shuttle-only button holds it. */
  private boolean zoneFlipsToScore() {
    return !shuttleHeld;
  }

  /** Whether the button that keeps {@code s} running is down; true for the states no button holds. */
  private boolean heldFor(RobotManagerState s) {
    return switch (s) {
      // The score-or-feed button holds either pipeline; the split buttons hold their own only.
      case PREPARE_SCORE, SCORE, PREPARE_FALLBACK_SCORE, FALLBACK_SCORE -> shootHeld || scoreHeld;
      case PREPARE_FEED, FEED -> shootHeld || shuttleHeld;
      case PREPARE_FALLBACK_FEED, FALLBACK_FEED -> manualFeedHeld();
      // In bring-up the driver's button is a force shot too (prepareScoreOrFeedRequest, holdScore).
      case PREPARE_FORCE_SCORE, FORCE_SCORE ->
          forceShootHeld || ((shootHeld || scoreHeld) && FeatureFlags.BRING_UP.getAsBoolean());
      case UNJAM -> Timer.getTimestamp() < unjamUntil;
      case IDLE, WARMUP_SCORE, WARMUP_FEED -> true;
    };
  }

  /**
   * Starts the fixed close manual shot. Guarded so it doesn't restart the prepare phase mid-force-score.
   * Outside autonomous it lasts one loop unless {@link #holdForceShoot} holds it.
   */
  public void forceShootRequest() {
    if (state != RobotManagerState.FORCE_SCORE) {
      setStateFromRequest(RobotManagerState.PREPARE_FORCE_SCORE);
    }
  }

  /**
   * Begins normal scoring, waiting in PREPARE for a usable pose if vision is lost. Recovery resumes
   * the same held request; it never selects a blind fixed-distance shot. Latched for an autonomous
   * routine, which ends it with {@link #idleRequest()}; outside autonomous it lasts one loop unless
   * {@link #holdShoot} or {@link #holdScore} holds it. The explicit force-shot request remains separate.
   */
  public void prepareScoreRequest() {
    if (state != RobotManagerState.FALLBACK_SCORE && state != RobotManagerState.SCORE) {
      setStateFromRequest(RobotManagerState.PREPARE_SCORE);
    }
  }

  /** Begins normal feeding. Only explicit teleop Y may select the guarded manual preset fallback. */
  public void prepareFeedRequest() {
    if (state != RobotManagerState.FALLBACK_FEED && state != RobotManagerState.FEED) {
      setStateFromRequest(RobotManagerState.PREPARE_FEED);
    }
  }

  /** Explicit Y + force-shot chord, manually aimed while stationary; never selected by pose loss. */
  public void holdManualShuttle(boolean held) {
    boolean pressed = held && !manualShuttleHeld;
    manualShuttleHeld = held && RobotState.isTeleop() && RobotState.isEnabled();
    if (pressed && manualShuttleHeld) prepareManualFeedRequest();
    if (!manualShuttleHeld && !shuttleHeld && (state == RobotManagerState.PREPARE_FALLBACK_FEED
        || state == RobotManagerState.FALLBACK_FEED)) idleRequest();
    endUnheldRequest();
  }

  /** Explicit held Y (when range is unavailable), or Y+force, owns the preset pipeline. */
  public void prepareManualFeedRequest() {
    if (!manualFeedHeld()) return;
    if (state != RobotManagerState.FALLBACK_FEED) {
      setStateFromRequest(RobotManagerState.PREPARE_FALLBACK_FEED);
    }
  }

  /**
   * The single score/feed driver button: force-shoot during bring-up, else score-or-feed by zone.
   * The button calls it through {@link #holdShoot}, which is what keeps it running.
   */
  public void prepareScoreOrFeedRequest() {
    if (FeatureFlags.BRING_UP.getAsBoolean()) {
      forceShootRequest();
      return;
    }
    if (localizationHealthy() && localizationTrustworthy() && !isInAllianceZone()) {
      prepareFeedRequest();
    } else {
      // Unknown position may prespin, but never selects a blind shuttle or starts transport.
      prepareScoreRequest();
    }
  }

  /** Warms up scoring, unless already in an active score pipeline state (581). */
  public void warmupScoreRequest() {
    switch (state) {
      case SCORE, PREPARE_SCORE, PREPARE_FALLBACK_SCORE, FALLBACK_SCORE -> {}
      default -> setStateFromRequest(RobotManagerState.WARMUP_SCORE);
    }
  }

  /** Warms up feeding, unless already in an active feed pipeline state (581). */
  public void warmupFeedRequest() {
    switch (state) {
      case FEED, PREPARE_FEED, PREPARE_FALLBACK_FEED, FALLBACK_FEED -> {}
      default -> setStateFromRequest(RobotManagerState.WARMUP_FEED);
    }
  }

  /** Warms up scoring or feeding depending on the current zone. */
  public void warmupScoreOrFeedRequest() {
    if (isInAllianceZone()) {
      warmupScoreRequest();
    } else {
      warmupFeedRequest();
    }
  }

  /** Cancels a warmup back to IDLE — but never cancels one of the 8 active score/feed states (581). */
  public void cancelWarmupRequest() {
    switch (state) {
      case SCORE,
          PREPARE_SCORE,
          PREPARE_FALLBACK_SCORE,
          FALLBACK_SCORE,
          FEED,
          PREPARE_FEED,
          PREPARE_FALLBACK_FEED,
          FALLBACK_FEED -> {}
      default -> idleRequest();
    }
  }

  /** Forces the near-trench interlock off (581 setTrenchOverrideRequest). */
  public void setTrenchOverrideRequest(boolean trenchOverride) {
    this.trenchOverride = trenchOverride;
  }

  /** Requests the manual two-way jam clear. Outside autonomous it runs for {@link #tapUnjam}'s time. */
  public void unjamRequest() {
    setStateFromRequest(RobotManagerState.UNJAM);
  }

  /** Kicks off deploy homing (delegates to the hopper, which owns the deploy). */
  public void homeDeployRequest() {
    hopperManager.homeDeployRequest();
  }

  /** Arms hood homing; {@link #periodic()} drives {@code hood.home()} each loop until homed. */
  public void homeShooterHoodRequest() {
    hoodHoming = true;
  }

  /** Latches the operator's full-stow request into the hopper. */
  public void stowDeployRequest() {
    hopperManager.setAutonomousCollectionRequested(false);
    hopperManager.setOperatorWantsStow(true);
  }

  /** Clears the operator's full-stow request. */
  public void cancelStowDeployRequest() {
    hopperManager.setAutonomousCollectionRequested(RobotState.isAutonomous() && RobotState.isEnabled());
    hopperManager.setOperatorWantsStow(false);
  }

  // --- Task-named aliases -------------------------------------------------------------------

  /** Starts intaking (581 intakeAutoRequest -> hopper driverWantsIntake = true). */
  public void startIntake() {
    hopperManager.setAutoIntakeRollerPrespin(false);
    hopperManager.setDriverWantsIntake(true);
  }

  /** Auto trench transit can spin rollers before the carriage's existing deploy-clear marker. */
  public void setAutoIntakeRollerPrespin(boolean enabled) {
    hopperManager.setAutoIntakeRollerPrespin(enabled);
  }

  /** Stops intaking (581 cancelIntakeRequest -> hopper driverWantsIntake = false). */
  public void stopIntake() {
    hopperManager.setDriverWantsIntake(false);
  }

  /** Requests a score (alias of {@link #prepareScoreRequest()}). */
  public void requestScore() {
    prepareScoreRequest();
  }

  /** Cancels the current score/feed and returns to IDLE. */
  public void cancelScore() {
    idleRequest();
  }

  /** Starts ejecting fuel (hold). Eject outranks intake and active shots in the hopper. */
  public void requestEject() {
    hopperManager.setDriverWantsEject(true);
  }

  /** Releases the eject request. */
  public void stopEject() {
    hopperManager.setDriverWantsEject(false);
  }

  // --- Aiming hooks (set by the aiming task; safe defaults until then) ----------------------

  /**
   * Sets the scoring distance (meters) used for the shooter RPM lookup and the hub-active TOF. The
   * aiming task pushes the live pose-derived value here each loop.
   */
  public void setScoringDistanceMeters(double meters) {
    scoringDistanceMeters = meters;
  }

  /** Sets the feeding distance (meters) used for the feed RPM lookup. */
  public void setFeedingDistanceMeters(double meters) {
    feedingDistanceMeters = meters;
  }

  /**
   * The hood angle for this state's shot, from 581's hood tables at the same distance the shooter's
   * speed is read at (581 shooterHood.scoreRequest / feedRequest): the fallback feed at the preset
   * distance, the unjam at its literal 3 m.
   */
  private double hoodDeg() {
    // Match the inherited shuttle RPM/TOF solution's hood table. Manual shuttle reads the same
    // fixed knot as its RPM, never an untrusted live pose. Scoring offsets remain scoring-only;
    // Hood.setAngleDeg still applies the existing measured travel/stall clamp.
    if (state.isFeeding() || state == RobotManagerState.WARMUP_FEED) {
      double distance = state == RobotManagerState.PREPARE_FALLBACK_FEED
          || state == RobotManagerState.FALLBACK_FEED ? PRESET_FEED_DISTANCE : effectiveFeedingDistanceMeters();
      return HoodConfig.DISTANCE_TO_FEED_DEG.get(distance);
    }
    double tableAngle = switch (state) {
      case PREPARE_FORCE_SCORE, FORCE_SCORE ->
          HoodConfig.DISTANCE_TO_SCORE_DEG.get(forceScoreDistanceMeters);
      case PREPARE_FEED, FEED -> HoodConfig.DISTANCE_TO_FEED_DEG.get(feedingDistanceMeters);
      case PREPARE_FALLBACK_FEED, FALLBACK_FEED -> HoodConfig.DISTANCE_TO_FEED_DEG.get(PRESET_FEED_DISTANCE);
      case UNJAM -> HoodConfig.DISTANCE_TO_SCORE_DEG.get(UNJAM_SHOT_DISTANCE_METERS);
      default -> HoodConfig.DISTANCE_TO_SCORE_DEG.get(scoringDistanceMeters);
    };
    // Hood.setAngleDeg retains the measured travel clamp. Idle and homing never use this offset.
    return tableAngle + ShooterConfig.hoodOffsetDeg();
  }

  /** Should be called from {@code Robot.teleopInit()} — the robot always drops to IDLE on teleop start (581). */
  public void teleopInit() {
    idleRequest();
  }

  // ==========================================================================================
  // Queries + helpers
  // ==========================================================================================

  /** The current coordinator state, for telemetry, tests, and driver feedback. */
  public RobotManagerState getState() {
    return state;
  }

  private void driveHoodHoming() {
    // Runs AFTER whileInState, so hood.home() overrides whatever position command the state issued
    // this loop. One homeShooterHoodRequest() drives homing to completion over subsequent loops.
    if (hoodHoming) {
      if (hood.hasHomed()) {
        hoodHoming = false;
      } else {
        hood.home();
      }
    }
  }

  private double timeInState() {
    return Timer.getTimestamp() - lastTransitionTimestamp;
  }

  private void logScoringTransition() {
    CatalystLog.log("RobotManager/Scoring/InAllianceZone", isInAllianceZone());
    CatalystLog.log("RobotManager/Scoring/ShooterAtSpeed", shooterAtSpeedDebounced);
    CatalystLog.log("RobotManager/Scoring/HoodAtGoal", hood.atGoal());
    CatalystLog.log("RobotManager/Scoring/HubActive", hubActive());
    CatalystLog.log("RobotManager/Scoring/DeployNotStowed", !hopperManager.deploy.isFullyStowed());
    CatalystLog.log("RobotManager/Scoring/NotNearTrench", !nearTrench());
  }

  private void logFeedTransition() {
    CatalystLog.log("RobotManager/Feeding/NotInAllianceZone", !isInAllianceZone());
    CatalystLog.log("RobotManager/Feeding/ShooterAtSpeed", shooterAtSpeedDebounced);
    CatalystLog.log("RobotManager/Feeding/HoodAtGoal", hood.atGoal(Hood.FEEDING_TOLERANCE_DEG));
    CatalystLog.log("RobotManager/Feeding/SafeFeedLocation", isInSafeFeedingLocation());
  }

  private void logTelemetry() {
    CatalystLog.log("RobotManager/State", state.name());
    CatalystLog.log("RobotManager/Defending", defending);
    CatalystLog.log("RobotManager/ShotFlightSeconds", scoreTimeOfFlight());
    CatalystLog.log("RobotManager/ShotArrivalDelaySeconds",
        scoreTimeOfFlight() + ShooterConfig.FEEDER_TO_SHOOTER_TRAVEL_TIME);
    CatalystLog.log("RobotManager/CommandedRpm", commandedRpm);
    CatalystLog.log("RobotManager/AutoWarmupDistanceMeters", autoWarmupDistanceMeters);
    CatalystLog.log("RobotManager/ScoringBaselineRpm", ShooterConfig.scoringRpm(scoringDistanceMeters));
    CatalystLog.log("RobotManager/ManualScoreRpmActive",
        !RobotState.isAutonomous() && ShooterConfig.manualScoreRpm() > 0.0);
    CatalystLog.log("RobotManager/ShooterAtSpeedDebounced", shooterAtSpeedDebounced);
    CatalystLog.log("RobotManager/ShooterAtSpeedNow", shooterAtSpeedNow);
    CatalystLog.log("RobotManager/ScoringDistanceMeters", scoringDistanceMeters);
    CatalystLog.log("RobotManager/HoodHoming", hoodHoming);
    CatalystLog.log("RobotManager/BlockedBy", blockedBy());
    CatalystLog.log("RobotManager/ShootHeld", shootHeld || scoreHeld);
    CatalystLog.log("RobotManager/ShuttleHeld", shuttleHeld);
    CatalystLog.log("RobotManager/ManualShuttleHeld", manualShuttleHeld);
    boolean presetFeed = state == RobotManagerState.PREPARE_FALLBACK_FEED
        || state == RobotManagerState.FALLBACK_FEED;
    CatalystLog.log("RobotManager/ShuttleManualAim", presetFeed);
    CatalystLog.log("RobotManager/ShuttleDistanceSource", presetFeed ? "FIXED_8.71M"
        : shuttleTrackingUsable() ? "LIVE_POSE" : "UNAVAILABLE");
    CatalystLog.log("RobotManager/ShuttleTargetDistanceMeters",
        presetFeed ? PRESET_FEED_DISTANCE : effectiveFeedingDistanceMeters());
    CatalystLog.log("RobotManager/ManualShuttleSpeedMps", observedChassisSpeedMps);
    CatalystLog.log("RobotManager/ManualShuttleTurnRateRadps", observedChassisTurnRateRadps);
    CatalystLog.log("RobotManager/ShotFeedforwardRequestedAmps", requestedShotFeedforwardAmps);
    CatalystLog.log("RobotManager/ShotFeedforwardAppliedAmps", appliedShotFeedforwardAmps);
    CatalystLog.log("RobotManager/ShotFeedforwardOverspeedLimited",
        appliedShotFeedforwardAmps + 1e-6 < requestedShotFeedforwardAmps);
    CatalystLog.log("RobotManager/ShotRecoveryAssistAmps", shotRecoveryAssistAmps);
    CatalystLog.log("RobotManager/ShotFeedforwardSourceFeederAmps", shotFeedforwardSourceFeederAmps);
    CatalystLog.log("RobotManager/ShotFeedforwardStateSeconds", shotFeedforwardStateSeconds);
    CatalystLog.log("RobotManager/ShotSpeedErrorRpm", shotSpeedErrorRpm);
  }
}
