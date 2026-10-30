package frc.robot.managers;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.framework.RobotBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.util.TunableNumber;
import frc.robot.conveyor.Conveyor;
import frc.robot.deploy.Deploy;
import frc.robot.feeder.Feeder;
import frc.robot.intake.Intake;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * The fuel-path coordinator: deploy + intake + conveyor + feeder, ported from team581's {@code
 * frc.robot.robot_manager.hopper_manager.HopperManager} (comp-bot, 2026).
 *
 * <p>This is a <b>plain class</b>, not a WPILib subsystem and not command-based: {@link #periodic()}
 * is called every loop from {@code Robot.robotPeriodic()} and drives everything. It replicates 581's
 * {@code StateMachineSubsystem} contract by hand — {@code collectInputs()} then {@code
 * getNextState()} then {@code whileInState()} each loop, with {@link #setStateFromRequest} firing
 * {@code afterTransition} exactly once on a real state change (a self-request is a no-op, so
 * afterTransition never re-fires while parked in a state).
 *
 * <p><b>Reduced hardware surface.</b> 581's HopperManager owned a CANrange (hopper fuel level) and a
 * DigitalInput (tower sensor) and did all the CANrange configuration, moving-average filtering, and
 * capacity thresholding inline. Here that hardware wiring lives in {@code Numbers}: the
 * constructor takes two {@link BooleanSupplier}s instead —
 * <ul>
 *   <li>{@code hopperFull}: 581's {@code isFull()} (hopper CANrange at HIGH capacity), and
 *   <li>{@code towerSensor}: the retained 581 input name; Numbers supplies guarded CANrange bulk
 *       Fuel occupancy here, replacing the absent SmartIO sensor. It cannot locate individual balls.
 * </ul>
 * The 0.25 s falling-edge debounce is retained to ride through briefly lost Fuel detection
 * (581 {@code towerSensorDebouncer}).
 *
 * <p><b>Reduced Deploy surface.</b> 581's Deploy was itself a state machine with named poses
 * ({@code INTAKE}, {@code STOW}, {@code SCORE_COMPACTION}, ...). The ported {@link Deploy} exposes
 * only {@code setLengthInches}/{@code idle}/{@code home}, so the poses become explicit length
 * commands here (see {@link DeployPose}). The one place 581 reads {@code deploy.getState()} — the
 * "don't yank the deploy back out mid-compaction" interlock on entering SCORE/FEED — is reproduced
 * by tracking the last pose we commanded in {@link #deployPose}, since this manager is the sole
 * commander of the deploy's position.
 */
public class HopperManager {

  // Retain 581's 0.25 s wait for FEED only. Scoring compaction starts immediately at readiness.
  private final TunableNumber compactionDelaySeconds =
      new TunableNumber("HopperManager/CompactionDelay", 0.25);

  // One continuous inward stroke, then hold. The saved duration remains the full-stroke
  // reference pace; the carriage runs at 85% throughout, with no midpoint wait or reset.
  // These plain NT values are captured once so a live edit cannot reshape an active shot.
  public static final double DEFAULT_SCORE_SWEEP_SECONDS = 0.65;
  /** Ready-active settling time before the carriage or its inward roller assist begins. */
  public static final double SCORE_SWEEP_START_DELAY_SECONDS = 0.20;
  private final LiveNumber compactionSweepSeconds =
      new LiveNumber("ShuffleSecondsPerStroke", DEFAULT_SCORE_SWEEP_SECONDS, 0.0, 3.0);

  // Never all the way: fully in with Fuel aboard, the intake crushes the hopper.
  private final LiveNumber shuffleInInches =
      new LiveNumber("ShuffleInInches", Deploy.STOW_LENGTH_INCHES, Deploy.STOW_LENGTH_INCHES,
          Deploy.DEPLOYED_LENGTH_INCHES);

  /** A number read from {@code /Catalyst/Numbers/Hopper/<key>} every time it is asked for, held to a range. */
  private static final class LiveNumber {
    private final org.wpilib.networktables.NetworkTableEntry entry;
    private final double fallback;
    private final double least;
    private final double most;

    LiveNumber(String key, double fallback, double least, double most) {
      this.entry = org.wpilib.networktables.NetworkTableInstance.getDefault()
          .getEntry("/Catalyst/Numbers/Hopper/" + key);
      this.fallback = fallback;
      this.least = least;
      this.most = most;
      entry.setDefaultDouble(fallback);
    }

    double get() {
      double v = entry.getDouble(fallback);
      return Double.isFinite(v) ? Math.clamp(v, least, most) : fallback;
    }
  }
  private final DoubleSupplier timestamp;
  private boolean scoreSweepStarted = false;
  private boolean scoreSweepFeedingStarted = false;
  private boolean prepareCompactionAllowed = false;
  private double scoreSweepStartInches;
  private double scoreSweepEndInches;
  private double scoreSweepDuration;
  private double scoreSweepElapsed;
  private double scoreSweepLastRanAt = Double.NaN;
  private double scoreSweepGoalInches;
  private double scoreSweepWaitingInches;
  private ScoreAgitation scoreAgitation;

  private BooleanSupplier collectionPrespin = () -> false;

  /** Collection may run beside autonomous prespin, while its feeder must hold Fuel below the drum. */
  public void setCollectionPrespin(BooleanSupplier prespin) {
    collectionPrespin = java.util.Objects.requireNonNull(prespin);
  }

  /**
   * Whether there is Fuel in the hopper (Numbers: the CANrange sees something nearer than the empty
   * floor). With Fuel aboard a stow the driver asks for stops at the shuffle's in-length instead of
   * fully in, where the intake crushes the hopper on it. Every operational stow, including auto,
   * now preserves the bumper-flush minimum regardless of Fuel detection.
   */
  private BooleanSupplier fuelAboard = () -> false;
  private final Debouncer fuelAboardDebouncer = new Debouncer(0.5, DebounceType.BOTH);
  private boolean stowHeldOffFuel = false;

  public void setFuelAboard(BooleanSupplier fuelAboard) {
    this.fuelAboard = fuelAboard;
  }

  /** How far in a stow goes, inches. */
  double stowTargetInches(boolean fuel, boolean autonomous) {
    if (!fuel || autonomous) {
      return DeployPose.STOW.lengthInches;
    }
    return Math.max(DeployPose.STOW.lengthInches, Math.min(DeployPose.INTAKE.lengthInches, shuffleInInches.get()));
  }

  private void commandStow() {
    if (holdPausedScoreSweep()) {
      return;
    }
    boolean fuel = fuelAboardDebouncer.calculate(fuelAboard.getAsBoolean());
    double target = stowTargetInches(fuel, RobotState.isAutonomous());
    stowHeldOffFuel = target > DeployPose.STOW.lengthInches;
    deployPose = DeployPose.STOW;
    deploy.setLengthInches(target);
  }

  /** The longest the rollers and the floor turn to help the intake in. It takes about a second. */
  private static final double RETRACT_ASSIST_LONGEST_S = 3.0;

  // 581 towerSensorDebouncer = new Debouncer(0.25, kFalling): holds "fuel present" true through a
  // brief sensor dropout so a passing ball doesn't flicker the reading.
  private static final double TOWER_SENSOR_DEBOUNCE_SECONDS = 0.25;

  // Reduction of 581's intake.hasBeenIntaking(): the ported roller Intake has no state introspection,
  // so we treat "have we been intaking for a beat" as a time-in-intaking check. This is the
  // CANrange-unavailable fallback path in shouldFillBalls() — 581 measured it inside the Intake
  // subsystem, which was dropped in the reduced roller port.
  // TODO(5805): recover 581 Intake.hasBeenIntaking()'s exact debounce window and match it here.
  private static final double INTAKE_FILL_DELAY_SECONDS = 0.5;

  /**
   * The deploy poses this manager commands, with their 581 lengths (inches). Ported verbatim from
   * 581 {@code DeployState}, with Numbers' 7-inch operational retraction floor.
   */
  private enum DeployPose {
    INTAKE(Deploy.DEPLOYED_LENGTH_INCHES), // Small operational offset; calibration reference stays 11.8.
    STOW(Deploy.STOW_LENGTH_INCHES),
    SAFE_KICKER_STOW(7.915), // 581 DeployState.SAFE_KICKER_STOW
    SCORE_COMPACTION_WAITING(Deploy.MAX_LENGTH_INCHES - 2.5), // 581 SCORE_COMPACTION_WAITING, 2026-09-18 (MAX-2.5 = 9.3; MAX-3.5 in July)
    SCORE_COMPACTION(Deploy.STOW_LENGTH_INCHES),
    FEED_COMPACTION(Deploy.STOW_LENGTH_INCHES),
    BEAST_MODE_COMPACTION(Deploy.STOW_LENGTH_INCHES);

    private final double lengthInches;

    DeployPose(double lengthInches) {
      this.lengthInches = lengthInches;
    }
  }

  /** Deploy — public so {@code RobotManager} can read {@code isFullyStowed()} for its shoot gate. */
  public final Deploy deploy;

  public final Intake intake;
  public final Conveyor conveyor;

  /** Feeder — public so {@code RobotManager} can read {@code getAverageCurrentAmps()} for the shooter feedforward. */
  public final Feeder feeder;

  private final BooleanSupplier hopperFull;
  private final BooleanSupplier towerSensor;

  private final Debouncer towerSensorDebouncer =
      new Debouncer(TOWER_SENSOR_DEBOUNCE_SECONDS, DebounceType.FALLING);
  private final Timer intakingTimer = new Timer();

  private HopperManagerState state = HopperManagerState.IDLE_DEPLOYED;
  private double lastTransitionTimestamp;

  // Last deploy pose commanded — stands in for 581's deploy.getState() (see class javadoc).
  private DeployPose deployPose = DeployPose.INTAKE;

  private boolean towerSensorDebounced = false;

  private boolean driverWantsIntake = false;
  private boolean driverWantsEject = false;
  private boolean operatorWantsStow = false;
  private boolean autoIntakeRollerPrespin;

  /** Rollers only: this never changes the carriage's stow/deploy intent. */
  public void setAutoIntakeRollerPrespin(boolean enabled) {
    autoIntakeRollerPrespin = enabled;
  }
  private boolean wantsSafeStow = false;
  private boolean autonomousCollectionRequested;
  private final frc.robot.intake.IntakeReach intakeReach = new frc.robot.intake.IntakeReach();

  /** Select extra reach only for this deployment. Button release leaves the selected reach intact. */
  public void requestIntakeReach(boolean intaking, boolean leftStick, boolean rightStick) {
    double previous = intakeReach.extraInches();
    intakeReach.request(intaking, leftStick, rightStick);
    if (previous != intakeReach.extraInches()) refreshCollectionReach();
  }

  public void resetIntakeReach() {
    double previous = intakeReach.extraInches();
    intakeReach.reset();
    if (previous != 0) refreshCollectionReach();
  }

  /** A reach change does not transition the state, so refresh only its existing collection goal. */
  private void refreshCollectionReach() {
    if (operatorWantsStow || wantsSafeStow || deployPose != DeployPose.INTAKE) return;
    switch (state) {
      case INTAKING, IDLE_DEPLOYED, SCORE_AND_INTAKE, FEED_AND_INTAKE -> {
        if (!scoreSweepStarted) commandDeploy(DeployPose.INTAKE);
      }
      default -> { /* Homing, unjam, safe stow and active shot compaction keep their own target. */ }
    }
  }
  public double intakeReachExtraInches() { return intakeReach.extraInches(); }

  /** OUT arms collection only for the active autonomous action; end/abort must disarm it. */
  public void setAutonomousCollectionRequested(boolean requested) {
    autonomousCollectionRequested = requested;
    if (requested) resetIntakeReach();
  }

  // Latched by scoreRequest(shouldBeastMode); drives the SCORE beast-mode branch in whileInState.
  private boolean shouldBeastMode = false;

  /**
   * Builds the hopper coordinator.
   *
   * @param deploy the extension/compaction mechanism (this class ticks its {@link Deploy#periodic()})
   * @param intake the front intake rollers
   * @param conveyor the hopper-to-tower conveyor rollers
   * @param feeder the tower-to-shooter feeder rollers
   * @param hopperFull 581 {@code isFull()} — hopper CANrange at HIGH capacity, wired in RobotContainer
   * @param towerSensor raw Fuel-present input; Numbers supplies its guarded CANrange occupancy
   */
  public HopperManager(
      Deploy deploy,
      Intake intake,
      Conveyor conveyor,
      Feeder feeder,
      BooleanSupplier hopperFull,
      BooleanSupplier towerSensor) {
    this(deploy, intake, conveyor, feeder, hopperFull, towerSensor, Timer::getTimestamp);
  }

  /** The same coordinator with a controllable clock for deterministic sequence tests. */
  HopperManager(
      Deploy deploy, Intake intake, Conveyor conveyor, Feeder feeder,
      BooleanSupplier hopperFull, BooleanSupplier towerSensor, DoubleSupplier timestamp) {
    this.deploy = deploy;
    this.intake = intake;
    this.conveyor = conveyor;
    this.feeder = feeder;
    this.hopperFull = hopperFull;
    this.towerSensor = towerSensor;
    this.timestamp = timestamp;
    lastTransitionTimestamp = timestamp.getAsDouble();
    intakingTimer.start();
  }

  // ==========================================================================================
  // Per-loop entry point
  // ==========================================================================================

  /**
   * Runs one loop of the hopper coordinator: samples inputs, evaluates auto-transitions, applies the
   * current state's per-loop actuation, and ticks the deploy. Call once per loop from {@code
   * Robot.robotPeriodic()} — <b>after</b> {@code RobotManager.periodic()}, so the score/feed/idle
   * request the robot manager issues this loop is acted on this loop rather than next.
   */
  public void periodic() {
    collectInputs();
    setStateFromRequest(getNextState(state));
    whileInState(state);

    // The reduced Deploy is a plain class, not a scheduler-driven subsystem, so its homing state
    // machine and goal re-assertion only advance when we tick it. 581's Deploy was a Subsystem the
    // framework ticked automatically.
    deploy.periodic();

    logTelemetry();
  }

  private void collectInputs() {
    // Numbers uses guarded bulk CANrange occupancy in place of 581's DigitalInput beam sensor.
    // Keep the existing 0.25 s falling debounce, without claiming an individual ball is staged.
    towerSensorDebounced = towerSensorDebouncer.calculate(towerSensor.getAsBoolean());

    // Accumulate intaking time for hasBeenIntaking(); reset whenever we are not intaking.
    if (!isIntakingState()) {
      intakingTimer.reset();
    }
  }

  // ==========================================================================================
  // State machine core (hand-rolled StateMachineSubsystem contract)
  // ==========================================================================================

  private void setStateFromRequest(HopperManagerState newState) {
    // Self-request is a no-op so afterTransition does not re-fire while parked (581 semantics).
    if (state == newState) {
      return;
    }
    // Intake, eject, feed, unjam and safe-stow are deliberate overrides. Only the two idle
    // states used by a shooting readiness gate preserve this shot's interrupted sweep.
    if (newState != HopperManagerState.SCORE
        && newState != HopperManagerState.PREPARE_SCORE
        && newState != HopperManagerState.IDLE_DEPLOYED
        && newState != HopperManagerState.IDLE_STOWED) {
      resetScoreCompaction();
    }
    state = newState;
    lastTransitionTimestamp = timestamp.getAsDouble();
    scoreSweepLastRanAt = Double.NaN; // A gate pause freezes progress; it does not re-arm the sweep.
    afterTransition(newState);
  }

  /**
   * Stowing: while the intake is still on its way in, its rollers and the floor turn inward slowly, so
   * the Fuel in front of it is carried in rather than pinched under it; once it is in, they stop.
   */
  private void runRollersWhileRetracting() {
    if (autoIntakeRollerPrespin && RobotState.isAutonomousEnabled()) {
      runCollectionRollers();
      conveyor.idle();
      return;
    }
    // Not for ever: an intake that jams part-way, or has no zero, never reports itself in, and the
    // floor would run until the robot was disabled.
    if (deploy.isFullyStowed() || timeInState() > RETRACT_ASSIST_LONGEST_S) {
      intake.idle();
      conveyor.idle();
    } else {
      intake.retractAssist();
      conveyor.intakeAssist();
    }
  }

  private HopperManagerState getNextState(HopperManagerState currentState) {
    // Only the idle/intaking/ejecting family auto-transitions (they resolve to the current idle
    // intent every loop); every shooting/unjamming/safe-stow state stays until externally requested.
    return switch (currentState) {
      case IDLE_DEPLOYED, IDLE_STOWED, INTAKING, EJECTING -> resolveIdleState();
      default -> currentState;
    };
  }

  private void afterTransition(HopperManagerState newState) {
    switch (newState) {
      case IDLE_DEPLOYED -> {
        intake.idle();
        if (!holdPausedScoreSweep()) {
          commandDeploy(DeployPose.INTAKE);
        }
        smartBallFill();
      }
      case IDLE_STOWED -> {
        commandStow();
        runRollersWhileRetracting();
        feeder.idle();
      }
      case IDLE_SAFE_KICKER_STOW -> {
        commandDeploy(DeployPose.SAFE_KICKER_STOW);
        intake.idle();
        smartBallFill();
      }
      case INTAKING -> {
        commandDeploy(DeployPose.INTAKE);
        runCollectionRollers();
        smartIntakeBallFill();
      }
      case EJECTING -> {
        commandDeploy(DeployPose.INTAKE);
        intake.eject();
        conveyor.ejectBalls();
        feeder.idle(); // 581: feeder OFF while ejecting so fuel doesn't climb the tower.
      }
      case UNJAMMING -> {
        commandDeploy(DeployPose.INTAKE);
        intake.eject(); // intake runs BACKWARD while conveyor + feeder run FORWARD — clears both ways.
        conveyor.shoot();
        feeder.shoot();
      }
      case PREPARE_SCORE, SCORE -> {
        if (newState == HopperManagerState.SCORE) scoreSweepFeedingStarted = true;
        if (!scoreSweepStarted) {
          // Wait where the intake actually is. Extending to INTAKE or snapping to the old 9.3-inch
          // wait pose would add another stroke before the continuous inward sweep.
          scoreSweepWaitingInches = deploy.getLengthInches();
          deployPose = DeployPose.SCORE_COMPACTION_WAITING;
          holdScoreSweepWaitingPosition();
        }
        intake.idle();
        if (newState == HopperManagerState.SCORE) {
          conveyor.initialShot();
          feeder.shoot();
        } else {
          conveyor.idle();
          feeder.idle();
        }
      }
      case SCORE_AND_INTAKE -> {
        commandDeploy(DeployPose.INTAKE);
        intake.intakeWithoutJamRecovery();
        conveyor.shoot();
        feeder.shoot();
      }
      case FEED -> {
        // INTERLOCK (581): same as SCORE, guarding the feed compaction pose.
        if (deployPose != DeployPose.FEED_COMPACTION) {
          commandDeploy(DeployPose.INTAKE);
        }
        intake.shoot();
        conveyor.initialShot();
        feeder.shoot();
      }
      case FEED_AND_INTAKE -> {
        commandDeploy(DeployPose.INTAKE);
        intake.intakeWithoutJamRecovery();
        conveyor.shoot();
        feeder.shoot();
      }
    }
  }

  /** Automatic roller recovery is collection-only and never borrows a carriage homing phase. */
  private void runCollectionRollers() {
    if (deploy.hasHomed()) intake.intake();
    else intake.intakeWithoutJamRecovery();
  }

  private void whileInState(HopperManagerState currentState) {
    if (currentState.canBallFill) {
      if (currentState == HopperManagerState.INTAKING) {
        smartIntakeBallFill();
      } else {
        smartBallFill();
      }
    }

    switch (currentState) {
      case INTAKING -> runCollectionRollers();
      case SCORE_AND_INTAKE, FEED_AND_INTAKE -> {
        // Feeding retains its forward collection assist; automatic clearing must not reverse it.
        intake.intakeWithoutJamRecovery();
        conveyor.shoot();
        feeder.shoot();
      }
      case PREPARE_SCORE -> {
        if (prepareCompactionAllowed && !scoreSweepFeedingStarted) {
          // Near-speed preparation may compact the hopper, but never feed the shooter.
          runScoreSweep();
          if (scoreSweepStarted && scoreSweepGoalInches > scoreSweepEndInches) conveyor.intakeAssist();
          else conveyor.idle();
        } else {
          // Later readiness interruptions freeze progress, rather than starting another sweep.
          if (!holdPausedScoreSweep()) holdScoreSweepWaitingPosition();
          intake.idle();
          conveyor.idle();
        }
        feeder.idle();
      }
      case SCORE -> {
        // Readiness permits floor/indexer feeding immediately; only intake agitation settles first.
        deployPose = shouldBeastMode ? DeployPose.BEAST_MODE_COMPACTION : DeployPose.SCORE_COMPACTION;
        runScoreSweep();
        conveyor.shoot();
        feeder.shoot();
      }
      case IDLE_STOWED -> {
        // 581 re-issues the full stow every loop as a latching guard.
        commandStow();
        runRollersWhileRetracting();
        feeder.idle();
      }
      case FEED -> {
        feeder.shoot();
        if (timeout(compactionDelaySeconds.get())) {
          commandDeploy(DeployPose.FEED_COMPACTION);
          intake.idle();
          conveyor.shoot();
        }
        // 581 has no else branch here (no beast-mode feed and no explicit wait pose) — kept verbatim.
      }
      default -> {}
    }
  }

  // ==========================================================================================
  // Ball-fill logic + the deploy-stowed interlock
  // ==========================================================================================

  /**
   * The central fuel-path interlock. Decides whether fuel is creeped up into the tower.
   *
   * <p>581's recent commits added the deploy guard: <b>never run the conveyor or feeder while the
   * deploy is retracted</b> — creeping fuel up with the deploy in jams the mechanism. 581 checks
   * {@code deploy.isFullyExtended()}; the reduced Deploy API exposes only {@code isFullyStowed()}, so
   * this port gates on "not stowed" instead (a documented relaxation — it permits filling while the
   * deploy is mid-travel, which 581 did not).
   */
  private boolean shouldFillBalls() {
    if (RobotState.isAutonomous() && collectionPrespin.getAsBoolean()) {
      // Staging into a spinning drum could launch without aim/RPM readiness. Every idle and
      // collection caller keeps Fuel below the drum; SCORE owns forward feeding separately.
      return false;
    }
    if (towerSensorDebounced) {
      // The tower sensor shows we're already holding fuel at the shooter, so we can't fill more.
      return false;
    }
    // INTERLOCK: never creep fuel up while the deploy is stowed.
    if (deploy.isFullyStowed()) {
      return false;
    }
    // 581 started filling once the hopper CANrange reached MEDIUM capacity. The reduced API supplies
    // only a single hopperFull (HIGH) boolean, so we fill once the hopper reports full OR once we've
    // been intaking a beat — 581's own CANrange-unavailable fallback (intake.hasBeenIntaking()).
    return hopperFull.getAsBoolean() || hasBeenIntaking();
  }

  /** 581 smartBallFillRequest(): fill both rollers if allowed, else idle both. */
  private void smartBallFill() {
    if (shouldFillBalls()) {
      conveyor.ballFilling();
      feeder.ballFilling();
    } else {
      conveyor.idle();
      feeder.idle();
    }
  }

  /**
   * Intake transport: fill if allowed, otherwise use low-voltage floor assist with the feeder
   * backward. Numbers' occupancy input sees bulk Fuel in the hopper, not a ball staged at the
   * shooter, so it must not stop the floor as soon as the first Fuel arrives. A full hopper or
   * stowed intake still stops both transport stages.
   */
  private void smartIntakeBallFill() {
    if (deploy.isFullyStowed() || hopperFull.getAsBoolean()) {
      conveyor.idle();
      feeder.idle();
      return;
    }
    if (shouldFillBalls()) {
      conveyor.ballFilling();
      feeder.ballFilling();
    } else {
      conveyor.intakeAssist(); // 581 conveyor.intakeRequest() (INTAKE state, ";TBD" 2 V)
      feeder.intaking(); // Reverse holds Fuel below the idle shooter while the floor clears the intake.
    }
  }

  // ==========================================================================================
  // State resolution ladders (581)
  // ==========================================================================================

  private HopperManagerState resolveIdleState() {
    return resolveIdleState(true);
  }

  private HopperManagerState resolveIdleState(boolean allowAutonomousCollection) {
    if (driverWantsEject) {
      return HopperManagerState.EJECTING;
    }
    if (driverWantsIntake) {
      return HopperManagerState.INTAKING;
    }
    if (operatorWantsStow) {
      return HopperManagerState.IDLE_STOWED;
    }
    if (wantsSafeStow) {
      return HopperManagerState.IDLE_SAFE_KICKER_STOW;
    }
    // OUT is a collection intent in auto, even before a later INTAKE path marker fires. Fuel
    // occupancy/full may stop transport, but must not leave the deployed collection rollers idle.
    // Teleop remains held-only; explicit stow/eject and active shooting states retain precedence.
    if (allowAutonomousCollection && autonomousCollectionRequested
        && RobotState.isAutonomous() && RobotState.isEnabled()) {
      return HopperManagerState.INTAKING;
    }
    return HopperManagerState.IDLE_DEPLOYED;
  }

  private HopperManagerState resolveScoreState() {
    // Eject outranks everything, even an active shot (581).
    if (driverWantsEject) {
      return HopperManagerState.EJECTING;
    }
    if (driverWantsIntake) {
      return HopperManagerState.SCORE_AND_INTAKE;
    }
    return HopperManagerState.SCORE;
  }

  private HopperManagerState resolveFeedState() {
    if (driverWantsEject) {
      return HopperManagerState.EJECTING;
    }
    if (driverWantsIntake) {
      return HopperManagerState.FEED_AND_INTAKE;
    }
    return HopperManagerState.FEED;
  }

  // ==========================================================================================
  // Public request API (called by RobotManager and by driver bindings)
  // ==========================================================================================

  /**
   * Requests a scoring feed. Eject/intake overrides are resolved into the concrete state.
   *
   * @param shouldBeastMode true to skip the compaction delay; the inward sweep stays slow
   */
  public void scoreRequest(boolean shouldBeastMode) {
    this.shouldBeastMode = shouldBeastMode;
    setStateFromRequest(resolveScoreState());
  }

  /** Requests a scoring feed with beast mode off. */
  public void scoreRequest() {
    scoreRequest(false);
  }

  /** Holds the rack during spin-up/readiness pauses, without feeding the shooter. */
  public void prepareScoreRequest() {
    prepareScoreRequest(false);
  }

  /** Before feeding starts, compaction may begin once the flywheel is close to its shot speed. */
  public void prepareScoreRequest(boolean nearShotSpeed) {
    prepareCompactionAllowed = nearShotSpeed;
    // An explicit shot preparation/pause outranks implicit OUT collection. In particular, never
    // re-enter INTAKING after a speed dip: it resets and re-extends the one-shot compaction sweep.
    HopperManagerState intent = resolveIdleState(false);
    setStateFromRequest(intent == HopperManagerState.IDLE_DEPLOYED
        ? HopperManagerState.PREPARE_SCORE : intent);
  }

  /** Requests a lob/feed. */
  public void feedRequest() {
    setStateFromRequest(resolveFeedState());
  }

  /** Returns the hopper to its resolved idle intent (deployed / stowed / safe-stow). */
  public void idleRequest() {
    setStateFromRequest(resolveIdleState());
  }

  /** Ends this shot's sweep. A PREPARE gate uses idleRequest alone and must not call this. */
  public void resetScoreCompaction() {
    boolean wasStarted = scoreSweepStarted;
    scoreSweepStarted = false;
    scoreAgitation = null;
    scoreSweepFeedingStarted = false;
    prepareCompactionAllowed = false;
    scoreSweepLastRanAt = Double.NaN;
    // A release during PREPARE may leave the hopper already in its idle state. Its next self-
    // request has no afterTransition, so restore the ordinary idle target here as well.
    if (wasStarted && state == HopperManagerState.IDLE_DEPLOYED) {
      commandDeploy(DeployPose.INTAKE);
    } else if (wasStarted && state == HopperManagerState.IDLE_STOWED) {
      commandStow();
    }
  }

  /** Requests the two-way jam clear. */
  public void unjamRequest() {
    setStateFromRequest(HopperManagerState.UNJAMMING);
  }

  /** Starts current-homing the deploy. One call kicks it off; {@link Deploy#periodic()} finishes it. */
  public void homeDeployRequest() {
    resetIntakeReach();
    resetScoreCompaction();
    deploy.home();
    deployPose = DeployPose.INTAKE; // 581 homing always ends at full extension.
  }

  /** Sets whether the driver is holding eject. Eject outranks intake, stow, and active shots. */
  public void setDriverWantsEject(boolean wantsEject) {
    driverWantsEject = wantsEject;
  }

  /**
   * Sets whether the driver wants to intake. Side effect (581): always clears the safe-stow request
   * first, so asking to intake cancels a pending safe stow.
   */
  public void setDriverWantsIntake(boolean wantsIntake) {
    wantsSafeStow = false;
    driverWantsIntake = wantsIntake;
  }

  /** Sets whether the operator wants a full stow. */
  /** Whether the intake is being held in ({@link #setOperatorWantsStow}). */
  public boolean operatorWantsStow() {
    return operatorWantsStow;
  }

  public void setOperatorWantsStow(boolean wantsStow) {
    operatorWantsStow = wantsStow;
    if (wantsStow) resetIntakeReach();
  }

  /** Sets whether a kicker-clearing safe stow is wanted. */
  public void setWantsSafeStow(boolean wantsSafeStow) {
    this.wantsSafeStow = wantsSafeStow;
    if (wantsSafeStow) resetIntakeReach();
  }

  // ==========================================================================================
  // Queries consumed by RobotManager
  // ==========================================================================================

  /**
   * 581 {@code isFull()}: the hopper is at HIGH capacity. Delegates to the injected supplier, which
   * carries 581's sim/real + CANrange logic in the RobotContainer wiring.
   */
  public boolean isFull() {
    return hopperFull.getAsBoolean();
  }

  /**
   * 581 {@code isIntaking()} (was {@code intake.getState() == INTAKE}). The reduced Intake has no
   * state introspection, so we report it from the hopper states that command {@code intake.intake()}.
   */
  public boolean isIntaking() {
    return isIntakingState();
  }

  /**
   * <b>Not "is the hopper shooting".</b> True when a shot is <em>not yet finished</em> — which
   * includes not having started.
   *
   * <p>The name came from 581 and is wrong, and an audit of this file called the early return a defect
   * on the strength of it. It is not: trace the one real caller and the behaviour is exactly right.
   * {@code Numbers.aimedShot} exits on {@code t >= min && !isShooting()}, and it needs three things —
   * keep aiming before {@code RobotManager} reaches a shooting state, keep aiming while the ball is
   * still in the tower, stop once it has gone. Returning {@code true} outside a shooting state is what
   * delivers the first of those. "Fixing" the inversion would make the command exit at
   * {@code minSeconds} on a shot that had not started yet, cutting it off.
   *
   * <p>So the logic is unchanged and only the name is honest now. {@link #isShooting()} is kept as a
   * deprecated alias because it is the name in 581's code and in the comments that cite it.
   *
   * @return false only when a shot has started and the tower has cleared
   */
  public boolean isShotUnfinished() {
    return isShooting();
  }

  /**
   * 581 {@code isShooting()}, kept verbatim. Prefer {@link #isShotUnfinished()}, whose name says what
   * this actually returns: this one reads as the opposite of its behaviour, which is how it came to be
   * reported as a bug.
   *
   * @deprecated the behaviour is correct and the name is not; call {@link #isShotUnfinished()}.
   */
  @Deprecated
  public boolean isShooting() {
    if (state != HopperManagerState.SCORE
        && state != HopperManagerState.SCORE_AND_INTAKE
        && state != HopperManagerState.FEED
        && state != HopperManagerState.FEED_AND_INTAKE) {
      // You need to actually be in a shooting state.
      return true;
    }
    return isShootingStrict();
  }

  private boolean isShootingStrict() {
    if (RobotBase.isSimulation()) {
      return !timeout(1.5);
    }
    return towerSensorDebounced;
  }

  /** The current coordinator state, for telemetry and tests. */
  public HopperManagerState getState() {
    return state;
  }

  // ==========================================================================================
  // Helpers
  // ==========================================================================================

  private boolean isIntakingState() {
    return state == HopperManagerState.INTAKING
        || state == HopperManagerState.SCORE_AND_INTAKE
        || state == HopperManagerState.FEED_AND_INTAKE;
  }

  private boolean hasBeenIntaking() {
    return isIntakingState() && intakingTimer.hasElapsed(INTAKE_FILL_DELAY_SECONDS);
  }

  /** Advance only the rack and its inward roller assist; the caller owns floor/feeder outputs. */
  private void runScoreSweep() {
    double measured = deploy.getLengthInches();
    if (!Double.isFinite(measured)) {
      deploy.idle();
      intake.idle();
      scoreSweepLastRanAt = Double.NaN;
      return;
    }
    deployPose = DeployPose.SCORE_COMPACTION;
    deploy.setLengthInches(scoreSweepLengthInches(timestamp.getAsDouble(), measured));
    if (scoreSweepElapsed < SCORE_SWEEP_START_DELAY_SECONDS) intake.idle();
    else if (scoreSweepGoalInches > scoreSweepEndInches) intake.retractAssist();
    // Keep feeding Fuel inward after the continuous stroke finishes; readiness pauses still idle
    // these rollers in PREPARE_SCORE, and the rack remains at its existing safe endpoint.
    else if (state == HopperManagerState.SCORE) intake.shoot();
    else intake.idle();
  }

  /** Active-time profile: settle, move continuously inward at reduced pace, then hold. */
  private double scoreSweepLengthInches(double now, double measuredInches) {
    double delta = 0;
    if (!scoreSweepStarted) {
      scoreSweepEndInches = Math.min(stowTargetInches(true, false),
          Math.clamp(measuredInches, Deploy.STOW_LENGTH_INCHES, Deploy.DEPLOYED_LENGTH_INCHES));
      scoreSweepStartInches = Math.clamp(measuredInches, scoreSweepEndInches, Deploy.DEPLOYED_LENGTH_INCHES);
      scoreSweepDuration = compactionSweepSeconds.get();
      scoreSweepElapsed = 0.0;
      scoreAgitation = new ScoreAgitation(scoreSweepStartInches, scoreSweepEndInches, scoreSweepDuration);
      scoreSweepStarted = true;
    } else if (Double.isFinite(now) && Double.isFinite(scoreSweepLastRanAt)) {
      delta = Math.max(0.0, now - scoreSweepLastRanAt);
      scoreSweepElapsed += delta;
    }
    scoreSweepLastRanAt = Double.isFinite(now) ? now : Double.NaN;
    if (scoreSweepElapsed < SCORE_SWEEP_START_DELAY_SECONDS) {
      scoreSweepGoalInches = scoreSweepStartInches;
      return scoreSweepGoalInches;
    }
    // Only the ready-active portion after the delay advances the captured continuous inward profile.
    delta = Math.max(0, scoreSweepElapsed - SCORE_SWEEP_START_DELAY_SECONDS)
        - Math.max(0, scoreSweepElapsed - delta - SCORE_SWEEP_START_DELAY_SECONDS);
    var feedback = deploy.getPositionFeedback();
    scoreSweepGoalInches = scoreAgitation.update(delta,
        feedback.leaderInches(), feedback.followerInches(), feedback.trusted());
    return scoreSweepGoalInches;
  }

  /** During a shooting gate pause, hold position instead of stowing early or extending again. */
  private boolean holdPausedScoreSweep() {
    if (!scoreSweepStarted) {
      return false;
    }
    scoreSweepLastRanAt = Double.NaN;
    deploy.setLengthInches(scoreSweepGoalInches);
    return true;
  }

  private void holdScoreSweepWaitingPosition() {
    if (Double.isFinite(scoreSweepWaitingInches)) {
      deploy.setLengthInches(Math.clamp(scoreSweepWaitingInches,
          Deploy.STOW_LENGTH_INCHES, Deploy.DEPLOYED_LENGTH_INCHES));
    } else {
      deploy.idle();
    }
  }

  private void commandDeploy(DeployPose pose) {
    deployPose = pose;
    deploy.setLengthInches(Math.min(Deploy.MAX_OPERATIONAL_LENGTH_INCHES,
        pose.lengthInches + (pose == DeployPose.INTAKE ? intakeReach.extraInches() : 0)));
  }

  private double timeInState() {
    return timestamp.getAsDouble() - lastTransitionTimestamp;
  }

  private boolean timeout(double seconds) {
    return timeInState() >= seconds;
  }

  private void logTelemetry() {
    CatalystLog.log("HopperManager/State", state.name());
    CatalystLog.log("HopperManager/SweepStarted", scoreSweepStarted);
    CatalystLog.log("HopperManager/SweepElapsedSeconds", scoreSweepElapsed);
    CatalystLog.log("HopperManager/SweepDurationSeconds", scoreSweepDuration);
    CatalystLog.log("HopperManager/SweepGoalInches", scoreSweepGoalInches);
    CatalystLog.log("HopperManager/SweepTargetSpeedInchesPerSecond",
        scoreAgitation == null || !Double.isFinite(scoreSweepLastRanAt)
            || scoreSweepElapsed < SCORE_SWEEP_START_DELAY_SECONDS
            ? 0.0 : scoreAgitation.targetSpeedInchesPerSecond());
    CatalystLog.log("HopperManager/AgitationPhase", scoreAgitation == null ? "INACTIVE" : scoreAgitation.phase().name());
    CatalystLog.log("HopperManager/AgitationReopenConfirmed", scoreAgitation != null && scoreAgitation.reopened());
    CatalystLog.log("HopperManager/AgitationSkippedReason", scoreAgitation == null ? "" : scoreAgitation.skippedReason());
    CatalystLog.log("HopperManager/DeployPose", deployPose.name());
    CatalystLog.log("Numbers/Intake/ReachLevel", intakeReach.level());
    CatalystLog.log("Numbers/Intake/ReachExtraInches", intakeReach.extraInches());
    CatalystLog.log("Numbers/Intake/CollectionGoalInches", Math.min(Deploy.MAX_OPERATIONAL_LENGTH_INCHES,
        Deploy.DEPLOYED_LENGTH_INCHES + intakeReach.extraInches()));
    CatalystLog.log("HopperManager/TowerSensorDebounced", towerSensorDebounced);
    CatalystLog.log("HopperManager/DriverWantsIntake", driverWantsIntake);
    CatalystLog.log("HopperManager/AutoRollerPrespin", autoIntakeRollerPrespin && RobotState.isAutonomousEnabled());
    CatalystLog.log("HopperManager/DriverWantsEject", driverWantsEject);
    CatalystLog.log("HopperManager/OperatorWantsStow", operatorWantsStow);
    CatalystLog.log("HopperManager/IsFull", isFull());
    CatalystLog.log("HopperManager/StowHeldOffFuel", stowHeldOffFuel);
  }
}
