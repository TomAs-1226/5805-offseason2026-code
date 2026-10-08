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
 * capacity thresholding inline. Here that hardware wiring lives in {@code RobotContainer}: the
 * constructor takes two {@link BooleanSupplier}s instead —
 * <ul>
 *   <li>{@code hopperFull}: 581's {@code isFull()} (hopper CANrange at HIGH capacity), and
 *   <li>{@code towerSensor}: the raw "fuel is at the shooter" boolean (already de-polarised for the
 *       comp/practice bot and gated by {@code USE_TOWER_SENSOR} in the wiring).
 * </ul>
 * The 0.25 s falling-edge debounce on the tower sensor is behaviour, not wiring, so it is kept here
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

  // 581 HopperManagerConfig.HOPPER_COMPACTION_DELAY: how long after entering SCORE/FEED before the
  // deploy sweeps in to compact the remaining fuel. 0.25 s on 581's comp bot of 2026-09-18 (0.7 s
  // when this robot was ported in July).
  private final TunableNumber compactionDelaySeconds =
      new TunableNumber("HopperManager/CompactionDelay", 0.25);

  // 581 HopperManagerConfig.HOPPER_COMPACTION_SHUFFLE_INTERVAL: while scoring, the deploy moves
  // between the compaction length and full extension every this many seconds, shaking the last fuel
  // down (581, 2026-09-18). 0 holds the compaction length instead, as the July port did. 581 shuffle
  // every 0.25 s; on this robot that threw the intake in and out four times a second (2026-10-07),
  // so it moves once a second here.
  //
  // These three are plain NetworkTables entries under /Catalyst/Numbers/Hopper/, live on the robot
  // and back at these values when the code restarts. Not TunableNumbers: Numbers switches those off
  // at boot, and one made of them answers its default whatever the dashboard says.
  private final LiveNumber compactionShuffleSeconds = new LiveNumber("ShuffleSecondsPerStroke", 1.0, 0.0, 3.0);

  // The shuffle on this robot (drive team, 2026-10-07). It comes in to the same length every time,
  // and never all the way: fully in with Fuel aboard, the intake crushes the hopper. It goes out
  // furthest the first time, when the hopper is fullest, and less far each time after, as the Fuel
  // goes; when the stroke is under half an inch it stays in.
  private final LiveNumber shuffleInInches =
      new LiveNumber("ShuffleInInches", 7.5, Deploy.MIN_LENGTH_INCHES, Deploy.MAX_LENGTH_INCHES);
  private final LiveNumber shuffleShrink = new LiveNumber("ShuffleShrinkPerStroke", 0.75, 0.0, 1.0);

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
  private static final double SHUFFLE_LEAST_STROKE_INCHES = 0.5;

  /** When this shot's shuffle began, and when SCORE last ran: a gate that blinks does not start it again. */
  private double shuffleStartedAt = Double.NEGATIVE_INFINITY;
  private double scoreLastRanAt = Double.NEGATIVE_INFINITY;
  private static final double SAME_SHOT_S = 0.5;

  /**
   * Whether there is Fuel in the hopper (Numbers: the CANrange sees something nearer than the empty
   * floor). With Fuel aboard a stow the driver asks for stops at the shuffle's in-length instead of
   * fully in, where the intake crushes the hopper on it, and goes the rest of the way by itself once
   * the Fuel is gone. An auto's stow is always all the way: it is for the trench.
   */
  private BooleanSupplier fuelAboard = () -> false;
  private final Debouncer fuelAboardDebouncer = new Debouncer(0.5, DebounceType.kBoth);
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
   * 581 {@code DeployState}; {@link Deploy#setLengthInches} clamps to {@code [5.0, 11.8]}, so {@code
   * SCORE_COMPACTION}'s placeholder 1.0 lands at the 5.0 floor exactly as it did on 581.
   */
  private enum DeployPose {
    INTAKE(Deploy.MAX_LENGTH_INCHES), // 581 DeployState.INTAKE (MAX_LENGTH = 11.8)
    STOW(5.0), // 581 DeployState.STOW (raised 1.0 -> 5.0 in commit 84074ccc)
    SAFE_KICKER_STOW(7.915), // 581 DeployState.SAFE_KICKER_STOW
    SCORE_COMPACTION_WAITING(Deploy.MAX_LENGTH_INCHES - 2.5), // 581 SCORE_COMPACTION_WAITING, 2026-09-18 (MAX-2.5 = 9.3; MAX-3.5 in July)
    SCORE_COMPACTION(1.0), // 581 SCORE_COMPACTION (placeholder 1.0, clamps to the 5.0 floor)
    FEED_COMPACTION(6.915), // 581 FEED_COMPACTION
    BEAST_MODE_COMPACTION(5.0); // 581 BEAST_MODE_COMPACTION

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
      new Debouncer(TOWER_SENSOR_DEBOUNCE_SECONDS, DebounceType.kFalling);
  private final Timer intakingTimer = new Timer();

  private HopperManagerState state = HopperManagerState.IDLE_DEPLOYED;
  private double lastTransitionTimestamp = Timer.getTimestamp();

  // Last deploy pose commanded — stands in for 581's deploy.getState() (see class javadoc).
  private DeployPose deployPose = DeployPose.INTAKE;

  private boolean towerSensorDebounced = false;

  private boolean driverWantsIntake = false;
  private boolean driverWantsEject = false;
  private boolean operatorWantsStow = false;
  private boolean wantsSafeStow = false;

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
   * @param towerSensor raw "fuel at the shooter" boolean, de-polarised and gated in RobotContainer
   */
  public HopperManager(
      Deploy deploy,
      Intake intake,
      Conveyor conveyor,
      Feeder feeder,
      BooleanSupplier hopperFull,
      BooleanSupplier towerSensor) {
    this.deploy = deploy;
    this.intake = intake;
    this.conveyor = conveyor;
    this.feeder = feeder;
    this.hopperFull = hopperFull;
    this.towerSensor = towerSensor;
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
    // 581 read a DigitalInput here (with comp/practice polarity inversion and a USE_TOWER_SENSOR
    // gate); that wiring now lives in RobotContainer behind the towerSensor supplier. We keep only
    // the load-bearing 0.25 s falling debounce.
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
    state = newState;
    lastTransitionTimestamp = Timer.getTimestamp();
    afterTransition(newState);
  }

  /**
   * Stowing: while the intake is still on its way in, its rollers and the floor turn inward slowly, so
   * the Fuel in front of it is carried in rather than pinched under it; once it is in, they stop.
   */
  private void runRollersWhileRetracting() {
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
        commandDeploy(DeployPose.INTAKE);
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
        intake.intake();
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
      case SCORE -> {
        // INTERLOCK (581): don't move the deploy back out to intake if it's already compacting from
        // a previous shot cycle. 581 checks deploy.getState(); we check our tracked deployPose.
        if (deployPose != DeployPose.SCORE_COMPACTION
            && deployPose != DeployPose.SCORE_COMPACTION_WAITING) {
          commandDeploy(DeployPose.INTAKE);
        }
        intake.shoot();
        conveyor.initialShot();
        feeder.shoot();
      }
      case SCORE_AND_INTAKE -> {
        commandDeploy(DeployPose.INTAKE);
        intake.intake();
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
        intake.intake();
        conveyor.shoot();
        feeder.shoot();
      }
    }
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
      case SCORE -> {
        if (shouldBeastMode) {
          // Beast mode skips the compaction delay and squeezes at once. 581 squeeze to the stow
          // length; on this robot that is the intake on a hopper of Fuel, so it stops where the
          // shuffle does.
          deployPose = DeployPose.BEAST_MODE_COMPACTION;
          deploy.setLengthInches(stowTargetInches(true, false));
          intake.shoot();
          conveyor.shoot();
        } else if (timeout(compactionDelaySeconds.get())
            || Timer.getTimestamp() - scoreLastRanAt < SAME_SHOT_S) {
          // After the delay: compact the remaining fuel, intake off - shuffling in and out, or
          // held in with the shuffle at 0.
          double now = Timer.getTimestamp();
          if (now - scoreLastRanAt >= SAME_SHOT_S) {
            shuffleStartedAt = now;
          }
          deployPose = DeployPose.SCORE_COMPACTION;
          deploy.setLengthInches(shuffleLengthInches(now - shuffleStartedAt));
          intake.idle();
          conveyor.shoot();
        } else {
          commandDeploy(DeployPose.SCORE_COMPACTION_WAITING);
        }
        if (!shouldBeastMode && timeout(compactionDelaySeconds.get())) {
          scoreLastRanAt = Timer.getTimestamp();
        }
      }
      case IDLE_STOWED -> {
        // 581 re-issues the full stow every loop as a latching guard.
        commandStow();
        runRollersWhileRetracting();
        feeder.idle();
      }
      case FEED -> {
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
   * 581 smartIntakeBallFillRequest(): fill if allowed; else if the tower already holds fuel, idle;
   * otherwise run the intake-assist churn (conveyor forward at low volts, feeder <b>backward</b> to
   * hold fuel below the tower sensor).
   */
  private void smartIntakeBallFill() {
    if (shouldFillBalls()) {
      conveyor.ballFilling();
      feeder.ballFilling();
    } else if (towerSensorDebounced) {
      conveyor.idle();
      feeder.idle();
    } else {
      conveyor.intakeAssist(); // 581 conveyor.intakeRequest() (INTAKE state, ";TBD" 2 V)
      feeder.intaking(); // 581 feeder.intakeRequest() (INTAKING state, -1 V backward)
    }
  }

  // ==========================================================================================
  // State resolution ladders (581)
  // ==========================================================================================

  private HopperManagerState resolveIdleState() {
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
   * @param shouldBeastMode true to skip the compaction delay and use the beast-mode deploy sweep
   */
  public void scoreRequest(boolean shouldBeastMode) {
    this.shouldBeastMode = shouldBeastMode;
    setStateFromRequest(resolveScoreState());
  }

  /** Requests a scoring feed with beast mode off. */
  public void scoreRequest() {
    scoreRequest(false);
  }

  /** Requests a lob/feed. */
  public void feedRequest() {
    setStateFromRequest(resolveFeedState());
  }

  /** Returns the hopper to its resolved idle intent (deployed / stowed / safe-stow). */
  public void idleRequest() {
    setStateFromRequest(resolveIdleState());
  }

  /** Requests the two-way jam clear. */
  public void unjamRequest() {
    setStateFromRequest(HopperManagerState.UNJAMMING);
  }

  /** Starts current-homing the deploy. One call kicks it off; {@link Deploy#periodic()} finishes it. */
  public void homeDeployRequest() {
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
  }

  /** Sets whether a kicker-clearing safe stow is wanted. */
  public void setWantsSafeStow(boolean wantsSafeStow) {
    this.wantsSafeStow = wantsSafeStow;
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

  /**
   * Where the intake is asked to be, {@code seconds} into a shot's shuffle: in, out, in, out a
   * little less, and so on, a stroke every shuffle interval.
   */
  double shuffleLengthInches(double seconds) {
    double in = Math.max(DeployPose.STOW.lengthInches, Math.min(DeployPose.INTAKE.lengthInches, shuffleInInches.get()));
    double interval = compactionShuffleSeconds.get();
    if (!(interval > 0)) {
      return in;
    }
    long stroke = (long) (Math.max(0.0, seconds) / interval);
    if (stroke % 2 == 0) {
      return in;
    }
    double shrink = Math.max(0.0, Math.min(1.0, shuffleShrink.get()));
    double out = (DeployPose.INTAKE.lengthInches - in) * Math.pow(shrink, stroke / 2);
    return out < SHUFFLE_LEAST_STROKE_INCHES ? in : in + out;
  }

  private void commandDeploy(DeployPose pose) {
    deployPose = pose;
    deploy.setLengthInches(pose.lengthInches);
  }

  private double timeInState() {
    return Timer.getTimestamp() - lastTransitionTimestamp;
  }

  private boolean timeout(double seconds) {
    return timeInState() >= seconds;
  }

  private void logTelemetry() {
    CatalystLog.log("HopperManager/State", state.name());
    CatalystLog.log("HopperManager/DeployPose", deployPose.name());
    CatalystLog.log("HopperManager/TowerSensorDebounced", towerSensorDebounced);
    CatalystLog.log("HopperManager/DriverWantsIntake", driverWantsIntake);
    CatalystLog.log("HopperManager/DriverWantsEject", driverWantsEject);
    CatalystLog.log("HopperManager/OperatorWantsStow", operatorWantsStow);
    CatalystLog.log("HopperManager/IsFull", isFull());
    CatalystLog.log("HopperManager/StowHeldOffFuel", stowHeldOffFuel);
  }
}
