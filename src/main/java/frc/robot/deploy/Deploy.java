package frc.robot.deploy;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.Slot2Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.mechanisms.DifferentialMechanism;
import com.ctre.phoenix6.mechanisms.DifferentialMotorConstants;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.lib.catalyst.hardware.CANRegistry;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.util.AlertManager;
import frc.robot.Constants;
import frc.robot.config.RobotKind;
import frc.robot.lib.mechanisms.DifferentialLinearMechanism;
import frc.robot.lib.mechanisms.TravelGuard;
import org.wpilib.system.Timer;
import org.wpilib.driverstation.RobotState;

/**
 * The deploy: a two-motor linear extension that pushes the intake/hopper structure out in front of
 * the robot, and retracts to compact fuel toward the shooter during a shot.
 *
 * <p>Each side is a Kraken with a 10-tooth pinion on a 50-tooth gear, and on that gear's shaft a
 * 10-tooth pinion on a 57-tooth rack: two rack teeth for every turn of the motor. The printed stops
 * keep the carriage off the ends of the rack, and the rack breaks if it is driven past either one, so
 * three things here exist only to make that impossible:
 *
 * <ul>
 *   <li><b>No drive into a stop, ever.</b> 581 found its zero by driving the carriage into a stop
 *       until both motors drew 35 A. This robot does what 5805's 2026 robot did: it is switched on
 *       stowed, and that is its zero ({@link #startUp()}).
 *   <li><b>The travel is measured, once, by hand.</b> With the motors off a person slides the carriage
 *       from one end to the other and the encoders count it ({@link #beginHandTravel()}). The code's
 *       lengths are then laid over that travel, a margin in from each end, and each motor controller
 *       is given the two limits to enforce by itself.
 *   <li><b>A motor that pushes and does not move stops pushing</b> ({@link TravelGuard.StallCutout}):
 *       whatever the zero and the limits say, this is what a wrong one looks like.
 * </ul>
 *
 * <p><b>Lengths are 581's inches, and nominal.</b> {@value #MIN_LENGTH_INCHES} is the inner reference and {@value
 * #DEPLOYED_LENGTH_INCHES} is fully out, because the hopper's sequences are written in those numbers. What
 * the two mean on this robot is wherever the hand travel put them; a length between them is the same
 * share of the way. Normal powered retraction stops at {@value #STOW_LENGTH_INCHES}; the original
 * inner reference remains exclusively for encoder zero and travel measurement.
 *
 * <p>Two {@link TalonFX} motors are coupled to the same carriage but mounted opposed, so they run
 * through a Phoenix&nbsp;6 {@link DifferentialMechanism}: the average axis carries the length, the
 * difference axis is pinned to zero to keep the two sides from racking. That plumbing lives in
 * {@link DifferentialLinearMechanism}. This is a plain subsystem: {@link #periodic()} is ticked every
 * loop by the owning manager, and the state methods set the intent that {@code periodic()} actuates.
 * The gains and current limits are team 581's ({@code DeployConfig}, frc-2026 comp-bot).
 */
public class Deploy {
  // --- Travel ---

  /** Original calibration reference; never change it to adjust the operational intake target. */
  public static final double MAX_LENGTH_INCHES = 11.8;
  /** Wider collection opening, independent of the original calibrated stop-to-stop geometry. */
  public static final double DEPLOYED_LENGTH_INCHES = MAX_LENGTH_INCHES + 0.75;
  /** Optional teleop combo reach; does not change the default or the calibrated geometry. */
  public static final double MAX_OPERATIONAL_LENGTH_INCHES = DEPLOYED_LENGTH_INCHES
      + frc.robot.intake.IntakeReach.EXTRA_MORE_INCHES;

  /** Original inner reference; retained for encoder zero and measured-travel scaling. */
  public static final double MIN_LENGTH_INCHES = 5.0;

  /** October 9: 0.5 inch farther inward than the previous bumper-flush stop, still 2 inches out. */
  public static final double STOW_LENGTH_INCHES = MIN_LENGTH_INCHES + 2.0;
  /** User-approved bump-only partial retraction; trenches still require exact full stow. */
  public static final double BUMP_READY_LENGTH_INCHES = 10.5;

  /** Original calibration endpoint margin, retained independently of the operational target. */
  static final double END_MARGIN_INCHES = 0.15;

  /** Where the carriage sits when it rests on its inner end: where the robot is switched on. */
  static final double REST_INCHES = MIN_LENGTH_INCHES - END_MARGIN_INCHES;

  /** Original outer calibration reference; the operational target is separate. */
  static final double FAR_INCHES = MAX_LENGTH_INCHES + END_MARGIN_INCHES;

  /**
   * Original fraction of measured travel used to define the calibration references. Preserve it when
   * changing the operational target, so stored motor travel continues to map to the same positions.
   * The operational target and its hardware soft limit still stop short of the printed outer stop.
   */
  public static final double EXTEND_SHARE = 0.85;

  /** The outer stop itself, in the code's inches: beyond {@link #FAR_INCHES}, never commanded. */
  static final double STOP_INCHES = REST_INCHES + (FAR_INCHES - REST_INCHES) / EXTEND_SHARE;

  /**
   * Whether both motor controllers carry a Pro licence. Without one Phoenix refuses torque-current
   * control, so the extension runs on voltage, capped low, with gains in volts.
   */
  static final boolean PRO_LICENSED = false;

  /** The most the voltage loop may apply either way, volts. First value on the robot: gentle. */
  private static final double PEAK_VOLTS = 3.0;
  /** Faster outward carriage motion; reverse remains gentle with the existing travel/stall guards. */
  static final double EXTEND_PEAK_VOLTS = 4.0;

  /**
   * The motor controllers' own limits: just outside the commanded range, and short of both ends. At
   * rest the carriage is already under the lower one, so nothing can push it into the inner stop.
   */
  private static final double SOFT_LIMIT_SLACK_INCHES = 0.05;

  /** A count this far outside the two ends is not a count of this mechanism. */
  private static final double BOOT_SLACK_INCHES = 0.4;

  /** The two sides' counts further apart than this are not both right. */
  private static final double SIDES_AGREE_INCHES = 1.0;

  /** A count within this of the inner end, as a hand travel begins, is an intake that is stowed. */
  private static final double STARTS_AT_REST_INCHES = 0.75;

  /**
   * Where each side started between its two ends, as a share of the travel: one carriage, so the same
   * for both. A side counting backwards reads the other's share taken from one, and from stowed that
   * is the whole travel apart.
   */
  private static final double SIDES_OPPOSED_FRACTION = 0.5;

  /** Through a hand travel the two sides may count this share of the travel apart, no more. */
  private static final double SIDES_DIFFER_FRACTION = 0.1;

  private static final double POSITION_TOLERANCE_INCHES = 0.25; // 581 POSITION_TOLERANCE

  /**
   * 581's scale: a 40:8 reduction onto a pinion of 0.5 in pitch radius, motor rotations per inch.
   * What this robot uses until its own travel has been measured, and what simulation always uses.
   */
  private static final double NOMINAL_ROTATIONS_PER_INCH = (40.0 / 8.0) * (1 / (Math.PI * (2 * 0.5)));

  /** End to end in motor rotations at 581's scale: what an unmeasured robot is taken to have. */
  public static final double NOMINAL_TRAVEL_MOTOR_ROTATIONS =
      (FAR_INCHES - REST_INCHES) * NOMINAL_ROTATIONS_PER_INCH;

  /**
   * The least and the most a hand travel may measure, motor rotations, and still be believed. Two
   * rack teeth a rotation: under 8 teeth nobody moved it end to end, and the rack has only 57.
   */
  public static final double LEAST_TRAVEL_MOTOR_ROTATIONS = 4.0;
  public static final double MOST_TRAVEL_MOTOR_ROTATIONS = 28.5;

  /** Rack teeth for one turn of the motor: 10 to 50, then a 10-tooth pinion. */
  public static final double RACK_TEETH_PER_MOTOR_ROTATION = 10.0 / 50.0 * 10.0;

  // --- The stall cut-out, extending. Position control is 8 A per inch of error (581's kP), so 15 A
  // with nothing moving is two inches short and stuck.
  private static final double STALL_SPEED_INCHES_PER_S = 0.5;
  private static final double STALL_CURRENT_AMPS = 15.0;
  private static final double STALL_CONFIRM_S = 0.25;
  /** After a stall it holds this long before trying again, then twice as long each time, to the cap. */
  private static final double STALL_FIRST_HOLD_S = 1.0;
  private static final double STALL_LONGEST_HOLD_S = 16.0;

  // Slot 0: average (length) axis. Slot 1: difference (left/right sync) axis. Slot 2: railed
  // desync-recovery gains for the average axis. Verbatim from 581 DeployConfig.
  private static final Slot0Configs AVERAGE_GAINS =
      new Slot0Configs().withKP(8.0).withKI(0).withKD(0.0).withKG(0.0).withKS(0.0).withKV(0.0).withKA(0);
  private static final Slot1Configs DIFFERENCE_GAINS =
      new Slot1Configs().withKP(8.0).withKI(0).withKD(0.0).withKS(0.0).withKV(0.0);
  private static final Slot2Configs DIFFERENCE_GAINS_FIX_DESYNC =
      new Slot2Configs().withKP(200.0).withKI(0).withKD(0.0).withKS(0.0).withKV(0.0);

  // The same three in volts per inch, for the unlicensed case. 3 V an inch reaches the cap an inch out.
  private static final Slot0Configs AVERAGE_GAINS_VOLTS = new Slot0Configs().withKP(3.0);
  private static final Slot1Configs DIFFERENCE_GAINS_VOLTS = new Slot1Configs().withKP(3.0);
  private static final Slot2Configs DIFFERENCE_GAINS_FIX_DESYNC_VOLTS = new Slot2Configs().withKP(30.0);

  /**
   * One side's configuration (581 DeployConfig.LEFT_MOTOR_CONFIG / RIGHT_MOTOR_CONFIG). The two sides
   * differ only in {@code inverted}: they face opposite ways on the same axis ({@link
   * MotorAlignmentValue#Opposed}).
   */
  private static TalonFXConfiguration motorConfig(InvertedValue inverted, double rotationsPerInch) {
    return new TalonFXConfiguration()
        .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(rotationsPerInch))
        .withMotorOutput(
            new MotorOutputConfigs()
                .withNeutralMode(RobotKind.IS_COMP_BOT ? NeutralModeValue.Brake : NeutralModeValue.Coast)
                .withInverted(inverted))
        .withCurrentLimits(
            new CurrentLimitsConfigs().withStatorCurrentLimit(50).withSupplyCurrentLimit(18))
        // Asymmetric on purpose: extending (forward) may pull 100 A, retracting (reverse) is
        // capped at 35 A — a second safety layer limiting how hard the mechanism can crush inward.
        .withTorqueCurrent(
            new TorqueCurrentConfigs().withPeakForwardTorqueCurrent(100).withPeakReverseTorqueCurrent(-35))
        .withMotionMagic(
            new MotionMagicConfigs().withMotionMagicCruiseVelocity(200.0).withMotionMagicAcceleration(50.0))
        .withVoltage(PRO_LICENSED
            ? new com.ctre.phoenix6.configs.VoltageConfigs()
            : new com.ctre.phoenix6.configs.VoltageConfigs()
                .withPeakForwardVoltage(EXTEND_PEAK_VOLTS).withPeakReverseVoltage(-PEAK_VOLTS))
        .withSlot0(PRO_LICENSED ? AVERAGE_GAINS : AVERAGE_GAINS_VOLTS)
        .withSlot1(PRO_LICENSED ? DIFFERENCE_GAINS : DIFFERENCE_GAINS_VOLTS)
        .withSlot2(PRO_LICENSED ? DIFFERENCE_GAINS_FIX_DESYNC : DIFFERENCE_GAINS_FIX_DESYNC_VOLTS);
  }

  /** Which control request the average axis is driven with while homed. */
  private enum ControlMode {
    /** Plain position control on Slot 0 — the normal extend/retract. */
    POSITION,
    /** Motion Magic on Slot 0 — a profiled move, used for the compaction squeeze. */
    MOTION_MAGIC,
    /** Railed Slot 2 gains — force the two sides back into sync after a rack (581 desync fix). */
    DESYNC_FIX
  }

  /** What a hand travel found: whether it is believed, the travel, and a sentence for the pit. */
  public record HandResult(boolean ok, double travelMotorRotations, String message) {}

  private final DifferentialLinearMechanism mechanism;
  private final TravelGuard.StallCutout stall =
      new TravelGuard.StallCutout(STALL_SPEED_INCHES_PER_S, STALL_CURRENT_AMPS, STALL_CONFIRM_S);
  private final TravelGuard.Retry retry = new TravelGuard.Retry(STALL_FIRST_HOLD_S, STALL_LONGEST_HOLD_S);

  /** Motor rotations per inch in use; changes when a hand travel is accepted. */
  private double rotationsPerInch;

  /** Whether the travel has been measured on this robot. Until then nothing here moves it. */
  private boolean calibrated;

  /** How {@link #periodic()} actuates the goal each loop. */
  private ControlMode controlMode = ControlMode.POSITION;

  /** The length last asked for, clamped to the range. */
  private double askedInches = DEPLOYED_LENGTH_INCHES;

  /** The length being driven to: what was asked, or where it stalled while that is held. */
  private double goalInches = DEPLOYED_LENGTH_INCHES;

  /** When true, {@link #periodic()} holds the motors neutral instead of a position. */
  private boolean idling = false;

  /** Tracks the homed edge so we can drive to full extension the loop a zero is established. */
  private boolean wasHomed = false;

  /** Where the zero came from, for the pit: nothing yet, the boot assumption, a kept count, a person. */
  private String zeroFrom = "NONE";

  /** The furthest out it goes while a stall is held; {@link #MAX_OPERATIONAL_LENGTH_INCHES} otherwise. */
  private double stallLimitInches = MAX_OPERATIONAL_LENGTH_INCHES;

  private double lastLengthInches = Double.NaN;
  private double lastLengthTime = Double.NaN;
  private boolean saidUncalibrated = false;
  private final RetractionAdvisory retractionAdvisory = new RetractionAdvisory();
  private final DeployRetractionRecovery retractionRecovery = new DeployRetractionRecovery();
  private java.util.function.BooleanSupplier stowRecoveryAllowed = () -> false;
  private DeployRetractionRecovery.Result recoveryOutput =
      new DeployRetractionRecovery.Result(false, false, 0, 0, "INACTIVE");

  /** The encoders have been given their count for this run of the robot code ({@link #startUp()}). */
  private boolean started = false;

  /** {@link #home()} has been asked: the deploy may act on its count. */
  private boolean zeroWanted = false;

  /** The hand travel in progress, in motor rotations; null when none. */
  private TravelGuard.HandTravel hand;
  /** Each side's own count through the hand travel, to catch one side counting the other way. */
  private TravelGuard.HandTravel handLeader;
  private TravelGuard.HandTravel handFollower;
  private boolean homedBeforeHand;
  private boolean startedStowed;
  private String zeroBeforeHand = "NONE";

  /** The deploy at 581's scale, taken as measured: simulation, and the tests. */
  public Deploy() {
    this(NOMINAL_TRAVEL_MOTOR_ROTATIONS, true);
  }

  /**
   * @param travelMotorRotations end to end in motor rotations: a stored hand travel, or {@link
   *     #NOMINAL_TRAVEL_MOTOR_ROTATIONS}
   * @param calibrated whether that number was measured on this robot. An unmeasured deploy refuses
   *     to move. (Simulation has no rack to measure: Numbers passes true there.)
   */
  public Deploy(double travelMotorRotations, boolean calibrated) {
    boolean believable = travelMotorRotations >= LEAST_TRAVEL_MOTOR_ROTATIONS
        && travelMotorRotations <= MOST_TRAVEL_MOTOR_ROTATIONS;
    this.calibrated = calibrated && believable;
    // A measured travel runs stop to stop, and the lengths cover EXTEND_SHARE of it. The nominal
    // travel is 581's commanded range itself, with nothing beyond it to keep clear.
    this.rotationsPerInch = this.calibrated
        ? travelMotorRotations / (STOP_INCHES - REST_INCHES)
        : NOMINAL_TRAVEL_MOTOR_ROTATIONS / (FAR_INCHES - REST_INCHES);

    // Phoenix's DifferentialMechanism builds these two Talons itself, so Catalyst's motor wrapper -
    // which claims its own ids - never sees them. Claimed here, before they exist, so a clash with
    // any other device's id is a boot-time CANConflictException naming both.
    CANRegistry.register("DeployLeader", Constants.Mechanisms.DEPLOY_LEADER, Constants.EXTENDER_BUS, "TalonFX (Kraken X60)");
    CANRegistry.register("DeployFollower", Constants.Mechanisms.DEPLOY_FOLLOWER, Constants.EXTENDER_BUS, "TalonFX (Kraken X60)");
    DifferentialMechanism<TalonFX> differentialMechanism =
        new DifferentialMechanism<>(
            TalonFX::new,
            new DifferentialMotorConstants<TalonFXConfiguration>()
                .withNetwork(Constants.phoenixBus(Constants.EXTENDER_BUS))
                .withLeaderId(Constants.Mechanisms.DEPLOY_LEADER)
                .withFollowerId(Constants.Mechanisms.DEPLOY_FOLLOWER)
                .withAlignment(MotorAlignmentValue.Opposed)
                // Swapped on the robot 2026-10-06: the hand measurement counted down as the intake came out.
                .withLeaderInitialConfigs(motorConfig(InvertedValue.CounterClockwise_Positive, rotationsPerInch))
                .withFollowerInitialConfigs(motorConfig(InvertedValue.Clockwise_Positive, rotationsPerInch))
                .withFollowerUsesCommonLeaderConfigs(true));

    mechanism =
        new DifferentialLinearMechanism(
            differentialMechanism,
            DifferentialLinearMechanism.Config.builder()
                .range(STOW_LENGTH_INCHES, MAX_OPERATIONAL_LENGTH_INCHES)
                .tolerance(POSITION_TOLERANCE_INCHES)
                .differenceHold(0.0)
                .torqueCurrent(PRO_LICENSED)
                .build());
  }

  /**
   * Ask for the zero. Asked on the first enable, and by the autos. Nothing is driven to find it: the
   * zero is the count the encoders were given when the robot started ({@link #startUp()}), and this
   * is what lets the deploy act on it. Does nothing once there is a zero; a wrong one is replaced by
   * {@link #markStowedHere()}.
   *
   * <p>Refused until the travel has been measured on this robot: the limits are laid over the travel,
   * and a guess at it is how the rack gets broken.
   */
  public void home() {
    zeroWanted = true;
    if (!calibrated && !saidUncalibrated) {
      saidUncalibrated = true;
      AlertManager.getInstance().error("Deploy",
          "the intake's travel has not been measured on this robot, so it will not move. Robot "
              + "disabled, set Setup/MeasureTravel true, slide the intake fully in and fully out by "
              + "hand, and set it false.");
    }
  }

  /**
   * Once, as soon as both motor controllers answer: where the intake is as the robot starts.
   *
   * <p>The robot is switched on with the intake stowed, so a motor controller that has just powered
   * up - one counting from about zero - is given the inner end as its count. One that kept its power
   * through a restart of the robot code still has its count, and the count stands: restarting with
   * the intake out and assuming "stowed" would send the next extension a whole travel too far. See
   * {@link TravelGuard#bootZero}.
   *
   * <p>Done at start-up and not at the first enable, because from this moment the count follows the
   * carriage: an intake pulled out by hand between power-on and the match is then known to be out,
   * instead of being a count that happens to look like one that was kept.
   */
  private void startUp() {
    double leader = mechanism.getLeaderPosition();
    double follower = mechanism.getFollowerPosition();
    boolean kept =
        TravelGuard.bootZero(leader, REST_INCHES, STOP_INCHES, BOOT_SLACK_INCHES) == TravelGuard.Boot.KEEP_COUNT
            && TravelGuard.bootZero(follower, REST_INCHES, STOP_INCHES, BOOT_SLACK_INCHES)
                == TravelGuard.Boot.KEEP_COUNT
            && Math.abs(leader - follower) <= SIDES_AGREE_INCHES;
    if (kept) {
      zeroFrom = "COUNT KEPT";
    } else {
      mechanism.preset(REST_INCHES);
      zeroFrom = "ASSUMED STOWED";
    }
    armLimits();
    started = true;
  }

  /**
   * A person's word that the intake is fully stowed right now: the zero is put here, whatever the
   * encoders read. For the pit, after the robot was switched on with the intake out, or a stall.
   */
  public void markStowedHere() {
    if (hand != null) {
      return;
    }
    mechanism.preset(REST_INCHES);
    zeroFrom = "MARKED STOWED";
    armLimits();
    started = true;
    zeroWanted = true;
    if (calibrated) {
      mechanism.trustCount();
    }
  }

  /** The motor controllers' limits, and a clean slate for the stall cut-out. */
  private void armLimits() {
    mechanism.setSoftLimits(
        STOW_LENGTH_INCHES, MAX_OPERATIONAL_LENGTH_INCHES + SOFT_LIMIT_SLACK_INCHES);
    stallLimitInches = MAX_OPERATIONAL_LENGTH_INCHES;
    stall.reset();
    retry.reset();
    lastLengthInches = Double.NaN;
  }

  /** True once there is a zero. Position commands are ignored until then. */
  public boolean hasHomed() {
    return mechanism.isHomed();
  }

  /** Where the zero came from: NONE, ASSUMED STOWED, COUNT KEPT, MARKED STOWED, MEASURED, MEASURING. */
  public String zeroFrom() {
    return zeroFrom;
  }

  /** Whether the travel has been measured on this robot (always true in simulation's default deploy). */
  public boolean isCalibrated() {
    return calibrated;
  }

  // ---------------------------------------------------------------- the hand travel

  /**
   * Start measuring the travel by hand: the motors are released and coast, every position is refused,
   * and from now on the lowest and highest count seen are the two ends. Robot disabled; the caller
   * checks. Slide the carriage fully in and fully out, in either order, then {@link #endHandTravel()}.
   *
   * @param startsStowed the person's word that it is fully stowed as the measuring begins. Then the
   *     way the count runs as it comes out says whether the motors are the right way round, which
   *     nothing else can say without driving them.
   */
  public void beginHandTravel(boolean startsStowed) {
    // Believed only if the count agrees: an intake that reads as out when the measuring begins was
    // not stowed, whatever was said, and its start then proves nothing about the motors.
    this.startedStowed =
        startsStowed && started && Math.abs(getLengthInches() - REST_INCHES) <= STARTS_AT_REST_INCHES;
    homedBeforeHand = mechanism.isHomed();
    zeroBeforeHand = zeroFrom;
    mechanism.unhome();
    mechanism.setCoast(true);
    hand = new TravelGuard.HandTravel();
    handLeader = new TravelGuard.HandTravel();
    handFollower = new TravelGuard.HandTravel();
    zeroFrom = "MEASURING";
  }

  /** Whether a hand travel is being measured. */
  public boolean measuringHandTravel() {
    return hand != null;
  }

  /**
   * Finish the hand travel. If the two ends are a believable distance apart, the scale is set from
   * them, the zero is put exactly where the carriage now is between them - no assumption needed -
   * and the limits are armed. Otherwise nothing changes: the deploy has the zero it had.
   *
   * @return what was found; the caller stores {@code travelMotorRotations} when {@code ok}
   */
  public HandResult endHandTravel() {
    if (hand == null) {
      return new HandResult(false, 0.0, "no hand travel was in progress");
    }
    TravelGuard.HandTravel measured = hand;
    hand = null;
    mechanism.setCoast(!RobotKind.IS_COMP_BOT);
    double travel = measured.travel();
    // Each side on its own first: a side counting backwards leaves the average where it was, and
    // that must read as a wrong side, not as an intake nobody moved.
    double furthest = Math.max(handLeader.travel(), handFollower.travel());
    String refused = null;
    if (furthest < LEAST_TRAVEL_MOTOR_ROTATIONS) {
      refused = String.format(
          "the intake moved %.1f motor rotations (%.0f rack teeth): not a full travel, nothing saved. "
              + "It should be between %.0f and %.0f rotations.",
          furthest, furthest * RACK_TEETH_PER_MOTOR_ROTATION, LEAST_TRAVEL_MOTOR_ROTATIONS,
          MOST_TRAVEL_MOTOR_ROTATIONS);
    } else if (Math.abs(handLeader.travel() - handFollower.travel()) > SIDES_DIFFER_FRACTION * furthest
        || Math.abs(handLeader.startFraction() - handFollower.startFraction()) > SIDES_OPPOSED_FRACTION) {
      // One carriage, so both sides turn the same. If they did not count the same, one of them is
      // counting backwards or slipped, and a scale laid over their average would be wrong for both.
      refused = String.format(
          "the two sides counted differently (%.1f and %.1f motor rotations): nothing saved. One motor's "
              + "direction is wrong in Deploy, or one side slipped a tooth.",
          handLeader.travel(), handFollower.travel());
    } else if (!measured.plausible(LEAST_TRAVEL_MOTOR_ROTATIONS, MOST_TRAVEL_MOTOR_ROTATIONS)) {
      refused = String.format(
          "the intake moved %.1f motor rotations (%.0f rack teeth): more than the rack has, nothing "
              + "saved. It should be between %.0f and %.0f rotations.",
          travel, travel * RACK_TEETH_PER_MOTOR_ROTATION, LEAST_TRAVEL_MOTOR_ROTATIONS,
          MOST_TRAVEL_MOTOR_ROTATIONS);
    } else if (startedStowed && measured.start() == TravelGuard.HandTravel.Start.HIGH_END) {
      // It began stowed and the count fell as it came out: the motors would extend it by driving in.
      refused = "the count went DOWN as the intake came out: both motors' directions are wrong in "
          + "Deploy (swap the two Inverted values). Nothing saved.";
    }
    if (refused != null) {
      // Nothing was seeded and the scale is unchanged, so the count it had is as good as it was.
      zeroFrom = "NONE";
      if (homedBeforeHand) {
        mechanism.trustCount();
        zeroFrom = zeroBeforeHand;
        armLimits();
      }
      return new HandResult(false, travel, refused);
    }
    double now = motorRotations();
    rotationsPerInch = travel / (STOP_INCHES - REST_INCHES);
    calibrated = true;
    saidUncalibrated = false;
    mechanism.setSensorToMechanismRatio(rotationsPerInch);
    mechanism.seed(REST_INCHES + (now - measured.min()) / rotationsPerInch);
    zeroFrom = "MEASURED";
    armLimits();
    started = true;
    zeroWanted = true;
    String direction = !startedStowed
        ? " Direction not checked: start the measurement with the intake stowed to check it."
        : measured.start() == TravelGuard.HandTravel.Start.LOW_END
            ? " The count rose as it came out: the motors are the right way round."
            : " Direction not checked: it was not started from stowed.";
    return new HandResult(true, travel, String.format(
        "intake travel %.2f motor rotations (%.1f rack teeth) end to end; saved. It is now at %.1f in "
            + "of %.1f to %.1f.%s",
        travel, travel * RACK_TEETH_PER_MOTOR_ROTATION, getLengthInches(), MIN_LENGTH_INCHES,
        DEPLOYED_LENGTH_INCHES, direction));
  }

  /** The two sides' average count in motor rotations, at the scale now in use. */
  private double motorRotations() {
    return (mechanism.getLeaderPosition() + mechanism.getFollowerPosition()) / 2.0 * rotationsPerInch;
  }

  // ---------------------------------------------------------------- commands

  /**
   * Command an extension length in inches with plain position control. The value is clamped to
   * {@code [STOW_LENGTH_INCHES, MAX_OPERATIONAL_LENGTH_INCHES]} - and to where it last stalled extending - and
   * the request is <b>refused</b> (no-op) until there is a zero.
   */
  public void setLengthInches(double inches) {
    if (!mechanism.isHomed()) {
      // No valid encoder zero yet — a position command would be meaningless/destructive.
      return;
    }
    controlMode = ControlMode.POSITION;
    idling = false;
    askedInches = mechanism.clamp(inches);
    goalInches = limit(askedInches);
    actuate();
  }

  /**
   * Command an extension length using Motion Magic (200 in/s, 50 in/s^2) instead of plain position
   * control — a profiled, smoother move. Used by the compaction squeeze (581 drives SCORE_COMPACTION
   * / SCORE_COMPACTION_WAITING with {@code MotionMagicTorqueCurrentFOC}). Clamped; refused until
   * homed. The compaction <i>sequence</i> timing (hold, then squeeze after a delay) lives in the
   * owning manager, not here.
   */
  public void setLengthInchesMotionMagic(double inches) {
    if (!mechanism.isHomed()) {
      return;
    }
    controlMode = ControlMode.MOTION_MAGIC;
    idling = false;
    askedInches = mechanism.clamp(inches);
    goalInches = limit(askedInches);
    actuate();
  }

  /**
   * Drive to full extension using the railed Slot 2 gains (kP=200) to force the two opposed sides
   * back into sync after a rack/desync. Hold it every loop while recovering — call
   * {@link #setLengthInches(double)} to leave. Refused until homed. (581 FIX_DIFFERENTIAL_DESYNC)
   */
  public void fixDifferentialDesync() {
    if (!mechanism.isHomed()) {
      return;
    }
    controlMode = ControlMode.DESYNC_FIX;
    idling = false;
    // 581 FIX_DIFFERENTIAL_DESYNC == MAX_LENGTH: drive to full extension on Slot 2.
    askedInches = DEPLOYED_LENGTH_INCHES;
    goalInches = limit(askedInches);
    actuate();
  }

  /** The software clamp, and no further out than where a stall is being held. */
  private double limit(double inches) {
    return Math.min(mechanism.clamp(inches), stallLimitInches);
  }

  /** The current measured extension length (differential average position), in inches. */
  public double getLengthInches() {
    return mechanism.getAveragePosition();
  }

  /**
   * True when both motors are individually within tolerance of the commanded goal. Always false when
   * unhomed or idling — nothing downstream can wait on the deploy and think it arrived.
   */
  public boolean atGoal() {
    return mechanism.isHomed() && !idling && !holdingBelowStow() && mechanism.atLength(goalInches);
  }

  /**
   * True when the deploy is fully extended to the intake length (both motors within tolerance). The
   * owning manager gates ball-filling on this (fuel cannot be fed up the tower while the deploy is
   * retracted) and vision uses it for camera-occlusion. (581 {@code isFullyExtended()}.)
   */
  public boolean isFullyExtended() {
    return mechanism.isHomed() && mechanism.atLength(DEPLOYED_LENGTH_INCHES);
  }

  /** True when the deploy is retracted to its stow length (both motors within tolerance). */
  public boolean isFullyStowed() {
    return mechanism.isHomed() && mechanism.atLength(STOW_LENGTH_INCHES);
  }

  /** Fresh calibrated carriage clearance for the wider bump lane, never for trench clearance. */
  public boolean isBumpReady() {
    var motors = mechanism.getDifferentialMechanism();
    return hand == null && RetractionAdvisory.bumpReady(
        com.ctre.phoenix6.Utils.getCurrentTimeSeconds(), calibrated, mechanism.isHomed(),
        cachedRetractionSide(motors.getLeader()), cachedRetractionSide(motors.getFollower()));
  }

  /** Cached calibrated position evidence, not the mechanism's looser 0.25-inch arrival flag. */
  public record PositionFeedback(double leaderInches, double followerInches, boolean trusted) {}

  public PositionFeedback getPositionFeedback() {
    var motors = mechanism.getDifferentialMechanism();
    var leader = cachedRetractionSide(motors.getLeader());
    var follower = cachedRetractionSide(motors.getFollower());
    boolean trusted = hand == null && calibrated && mechanism.isHomed()
        && RetractionAdvisory.pairedFresh(com.ctre.phoenix6.Utils.getCurrentTimeSeconds(), leader, follower)
        && leader.inches() >= MIN_LENGTH_INCHES - .25 && follower.inches() >= MIN_LENGTH_INCHES - .25
        && leader.inches() <= MAX_OPERATIONAL_LENGTH_INCHES + .25
        && follower.inches() <= MAX_OPERATIONAL_LENGTH_INCHES + .25;
    return new PositionFeedback(leader.inches(), follower.inches(), trusted);
  }

  /** Whether it stalled extending and is being held there before it tries again. */
  public boolean stalledExtending() {
    return stallLimitInches < MAX_OPERATIONAL_LENGTH_INCHES;
  }

  /** Stalls extending in a row, since the last extension that arrived. */
  public int stallsInARow() {
    return retry.stalls();
  }

  /** The differential mechanism underneath, for telemetry, tests and the bring-up modes. */
  public DifferentialLinearMechanism getMechanism() {
    return mechanism;
  }

  /** Release active position control and hold the motors in neutral until the next length command. */
  public void idle() {
    idling = true;
    actuate();
  }

  /** Owning manager must positively identify ordinary stow, never scoring compaction at seven inches. */
  public void setStowRecoveryAllowed(java.util.function.BooleanSupplier allowed) {
    stowRecoveryAllowed = java.util.Objects.requireNonNull(allowed);
  }

  private boolean recoveryAllowed() {
    return RobotState.isEnabled() && calibrated && mechanism.isHomed() && hand == null && !idling
        && !holdingBelowStow() && controlMode == ControlMode.POSITION
        && Math.abs(askedInches - STOW_LENGTH_INCHES) < 1e-6 && stowRecoveryAllowed.getAsBoolean();
  }

  // Shared production input seam: deterministic native tests provide confirmed feedback because
  // Phoenix's differential sim instantly arrives and cannot physically model a carriage bind.
  void updateRetractionRecovery(double now, boolean confirmedStall,
      RetractionAdvisory.Side left, RetractionAdvisory.Side right) {
    recoveryOutput = retractionRecovery.update(now, recoveryAllowed(), RobotState.isAutonomous(),
        confirmedStall, limit(MAX_OPERATIONAL_LENGTH_INCHES), left, right);
  }

  /** Read the encoders, watch for a stall, and re-assert the current intent (or neutral). Call every loop. */
  public void periodic() {
    mechanism.periodic();

    if (hand != null) {
      retractionAdvisory.reset();
      hand.add(motorRotations());
      handLeader.add(mechanism.getLeaderPosition() * rotationsPerInch);
      handFollower.add(mechanism.getFollowerPosition() * rotationsPerInch);
      publish();
      return;
    }

    if (!started && mechanism.encodersReporting()) {
      startUp();
    }
    if (started && zeroWanted && calibrated && !mechanism.isHomed()) {
      mechanism.trustCount();
    }

    // 581: a fresh zero always ends at INTAKE (full extension). Drive there once it lands.
    if (mechanism.isHomed() && !wasHomed) {
      controlMode = ControlMode.POSITION;
      askedInches = DEPLOYED_LENGTH_INCHES;
      goalInches = limit(askedInches);
      idling = false;
    }
    wasHomed = mechanism.isHomed();

    watchForStall();
    updateRetractionAdvisory();
    var motors = mechanism.getDifferentialMechanism();
    updateRetractionRecovery(com.ctre.phoenix6.Utils.getCurrentTimeSeconds(),
        retractionAdvisory.result().stalled(), cachedRetractionSide(motors.getLeader()),
        cachedRetractionSide(motors.getFollower()));
    actuate();
    publish();
  }

  /**
   * Extending, drawing current, and not moving: it has met something - the outer stop, if the zero is
   * wrong (the robot was switched on with the intake out), or a wall. Either way it stops pushing and
   * holds where it is, then tries again: after a second, then two, four, up to sixteen ({@link
   * TravelGuard.Retry}). So an intake that met a wall extends by itself once the wall has gone, and one
   * pushing on its own outer stop touches it a few times in a match instead of leaning on it at up to
   * 100 A. An extension that arrives clears the count. It does not take the stall as the outer end and
   * re-zero there: a jam half-way would then move every limit by half the travel.
   *
   * <p>Only extending. Retracting presses on the fuel on purpose (the compaction squeeze); there
   * the native 50 A stator limit remains the guard. Retraction diagnostics below are advisory only;
   * they never change the requested squeeze, encoder trust, or motor output.
   */
  private void watchForStall() {
    double now = Timer.getTimestamp();
    double length = getLengthInches();
    double speed = Double.NaN;
    if (Double.isFinite(lastLengthTime) && now > lastLengthTime && Double.isFinite(lastLengthInches)) {
      speed = (length - lastLengthInches) / (now - lastLengthTime);
    }
    lastLengthInches = length;
    lastLengthTime = now;
    if (stallLimitInches < MAX_OPERATIONAL_LENGTH_INCHES && !retry.holding(now)) {
      // The hold is over: it may try for what was asked again.
      stallLimitInches = MAX_OPERATIONAL_LENGTH_INCHES;
      stall.reset();
    }
    goalInches = limit(askedInches);
    if (mechanism.isHomed() && !idling && askedInches > MIN_LENGTH_INCHES && mechanism.atLength(askedInches)) {
      retry.arrived();
    }
    boolean extending =
        mechanism.isHomed() && !idling && goalInches - length > POSITION_TOLERANCE_INCHES;
    double amps = Math.max(
        Math.abs(mechanism.getLeaderStatorCurrent()), Math.abs(mechanism.getFollowerStatorCurrent()));
    if (stall.update(now, extending, speed, amps) && stallLimitInches > length) {
      retry.stalled(now);
      stall.reset();
      stallLimitInches = Math.max(MIN_LENGTH_INCHES, length);
      goalInches = limit(askedInches);
      AlertManager.getInstance().error("Deploy", String.format(
          "the intake stalled extending at %.1f in (of %.1f), %d time(s) in a row, and has stopped "
              + "pushing; it tries again shortly. If the robot was switched on with the intake out, its "
              + "zero is wrong: stow it and run Bring-up > Zero intake here.",
          length, DEPLOYED_LENGTH_INCHES, retry.stalls()));
    }
  }

  /**
   * The deploy's position for dashboards, every loop, the way {@code Hood} publishes its angle. Without
   * it nothing outside the robot can tell how far the intake is out: {@code HopperManager/DeployPose}
   * names the pose that was asked for, not where the carriage is. The length means nothing until
   * {@code Deploy/Homed} is true.
   */
  private void publish() {
    CatalystLog.log("Deploy/LengthInches", getLengthInches());
    CatalystLog.log("Deploy/GoalInches", goalInches);
    CatalystLog.log("Deploy/Homed", mechanism.isHomed());
    CatalystLog.log("Deploy/PhoenixMechanism", mechanism.phoenixState());
    CatalystLog.log("Deploy/LeaderInches", mechanism.getLeaderPosition());
    CatalystLog.log("Deploy/FollowerInches", mechanism.getFollowerPosition());
    CatalystLog.log("Deploy/LeaderAmps", mechanism.getLeaderStatorCurrent());
    CatalystLog.log("Deploy/FollowerAmps", mechanism.getFollowerStatorCurrent());
    CatalystLog.log("Deploy/AtGoal", atGoal());
    CatalystLog.log("Deploy/Calibrated", calibrated);
    CatalystLog.log("Deploy/ZeroFrom", zeroFrom);
    CatalystLog.log("Deploy/StalledExtending", stalledExtending());
    CatalystLog.log("Deploy/StallsInARow", (double) retry.stalls());
    var retraction = retractionAdvisory.result();
    CatalystLog.log("Deploy/StalledRetracting", retraction.stalled());
    CatalystLog.log("Deploy/LeaderStalledRetracting", retraction.leaderStalled());
    CatalystLog.log("Deploy/FollowerStalledRetracting", retraction.followerStalled());
    CatalystLog.log("Deploy/RetractionSideMismatch", retraction.sideMismatch());
    CatalystLog.log("Deploy/RetractionSamplesFresh", retraction.samplesFresh());
    CatalystLog.log("Deploy/RetractionBlocker", retraction.blocker());
    CatalystLog.log("Deploy/RetractionRecovery", recoveryOutput.state());
    CatalystLog.log("Deploy/RetractionRecoveryAttempts", (double) recoveryOutput.attempts());
    CatalystLog.log("Deploy/AskedInches", askedInches);
    CatalystLog.log("Deploy/EffectiveGoalInches", recoveryOutput.override() ? recoveryOutput.goalInches() : goalInches);
    CatalystLog.log("Deploy/TravelMotorRotations",
        rotationsPerInch * ((calibrated ? STOP_INCHES : FAR_INCHES) - REST_INCHES));
    CatalystLog.log("Deploy/MotorRotations", motorRotations());
  }

  private void updateRetractionAdvisory() {
    double now = com.ctre.phoenix6.Utils.getCurrentTimeSeconds();
    var motors = mechanism.getDifferentialMechanism();
    retractionAdvisory.update(now,
        RobotState.isEnabled() && calibrated && mechanism.isHomed() && !idling
            && !holdingBelowStow(),
        goalInches, cachedRetractionSide(motors.getLeader()),
        cachedRetractionSide(motors.getFollower()));
  }

  private static RetractionAdvisory.Side cachedRetractionSide(TalonFX motor) {
    // mechanism.periodic() has already refreshed these exact Phoenix position/current inputs.
    // Derive velocity per side from successive capture times; the average can hide a bound side.
    var position = motor.getPosition(false);
    var current = motor.getStatorCurrent(false);
    double positionAge = position.getTimestamp().getLatency();
    double currentAge = current.getTimestamp().getLatency();
    boolean fresh = position.getStatus().isOK() && current.getStatus().isOK()
        && position.getTimestamp().isValid() && current.getTimestamp().isValid()
        && Double.isFinite(positionAge) && positionAge >= 0
        && positionAge <= RetractionAdvisory.MAX_SAMPLE_AGE_SECONDS
        && Double.isFinite(currentAge) && currentAge >= 0
        && currentAge <= RetractionAdvisory.MAX_SAMPLE_AGE_SECONDS
        && Math.abs(positionAge - currentAge) <= RetractionAdvisory.MAX_SAMPLE_SKEW_SECONDS;
    return new RetractionAdvisory.Side(position.getValueAsDouble(), current.getValueAsDouble(),
        position.getTimestamp().getTime(), fresh);
  }

  /**
   * Re-assert the current intent onto the mechanism. The single actuation point, so switching
   * between position, Motion Magic, and desync-fix modes never leaves a stale control request
   * running. No-op without a zero — the mechanism holds neutral itself then.
   */
  private void actuate() {
    if (!recoveryAllowed()) {
      retractionRecovery.reset();
      recoveryOutput = new DeployRetractionRecovery.Result(false, false, 0, 0, "INACTIVE");
    }
    if (!mechanism.isHomed()) {
      return;
    }
    if (idling || holdingBelowStow()) {
      mechanism.neutral();
      return;
    }
    if (recoveryOutput.override()) {
      if (recoveryOutput.neutral()) mechanism.neutral();
      else mechanism.setPosition(limit(recoveryOutput.goalInches()));
      return;
    }
    switch (controlMode) {
      case POSITION -> mechanism.setPosition(goalInches);
      case MOTION_MAGIC -> mechanism.setMotionMagicPosition(goalInches);
      case DESYNC_FIX -> mechanism.fixDifferentialDesync(goalInches);
    }
  }

  /** A stall on the way out from the physical zero must not be clamped into continued pushing. */
  private boolean holdingBelowStow() {
    return stallLimitInches < STOW_LENGTH_INCHES && retry.holding(Timer.getTimestamp());
  }
}
