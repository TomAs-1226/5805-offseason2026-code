package frc.robot.deploy;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import frc.robot.config.FeatureFlags;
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
import org.wpilib.driverstation.DriverStation;
import frc.lib.catalyst.hardware.CANRegistry;
import frc.lib.catalyst.logging.CatalystLog;
import frc.robot.Constants;
import frc.robot.config.RobotKind;
import frc.robot.lib.mechanisms.DifferentialLinearMechanism;
import org.wpilib.driverstation.RobotState;

/**
 * The deploy: a two-motor, current-homed linear extension (measured in <b>inches</b>) that pushes
 * the intake/hopper structure out in front of the robot, and retracts to compact fuel toward the
 * shooter during a shot.
 *
 * <p>Two {@link TalonFX} motors (leader {@code 15}, follower {@code 30}) are physically coupled to
 * the same carriage but mounted opposed, so they run through a Phoenix&nbsp;6 {@link
 * DifferentialMechanism}: the average axis carries the extension length, the difference axis is
 * pinned to zero to keep the two sides from racking. All of that plumbing lives in {@link
 * DifferentialLinearMechanism}; this class supplies the robot-specific configuration and a small
 * manager-friendly API.
 *
 * <p>This is a plain subsystem: {@link #periodic()} is ticked every loop by the owning manager, and
 * the state methods ({@link #home()}, {@link #setLengthInches(double)}, {@link #idle()}) set the
 * intent that {@code periodic()} actuates. It is not command-based.
 *
 * <p>Tuning constants below are ported verbatim from team581's {@code DeployConfig} /
 * {@code DeployState} (frc-2026 comp-bot). CAN IDs and the bus name come from {@link Constants}.
 */
public class Deploy {
  // --- Travel and homing constants (581 source: DeployConfig.java) ---

  /** Fully extended (intake) length, inches. (581 DeployConfig.MAX_LENGTH) */
  public static final double MAX_LENGTH_INCHES = 11.8;

  /** The 5-inch safety floor: retracting past this jams/damages the mechanism. (581 MIN_LENGTH) */
  public static final double MIN_LENGTH_INCHES = 5.0;

  // Stow length, inches. (581 DeployState.STOW, raised from 1.0 to 5.0 in commit 84074ccc.)
  // 581 also carves STOW out of the clamp (commit 1bedf069) so a bench-tuned value below MIN_LENGTH
  // could be commanded. At 5.0 == MIN_LENGTH that carve-out is a no-op today, so setLengthInches()
  // (which always clamps) reproduces it exactly; DifferentialLinearMechanism.setPositionUnclamped()
  // is the escape hatch if STOW is ever tuned below the floor.
  private static final double STOW_LENGTH_INCHES = 5.0;

  // Encoder seeds after homing. INWARD seeds BELOW the clamp floor, OUTWARD seeds 0.1 in ABOVE the
  // software max (the outer hardstop physically sits just past it). Both preserved verbatim.
  private static final double HOMING_SEED_INWARD = 0.0; // 581 HOMING_END_POSITION_INWARD
  private static final double HOMING_SEED_OUTWARD = 11.9; // 581 HOMING_END_POSITION_OUTWARD

  private static final double HOMING_VOLTAGE_INWARD = -2.0; // 581 HOMING_VOLTAGE_INWARD
  private static final double HOMING_VOLTAGE_OUTWARD = 4.0; // 581 HOMING_VOLTAGE_OUTWARD (raised from 3)
  private static final double HOMING_CURRENT_INWARD = 20.0; // 581 HOMING_CURRENT (both motors)
  private static final double HOMING_CURRENT_OUTWARD = 35.0; // 581 HOMING_CURRENT_OUTWARD (both motors)

  private static final double POSITION_TOLERANCE_INCHES = 0.25; // 581 POSITION_TOLERANCE

  // 40:8 (5:1) reduction combined with a 0.5 in radius drum (pi in circumference) folded in, so all
  // positions/setpoints/tolerances read directly in inches. (581 DeployConfig, both motors)
  private static final double SENSOR_TO_MECHANISM_RATIO = (40.0 / 8.0) * (1 / (Math.PI * (2 * 0.5)));

  // Slot 0: average (length) axis. Slot 1: difference (left/right sync) axis. Slot 2: railed
  // desync-recovery gains for the average axis. Verbatim from 581 DeployConfig.
  private static final Slot0Configs AVERAGE_GAINS =
      new Slot0Configs().withKP(8.0).withKI(0).withKD(0.0).withKG(0.0).withKS(0.0).withKV(0.0).withKA(0);
  private static final Slot1Configs DIFFERENCE_GAINS =
      new Slot1Configs().withKP(8.0).withKI(0).withKD(0.0).withKS(0.0).withKV(0.0);
  private static final Slot2Configs DIFFERENCE_GAINS_FIX_DESYNC =
      new Slot2Configs().withKP(200.0).withKI(0).withKD(0.0).withKS(0.0).withKV(0.0);

  /**
   * Leader ("left") motor config. Differs from the follower ONLY in the {@code Inverted} field —
   * the two motors face opposite directions on the same axis ({@link MotorAlignmentValue#Opposed}).
   * Verbatim from 581 DeployConfig.LEFT_MOTOR_CONFIG.
   */
  private static final TalonFXConfiguration LEFT_MOTOR_CONFIG =
      new TalonFXConfiguration()
          .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(SENSOR_TO_MECHANISM_RATIO))
          .withMotorOutput(
              new MotorOutputConfigs()
                  .withNeutralMode(RobotKind.IS_COMP_BOT ? NeutralModeValue.Brake : NeutralModeValue.Coast)
                  .withInverted(InvertedValue.Clockwise_Positive))
          .withCurrentLimits(
              new CurrentLimitsConfigs().withStatorCurrentLimit(50).withSupplyCurrentLimit(18))
          // Asymmetric on purpose: extending (forward) may pull 100 A, retracting (reverse) is
          // capped at 35 A — a second safety layer limiting how hard the mechanism can crush inward.
          .withTorqueCurrent(
              new TorqueCurrentConfigs().withPeakForwardTorqueCurrent(100).withPeakReverseTorqueCurrent(-35))
          .withMotionMagic(
              new MotionMagicConfigs().withMotionMagicCruiseVelocity(200.0).withMotionMagicAcceleration(50.0))
          .withSlot0(AVERAGE_GAINS)
          .withSlot1(DIFFERENCE_GAINS)
          .withSlot2(DIFFERENCE_GAINS_FIX_DESYNC);

  /** Follower ("right") motor config. Verbatim from 581 DeployConfig.RIGHT_MOTOR_CONFIG. */
  private static final TalonFXConfiguration RIGHT_MOTOR_CONFIG =
      new TalonFXConfiguration()
          .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(SENSOR_TO_MECHANISM_RATIO))
          .withMotorOutput(
              new MotorOutputConfigs()
                  .withNeutralMode(RobotKind.IS_COMP_BOT ? NeutralModeValue.Brake : NeutralModeValue.Coast)
                  .withInverted(InvertedValue.CounterClockwise_Positive))
          .withCurrentLimits(
              new CurrentLimitsConfigs().withStatorCurrentLimit(50).withSupplyCurrentLimit(18))
          .withTorqueCurrent(
              new TorqueCurrentConfigs().withPeakForwardTorqueCurrent(100).withPeakReverseTorqueCurrent(-35))
          .withMotionMagic(
              new MotionMagicConfigs().withMotionMagicCruiseVelocity(200.0).withMotionMagicAcceleration(50.0))
          .withSlot0(AVERAGE_GAINS)
          .withSlot1(DIFFERENCE_GAINS)
          .withSlot2(DIFFERENCE_GAINS_FIX_DESYNC);

  /** Which control request the average axis is driven with while homed. */
  private enum ControlMode {
    /** Plain position control on Slot 0 — the normal extend/retract. */
    POSITION,
    /** Motion Magic on Slot 0 — a profiled move, used for the compaction squeeze. */
    MOTION_MAGIC,
    /** Railed Slot 2 gains — force the two sides back into sync after a rack (581 desync fix). */
    DESYNC_FIX
  }

  private final DifferentialLinearMechanism mechanism;

  /** How {@link #periodic()} actuates the goal each loop. */
  private ControlMode controlMode = ControlMode.POSITION;

  /** Last commanded length goal, clamped. Meaningful only while homed and not idling. */
  private double goalInches = MAX_LENGTH_INCHES;

  /** When true, {@link #periodic()} holds the motors neutral instead of a position. */
  private boolean idling = false;

  /** Tracks the homed edge so we can drive to full extension the loop homing completes. */
  private boolean wasHomed = false;

  /** Constructs the deploy, building its opposed two-motor differential mechanism from Constants. */
  public Deploy() {
    // Phoenix's DifferentialMechanism builds these two Talons itself, so Catalyst's motor wrapper -
    // which claims its own ids - never sees them. Claimed here, before they exist, so a clash with
    // any other device's id is a boot-time CANConflictException naming both.
    CANRegistry.register("DeployLeader", Constants.Mechanisms.DEPLOY_LEADER, Constants.MECHANISM_BUS, "TalonFX (Kraken X60)");
    CANRegistry.register("DeployFollower", Constants.Mechanisms.DEPLOY_FOLLOWER, Constants.MECHANISM_BUS, "TalonFX (Kraken X60)");
    DifferentialMechanism<TalonFX> differentialMechanism =
        new DifferentialMechanism<>(
            TalonFX::new,
            new DifferentialMotorConstants<TalonFXConfiguration>()
                .withCANBusName(Constants.phoenixBus(Constants.MECHANISM_BUS).getName())
                .withLeaderId(Constants.Mechanisms.DEPLOY_LEADER)
                .withFollowerId(Constants.Mechanisms.DEPLOY_FOLLOWER)
                .withAlignment(MotorAlignmentValue.Opposed)
                .withLeaderInitialConfigs(LEFT_MOTOR_CONFIG)
                .withFollowerInitialConfigs(RIGHT_MOTOR_CONFIG)
                .withFollowerUsesCommonLeaderConfigs(true));

    mechanism =
        new DifferentialLinearMechanism(
            differentialMechanism,
            DifferentialLinearMechanism.Config.builder()
                .range(MIN_LENGTH_INCHES, MAX_LENGTH_INCHES)
                .tolerance(POSITION_TOLERANCE_INCHES)
                .differenceHold(0.0)
                .inwardHoming(HOMING_VOLTAGE_INWARD, HOMING_CURRENT_INWARD, HOMING_SEED_INWARD)
                .outwardHoming(HOMING_VOLTAGE_OUTWARD, HOMING_CURRENT_OUTWARD, HOMING_SEED_OUTWARD)
                .build());
  }

  /**
   * Begin the current-homing sequence. The mechanism drives into a hardstop until both motors spike,
   * then seeds its encoder and reports {@link #hasHomed()}.
   *
   * <p>Inward in autonomous, outward otherwise — gated on {@link FeatureFlags#HOME_DEPLOY_INWARD_IN_AUTO}.
   *
   * <p>581's original had no {@code else} between the two requests, and since a homing request is a
   * plain field assignment the second always won: it homed OUTWARD in every phase and the inward
   * branch never ran once. That was ported verbatim and left alone, which means every autonomous this
   * robot has run has driven the deploy to full extension at the start of the match. Turning the flag
   * off restores exactly that, byte for byte, because it is the behaviour that has actually been
   * tested.
   */
  public void home() {
    if (RobotState.isAutonomous() && FeatureFlags.HOME_DEPLOY_INWARD_IN_AUTO.getAsBoolean()) {
      mechanism.requestHomeInward();
      return;
    }
    mechanism.requestHomeOutward();
  }

  /** True once homing has established a valid encoder zero. Position commands are ignored until then. */
  public boolean hasHomed() {
    return mechanism.isHomed();
  }

  /**
   * Command an extension length in inches with plain position control. The value is clamped to
   * {@code [MIN_LENGTH_INCHES, MAX_LENGTH_INCHES]}, and the request is <b>refused</b> (no-op) until
   * the mechanism has homed.
   */
  public void setLengthInches(double inches) {
    if (!mechanism.isHomed()) {
      // No valid encoder zero yet — a position command would be meaningless/destructive.
      return;
    }
    controlMode = ControlMode.POSITION;
    idling = false;
    goalInches = mechanism.clamp(inches);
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
    goalInches = mechanism.clamp(inches);
    actuate();
  }

  /**
   * Drive to full extension using the railed Slot 2 gains (kP=200) to force the two opposed sides
   * back into sync after a rack/desync. This is the in-match recovery bound to operator B in 581
   * (hold to fix, release to return to normal extend). Hold it every loop while recovering — call
   * {@link #setLengthInches(double)} to leave. Refused until homed. (581 FIX_DIFFERENTIAL_DESYNC)
   */
  public void fixDifferentialDesync() {
    if (!mechanism.isHomed()) {
      return;
    }
    controlMode = ControlMode.DESYNC_FIX;
    idling = false;
    // 581 FIX_DIFFERENTIAL_DESYNC == MAX_LENGTH: drive to full extension on Slot 2.
    goalInches = MAX_LENGTH_INCHES;
    actuate();
  }

  /** The current measured extension length (differential average position), in inches. */
  public double getLengthInches() {
    return mechanism.getAveragePosition();
  }

  /**
   * True when both motors are individually within tolerance of the commanded goal. Always false when
   * unhomed, still homing, or idling — nothing downstream can wait on the deploy and think it arrived.
   */
  public boolean atGoal() {
    return mechanism.isHomed() && !idling && mechanism.atLength(goalInches);
  }

  /**
   * True when the deploy is fully extended to the intake length (both motors within tolerance). The
   * owning manager gates ball-filling on this (fuel cannot be fed up the tower while the deploy is
   * retracted) and vision uses it for camera-occlusion. (581 {@code isFullyExtended()}.)
   */
  public boolean isFullyExtended() {
    return mechanism.isHomed() && mechanism.atLength(MAX_LENGTH_INCHES);
  }

  /** True when the deploy is retracted to its stow length (both motors within tolerance). */
  public boolean isFullyStowed() {
    return mechanism.isHomed() && mechanism.atLength(STOW_LENGTH_INCHES);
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

  /** Tick the homing state machine and re-assert the current intent (or neutral). Call every loop. */
  public void periodic() {
    mechanism.periodic();

    // 581: both homing routines always end at INTAKE (full extension). Drive there once homing lands.
    if (mechanism.isHomed() && !wasHomed) {
      controlMode = ControlMode.POSITION;
      goalInches = MAX_LENGTH_INCHES;
      idling = false;
    }
    wasHomed = mechanism.isHomed();

    actuate();
    publish();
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
    CatalystLog.log("Deploy/AtGoal", atGoal());
  }

  /**
   * Re-assert the current intent onto the mechanism. The single actuation point, so switching
   * between position, Motion Magic, and desync-fix modes never leaves a stale control request
   * running. No-op until homed — while unhomed or homing, {@code mechanism.periodic()} drives the
   * neutral / homing voltage itself.
   */
  private void actuate() {
    if (!mechanism.isHomed()) {
      return;
    }
    if (idling) {
      mechanism.neutral();
      return;
    }
    switch (controlMode) {
      case POSITION -> mechanism.setPosition(goalInches);
      case MOTION_MAGIC -> mechanism.setMotionMagicPosition(goalInches);
      case DESYNC_FIX -> mechanism.fixDifferentialDesync(goalInches);
    }
  }
}
