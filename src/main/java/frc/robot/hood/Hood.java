package frc.robot.hood;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Timer;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.mechanisms.RotationalMechanism;
import frc.lib.catalyst.util.AlertManager;
import frc.robot.Constants;

/**
 * Shooter hood: a single-TalonFX position-controlled pivot that sets ball launch angle.
 *
 * <p>Port of 581's {@code frc.robot.shooter_hood.ShooterHood} onto Catalyst's
 * {@link RotationalMechanism}. Plain class, not command-based: the robot manager calls exactly one
 * of {@link #home()}, {@link #idle()}, or {@link #setAngleDeg(double)} every loop from {@code
 * Robot.robotPeriodic()}. Distance-to-angle mapping (581's interpolation tables) lives in the
 * manager, not here — this class only takes a goal angle.
 *
 * <p><b>Angle convention:</b> all angles are degrees from the floor/horizontal, not degrees of
 * motor travel. 11 deg is the effective hood angle when fully retracted against the hard stop;
 * homing seeds the encoder there, so afterwards the encoder reads floor-relative angle directly.
 * The 119.35:1 gearbox is baked into the Talon's SensorToMechanismRatio, so 1.0 mechanism rotation
 * == 360 hood degrees.
 *
 * <p><b>The UNHOMED interlock is the central safety property:</b> the hood has no absolute encoder
 * and no limit switch, so before current-spike homing the rotor position is meaningless. While
 * unhomed, every position request is refused and the motor sits in neutral/coast. Only {@link
 * #home()} gets through.
 */
public class Hood {

  // --- 581 constants, ported verbatim from ShooterHoodConfig.java ---

  /** Effective hood angle vs the floor when fully retracted (581 ANGLE_FROM_HORIZONTAL). */
  public static final double ANGLE_FROM_HORIZONTAL_DEG = 11;

  // 581 comment kept verbatim: "33 is max without top rollers touching" — the software
  // limit is deliberately 1 deg of travel past that figure (ShooterHoodConfig.MAX_ANGLE).
  public static final double MAX_ANGLE_DEG = ANGLE_FROM_HORIZONTAL_DEG + 34.0; // 45

  /** Minimum commandable angle (581 MIN_ANGLE = ANGLE_FROM_HORIZONTAL + 2). */
  public static final double MIN_ANGLE_DEG = ANGLE_FROM_HORIZONTAL_DEG + 2.0; // 13

  /** Stow angle, 2 deg off the hard stop (581 IDLE_ANGLE). */
  public static final double IDLE_ANGLE_DEG = ANGLE_FROM_HORIZONTAL_DEG + 2.0; // 13

  /** Default position tolerance, used for IDLE and SCORING (581 TOLERANCE). */
  public static final double TOLERANCE_DEG = 3;

  /** Looser tolerance 581 uses only for FEEDING (581 FEEDING_TOLERANCE). */
  public static final double FEEDING_TOLERANCE_DEG = 5;

  // 581 ShooterHoodConfig, marked there "// TODO: Update Homing numbers" — never finalized.
  private static final double HOMING_VOLTAGE = -1;
  private static final double HOMING_CURRENT_THRESHOLD_AMPS = 10;

  /**
   * How long homing may push before giving up.
   *
   * 581 had no bound at all. The hood's full travel at -1 V takes well under a second, so a few
   * seconds is generous and still far short of "forever": long enough that a stiff mechanism on a cold
   * morning is not called a failure, short enough that nobody stands there wondering.
   */
  private static final double HOMING_TIMEOUT_S = 4.0;
  private static final double HOMING_END_POSITION_DEG = ANGLE_FROM_HORIZONTAL_DEG; // 11

  // Two reduction stages, 8:62 then 10:154 = 119.35:1 exactly. Becomes the Talon's
  // SensorToMechanismRatio via the Catalyst builder (581 ShooterHoodConfig FeedbackConfigs).
  private static final double GEAR_RATIO = 1.0 / ((8.0 / 62.0) * (10.0 / 154.0));

  // 581 getGoalAngle() returns -1 while UNHOMED/HOMING (sentinel, never compared —
  // atGoal() is hard false in those states).
  private static final double UNHOMED_GOAL_SENTINEL = -1;

  /** Mirrors 581's ShooterHoodState; SCORING/FEEDING collapse to TRACKING since the
   * distance-to-angle mapping (their only difference besides tolerance) is manager-side. */
  private enum State {
    UNHOMED,
    HOMING,
    IDLE,
    TRACKING
  }

  private final RotationalMechanism mech;
  private final TalonFX talon;

  // 581-verbatim control requests (ShooterHood.java): FOC explicitly disabled on both.
  // Held here because CatalystMotor's internal requests leave EnableFOC at the Phoenix
  // default (true).
  private final PositionVoltage positionRequest = new PositionVoltage(0).withEnableFOC(false);
  private final VoltageOut homingVoltsRequest = new VoltageOut(0).withEnableFOC(false);
  private final NeutralOut neutralRequest = new NeutralOut();

  private State state = State.UNHOMED;
  private double homingStartedAt = 0;
  private boolean homingFailed = false;
  private double goalDeg = UNHOMED_GOAL_SENTINEL;

  /** Builds the hood on TalonFX {@link Constants.Mechanisms#HOOD} (the mechanism bus). */
  public Hood() {
    mech =
        new RotationalMechanism(
            RotationalMechanism.Config.builder()
                .name("Hood")
                .motor(Constants.Mechanisms.HOOD)
                .canBus(Constants.MECHANISM_BUS)
                .inverted(true) // 581: InvertedValue.Clockwise_Positive
                .brakeMode(false) // 581: NeutralModeValue.Coast
                .gearRatio(GEAR_RATIO)
                // Drives both the software clamp in setAngleDeg() (verbatim 581 clamp())
                // and the sim arm bounds. The hardware soft limits it also installs are
                // disabled below.
                .range(MIN_ANGLE_DEG, MAX_ANGLE_DEG)
                .pid(300.0, 0, 0) // 581 Slot0: kP=300 V per mechanism rotation, kI/kD unset
                .useCosineGravity(false) // 581 has no gravity feedforward at all (kG absent)
                .currentLimit(40) // 581 SupplyCurrentLimit
                .statorCurrentLimit(40) // 581 StatorCurrentLimit
                .tolerance(TOLERANCE_DEG)
                .position("IDLE", IDLE_ANGLE_DEG)
                .build());
    talon = mech.getMotor().getTalonFX();

    // 581: PeakForwardVoltage +10 / PeakReverseVoltage -10. With no motion profile, this
    // clamp is what keeps kP=300 civilized (saturates at ~12 deg of error) — do not drop it.
    // Applied post-build because RotationalMechanism's builder doesn't expose voltage peaks.
    talon.getConfigurator()
        .apply(new VoltageConfigs().withPeakForwardVoltage(10).withPeakReverseVoltage(-10));

    // RotationalMechanism unconditionally installs hardware soft limits from range().
    // 581 has none — and the 13-deg reverse limit would deadlock homing: at boot the
    // encoder reads ~0 deg (below the limit), so the -1 V homing drive would be blocked.
    // A fresh SoftwareLimitSwitchConfigs disables both; the [13, 45] clamp in
    // setAngleDeg() is the real limit, exactly as in 581.
    talon.getConfigurator().apply(new SoftwareLimitSwitchConfigs());

    // 581 registers stator current with their Signals plumbing at loop rate; Phoenix's
    // default rate for it is too slow for a current-spike comparison polled every 20 ms.
    BaseStatusSignal.setUpdateFrequencyForAll(50, talon.getStatorCurrent());

    // 581 UNHOMED behavior: NeutralOut (coast, no output) until homed.
    talon.setControl(neutralRequest);
  }

  /**
   * Starts or continues current-spike homing: drives open-loop at -1 V into the retracted hard
   * stop until stator current reaches 10 A, then seeds the encoder to 11 deg and settles at the
   * 13-deg idle angle. Call every loop until {@link #hasHomed()} is true. Calling it again once
   * homed restarts homing (581's homingRequest() is unguarded from any state). In simulation the
   * drive-to-stop phase is skipped and the encoder is seeded immediately, as in 581.
   *
   * <p>581's version had no timeout and no failure state: if the current spike never arrived the hood
   * pushed into the stop at -1 V indefinitely, bounded only by the 40 A stator limit, with nothing
   * anywhere saying so. Its source carries "// TODO: Update Homing numbers". A homing that silently
   * never completes is the worst shape of failure available here, because the hood has no absolute
   * encoder: every angle afterwards is measured from a zero that was never established, and the only
   * symptom is shots that miss by a constant.
   *
   * <p>So there is a timeout now. It does not force a zero — seeding one from a home that did not reach
   * the stop would be inventing a measurement — it stops pushing, stays unhomed, and raises an error
   * alert. {@code hasHomed()} keeps refusing position commands, which is the existing and correct
   * behaviour for an unhomed mechanism.
   */
  public void home() {
    if (RobotBase.isSimulation()) {
      // 581 ShooterHood.simulationPeriodic: skip homing instantly — seed 11 deg, go IDLE.
      finishHoming();
    } else if (state != State.HOMING) {
      // Entry (581 afterTransition(HOMING)): command the homing voltage. The first current
      // poll happens next loop, matching 581's collectInputs -> getNextState ordering.
      state = State.HOMING;
      goalDeg = UNHOMED_GOAL_SENTINEL;
      homingStartedAt = Timer.getTimestamp();
      homingFailed = false;
      talon.setControl(homingVoltsRequest.withOutput(HOMING_VOLTAGE));
    } else if (mech.getCurrent() >= HOMING_CURRENT_THRESHOLD_AMPS) {
      // Poll (581 getNextState(HOMING)): spike seen — we are on the hard stop.
      finishHoming();
    } else if (Timer.getTimestamp() - homingStartedAt > HOMING_TIMEOUT_S) {
      failHoming();
    }
    logTelemetry();
  }

  /**
   * Give up on a home that never reached the stop.
   *
   * <p>Deliberately does not seed the encoder. A hood whose zero is guessed reads plausible and aims
   * wrong for the rest of the match; a hood that refuses to move is obvious in the pit, which is where
   * this wants to be discovered.
   */
  private void failHoming() {
    talon.setControl(new NeutralOut());
    state = State.UNHOMED;
    homingFailed = true;
    goalDeg = UNHOMED_GOAL_SENTINEL;
    AlertManager.getInstance()
        .error(
            "Hood",
            String.format(
                "homing gave up after %.1f s without reaching %.0f A - the hood is UNHOMED and will "
                    + "refuse angles. Check for an obstruction, a slipping belt, or a spike threshold "
                    + "the mechanism cannot reach.",
                HOMING_TIMEOUT_S, HOMING_CURRENT_THRESHOLD_AMPS));
  }

  /** Whether the last homing attempt timed out rather than finding the stop. */
  public boolean homingFailed() {
    return homingFailed;
  }

  /** Seeds the encoder at the hard stop and transitions to IDLE (581 HOMING -> IDLE exit). */
  private void finishHoming() {
    mech.getMotor().setEncoderPosition(Units.degreesToRotations(HOMING_END_POSITION_DEG));
    state = State.IDLE;
    goalDeg = IDLE_ANGLE_DEG;
    // Backs the hood 2 deg off the stop (581 afterTransition(IDLE)).
    talon.setControl(positionRequest.withPosition(Units.degreesToRotations(goalDeg)));
  }

  /** True once current-spike homing has completed and the encoder is trustworthy. */
  public boolean hasHomed() {
    return state != State.UNHOMED && state != State.HOMING;
  }

  /**
   * Commands the hood to an angle in floor-relative degrees, hard-clamped to [13, 45]. Refused
   * (no-op) until homed — the UNHOMED interlock. Call every loop; 581 re-commands SCORING/FEEDING
   * targets each loop because the distance-derived angle changes continuously.
   */
  public void setAngleDeg(double angleDeg) {
    if (hasHomed()) {
      goalDeg = Math.clamp(angleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
      state = State.TRACKING;
      talon.setControl(positionRequest.withPosition(Units.degreesToRotations(goalDeg)));
      simArrive();
    }
    logTelemetry();
  }

  /**
   * Commands the 13-deg stow angle. Refused (no-op) until homed. Safe to call every loop — the
   * setpoint is static, so it is only sent on the transition (581 commands IDLE once in
   * afterTransition and does nothing in whileInState).
   */
  public void idle() {
    if (hasHomed() && state != State.IDLE) {
      state = State.IDLE;
      goalDeg = IDLE_ANGLE_DEG;
      talon.setControl(positionRequest.withPosition(Units.degreesToRotations(goalDeg)));
      simArrive();
    }
    logTelemetry();
  }

  /**
   * Simulation-only: report instant arrival at the goal. The raw TalonFX has no sim model wired, so
   * without this the angle reads its seed forever and atGoal() gates stall every manager sequence.
   * setPosition() writes mechanism-unit rotations (post gear ratio) — no rotor bookkeeping. Sim
   * verifies sequencing; the kP=300 position loop is verified on hardware.
   */
  private void simArrive() {
    if (RobotBase.isSimulation()) {
      talon.setPosition(Units.degreesToRotations(goalDeg));
    }
  }

  /** Current hood angle in floor-relative degrees (meaningless until {@link #hasHomed()}). */
  public double getAngleDeg() {
    return mech.getAngle();
  }

  /**
   * True when within the default 3-deg tolerance of the goal. Always false while UNHOMED/HOMING.
   * The comparison uses the clamped goal, so an out-of-range request still reports atGoal once the
   * hood reaches the clamp limit — deliberate 581 behavior that prevents deadlock.
   */
  public boolean atGoal() {
    return atGoal(TOLERANCE_DEG);
  }

  /**
   * {@link #atGoal()} with an explicit tolerance; the manager passes {@link #FEEDING_TOLERANCE_DEG}
   * (5 deg) while feeding, matching 581's looser FEEDING check.
   */
  public boolean atGoal(double toleranceDeg) {
    if (!hasHomed()) {
      return false;
    }
    return MathUtil.isNear(goalDeg, getAngleDeg(), toleranceDeg);
  }

  /**
   * The underlying Catalyst mechanism, for dashboards, health checks, and the power manager
   * (581's TURBO_MODE drops the hood supply limit to 10 A via
   * {@code getMechanism().getMotor().setSupplyCurrentLimit(...)}).
   */
  public RotationalMechanism getMechanism() {
    return mech;
  }

  /** Mirrors 581's per-loop DogLog keys (ShooterHood/GoalAngle, AtGoal, plus state). */
  private void logTelemetry() {
    CatalystLog.log("Hood/GoalAngle", goalDeg);
    CatalystLog.log("Hood/AtGoal", atGoal());
    CatalystLog.log("Hood/State", state.name());
  }
}
