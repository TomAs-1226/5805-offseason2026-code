package frc.robot.hood;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Timer;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.mechanisms.RotationalMechanism;
import frc.lib.catalyst.util.AlertManager;
import frc.robot.Constants;
import frc.robot.lib.mechanisms.TravelGuard;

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
 * motor travel. 11 deg is the effective hood angle when fully down against the hard stop, so with
 * the zero there the encoder reads floor-relative angle directly. The 119.35:1 gearbox is baked into
 * the Talon's SensorToMechanismRatio, so 1.0 mechanism rotation == 360 hood degrees.
 *
 * <p><b>The zero, the limits and the stall cut-out are the intake's</b> ({@link TravelGuard}), which
 * are how team 5805's 2026 robot ran its hood. 581 found its zero by driving the hood down into the
 * stop until it drew 10 A; this hood never drives into a stop. It is switched on fully down, and that
 * is 11 degrees ({@link #startUp()}). Once it has a zero the motor controller enforces both ends of the
 * range by itself, and a hood that pushes without moving stops pushing. The top of the range is
 * 581's 45 degrees, or lower if a hand travel ({@link #beginHandTravel()}) found this robot's hood
 * stops sooner.
 *
 * <p><b>Without a zero it does nothing:</b> every position request is refused and the motor sits in
 * neutral/coast.
 */
public class Hood {

  // --- 581 constants, ported verbatim from ShooterHoodConfig.java ---

  /** Effective hood angle vs the floor when fully down (581 ANGLE_FROM_HORIZONTAL). */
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

  // Two reduction stages, 8:62 then 10:154 = 119.35:1 exactly. Becomes the Talon's
  // SensorToMechanismRatio via the Catalyst builder (581 ShooterHoodConfig FeedbackConfigs).
  private static final double GEAR_RATIO = 1.0 / ((8.0 / 62.0) * (10.0 / 154.0));

  /** 581's travel above the stop: what an unmeasured hood is taken to have. */
  public static final double NOMINAL_TRAVEL_DEG = MAX_ANGLE_DEG - ANGLE_FROM_HORIZONTAL_DEG;

  /**
   * How far short of its measured top the hood stops, deg. With the motor controller's own limit half a
   * degree above that, nothing drives it nearer than 1.5 deg to the hard stop: pressed on the stop
   * the motor draws its whole current limit.
   */
  private static final double TOP_MARGIN_DEG = 2.0;

  /** A count within this of the stop, as a hand travel begins, is a hood that is down. */
  private static final double STARTS_DOWN_DEG = 3.5;

  /** The least and most a hand travel may measure and be believed, deg. */
  public static final double LEAST_TRAVEL_DEG = 10.0;
  public static final double MOST_TRAVEL_DEG = 70.0;

  /** A count this far outside the range is not this hood's. A fresh controller reads within 3 deg of 0. */
  private static final double BOOT_SLACK_DEG = 2.0;

  /**
   * The motor controller's own limits sit this far inside the stop below and outside the range
   * above, deg. Down on the stop the hood is already under the lower one: nothing can push it in.
   */
  private static final double SOFT_LIMIT_SLACK_DEG = 0.5;

  // --- The stall cut-out. Position control is 0.83 V per degree of error (581's kP 300), and a volt
  // into a stalled Kraken is tens of amps: 15 A with nothing moving is a hood pressed on something.
  private static final double STALL_ERROR_DEG = 1.5;
  private static final double STALL_SPEED_DEG_PER_S = 2.0;
  private static final double STALL_CURRENT_AMPS = 15.0;
  private static final double STALL_CONFIRM_S = 0.25;
  /** After a stall it holds this long before trying again, then twice as long each time, to the cap. */
  private static final double STALL_FIRST_HOLD_S = 1.0;
  private static final double STALL_LONGEST_HOLD_S = 16.0;

  // 581 getGoalAngle() returns -1 while UNHOMED (sentinel, never compared — atGoal() is hard false).
  private static final double UNHOMED_GOAL_SENTINEL = -1;

  /** Mirrors 581's ShooterHoodState; SCORING/FEEDING collapse to TRACKING since the
   * distance-to-angle mapping (their only difference besides tolerance) is manager-side. */
  private enum State {
    UNHOMED,
    MEASURING,
    IDLE,
    TRACKING
  }

  /** What a hand travel found: whether it is believed, the travel in degrees, and a sentence for the pit. */
  public record HandResult(boolean ok, double travelDeg, String message) {}

  private final RotationalMechanism mech;
  private final TalonFX talon;

  // 581-verbatim control requests (ShooterHood.java): FOC explicitly disabled.
  // Held here because CatalystMotor's internal requests leave EnableFOC at the Phoenix
  // default (true).
  private final PositionVoltage positionRequest = new PositionVoltage(0).withEnableFOC(false);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final TravelGuard.StallCutout stall =
      new TravelGuard.StallCutout(STALL_SPEED_DEG_PER_S, STALL_CURRENT_AMPS, STALL_CONFIRM_S);
  private final TravelGuard.Retry retry = new TravelGuard.Retry(STALL_FIRST_HOLD_S, STALL_LONGEST_HOLD_S);

  private State state = State.UNHOMED;
  private double goalDeg = UNHOMED_GOAL_SENTINEL;
  /** What was last asked for, clamped to the range but not to a stall: what atGoal answers about. */
  private double askedDeg = UNHOMED_GOAL_SENTINEL;
  /** The top of the range in use: 581's, or this robot's measured top less a margin. */
  private double maxAngleDeg;
  private boolean measured;
  private String zeroFrom = "NONE";
  /** Where a stall is holding it, either way; the range's own ends otherwise. */
  private double stallMinDeg = MIN_ANGLE_DEG;
  private double stallMaxDeg;
  private double lastAngleDeg = Double.NaN;
  private double lastAngleTime = Double.NaN;
  private TravelGuard.HandTravel hand;
  private boolean homedBeforeHand;
  private boolean startedDown;
  /** The encoder has been given its count for this run of the robot code ({@link #startUp()}). */
  private boolean started = false;
  /** {@link #home()} has been asked: the hood may act on its count. */
  private boolean zeroWanted = false;

  /** The hood on 581's range: simulation, and the tests. */
  public Hood() {
    this(NOMINAL_TRAVEL_DEG, false);
  }

  /**
   * @param travelDeg the hood's travel above its stop: a stored hand travel, or {@link #NOMINAL_TRAVEL_DEG}
   * @param measured whether that was measured on this robot. An unmeasured hood runs 581's range, which
   *     is the range this hood was built to.
   */
  public Hood(double travelDeg, boolean measured) {
    this.measured = measured && travelDeg >= LEAST_TRAVEL_DEG && travelDeg <= MOST_TRAVEL_DEG;
    this.maxAngleDeg = this.measured ? topFor(travelDeg) : MAX_ANGLE_DEG;
    this.stallMaxDeg = maxAngleDeg;
    mech =
        new RotationalMechanism(
            RotationalMechanism.Config.builder()
                .name("Hood")
                .motor(Constants.Mechanisms.HOOD)
                // On the bus with the hopper's CANrange, where the robot has it (2026-10-07).
                .canBus(Constants.SENSOR_BUS)
                .inverted(true) // 581: InvertedValue.Clockwise_Positive
                .brakeMode(false) // 581: NeutralModeValue.Coast
                .gearRatio(GEAR_RATIO)
                // The sim arm's bounds. The motor controller's limits are set in armLimits(), once
                // there is a zero for them to mean something against.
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

    // RotationalMechanism installs soft limits from range() against a count that means nothing yet.
    // Off until there is a zero; armLimits() puts the real ones on.
    talon.getConfigurator().apply(new SoftwareLimitSwitchConfigs());

    // Phoenix's default rate for the stator current is too slow for the stall cut-out, which reads
    // it every 20 ms.
    BaseStatusSignal.setUpdateFrequencyForAll(50, talon.getStatorCurrent());

    // Without a zero: NeutralOut (coast, no output).
    talon.setControl(neutralRequest);
  }

  /** The top of the range for a hood that travels {@code travelDeg} above its stop: never past 581's. */
  private static double topFor(double travelDeg) {
    return Math.max(MIN_ANGLE_DEG,
        Math.min(MAX_ANGLE_DEG, ANGLE_FROM_HORIZONTAL_DEG + travelDeg - TOP_MARGIN_DEG));
  }

  /**
   * Ask for the zero. The robot manager calls it on the first enable until {@link #hasHomed()}.
   * Nothing is driven to find it: the zero is the count the encoder was given when the robot started
   * ({@link #startUp()}), and this is what lets the hood act on it. Does nothing once there is a
   * zero; a wrong one is replaced by {@link #markDownHere()}.
   */
  public void home() {
    zeroWanted = true;
    tick();
  }

  /**
   * Once, as soon as the motor controller answers: where the hood is as the robot starts.
   *
   * <p>The robot is switched on with the hood fully down, so a motor controller that has just
   * powered up - one counting from about zero - is given 11 degrees, the stop. One that kept its power
   * through a restart of the robot code still has its count, and the count stands. See {@link
   * TravelGuard#bootZero}. At start-up and not at the first enable, so that a hood moved by hand
   * between power-on and the match is followed rather than mistaken for a kept count.
   */
  private void startUp() {
    boolean kept = !RobotBase.isSimulation()
        && TravelGuard.bootZero(getAngleDeg(), ANGLE_FROM_HORIZONTAL_DEG, maxAngleDeg, BOOT_SLACK_DEG)
            == TravelGuard.Boot.KEEP_COUNT;
    if (kept) {
      zeroFrom = "COUNT KEPT";
    } else {
      mech.getMotor().setEncoderPosition(Units.degreesToRotations(ANGLE_FROM_HORIZONTAL_DEG));
      zeroFrom = "ASSUMED DOWN";
    }
    armLimits();
    started = true;
  }

  /**
   * A person's word that the hood is fully down right now: the zero is put here, whatever the encoder
   * reads. For the pit, after the robot was switched on with the hood up, or a stall.
   */
  public void markDownHere() {
    if (hand != null) {
      return;
    }
    mech.getMotor().setEncoderPosition(Units.degreesToRotations(ANGLE_FROM_HORIZONTAL_DEG));
    zeroFrom = "MARKED DOWN";
    armLimits();
    started = true;
    zeroWanted = true;
    settle();
    tick();
  }

  /** With a zero: any stall is forgotten, and the hood backs 2 deg off the stop. */
  private void settle() {
    state = State.IDLE;
    askedDeg = IDLE_ANGLE_DEG;
    goalDeg = clampToStall(askedDeg);
    talon.setControl(positionRequest.withPosition(Units.degreesToRotations(goalDeg)));
    simArrive();
  }

  /**
   * The motor controller's own limits, in its rotations, and a clean slate for the stall cut-out. No
   * output downward below half a degree above the stop, none upward above the top of the range.
   */
  private void armLimits() {
    talon.getConfigurator().apply(new SoftwareLimitSwitchConfigs()
        .withReverseSoftLimitEnable(true)
        .withReverseSoftLimitThreshold(
            Units.degreesToRotations(ANGLE_FROM_HORIZONTAL_DEG + SOFT_LIMIT_SLACK_DEG))
        .withForwardSoftLimitEnable(true)
        .withForwardSoftLimitThreshold(Units.degreesToRotations(maxAngleDeg + SOFT_LIMIT_SLACK_DEG)));
    stallMinDeg = MIN_ANGLE_DEG;
    stallMaxDeg = maxAngleDeg;
    stall.reset();
    retry.reset();
    lastAngleDeg = Double.NaN;
  }

  /** True once there is a zero and the encoder is trustworthy. */
  public boolean hasHomed() {
    return state == State.IDLE || state == State.TRACKING;
  }

  /** Where the zero came from: NONE, ASSUMED DOWN, COUNT KEPT, MARKED DOWN, MEASURED. */
  public String zeroFrom() {
    return zeroFrom;
  }

  /** Whether this robot's hood travel has been measured by hand. */
  public boolean isMeasured() {
    return measured;
  }

  /** The top of the range in use, floor-relative degrees. */
  public double maxAngleDeg() {
    return maxAngleDeg;
  }

  // ---------------------------------------------------------------- the hand travel

  /**
   * Start measuring the travel by hand: the motor is released (it coasts), every angle is refused,
   * and from now on the lowest and highest count seen are the two ends. Robot disabled; the caller
   * checks. Move the hood fully down and fully up, in either order, then {@link #endHandTravel()}.
   *
   * @param startsDown the person's word that it is fully down as the measuring begins. Then the way
   *     the count runs as it is raised says whether the motor is the right way round.
   */
  public void beginHandTravel(boolean startsDown) {
    // Believed only if the count agrees: a hood that reads as raised when the measuring begins was
    // not down, whatever was said. (With a zero it idles 2 deg off the stop.)
    startedDown = startsDown && started
        && Math.abs(getAngleDeg() - ANGLE_FROM_HORIZONTAL_DEG) <= STARTS_DOWN_DEG;
    homedBeforeHand = hasHomed();
    state = State.MEASURING;
    goalDeg = UNHOMED_GOAL_SENTINEL;
    askedDeg = UNHOMED_GOAL_SENTINEL;
    talon.setControl(neutralRequest);
    hand = new TravelGuard.HandTravel();
    tick();
  }

  /** Whether a hand travel is being measured. */
  public boolean measuringHandTravel() {
    return hand != null;
  }

  /**
   * Finish the hand travel. If the two ends are a believable distance apart, the top of the range
   * becomes this hood's own (never past 581's 45 degrees), and the zero is put exactly where the hood
   * now is above its stop. Otherwise nothing changes: the hood has the zero and the range it had.
   *
   * @return what was found; the caller stores {@code travelDeg} when {@code ok}
   */
  public HandResult endHandTravel() {
    if (hand == null) {
      return new HandResult(false, 0.0, "no hand travel was in progress");
    }
    TravelGuard.HandTravel found = hand;
    hand = null;
    double travel = found.travel();
    String refused = null;
    if (!found.plausible(LEAST_TRAVEL_DEG, MOST_TRAVEL_DEG)) {
      refused = String.format(
          "the hood moved %.1f deg: not a full travel, nothing saved (it should be %.0f to %.0f). It "
              + "keeps the range it had, up to %.0f deg.",
          travel, LEAST_TRAVEL_DEG, MOST_TRAVEL_DEG, maxAngleDeg);
    } else if (startedDown && found.start() == TravelGuard.HandTravel.Start.HIGH_END) {
      // It began fully down and the count fell as it was raised: the motor would raise it by driving down.
      refused = "the count went DOWN as the hood was raised: the hood motor's direction is wrong in Hood "
          + "(its inverted setting). Nothing saved.";
    }
    if (refused != null) {
      // Nothing was seeded, so the count it had is as good as it was.
      state = State.UNHOMED;
      if (homedBeforeHand) {
        armLimits();
        settle();
      }
      tick();
      return new HandResult(false, travel, refused);
    }
    double above = getAngleDeg() - found.min();
    measured = true;
    maxAngleDeg = topFor(travel);
    mech.getMotor().setEncoderPosition(Units.degreesToRotations(ANGLE_FROM_HORIZONTAL_DEG + above));
    zeroFrom = "MEASURED";
    armLimits();
    started = true;
    zeroWanted = true;
    settle();
    tick();
    boolean short581 = ANGLE_FROM_HORIZONTAL_DEG + travel - TOP_MARGIN_DEG < MAX_ANGLE_DEG;
    String direction = !startedDown
        ? " Direction not checked: start the measurement with the hood down to check it."
        : found.start() == TravelGuard.HandTravel.Start.LOW_END
            ? " The count rose as it was raised: the motor is the right way round."
            : " Direction not checked: it was not started from fully down.";
    return new HandResult(true, travel, String.format(
        "hood travel %.1f deg above its stop; saved. %s%s",
        travel,
        short581
            ? String.format("That is short of 581's %.0f deg: the top of the range is now %.1f deg, and "
                + "shots whose table asks for more are taken from there.", NOMINAL_TRAVEL_DEG, maxAngleDeg)
            : String.format("That covers 581's range: the top stays %.0f deg.", maxAngleDeg),
        direction));
  }

  // ---------------------------------------------------------------- commands

  /**
   * Commands the hood to an angle in floor-relative degrees, clamped to the range - and to where it
   * last stalled. Refused (no-op) without a zero. Call every loop; 581 re-commands SCORING/FEEDING
   * targets each loop because the distance-derived angle changes continuously.
   */
  public void setAngleDeg(double angleDeg) {
    if (hasHomed()) {
      askedDeg = Math.clamp(angleDeg, MIN_ANGLE_DEG, maxAngleDeg);
      goalDeg = clampToStall(askedDeg);
      state = State.TRACKING;
      talon.setControl(positionRequest.withPosition(Units.degreesToRotations(goalDeg)));
      simArrive();
    }
    tick();
  }

  /**
   * Commands the 13-deg stow angle. Refused (no-op) without a zero. Safe to call every loop — the
   * setpoint is static, so it is only sent on the transition (581 commands IDLE once in
   * afterTransition and does nothing in whileInState).
   */
  public void idle() {
    if (hasHomed() && state != State.IDLE) {
      state = State.IDLE;
      askedDeg = IDLE_ANGLE_DEG;
      goalDeg = clampToStall(askedDeg);
      talon.setControl(positionRequest.withPosition(Units.degreesToRotations(goalDeg)));
      simArrive();
    }
    tick();
  }

  private double clampToStall(double angleDeg) {
    return Math.clamp(angleDeg, Math.min(stallMinDeg, stallMaxDeg), Math.max(stallMinDeg, stallMaxDeg));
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
   * True when within the default 3-deg tolerance of the goal. Always false without a zero. The
   * comparison uses the angle asked for after the range's clamp, so an out-of-range request still
   * reports atGoal once the hood reaches the end of the range — deliberate 581 behavior that
   * prevents deadlock. A hood held short by a stall is <em>not</em> at its goal: the shot would
   * leave at the wrong angle, and waiting on HOOD says so.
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
    return MathUtil.isNear(askedDeg, getAngleDeg(), toleranceDeg);
  }

  /** Whether it stalled and is being held there before it tries again. */
  public boolean stalled() {
    return stallMinDeg > MIN_ANGLE_DEG || stallMaxDeg < maxAngleDeg;
  }

  /** Stalls in a row, since the last move that arrived. */
  public int stallsInARow() {
    return retry.stalls();
  }

  /**
   * The underlying Catalyst mechanism, for dashboards, health checks, and the power manager
   * (581's TURBO_MODE drops the hood supply limit to 10 A via
   * {@code getMechanism().getMotor().setSupplyCurrentLimit(...)}).
   */
  public RotationalMechanism getMechanism() {
    return mech;
  }

  /**
   * Once a loop, from whichever of home, idle and setAngleDeg the manager called: the hand travel's
   * reading, the stall cut-out, and the telemetry.
   */
  private void tick() {
    if (hand != null) {
      hand.add(getAngleDeg());
    } else {
      if (!started && talon.getPosition().getStatus().isOK()) {
        startUp();
      }
      if (started && zeroWanted && !hasHomed()) {
        settle();
      }
      watchForStall();
    }
    logTelemetry();
  }

  /**
   * Pushing toward its goal, drawing current, and not moving: it has met something - a stop that is
   * not where the numbers say (the robot was switched on with the hood up), or a jam. It stops
   * pushing and holds where it is, then tries again: after a second, then two, four, up to sixteen
   * ({@link TravelGuard.Retry}). A ball that wedged it for a moment costs a second, and a hood on a
   * stop touches it a few times in a match instead of leaning on it. A move that arrives clears the
   * count. While it is held it is not at its goal, so the shot waits on HOOD.
   */
  private void watchForStall() {
    double now = Timer.getTimestamp();
    double angle = getAngleDeg();
    double speed = Double.NaN;
    if (Double.isFinite(lastAngleTime) && now > lastAngleTime && Double.isFinite(lastAngleDeg)) {
      speed = (angle - lastAngleDeg) / (now - lastAngleTime);
    }
    lastAngleDeg = angle;
    lastAngleTime = now;
    if (stalled() && !retry.holding(now)) {
      // The hold is over: it may try for what was asked again.
      stallMinDeg = MIN_ANGLE_DEG;
      stallMaxDeg = maxAngleDeg;
      stall.reset();
      if (hasHomed()) {
        goalDeg = clampToStall(askedDeg);
        talon.setControl(positionRequest.withPosition(Units.degreesToRotations(goalDeg)));
        simArrive();
      }
    }
    if (hasHomed() && MathUtil.isNear(askedDeg, angle, STALL_ERROR_DEG)) {
      retry.arrived();
    }
    double error = goalDeg - angle;
    boolean pushing = hasHomed() && Math.abs(error) > STALL_ERROR_DEG;
    if (!stall.update(now, pushing, speed, mech.getCurrent())) {
      return;
    }
    if (error > 0 && stallMaxDeg > angle) {
      stallMaxDeg = Math.max(stallMinDeg, angle);
    } else if (error < 0 && stallMinDeg < angle) {
      stallMinDeg = Math.min(stallMaxDeg, angle);
    } else {
      return;
    }
    retry.stalled(now);
    stall.reset();
    goalDeg = clampToStall(goalDeg);
    talon.setControl(positionRequest.withPosition(Units.degreesToRotations(goalDeg)));
    AlertManager.getInstance().error("Hood", String.format(
        "the hood stalled going %s at %.1f deg, %d time(s) in a row, and has stopped pushing; it tries "
            + "again shortly. If the robot was switched on with the hood up, its zero is wrong: put it "
            + "fully down and run Bring-up > Zero hood here.",
        error > 0 ? "up" : "down", angle, retry.stalls()));
  }

  /** Mirrors 581's per-loop DogLog keys (ShooterHood/GoalAngle, AtGoal, plus state). */
  private void logTelemetry() {
    CatalystLog.log("Hood/GoalAngle", goalDeg);
    CatalystLog.log("Hood/AtGoal", atGoal());
    CatalystLog.log("Hood/State", state.name());
    CatalystLog.log("Hood/ZeroFrom", zeroFrom);
    CatalystLog.log("Hood/MaxAngleDeg", maxAngleDeg);
    CatalystLog.log("Hood/Measured", measured);
    CatalystLog.log("Hood/Stalled", stalled());
    CatalystLog.log("Hood/StallsInARow", (double) retry.stalls());
  }
}
