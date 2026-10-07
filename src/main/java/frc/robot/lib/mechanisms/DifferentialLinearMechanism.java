package frc.robot.lib.mechanisms;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.mechanisms.DifferentialMechanism;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Timer;
import frc.lib.catalyst.util.AlertManager;

/**
 * Generic, reusable linear extension mechanism driven by a CTRE Phoenix&nbsp;6 {@link
 * DifferentialMechanism} of two opposed {@link TalonFX} motors.
 *
 * <p>Catalyst's {@link frc.lib.catalyst.mechanisms.LinearMechanism} assumes a single control axis
 * (a leader plus plain Phoenix followers). This mechanism instead uses the firmware's two-axis
 * differential control, which is the right model when two motors are rigidly coupled to the same
 * carriage but mounted facing opposite directions:
 *
 * <ul>
 *   <li><b>Average axis</b> (Slot&nbsp;0) carries the extension-length setpoint, in the same units
 *       the motors' {@code SensorToMechanismRatio} produces (fold the drum radius into that ratio so
 *       positions read directly in inches).
 *   <li><b>Difference axis</b> (Slot&nbsp;1) is pinned to a fixed hold value (normally {@code 0.0})
 *       so the two sides cannot drift apart. Any nonzero left/right difference means the mechanism
 *       has racked/skipped and is binding — that is the failure mode this design exists to catch.
 *   <li><b>Slot&nbsp;2</b> holds railed desync-recovery gains, applied to the average axis by {@link
 *       #fixDifferentialDesync(double)} to force the two sides back into sync in-match.
 * </ul>
 *
 * <p>There is no absolute encoder or limit switch. Position is established purely by current-spike
 * homing against a hardstop, requiring <b>both</b> motors to spike (an AND, never an OR — one side
 * spiking alone is racking, not the stop). Until homing completes the mechanism is {@code UNHOMED}
 * and every position command is refused, because an unhomed mechanism has no valid encoder zero.
 *
 * <p>This class owns the low-level differential plumbing (control requests, signal refresh, the
 * homing state machine, the software clamp, and the homed interlock). Robot-specific wiring — CAN
 * IDs, the {@link com.ctre.phoenix6.configs.TalonFXConfiguration}s (gear ratio, gains, current
 * limits, Motion Magic), and the choice of when to home or extend — belongs in the wrapper that owns
 * an instance of this class.
 */
public class DifferentialLinearMechanism {

  /** Homing lifecycle. All position commands are refused unless the state is {@link #HOMED}. */
  public enum HomingState {
    /** No valid zero yet. Motors held neutral; position commands refused. */
    UNHOMED,
    /** Driving into the inner hardstop, waiting for both motors to spike. */
    HOMING_INWARD,
    /** Driving into the outer hardstop, waiting for both motors to spike. */
    HOMING_OUTWARD,
    /** Zero established. Position commands accepted. */
    HOMED
  }

  private final Config config;
  private final DifferentialMechanism<TalonFX> differentialMechanism;
  private final TalonFX leaderMotor;
  private final TalonFX followerMotor;

  // Reused control requests — avoid per-loop allocation. The average-axis Position request is reused
  // across Slot 0 (normal) and Slot 2 (desync fix); .withSlot(...) selects the slot at call time,
  // exactly as team581's Deploy does.
  private final PositionTorqueCurrentFOC positionRequest = new PositionTorqueCurrentFOC(0).withSlot(0);
  private final MotionMagicTorqueCurrentFOC motionMagicRequest =
      new MotionMagicTorqueCurrentFOC(0).withSlot(0);
  private final PositionTorqueCurrentFOC differenceRequest = new PositionTorqueCurrentFOC(0).withSlot(1);
  // The same three, in volts and without FOC, for motor controllers that have no Pro licence: Phoenix
  // refuses a torque-current request on those, and the mechanism would sit still.
  private final PositionVoltage positionVoltage = new PositionVoltage(0).withSlot(0).withEnableFOC(false);
  private final MotionMagicVoltage motionMagicVoltage = new MotionMagicVoltage(0).withSlot(0).withEnableFOC(false);
  private final PositionVoltage differenceVoltage = new PositionVoltage(0).withSlot(1).withEnableFOC(false);
  private final PositionVoltage followerPositionVoltage = new PositionVoltage(0).withSlot(0).withEnableFOC(false);
  private final MotionMagicVoltage followerMotionMagicVoltage =
      new MotionMagicVoltage(0).withSlot(0).withEnableFOC(false);
  private final com.ctre.phoenix6.controls.NeutralOut neutralRequest = new com.ctre.phoenix6.controls.NeutralOut();
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(false);
  private final VoltageOut voltageDifferenceRequest = new VoltageOut(0).withEnableFOC(false);

  private final StatusSignal<Angle> leaderPositionSignal;
  private final StatusSignal<Angle> followerPositionSignal;
  private final StatusSignal<Angle> averagePositionSignal;
  private final StatusSignal<Current> leaderStatorCurrentSignal;
  private final StatusSignal<Current> followerStatorCurrentSignal;

  private HomingState homingState = HomingState.UNHOMED;
  private double homingStartedAt = 0;
  private boolean homingFailed = false;

  /**
   * How long homing may push before giving up.
   *
   * <p>There was no bound. Both branches looped forever applying homing voltage until BOTH motors
   * spiked, which is a better test than one motor (it catches a racked mechanism) and still no test at
   * all for "this will never spike". A deploy that is binding mid-travel, or whose belt is slipping,
   * pushed indefinitely with nothing distinguishing it from one that was simply still travelling.
   *
   * <p>Deliberately longer than the hood's: this is a two-motor linear extension with real travel, and
   * the cost of being too eager here is a false failure on a cold mechanism.
   */
  private static final double HOMING_TIMEOUT_S = 6.0;
  private double leaderPosition = 0.0;
  private double followerPosition = 0.0;
  private double averagePosition = 0.0;
  private double leaderStatorCurrent = 0.0;
  private double followerStatorCurrent = 0.0;

  /**
   * @param differentialMechanism the already-constructed opposed two-motor mechanism (the caller
   *     owns its CAN IDs, bus, alignment, and per-motor configs)
   * @param config clamp bounds, tolerance, and homing parameters for this mechanism
   */
  public DifferentialLinearMechanism(
      DifferentialMechanism<TalonFX> differentialMechanism, Config config) {
    this.differentialMechanism = differentialMechanism;
    this.config = config;
    this.leaderMotor = differentialMechanism.getLeader();
    this.followerMotor = differentialMechanism.getFollower();

    // Prime both average-axis request objects with the firmware before settling to neutral, so the
    // first real setControl() doesn't stall. Ported from team581's Deploy constructor.
    command(0, 0, false);
    command(0, 0, true);
    differentialMechanism.setNeutralOut();

    leaderPositionSignal = leaderMotor.getPosition(false);
    followerPositionSignal = followerMotor.getPosition(false);
    averagePositionSignal = differentialMechanism.getAveragePosition(false);
    leaderStatorCurrentSignal = leaderMotor.getStatorCurrent(false);
    followerStatorCurrentSignal = followerMotor.getStatorCurrent(false);
  }

  /**
   * Refresh inputs and advance the homing state machine. Call once per robot loop <b>before</b>
   * issuing any command for this loop. While {@link HomingState#UNHOMED} it holds the motors neutral;
   * while homing it drives into the hardstop and, on a dual current spike, seeds the encoder and
   * transitions to {@link HomingState#HOMED}. In {@link HomingState#HOMED} it does not command
   * anything itself — the owner re-asserts the position (or neutral) each loop.
   */
  public void periodic() {
    refreshSignals();

    switch (homingState) {
      case HOMING_INWARD -> {
        // Both motors must spike — one side alone means racking, not the stop. In simulation no
        // current spike is modeled, so seed and complete instantly (mirrors team581's sim path).
        boolean spiked =
            leaderStatorCurrent > config.inwardHomingCurrent
                && followerStatorCurrent > config.inwardHomingCurrent;
        if (RobotBase.isSimulation() || spiked) {
          differentialMechanism.setPosition(config.inwardHomingSeed);
          homingState = HomingState.HOMED;
          homingFailed = false;
        } else if (timedOut()) {
          failHoming("inward", config.inwardHomingCurrent);
        } else {
          applyHomingVoltage(config.inwardHomingVoltage);
        }
      }
      case HOMING_OUTWARD -> {
        boolean spiked =
            leaderStatorCurrent > config.outwardHomingCurrent
                && followerStatorCurrent > config.outwardHomingCurrent;
        if (RobotBase.isSimulation() || spiked) {
          differentialMechanism.setPosition(config.outwardHomingSeed);
          homingState = HomingState.HOMED;
          homingFailed = false;
        } else if (timedOut()) {
          failHoming("outward", config.outwardHomingCurrent);
        } else {
          applyHomingVoltage(config.outwardHomingVoltage);
        }
      }
      case UNHOMED -> differentialMechanism.setNeutralOut();
      case HOMED -> {
        // Holding is driven by the owner via the command methods below.
      }
    }
  }

  private void refreshSignals() {
    BaseStatusSignal.refreshAll(
        leaderPositionSignal,
        followerPositionSignal,
        averagePositionSignal,
        leaderStatorCurrentSignal,
        followerStatorCurrentSignal);
    leaderPosition = leaderPositionSignal.getValueAsDouble();
    followerPosition = followerPositionSignal.getValueAsDouble();
    leaderStatorCurrent = leaderStatorCurrentSignal.getValueAsDouble();
    followerStatorCurrent = followerStatorCurrentSignal.getValueAsDouble();
    if (RobotBase.isSimulation()) {
      // The firmware's DifferentialAveragePosition isn't reliably computed in sim, so derive it from
      // the individual motor positions instead (team581 Deploy.collectInputs).
      averagePosition = (leaderPosition + followerPosition) / 2.0;
    } else {
      averagePosition = averagePositionSignal.getValueAsDouble();
    }
  }

  private void applyHomingVoltage(double volts) {
    differentialMechanism.setControl(
        voltageRequest.withOutput(volts), voltageDifferenceRequest.withOutput(0));
  }

  // --- Position commands (all refused unless HOMED — the unhomed interlock) ---

  /**
   * Command the average axis to {@code inches} using plain position control (Slot&nbsp;0), clamped
   * to the configured range, with the difference axis pinned to its hold value. No-op unless homed.
   */
  public void setPosition(double inches) {
    if (!isHomed()) {
      return;
    }
    command(clamp(inches), 0, false);
    simArrive(clamp(inches));
  }

  /** One request for the average axis and the pinned difference axis, in the units this mechanism runs in. */
  private void command(double inches, int slot, boolean profiled) {
    double hold = config.differenceHoldPosition;
    if (config.torqueCurrent) {
      if (profiled) {
        differentialMechanism.setControl(
            motionMagicRequest.withPosition(inches).withSlot(slot), differenceRequest.withPosition(hold).withSlot(1));
      } else {
        differentialMechanism.setControl(
            positionRequest.withPosition(inches).withSlot(slot), differenceRequest.withPosition(hold).withSlot(1));
      }
    } else if (profiled) {
      // Voltage, and each motor on its own loop to the same length. Not through the Phoenix
      // mechanism: on the robot (2026-10-06) it accepted every request and moved neither motor, and
      // it can hold itself disabled after a device reset until told otherwise. Two position loops on
      // one carriage keep the sides together by each going to the same place.
      leaderMotor.setControl(motionMagicVoltage.withPosition(inches).withSlot(slot));
      followerMotor.setControl(followerMotionMagicVoltage.withPosition(inches).withSlot(slot));
    } else {
      leaderMotor.setControl(positionVoltage.withPosition(inches).withSlot(slot));
      followerMotor.setControl(followerPositionVoltage.withPosition(inches).withSlot(slot));
    }
  }

  /** The Phoenix mechanism's own verdict on itself, for the pit: OK, or why it is not driving. */
  public String phoenixState() {
    return differentialMechanism.getMechanismState() + " / disabled: " + differentialMechanism.getDisabledReason()
        + " / needs: " + differentialMechanism.getRequiresUserReason();
  }

  /**
   * Simulation-only: report instant arrival at the commanded position. The CTRE differential
   * hardware has no usable sim model here, so without this the position signals read zero forever
   * and every atLength()/sequencing gate stalls. TalonFX.setPosition() writes in mechanism units
   * (inches, given the SensorToMechanismRatio), which sidesteps rotor/offset bookkeeping entirely.
   * Sim verifies sequencing and interlocks, not the differential control loop — that is hardware's
   * job.
   */
  private void simArrive(double inches) {
    if (RobotBase.isSimulation() && isHomed()) {
      leaderMotor.setPosition(inches);
      followerMotor.setPosition(inches);
    }
  }

  /**
   * Command the average axis to {@code inches} using plain position control (Slot&nbsp;0),
   * <b>without</b> the software clamp, with the difference axis pinned. Use for setpoints that are
   * deliberately allowed below the clamp floor. No-op unless homed.
   */
  public void setPositionUnclamped(double inches) {
    if (!isHomed()) {
      return;
    }
    command(inches, 0, false);
    if (RobotBase.isSimulation() && isHomed()) {
      leaderMotor.setPosition(inches);
      followerMotor.setPosition(inches);
    }
  }

  /**
   * Command the average axis to {@code inches} using Motion Magic (Slot&nbsp;0), clamped, with the
   * difference axis pinned. Use for profiled moves such as a compaction squeeze. No-op unless homed.
   */
  public void setMotionMagicPosition(double inches) {
    if (!isHomed()) {
      return;
    }
    command(clamp(inches), 0, true);
    simArrive(clamp(inches));
  }

  /**
   * Drive the average axis to {@code inches} using the railed Slot&nbsp;2 gains to force the two
   * sides back into sync after a rack/desync, clamped, with the difference axis pinned. Hold this
   * every loop while recovering. No-op unless homed.
   */
  public void fixDifferentialDesync(double inches) {
    if (!isHomed()) {
      return;
    }
    command(clamp(inches), 2, false);
  }

  /** Hold both motors in neutral output (brake or coast per the motor config). Always allowed. */
  public void neutral() {
    if (config.torqueCurrent) {
      differentialMechanism.setNeutralOut();
    } else {
      leaderMotor.setControl(neutralRequest);
      followerMotor.setControl(neutralRequest);
    }
  }

  // --- Homing ---

  /** Begin homing into the inner hardstop. Allowed from any state (re-homes if already homed). */
  public void requestHomeInward() {
    homingState = HomingState.HOMING_INWARD;
    beginHoming();
  }

  /** Begin homing into the outer hardstop. Allowed from any state (re-homes if already homed). */
  public void requestHomeOutward() {
    homingState = HomingState.HOMING_OUTWARD;
    beginHoming();
  }

  // --- A zero without a drive, and the limits that go with it ---

  /**
   * Take {@code inches} as where the mechanism is now: both encoders are set to it and positions are
   * accepted from here. No motor moves. For a mechanism whose position is known some other way than by
   * driving into a stop - it is resting on one, or a person has just measured it.
   */
  public void seed(double inches) {
    differentialMechanism.setPosition(inches);
    leaderPosition = inches;
    followerPosition = inches;
    averagePosition = inches;
    homingState = HomingState.HOMED;
    homingFailed = false;
  }

  /**
   * Set both encoders to {@code inches} without taking it as a zero: positions are still refused.
   * For putting a count on a motor controller that has just powered up, before anything is asked.
   */
  public void preset(double inches) {
    differentialMechanism.setPosition(inches);
    leaderPosition = inches;
    followerPosition = inches;
    averagePosition = inches;
  }

  /**
   * Whether both motor controllers have answered with a position. Before they have, a reading of
   * zero is not a count of zero: it is no reading.
   */
  public boolean encodersReporting() {
    return leaderPositionSignal.getStatus().isOK() && followerPositionSignal.getStatus().isOK();
  }

  /** Take the encoders' own count as the position: it survived whatever restarted the robot code. */
  public void trustCount() {
    homingState = HomingState.HOMED;
    homingFailed = false;
  }

  /** Back to having no zero: neutral, and every position refused until one is established again. */
  public void unhome() {
    homingState = HomingState.UNHOMED;
    differentialMechanism.setNeutralOut();
  }

  /**
   * Limits each motor controller enforces by itself, in inches: no output below {@code reverse} in
   * the retracting direction, none above {@code forward} in the extending one, whatever is commanded.
   * The clamp in this class stops a wrong number; this stops a wrong program.
   */
  public void setSoftLimits(double reverse, double forward) {
    SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs()
        .withReverseSoftLimitEnable(true).withReverseSoftLimitThreshold(reverse)
        .withForwardSoftLimitEnable(true).withForwardSoftLimitThreshold(forward);
    leaderMotor.getConfigurator().apply(limits);
    followerMotor.getConfigurator().apply(limits);
  }

  /**
   * Both motors coast (free to move by hand) or go back to braking. The rest of each motor's output
   * configuration - its direction above all - is read back and kept.
   */
  public void setCoast(boolean coast) {
    NeutralModeValue mode = coast ? NeutralModeValue.Coast : NeutralModeValue.Brake;
    for (TalonFX motor : new TalonFX[] {leaderMotor, followerMotor}) {
      MotorOutputConfigs output = new MotorOutputConfigs();
      motor.getConfigurator().refresh(output);
      output.NeutralMode = mode;
      motor.getConfigurator().apply(output);
    }
  }

  /**
   * Motor rotations per inch, on both motors. Everything else in the feedback configuration is read
   * back and kept. The readings rescale at once, so seed the position straight after.
   */
  public void setSensorToMechanismRatio(double motorRotationsPerInch) {
    for (TalonFX motor : new TalonFX[] {leaderMotor, followerMotor}) {
      FeedbackConfigs feedback = new FeedbackConfigs();
      motor.getConfigurator().refresh(feedback);
      feedback.SensorToMechanismRatio = motorRotationsPerInch;
      motor.getConfigurator().apply(feedback);
    }
  }

  // --- Queries ---

  /** Clamp {@code inches} to the configured travel range. */
  public double clamp(double inches) {
    return Math.clamp(inches, config.minInches, config.maxInches);
  }

  /** True once homing has established a valid encoder zero. */
  private void beginHoming() {
    homingStartedAt = Timer.getTimestamp();
    homingFailed = false;
  }

  private boolean timedOut() {
    return Timer.getTimestamp() - homingStartedAt > HOMING_TIMEOUT_S;
  }

  /**
   * Give up on a home that never reached the stop.
   *
   * <p>It does not seed a position. Seeding one from a home that did not find the hardstop would
   * invent a zero, and every extension afterwards would be measured from it — plausible-looking and
   * wrong. Staying UNHOMED means the command methods keep refusing positions, which is loud in a pit
   * and safe on a field.
   */
  private void failHoming(String direction, double thresholdAmps) {
    differentialMechanism.setNeutralOut();
    homingState = HomingState.UNHOMED;
    homingFailed = true;
    AlertManager.getInstance()
        .error(
            "Deploy",
            String.format(
                "%s homing gave up after %.1f s without both motors reaching %.0f A - UNHOMED, and "
                    + "positions will be refused. Check for binding, a slipping belt, or a threshold "
                    + "this mechanism cannot reach.",
                direction, HOMING_TIMEOUT_S, thresholdAmps));
  }

  /** Whether the last homing attempt timed out rather than finding the stop. */
  public boolean homingFailed() {
    return homingFailed;
  }

  public boolean isHomed() {
    return homingState == HomingState.HOMED;
  }

  /** The current homing lifecycle state. */
  public HomingState getHomingState() {
    return homingState;
  }

  /**
   * True when <b>both</b> motors are individually within tolerance of {@code inches}. Checking each
   * side (not the average) is the sync guard: a racked mechanism whose average happens to be correct
   * still reports false.
   */
  public boolean atLength(double inches) {
    return MathUtil.isNear(inches, leaderPosition, config.toleranceInches)
        && MathUtil.isNear(inches, followerPosition, config.toleranceInches);
  }

  /** The firmware average-axis position, in the mechanism's linear units (inches). */
  public double getAveragePosition() {
    return averagePosition;
  }

  /** The leader motor's measured position, in inches. */
  public double getLeaderPosition() {
    return leaderPosition;
  }

  /** The follower motor's measured position, in inches. */
  public double getFollowerPosition() {
    return followerPosition;
  }

  /** The leader motor's stator current, in amps. */
  public double getLeaderStatorCurrent() {
    return leaderStatorCurrent;
  }

  /** The follower motor's stator current, in amps. */
  public double getFollowerStatorCurrent() {
    return followerStatorCurrent;
  }

  /** The underlying CTRE mechanism, for advanced or robot-specific use. */
  public DifferentialMechanism<TalonFX> getDifferentialMechanism() {
    return differentialMechanism;
  }

  // ===========================================
  //                  CONFIG
  // ===========================================

  /** Clamp bounds, position tolerance, and current-homing parameters for a differential linear axis. */
  public static class Config {
    final double minInches;
    final double maxInches;
    final double toleranceInches;
    final double differenceHoldPosition;
    final double inwardHomingVoltage;
    final double inwardHomingCurrent;
    final double inwardHomingSeed;
    final double outwardHomingVoltage;
    final double outwardHomingCurrent;
    final double outwardHomingSeed;
    final boolean torqueCurrent;

    private Config(Builder b) {
      this.torqueCurrent = b.torqueCurrent;
      this.minInches = b.minInches;
      this.maxInches = b.maxInches;
      this.toleranceInches = b.toleranceInches;
      this.differenceHoldPosition = b.differenceHoldPosition;
      this.inwardHomingVoltage = b.inwardHomingVoltage;
      this.inwardHomingCurrent = b.inwardHomingCurrent;
      this.inwardHomingSeed = b.inwardHomingSeed;
      this.outwardHomingVoltage = b.outwardHomingVoltage;
      this.outwardHomingCurrent = b.outwardHomingCurrent;
      this.outwardHomingSeed = b.outwardHomingSeed;
    }

    public static Builder builder() {
      return new Builder();
    }

    public static class Builder {
      private double minInches = 0.0;
      private double maxInches = 1.0;
      private double toleranceInches = 0.25;
      private double differenceHoldPosition = 0.0;
      private double inwardHomingVoltage = -2.0;
      private double inwardHomingCurrent = 20.0;
      private double inwardHomingSeed = 0.0;
      private double outwardHomingVoltage = 4.0;
      private double outwardHomingCurrent = 35.0;
      private double outwardHomingSeed = 0.0;
      private boolean torqueCurrent = true;

      /**
       * Whether positions are held with torque current (needs a Pro licence on both motor controllers;
       * gains in amps) or with voltage (needs none; gains in volts). Torque current unless said.
       */
      public Builder torqueCurrent(boolean torqueCurrent) {
        this.torqueCurrent = torqueCurrent;
        return this;
      }

      /** Software clamp range for the average (length) axis, in inches. */
      public Builder range(double minInches, double maxInches) {
        this.minInches = minInches;
        this.maxInches = maxInches;
        return this;
      }

      /** Per-motor position tolerance for {@link DifferentialLinearMechanism#atLength(double)}, in inches. */
      public Builder tolerance(double inches) {
        this.toleranceInches = inches;
        return this;
      }

      /** The value the difference axis is pinned to (normally {@code 0.0} — keep the sides synced). */
      public Builder differenceHold(double inches) {
        this.differenceHoldPosition = inches;
        return this;
      }

      /**
       * Inward (retract) homing: drive at {@code volts} until <b>both</b> stator currents exceed
       * {@code currentThresholdAmps}, then seed the encoder to {@code seedInches}.
       */
      public Builder inwardHoming(double volts, double currentThresholdAmps, double seedInches) {
        this.inwardHomingVoltage = volts;
        this.inwardHomingCurrent = currentThresholdAmps;
        this.inwardHomingSeed = seedInches;
        return this;
      }

      /**
       * Outward (extend) homing: drive at {@code volts} until <b>both</b> stator currents exceed
       * {@code currentThresholdAmps}, then seed the encoder to {@code seedInches}.
       */
      public Builder outwardHoming(double volts, double currentThresholdAmps, double seedInches) {
        this.outwardHomingVoltage = volts;
        this.outwardHomingCurrent = currentThresholdAmps;
        this.outwardHomingSeed = seedInches;
        return this;
      }

      public Config build() {
        return new Config(this);
      }
    }
  }
}
