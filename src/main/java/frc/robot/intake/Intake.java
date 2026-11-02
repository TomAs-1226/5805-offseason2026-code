package frc.robot.intake;

import frc.lib.catalyst.mechanisms.RollerMechanism;
import frc.lib.catalyst.logging.CatalystLog;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.BaseStatusSignal;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import frc.robot.Constants;
import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableInstance;

/**
 * Intake roller subsystem: two counter-rotating rollers that pull fuel into the hopper.
 *
 * <p>Ported from team581's {@code frc.robot.intake.Intake} (IntakeState / IntakeConfig). A "dumb"
 * open-loop roller. {@code HopperManager} requests its mode every loop; collection alone may run
 * a bounded stop/reverse/retry sequence for a fresh measured motor stall. Direction and neutral
 * behavior come from the established motor configuration.
 *
 * <p>After the pulley repair, paired mode uses
 * CAN 50 as the CounterClockwise_Positive leader and CAN 31 as its opposed follower. Both modes use
 * the mechanism bus ({@link Constants#INTAKE_BUS}) and coast on neutral.
 */
public class Intake {

  /** Both roller drives are repaired; retain the emergency one-motor branch for an explicit future change. */
  public static final boolean RIGHT_ONLY = false;

  /** Saved/live collection request volts; the repaired pair applies its final 4% derate once. */
  public static final String COLLECTION_VOLTS_KEY = "/Catalyst/Numbers/Intake/CollectionVolts";
  public static final double DEFAULT_COLLECTION_VOLTS = 7.2;
  public static final double MIN_COLLECTION_VOLTS = 3.6;
  public static final double MAX_COLLECTION_VOLTS = 9.0;
  /** Apply once to the final forward collection output, including saved/live voltage and its boost. */
  public static final double COLLECTION_OUTPUT_SCALE = .96;
  public static final double COLLECTION_BOOST_DELAY_SECONDS = 2.0;
  public static final double COLLECTION_BOOST_VOLTS = 0.9;
  /** Held RB collection boost, still bounded by normal voltage/current and jam protection. */
  public static final double DRIVER_BOOST_VOLTS = 1.0;
  private boolean driverBoost;
  private static final double EJECT_VOLTAGE = -6.0; // EJECT: spit fuel out
  private static final double SHOOT_VOLTAGE = 3.25; // SHOOT: low-speed agitate while shooting
  /** While the intake slides back in: enough to roll Fuel in ahead of it, so none is pinched under it. */
  private static final double RETRACT_VOLTAGE = 2.75;
  // IDLE = 0 V -> NeutralOut (coast), emitted by idle() below rather than a 0 V hold.

  // Loaded roller damage: reduce 581's 75 A stator limit to 60 A. Supply remains 25 A at boot
  // default — the power manager rewrites it at runtime (50 A at IDLE, 85 A intake priority, down to
  // 5 A in turbo). The stator limit is never touched. Both motors coast on neutral.
  private static final double STATOR_CURRENT_LIMIT_AMPS = 60.0;
  private static final double SUPPLY_CURRENT_LIMIT_AMPS = 25.0;

  private final RollerMechanism mechanism;
  /** Safety-only handle: clears retained firmware requests without changing left motor configuration. */
  private final TalonFX isolatedLeft;
  private final NeutralOut isolatedNeutral = new NeutralOut();
  private final DoubleSupplier timestamp;
  private final BooleanSupplier enabled;
  private final Supplier<MotorLoad> motorLoad;
  private final CollectionBoost collectionBoost = new CollectionBoost();
  private final IntakeJamRecovery jamRecovery = new IntakeJamRecovery();
  private static final double JAM_SIGNAL_MAX_AGE_SECONDS = .10;
  private final NetworkTableEntry collectionVolts =
      NetworkTableInstance.getDefault().getEntry(COLLECTION_VOLTS_KEY);

  /** Constructs only the usable intake motor(s), keeping their established physical direction. */
  public Intake() {
    this(Timer::getTimestamp, RobotState::isEnabled);
  }

  Intake(DoubleSupplier timestamp, BooleanSupplier enabled) {
    this(timestamp, enabled, null);
  }

  /** Deterministic motor observations for native-output tests; production reads cached signals. */
  record MotorLoad(double velocityRps, double statorAmps, boolean fresh) {}

  Intake(DoubleSupplier timestamp, BooleanSupplier enabled, Supplier<MotorLoad> motorLoad) {
    this.timestamp = timestamp;
    this.enabled = enabled;
    this.motorLoad = motorLoad;
    collectionVolts.setDefaultDouble(DEFAULT_COLLECTION_VOLTS);
    var config = RollerMechanism.Config.builder()
                .name("Intake")
                // 581 had the intake on the roboRIO's own bus. This was .canBus("rio"), which
                // Catalyst reads as a CANivore NAMED "rio" - no such device - so on Systemcore the
                // intake would never have been found. It is on the mechanism bus now.
                .canBus(Constants.INTAKE_BUS)
                .motor(RIGHT_ONLY ? Constants.Mechanisms.INTAKE_RIGHT : Constants.Mechanisms.INTAKE_LEFT)
                // Standalone 31 must match its former Opposed output relative to CCW-positive 50.
                .inverted(RIGHT_ONLY)
                .brakeMode(false) // 581: NeutralModeValue.Coast on both
                .currentLimit(SUPPLY_CURRENT_LIMIT_AMPS)
                .statorCurrentLimit(STATOR_CURRENT_LIMIT_AMPS);
    if (!RIGHT_ONLY) config.follower(Constants.Mechanisms.INTAKE_RIGHT, true);
    mechanism = new RollerMechanism(config.build());
    if (!RIGHT_ONLY) {
      var follower = mechanism.getMotor().getFollowerTalonFX();
      follower.getVelocity().setUpdateFrequency(50);
      follower.getStatorCurrent().setUpdateFrequency(50);
    }
    isolatedLeft = RIGHT_ONLY
        ? new TalonFX(Constants.Mechanisms.INTAKE_LEFT, Constants.phoenixBus(Constants.INTAKE_BUS))
        : null;
    periodic();
  }

  /** Refresh paired stall observations and enforce neutral/reverse deadlines even when managers pause. */
  public void periodic() {
    if (isolatedLeft != null) isolatedLeft.setControl(isolatedNeutral);
    if (!RIGHT_ONLY && motorLoad == null) {
      var follower = mechanism.getMotor().getFollowerTalonFX();
      // Refresh already subscribed native signals without a waitForUpdate or CAN config write.
      BaseStatusSignal.refreshAll(follower.getVelocity(false), follower.getStatorCurrent(false));
    }
    if (!enabled.getAsBoolean()) {
      collectionBoost.reset();
      jamRecovery.reset();
      mechanism.getMotor().stop();
    } else if (jamRecovery.reverseExpired(timestamp.getAsDouble())) {
      // Managers may be paused while this safety periodic still runs. Never retain -4 V past
      // its deadline; the next collection request owns the normal settle transition.
      mechanism.getMotor().stop();
    }
  }

  /** Package-visible for the actual native isolation-request regression. */
  TalonFX isolatedLeftMotor() { return isolatedLeft; }

  /** RB affects collection only; feeding/retract/eject retain their established requests. */
  public void setDriverBoost(boolean held) { driverBoost = held; }

  /** Runs collection at the live bounded voltage; shooting and retract assist use separate values. */
  public void intake() {
    collect(true);
  }

  /** Combined shooting/feeding collection never automatically reverses into an active shot. */
  public void intakeWithoutJamRecovery() {
    jamRecovery.reset();
    collect(false);
  }

  private void collect(boolean recoverStalls) {
    double requested = collectionVolts.getDouble(DEFAULT_COLLECTION_VOLTS);
    requested = Double.isFinite(requested)
        ? Math.clamp(requested, MIN_COLLECTION_VOLTS, MAX_COLLECTION_VOLTS) : DEFAULT_COLLECTION_VOLTS;
    if (driverBoost && recoverStalls) requested = Math.min(MAX_COLLECTION_VOLTS, requested + DRIVER_BOOST_VOLTS);
    boolean isEnabled = enabled.getAsBoolean();
    double now = timestamp.getAsDouble();
    if (jamRecovery.phase() != IntakeJamRecovery.Phase.COLLECTING) collectionBoost.reset();
    double volts = collectionBoost.voltage(now, isEnabled, requested);
    if (recoverStalls) {
      MotorLoad load = motorLoad == null ? cachedMotorLoad() : motorLoad.get();
      volts = jamRecovery.voltage(now, isEnabled, volts,
          load == null ? Double.NaN : load.velocityRps(),
          load == null ? Double.NaN : load.statorAmps(), load != null && load.fresh());
      if (jamRecovery.phase() != IntakeJamRecovery.Phase.COLLECTING) collectionBoost.reset();
    } else if (!Double.isFinite(now)) {
      collectionBoost.reset();
      volts = 0.0;
    }
    if (volts > 0.0) volts *= COLLECTION_OUTPUT_SCALE;
    if (isEnabled && volts != 0.0) mechanism.getMotor().setVoltage(volts);
    else mechanism.getMotor().stop();
    publishOutput(volts);
  }

  private static boolean freshJamSignalAge(double age) {
    return Double.isFinite(age) && age >= 0.0 && age <= JAM_SIGNAL_MAX_AGE_SECONDS;
  }

  private MotorLoad cachedMotorLoad() {
    var motor = mechanism.getMotor();
    MotorLoad leader = cachedMotorLoad(motor.getTalonFX());
    return RIGHT_ONLY ? leader : combinedMotorLoad(leader, cachedMotorLoad(motor.getFollowerTalonFX()));
  }

  private static MotorLoad cachedMotorLoad(TalonFX motor) {
    // Read cached Phoenix signals only. The ordinary motor periodic owns signal updates.
    var velocity = motor.getVelocity(false);
    var stator = motor.getStatorCurrent(false);
    boolean fresh = velocity.getStatus().isOK() && stator.getStatus().isOK()
        && freshJamSignalAge(velocity.getTimestamp().getLatency())
        && freshJamSignalAge(stator.getTimestamp().getLatency());
    return new MotorLoad(velocity.getValueAsDouble(), stator.getValueAsDouble(), fresh);
  }

  /** A stall must be measured on one actual motor; never combine one motor's speed with another's current. */
  static MotorLoad combinedMotorLoad(MotorLoad left, MotorLoad right) {
    boolean leftUsable = usableMotorLoad(left);
    boolean rightUsable = usableMotorLoad(right);
    if (leftUsable && stalledMotorLoad(left)) return left;
    if (rightUsable && stalledMotorLoad(right)) return right;
    if (leftUsable && rightUsable) return left.statorAmps() >= right.statorAmps() ? left : right;
    // An unknown partner must neither invent a stall nor erase a valid partner's measured stall.
    return new MotorLoad(Double.NaN, Double.NaN, false);
  }

  private static boolean usableMotorLoad(MotorLoad load) {
    return load != null && load.fresh() && Double.isFinite(load.velocityRps())
        && Double.isFinite(load.statorAmps());
  }

  private static boolean stalledMotorLoad(MotorLoad load) {
    return Math.abs(load.velocityRps()) <= 5.0 && load.statorAmps() >= 45.0;
  }

  /**
   * Inward, slowly, for while the intake is being pulled in: a ball caught between the rollers and the
   * bumper as it comes back jams it part-way (the drive team, 2026-10-07).
   */
  public void retractAssist() {
    jamRecovery.reset();
    collectionBoost.reset();
    mechanism.getMotor().setVoltage(RETRACT_VOLTAGE);
    publishOutput(RETRACT_VOLTAGE);
  }

  /** Reverses the intake at -6 V to spit fuel out. */
  public void eject() {
    jamRecovery.reset();
    collectionBoost.reset();
    mechanism.getMotor().setVoltage(EJECT_VOLTAGE);
    publishOutput(EJECT_VOLTAGE);
  }

  /** Runs a low-speed 3.25 V agitate to keep fuel moving while shooting. */
  public void shoot() {
    jamRecovery.reset();
    collectionBoost.reset();
    mechanism.getMotor().setVoltage(SHOOT_VOLTAGE);
    publishOutput(SHOOT_VOLTAGE);
  }

  /** Commands neutral output (coast) — 581 IntakeState.IDLE emits NeutralOut, not a 0 V hold. */
  public void idle() {
    jamRecovery.reset();
    collectionBoost.reset();
    mechanism.getMotor().stop();
    publishOutput(0.0);
  }

  private void publishOutput(double volts) {
    periodic();
    CatalystLog.log("Numbers/Intake/MotorMode", RIGHT_ONLY ? "RIGHT_ONLY" : "PAIRED");
    CatalystLog.log("Numbers/Intake/UsableMotorCount", RIGHT_ONLY ? 1 : 2);
    CatalystLog.log("Numbers/Intake/PrimaryCanId",
        RIGHT_ONLY ? Constants.Mechanisms.INTAKE_RIGHT : Constants.Mechanisms.INTAKE_LEFT);
    CatalystLog.log("Numbers/Intake/CollectionBoostActive", collectionBoost.active());
    CatalystLog.log("Numbers/Intake/DriverBoostHeld", driverBoost);
    CatalystLog.log("Numbers/Intake/CommandedVolts", enabled.getAsBoolean() ? volts : 0.0);
    CatalystLog.log("Numbers/Intake/JamRecoveryPhase", jamRecovery.phase().name());
    CatalystLog.log("Numbers/Intake/JamRecoveryAttempts", jamRecovery.attempts());
  }

  /** Continuous collection needs repeated commands; interruptions never borrow a previous timer. */
  static final class CollectionBoost {
    private static final double MAX_REQUEST_GAP_SECONDS = .25;
    private double started = Double.NaN;
    private double lastRequested = Double.NaN;
    private boolean active;

    double voltage(double now, boolean enabled, double requested) {
      double base = Double.isFinite(requested)
          ? Math.clamp(requested, MIN_COLLECTION_VOLTS, MAX_COLLECTION_VOLTS)
          : DEFAULT_COLLECTION_VOLTS;
      if (!enabled || !Double.isFinite(now)) {
        reset();
        return enabled ? base : 0.0;
      }
      if (!Double.isFinite(lastRequested) || now < lastRequested
          || now - lastRequested > MAX_REQUEST_GAP_SECONDS) started = now;
      lastRequested = now;
      active = now - started > COLLECTION_BOOST_DELAY_SECONDS;
      return Math.min(MAX_COLLECTION_VOLTS, base + (active ? COLLECTION_BOOST_VOLTS : 0.0));
    }

    void reset() {
      started = lastRequested = Double.NaN;
      active = false;
    }

    boolean active() { return active; }
  }

  /** Returns the backing Catalyst roller mechanism, for telemetry and tests. */
  public RollerMechanism getMechanism() {
    return mechanism;
  }
}
