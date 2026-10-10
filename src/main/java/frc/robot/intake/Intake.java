package frc.robot.intake;

import frc.lib.catalyst.mechanisms.RollerMechanism;
import frc.lib.catalyst.logging.CatalystLog;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.TalonFX;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import frc.robot.Constants;
import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableInstance;

/**
 * Intake roller subsystem: two counter-rotating rollers that pull fuel into the hopper.
 *
 * <p>Ported from team581's {@code frc.robot.intake.Intake} (IntakeState / IntakeConfig). A "dumb"
 * open-loop roller — it holds no logic and never self-transitions. {@code HopperManager} drives
 * every state by calling the plain {@code void} methods below each loop; direction and neutral
 * behavior come from the motor configuration, not from these methods.
 *
 * <p>With the damaged left drive isolated, only CAN 31 receives powered commands. Its standalone
 * Clockwise_Positive output preserves its previous opposed-follower direction. Repaired mode uses
 * CAN 50 as the CounterClockwise_Positive leader and CAN 31 as its opposed follower. Both modes use
 * the mechanism bus ({@link Constants#INTAKE_BUS}) and coast on neutral.
 */
public class Intake {

  /** Left CAN 50 is mechanically damaged; command only neutral until repaired. */
  public static final boolean RIGHT_ONLY = true;

  /** Collection only: 6.5 V was reported weak in groups; this starting value still needs loaded testing. */
  public static final String COLLECTION_VOLTS_KEY = "/Catalyst/Numbers/Intake/CollectionVolts";
  public static final double DEFAULT_COLLECTION_VOLTS = 8.0;
  public static final double MIN_COLLECTION_VOLTS = 4.0;
  public static final double MAX_COLLECTION_VOLTS = 10.0;
  public static final double COLLECTION_BOOST_DELAY_SECONDS = 2.0;
  public static final double COLLECTION_BOOST_VOLTS = 1.0;
  private static final double EJECT_VOLTAGE = -6.0; // EJECT: spit fuel out
  private static final double SHOOT_VOLTAGE = 3.25; // SHOOT: low-speed agitate while shooting
  /** While the intake slides back in: enough to roll Fuel in ahead of it, so none is pinched under it. */
  private static final double RETRACT_VOLTAGE = 2.75;
  // IDLE = 0 V -> NeutralOut (coast), emitted by idle() below rather than a 0 V hold.

  // 581 IntakeConfig current limits: 75 A stator, 25 A supply. The supply value is only the boot
  // default — the power manager rewrites it at runtime (50 A at IDLE, 85 A intake priority, down to
  // 5 A in turbo). The stator limit is never touched. Both motors coast on neutral.
  private static final double STATOR_CURRENT_LIMIT_AMPS = 75.0;
  private static final double SUPPLY_CURRENT_LIMIT_AMPS = 25.0;

  private final RollerMechanism mechanism;
  /** Safety-only handle: clears retained firmware requests without changing left motor configuration. */
  private final TalonFX isolatedLeft;
  private final NeutralOut isolatedNeutral = new NeutralOut();
  private final DoubleSupplier timestamp;
  private final BooleanSupplier enabled;
  private final CollectionBoost collectionBoost = new CollectionBoost();
  private final NetworkTableEntry collectionVolts =
      NetworkTableInstance.getDefault().getEntry(COLLECTION_VOLTS_KEY);

  /** Constructs only the usable intake motor(s), keeping their established physical direction. */
  public Intake() {
    this(Timer::getTimestamp, RobotState::isEnabled);
  }

  Intake(DoubleSupplier timestamp, BooleanSupplier enabled) {
    this.timestamp = timestamp;
    this.enabled = enabled;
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
    isolatedLeft = RIGHT_ONLY
        ? new TalonFX(Constants.Mechanisms.INTAKE_LEFT, Constants.phoenixBus(Constants.INTAKE_BUS))
        : null;
    periodic();
  }

  /** Reassert left isolation every robot loop, including disabled and parked states. */
  public void periodic() {
    if (isolatedLeft != null) isolatedLeft.setControl(isolatedNeutral);
  }

  /** Package-visible for the actual native isolation-request regression. */
  TalonFX isolatedLeftMotor() { return isolatedLeft; }

  /** Runs collection at the live bounded voltage; shooting and retract assist use separate values. */
  public void intake() {
    double requested = collectionVolts.getDouble(DEFAULT_COLLECTION_VOLTS);
    boolean isEnabled = enabled.getAsBoolean();
    double volts = collectionBoost.voltage(timestamp.getAsDouble(), isEnabled, requested);
    if (isEnabled) mechanism.getMotor().setVoltage(volts);
    else mechanism.getMotor().stop();
    publishOutput(volts);
  }

  /**
   * Inward, slowly, for while the intake is being pulled in: a ball caught between the rollers and the
   * bumper as it comes back jams it part-way (the drive team, 2026-10-07).
   */
  public void retractAssist() {
    collectionBoost.reset();
    mechanism.getMotor().setVoltage(RETRACT_VOLTAGE);
    publishOutput(RETRACT_VOLTAGE);
  }

  /** Reverses the intake at -6 V to spit fuel out. */
  public void eject() {
    collectionBoost.reset();
    mechanism.getMotor().setVoltage(EJECT_VOLTAGE);
    publishOutput(EJECT_VOLTAGE);
  }

  /** Runs a low-speed 3.25 V agitate to keep fuel moving while shooting. */
  public void shoot() {
    collectionBoost.reset();
    mechanism.getMotor().setVoltage(SHOOT_VOLTAGE);
    publishOutput(SHOOT_VOLTAGE);
  }

  /** Commands neutral output (coast) — 581 IntakeState.IDLE emits NeutralOut, not a 0 V hold. */
  public void idle() {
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
    CatalystLog.log("Numbers/Intake/CommandedVolts", volts);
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
