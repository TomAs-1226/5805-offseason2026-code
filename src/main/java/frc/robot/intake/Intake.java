package frc.robot.intake;

import frc.lib.catalyst.mechanisms.RollerMechanism;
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
 * <p>Hardware: leader = intake left motor (CAN 50, CounterClockwise_Positive), follower = intake
 * right motor (CAN 31), mounted opposed so the pair counter-rotates. Both coast on neutral; the
 * mechanism bus ({@link Constants#INTAKE_BUS}).
 */
public class Intake {

  /** Collection only: 6.5 V was reported weak in groups; this starting value still needs loaded testing. */
  public static final String COLLECTION_VOLTS_KEY = "/Catalyst/Numbers/Intake/CollectionVolts";
  public static final double DEFAULT_COLLECTION_VOLTS = 8.0;
  public static final double MIN_COLLECTION_VOLTS = 4.0;
  public static final double MAX_COLLECTION_VOLTS = 10.0;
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
  private final NetworkTableEntry collectionVolts =
      NetworkTableInstance.getDefault().getEntry(COLLECTION_VOLTS_KEY);

  /** Constructs the intake and its two opposed rollers from {@link Constants} CAN IDs. */
  public Intake() {
    collectionVolts.setDefaultDouble(DEFAULT_COLLECTION_VOLTS);
    mechanism =
        new RollerMechanism(
            RollerMechanism.Config.builder()
                .name("Intake")
                // 581 had the intake on the roboRIO's own bus. This was .canBus("rio"), which
                // Catalyst reads as a CANivore NAMED "rio" - no such device - so on Systemcore the
                // intake would never have been found. It is on the mechanism bus now.
                .canBus(Constants.INTAKE_BUS)
                .motor(Constants.Mechanisms.INTAKE_LEFT)
                // Leader = 581 LEFT_MOTOR_CONFIG: CounterClockwise_Positive (inverted=false).
                .inverted(false)
                // Follower = 581 RIGHT_MOTOR_CONFIG: opposed so the rollers counter-rotate.
                .follower(Constants.Mechanisms.INTAKE_RIGHT, true)
                .brakeMode(false) // 581: NeutralModeValue.Coast on both
                .currentLimit(SUPPLY_CURRENT_LIMIT_AMPS)
                .statorCurrentLimit(STATOR_CURRENT_LIMIT_AMPS)
                .build());
  }

  /** Runs collection at the live bounded voltage; shooting and retract assist use separate values. */
  public void intake() {
    double requested = collectionVolts.getDouble(DEFAULT_COLLECTION_VOLTS);
    double volts = Double.isFinite(requested)
        ? Math.clamp(requested, MIN_COLLECTION_VOLTS, MAX_COLLECTION_VOLTS)
        : DEFAULT_COLLECTION_VOLTS;
    mechanism.getMotor().setVoltage(volts);
  }

  /**
   * Inward, slowly, for while the intake is being pulled in: a ball caught between the rollers and the
   * bumper as it comes back jams it part-way (the drive team, 2026-10-07).
   */
  public void retractAssist() {
    mechanism.getMotor().setVoltage(RETRACT_VOLTAGE);
  }

  /** Reverses the intake at -6 V to spit fuel out. */
  public void eject() {
    mechanism.getMotor().setVoltage(EJECT_VOLTAGE);
  }

  /** Runs a low-speed 3.25 V agitate to keep fuel moving while shooting. */
  public void shoot() {
    mechanism.getMotor().setVoltage(SHOOT_VOLTAGE);
  }

  /** Commands neutral output (coast) — 581 IntakeState.IDLE emits NeutralOut, not a 0 V hold. */
  public void idle() {
    mechanism.getMotor().stop();
  }

  /** Returns the backing Catalyst roller mechanism, for telemetry and tests. */
  public RollerMechanism getMechanism() {
    return mechanism;
  }
}
