package frc.robot.conveyor;

import frc.lib.catalyst.mechanisms.RollerMechanism;
import frc.robot.Constants;
import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableInstance;

/**
 * Conveyor roller subsystem: carries fuel up from the hopper toward the tower and feeder.
 *
 * <p>Ported from team581's {@code frc.robot.conveyor.Conveyor} (ConveyorState / ConveyorConfig). A
 * "dumb" open-loop roller with no self-transitions; {@code HopperManager} commands every state each
 * loop via the plain {@code void} methods below.
 *
 * <p>Hardware: leader = conveyor top motor (CAN 26, Clockwise_Positive), follower = conveyor bottom
 * motor (CAN 25), driven the same direction (aligned). Both coast on neutral; the mechanism bus.
 */
public class Conveyor {

  /** Bounded, file-backed shooting-stage setting; staging and neutral use their own outputs. */
  public static final String SHOOT_VOLTS_KEY = "/Catalyst/Numbers/Hopper/FloorShootVolts";
  public static final double DEFAULT_SHOOT_VOLTS = 13.0;
  public static final double MIN_SHOOT_VOLTS = 8.0;
  public static final double MAX_SHOOT_VOLTS = 13.0;
  // INITIAL_SHOT retains its separate state but shares the saved shooting-stage voltage.
  private static final double BALL_FILLING_VOLTAGE = 1.0; // BALL_FILLING: creep fuel up into tower
  private static final double EJECT_VOLTAGE = -12.0; // EJECT
  // INTAKE churns fuel while the hopper loads. 581 source comment "// ;TBD" â€” value never
  // finalized; kept verbatim.
  private static final double INTAKE_ASSIST_VOLTAGE = 2.0; // INTAKE (;TBD)
  // IDLE = 0 V -> NeutralOut (coast), emitted by idle() below.

  // 581 ConveyorConfig current limits: 50 A stator, 10 A supply. Supply is only the boot default â€”
  // the power manager rewrites it at runtime (10 A baseline, 20 A scoring, 30 A beast mode/feeding).
  // The stator limit is never touched. Both motors coast on neutral.
  private static final double STATOR_CURRENT_LIMIT_AMPS = 50.0;
  private static final double SUPPLY_CURRENT_LIMIT_AMPS = 10.0;

  private final RollerMechanism mechanism;
  private final NetworkTableEntry shootVolts =
      NetworkTableInstance.getDefault().getEntry(SHOOT_VOLTS_KEY);

  /** Constructs the conveyor and its two aligned rollers from {@link Constants} CAN IDs. */
  public Conveyor() {
    mechanism =
        new RollerMechanism(
            RollerMechanism.Config.builder()
                .name("Conveyor")
                .canBus(Constants.SHOOTER_BUS)
                .motor(Constants.Mechanisms.CONVEYOR_TOP)
                // Leader = 581 TOP_MOTOR_CONFIG: Clockwise_Positive (inverted=true).
                .inverted(true)
                // Follower = 581 BOTTOM_MOTOR_CONFIG: same direction as leader (both CW+), aligned.
                .follower(Constants.Mechanisms.CONVEYOR_BOTTOM, false)
                .brakeMode(false) // 581: NeutralModeValue.Coast on both
                .currentLimit(SUPPLY_CURRENT_LIMIT_AMPS)
                .statorCurrentLimit(STATOR_CURRENT_LIMIT_AMPS)
                .build());
  }

  /** Runs the saved shooting voltage (12 V default) only when the hopper requests a shot. */
  public void shoot() {
    mechanism.getMotor().setVoltage(shootVoltage());
  }

  /**
   * Runs the same saved shooting voltage for the first shot of a cycle â€” a separate state from
   * {@link #shoot()} (581 ConveyorState.INITIAL_SHOT).
   */
  public void initialShot() {
    mechanism.getMotor().setVoltage(shootVoltage());
  }

  private double shootVoltage() {
    double volts = shootVolts.getDouble(DEFAULT_SHOOT_VOLTS);
    return Double.isFinite(volts) ? Math.clamp(volts, MIN_SHOOT_VOLTS, MAX_SHOOT_VOLTS)
        : DEFAULT_SHOOT_VOLTS;
  }

  /** Creeps at 1 V to fill fuel up into the tower (581 ConveyorState.BALL_FILLING). */
  public void ballFilling() {
    mechanism.getMotor().setVoltage(BALL_FILLING_VOLTAGE);
  }

  /** Reverses at -12 V to eject fuel (581 ConveyorState.EJECT). */
  public void ejectBalls() {
    mechanism.getMotor().setVoltage(EJECT_VOLTAGE);
  }

  /** Runs forward at 2 V to churn fuel while the hopper loads (581 ConveyorState.INTAKE, ;TBD). */
  public void intakeAssist() {
    mechanism.getMotor().setVoltage(INTAKE_ASSIST_VOLTAGE);
  }

  /** Commands neutral output (coast) â€” 581 ConveyorState.IDLE emits NeutralOut. */
  public void idle() {
    mechanism.getMotor().stop();
  }

  /** Returns the backing Catalyst roller mechanism, for telemetry and tests. */
  public RollerMechanism getMechanism() {
    return mechanism;
  }
}
