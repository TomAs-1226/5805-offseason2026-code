package frc.robot.conveyor;

import frc.lib.catalyst.mechanisms.RollerMechanism;
import frc.robot.Constants;

/**
 * Conveyor roller subsystem: carries fuel up from the hopper toward the tower and feeder.
 *
 * <p>Ported from team581's {@code frc.robot.conveyor.Conveyor} (ConveyorState / ConveyorConfig). A
 * "dumb" open-loop roller with no self-transitions; {@code HopperManager} commands every state each
 * loop via the plain {@code void} methods below.
 *
 * <p>Hardware: leader = conveyor top motor (CAN 18, Clockwise_Positive), follower = conveyor bottom
 * motor (CAN 19), driven the same direction (aligned). Both coast on neutral; CANivore bus.
 */
public class Conveyor {

  // 581 ConveyorState voltages (frc.robot.conveyor.ConveyorState) — ported verbatim.
  private static final double SHOOT_VOLTAGE = 10.0; // SHOOT
  // INITIAL_SHOT is the same voltage as SHOOT today but a SEPARATE state (581 commit 95b0c9aa) so
  // the first shot can be tuned independently; kept separate on purpose.
  private static final double INITIAL_SHOT_VOLTAGE = 10.0; // INITIAL_SHOT
  private static final double BALL_FILLING_VOLTAGE = 1.0; // BALL_FILLING: creep fuel up into tower
  private static final double EJECT_VOLTAGE = -12.0; // EJECT
  // INTAKE churns fuel while the hopper loads. 581 source comment "// ;TBD" — value never
  // finalized; kept verbatim.
  private static final double INTAKE_ASSIST_VOLTAGE = 2.0; // INTAKE (;TBD)
  // IDLE = 0 V -> NeutralOut (coast), emitted by idle() below.

  // 581 ConveyorConfig current limits: 50 A stator, 10 A supply. Supply is only the boot default —
  // the power manager rewrites it at runtime (10 A baseline, 20 A scoring, 30 A beast mode/feeding).
  // The stator limit is never touched. Both motors coast on neutral.
  private static final double STATOR_CURRENT_LIMIT_AMPS = 50.0;
  private static final double SUPPLY_CURRENT_LIMIT_AMPS = 10.0;

  private final RollerMechanism mechanism;

  /** Constructs the conveyor and its two aligned rollers from {@link Constants} CAN IDs. */
  public Conveyor() {
    mechanism =
        new RollerMechanism(
            RollerMechanism.Config.builder()
                .name("Conveyor")
                .canBus(Constants.CANIVORE_BUS_NAME)
                .motor(Constants.Canivore.CONVEYOR_TOP_MOTOR)
                // Leader = 581 TOP_MOTOR_CONFIG: Clockwise_Positive (inverted=true).
                .inverted(true)
                // Follower = 581 BOTTOM_MOTOR_CONFIG: same direction as leader (both CW+), aligned.
                .follower(Constants.Canivore.CONVEYOR_BOTTOM_MOTOR, false)
                .brakeMode(false) // 581: NeutralModeValue.Coast on both
                .currentLimit(SUPPLY_CURRENT_LIMIT_AMPS)
                .statorCurrentLimit(STATOR_CURRENT_LIMIT_AMPS)
                .build());
  }

  /** Runs at 10 V to move fuel up during a shot (581 ConveyorState.SHOOT). */
  public void shoot() {
    mechanism.getMotor().setVoltage(SHOOT_VOLTAGE);
  }

  /**
   * Runs at 10 V for the first shot of a cycle — a separate, independently tunable state from
   * {@link #shoot()} (581 ConveyorState.INITIAL_SHOT).
   */
  public void initialShot() {
    mechanism.getMotor().setVoltage(INITIAL_SHOT_VOLTAGE);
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

  /** Commands neutral output (coast) — 581 ConveyorState.IDLE emits NeutralOut. */
  public void idle() {
    mechanism.getMotor().stop();
  }

  /** Returns the backing Catalyst roller mechanism, for telemetry and tests. */
  public RollerMechanism getMechanism() {
    return mechanism;
  }
}
