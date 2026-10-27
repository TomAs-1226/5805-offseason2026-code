package frc.robot.feeder;

import frc.lib.catalyst.mechanisms.RollerMechanism;
import frc.robot.Constants;
import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableInstance;

/**
 * Feeder roller subsystem: the last stage that pushes fuel into the shooter wheels.
 *
 * <p>Ported from team581's {@code frc.robot.feeder.Feeder} (FeederState / FeederConfig). A "dumb"
 * open-loop roller with no self-transitions; {@code HopperManager} commands every state each loop.
 * Unlike the intake and conveyor, the feeder BRAKES on neutral so it holds staged fuel in place
 * instead of letting it roll back down.
 *
 * <p>Hardware: leader = feeder top motor (CAN 20, Clockwise_Positive), follower = feeder bottom
 * motor (CAN 21), driven the same direction (aligned). Both brake on neutral; the mechanism bus.
 */
public class Feeder {

  // 581 FeederState voltages (frc.robot.feeder.FeederState), as 581's comp bot had them on
  // 2026-09-18. BALL_FILLING and INTAKING were 1.0 and -1.0 V when this robot was ported in July.
  public static final String SHOOT_VOLTS_KEY = "/Catalyst/Numbers/Hopper/IndexerShootVolts";
  public static final double DEFAULT_SHOOT_VOLTS = 11.0;
  public static final double MIN_SHOOT_VOLTS = 8.0;
  public static final double MAX_SHOOT_VOLTS = 12.0;
  private static final double BALL_FILLING_VOLTAGE = 1.5; // BALL_FILLING
  // INTAKING is NEGATIVE: the feeder runs backward while intaking to push fuel back down and stop
  // it reaching the shooter prematurely.
  private static final double INTAKING_VOLTAGE = -1.5; // INTAKING
  private static final double EJECT_VOLTAGE = -6.0; // EJECT: -6 V, deliberately NOT -12 V.
  // IDLE = 0 V -> NeutralOut (brake), emitted by idle() below.

  // 581 FeederConfig current limits: 50 A stator, 10 A supply. Supply is only the boot default —
  // the power manager rewrites it at runtime (10 A baseline, 20 A scoring, 30 A beast mode/feeding).
  // The stator limit is never touched. Both motors BRAKE on neutral (deliberate: holds fuel at idle).
  private static final double STATOR_CURRENT_LIMIT_AMPS = 50.0;
  private static final double SUPPLY_CURRENT_LIMIT_AMPS = 10.0;

  private final RollerMechanism mechanism;
  private final NetworkTableEntry shootVolts =
      NetworkTableInstance.getDefault().getEntry(SHOOT_VOLTS_KEY);

  /** Constructs the feeder and its two aligned rollers from {@link Constants} CAN IDs. */
  public Feeder() {
    mechanism =
        new RollerMechanism(
            RollerMechanism.Config.builder()
                .name("Feeder")
                .canBus(Constants.SHOOTER_BUS)
                .motor(Constants.Mechanisms.FEEDER_TOP)
                // Leader = 581 TOP_MOTOR_CONFIG: Clockwise_Positive (inverted=true).
                .inverted(true)
                // Follower = 581 BOTTOM_MOTOR_CONFIG: same direction as leader (both CW+), aligned.
                .follower(Constants.Mechanisms.FEEDER_BOTTOM, false)
                .brakeMode(true) // 581: NeutralModeValue.Brake on both — holds staged fuel at idle
                .currentLimit(SUPPLY_CURRENT_LIMIT_AMPS)
                .statorCurrentLimit(STATOR_CURRENT_LIMIT_AMPS)
                .build());
  }

  /** Runs the saved shooting voltage (11 V default), after the manager's readiness checks. */
  public void shoot() {
    double volts = shootVolts.getDouble(DEFAULT_SHOOT_VOLTS);
    mechanism.getMotor().setVoltage(Double.isFinite(volts)
        ? Math.clamp(volts, MIN_SHOOT_VOLTS, MAX_SHOOT_VOLTS) : DEFAULT_SHOOT_VOLTS);
  }

  /** Creeps at 1 V to stage fuel up to the tower (581 FeederState.BALL_FILLING). */
  public void ballFilling() {
    mechanism.getMotor().setVoltage(BALL_FILLING_VOLTAGE);
  }

  /** Reverses at -1 V while intaking to hold fuel below the tower sensor (581 FeederState.INTAKING). */
  public void intaking() {
    mechanism.getMotor().setVoltage(INTAKING_VOLTAGE);
  }

  /** Reverses at -6 V to eject fuel (581 FeederState.EJECT — note -6 V, not -12 V). */
  public void ejectBalls() {
    mechanism.getMotor().setVoltage(EJECT_VOLTAGE);
  }

  /** Commands neutral output (brake) — 581 FeederState.IDLE emits NeutralOut, holding staged fuel. */
  public void idle() {
    mechanism.getMotor().stop();
  }

  /**
   * Returns the average feeder stator current in amps, consumed by the shooter for a
   * feeder-current-based feedforward (581 commit 0e6f7c78;
   * {@code ShooterConfig.FEEDER_CURRENT_TO_SHOOTER_FEED_FORWARD}). The harder the feeder works, the
   * more fuel is being jammed into the shooter wheels, so the shooter adds proportional feedforward.
   *
   * <p>Matches 581 {@code Feeder.collectInputs()}:
   * {@code MathHelpers.average(topStatorCurrent, bottomStatorCurrent) = (top + bottom) / 2.0},
   * averaging the leader (top, CAN 20) and follower (bottom, CAN 21) stator currents. This is
   * load-bearing behavior — dropping the follower term biases the average.
   */
  public double getAverageCurrentAmps() {
    double leaderAmps = mechanism.getMotor().getStatorCurrent();
    double[] followerAmps = mechanism.getMotor().getFollowerStatorCurrents();
    double followerCurrent = followerAmps.length > 0 ? followerAmps[0] : leaderAmps;
    return (leaderAmps + followerCurrent) / 2.0;
  }

  /** Returns the backing Catalyst roller mechanism, for telemetry and tests. */
  public RollerMechanism getMechanism() {
    return mechanism;
  }
}
