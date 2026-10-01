package frc.robot.drive;

/**
 * Who drives Numbers, decided in one place.
 *
 * <p>The new driver keeps the sticks by default. The operator can take the drivetrain outright with
 * one button (the driver's intake, eject and shoot buttons keep working, so the driver runs the
 * mechanisms while the operator drives) and give it back with the same button. Separately, the
 * operator can turn the driver down: a governor on the driver's top speed, stepping 100% / 70% /
 * 45%. It never slows the operator.
 *
 * <p>While RobotManager scores or feeds, the aim takes the heading from whoever holds the sticks;
 * that is {@link Owner#DRIVER_AIMED} or {@link Owner#OPERATOR_AIMED}. Pure: no HAL, so its rules
 * are unit-tested.
 */
public final class DriveOwner {

  public enum Owner {
    DRIVER,
    DRIVER_AIMED,
    OPERATOR,
    OPERATOR_AIMED,
    AUTO
  }

  /** The governor's steps, the driver's share of top speed. */
  static final double[] GOVERNOR_STEPS = {1.0, 0.7, 0.45};

  private boolean operatorHasDrive;
  private int governor;

  /** The operator's take-the-drive button: takes it, or gives it back. */
  public void toggleOperator() {
    operatorHasDrive = !operatorHasDrive;
  }

  /** Gives the drive back to the driver, e.g. when teleop starts; the governor is kept. */
  public void driverHasDrive() {
    operatorHasDrive = false;
  }

  /** Full speed again, when teleop starts: a limit left on from the last match must not carry over. */
  public void resetGovernor() {
    governor = 0;
  }

  /** The operator's governor button: the next step down, and from the slowest back to full. */
  public void cycleGovernor() {
    governor = (governor + 1) % GOVERNOR_STEPS.length;
  }

  public boolean operatorHasDrive() {
    return operatorHasDrive;
  }

  /** The governor's step, 0 = full speed. */
  public int governorStep() {
    return governor;
  }

  /**
   * What the drivetrain's speed multiplier is scaled by: the governor while the driver drives, 1
   * while the operator does.
   */
  public double speedFactor() {
    return operatorHasDrive ? 1.0 : GOVERNOR_STEPS[governor];
  }

  /**
   * The owner this loop.
   *
   * @param autonomous an autonomous routine runs
   * @param aiming the aim holds the heading (RobotManager scores or feeds)
   */
  public Owner owner(boolean autonomous, boolean aiming) {
    if (autonomous) {
      return Owner.AUTO;
    }
    if (operatorHasDrive) {
      return aiming ? Owner.OPERATOR_AIMED : Owner.OPERATOR;
    }
    return aiming ? Owner.DRIVER_AIMED : Owner.DRIVER;
  }
}
