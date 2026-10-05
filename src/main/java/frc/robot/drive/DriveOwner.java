package frc.robot.drive;

/**
 * Who has the drivetrain, for the log and Catalyst Console ({@code /Catalyst/Numbers/DriveOwner}).
 *
 * <p>Numbers has one driver and no operator (2026-10-04), so this only tells the three cases a
 * screen should tell apart: an autonomous routine drives, the driver drives, or the driver drives
 * while the aim holds the heading for a shot. The operator's takeover and the stepped speed limit that
 * lived here went with the second pad; a slower driver is the profile's speed cap.
 */
public final class DriveOwner {
  private DriveOwner() {}

  /** Who is driving. */
  public enum Owner {
    /** The driver's sticks, heading and all. */
    DRIVER,
    /** The driver translates; the aim holds the heading for the shot. */
    DRIVER_AIMED,
    /** An autonomous routine. */
    AUTO
  }

  /**
   * @param autonomous enabled in autonomous
   * @param aiming the aim is turning the robot for a shot
   */
  public static Owner of(boolean autonomous, boolean aiming) {
    if (autonomous) {
      return Owner.AUTO;
    }
    return aiming ? Owner.DRIVER_AIMED : Owner.DRIVER;
  }
}
