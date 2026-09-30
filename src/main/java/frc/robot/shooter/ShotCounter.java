package frc.robot.shooter;

/**
 * Roughly how many balls Numbers has fired this match: each time the tower sensor stops seeing a ball
 * while the robot is shooting, one has gone into the shooter. Two balls pressed together pass the
 * sensor without a gap and count as one, so this reads low, never high. Nothing in 581's code or
 * Numbers counted shots before; it is for the drive team's screen, not for any decision.
 */
public final class ShotCounter {
  private boolean wasPresent;
  private int shots;

  /**
   * One loop.
   *
   * @param ballPresent the tower sensor sees a ball
   * @param shooting the robot is in a shooting state
   */
  public void update(boolean ballPresent, boolean shooting) {
    if (shooting && wasPresent && !ballPresent) {
      shots++;
    }
    wasPresent = ballPresent;
  }

  /** A new match. */
  public void reset() {
    shots = 0;
  }

  public int shots() {
    return shots;
  }
}
