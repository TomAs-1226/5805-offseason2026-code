package frc.robot.intake;

/** Temporary reach for one intake deployment; releasing the buttons never shortens it. */
public final class IntakeReach {
  public static final double EXTRA_INCHES = .10;
  public static final double EXTRA_MORE_INCHES = .20;
  private int level;

  public void request(boolean intaking, boolean leftStick, boolean rightStick) {
    if (intaking && (leftStick || rightStick)) level = Math.max(level, leftStick ? 2 : 1);
  }

  public double extraInches() {
    return switch (level) { case 1 -> EXTRA_INCHES; case 2 -> EXTRA_MORE_INCHES; default -> 0; };
  }

  public int level() { return level; }
  public void reset() { level = 0; }
}
