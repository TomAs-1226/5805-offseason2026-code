package frc.robot.drive;

/**
 * Slows the drivetrain while the robot is tilted - crossing a bump - and lets it go once the robot
 * has been level for a moment.
 *
 * <p>The tilt is measured against the robot's own level: whatever the Pigeon reads while the robot
 * is disabled on the carpet, averaged, is zero. The Pigeon's mount is not measured yet, and a
 * mount a few degrees off would otherwise read as a permanent bump and cap the robot all match.
 * Pitch and roll are combined, so it works whichever way the Pigeon was mounted.
 *
 * <p>Pure: Numbers feeds it the Pigeon and applies its cap.
 */
public final class BumpGate {

  /** Tilt that means "on a bump", degrees from level. */
  public static final double ENTER_DEG = 6.0;

  /** Tilt under which the robot counts as level again. */
  public static final double EXIT_DEG = 3.0;

  /** How long the robot must be level before the cap lifts, s. */
  public static final double LEVEL_HOLD_S = 0.3;

  /** The speed cap on a bump, m/s. */
  public static final double CAP_MPS = 1.5;

  /** How quickly the level reference follows the readings while disabled (per loop). */
  static final double BASELINE_GAIN = 0.05;

  private double pitchZero;
  private double rollZero;
  private boolean baselined;
  private boolean onBump;
  private double levelSince = Double.NaN;
  private double tiltDeg;

  /**
   * One loop.
   *
   * @param now the robot clock, s
   * @param pitchDeg the Pigeon's pitch
   * @param rollDeg the Pigeon's roll
   * @param enabled whether the robot is enabled; while disabled the readings teach the level
   * @return whether the cap applies this loop
   */
  public boolean update(double now, double pitchDeg, double rollDeg, boolean enabled) {
    if (!Double.isFinite(pitchDeg) || !Double.isFinite(rollDeg)) {
      return onBump;
    }
    if (!enabled) {
      if (!baselined) {
        pitchZero = pitchDeg;
        rollZero = rollDeg;
        baselined = true;
      } else {
        pitchZero += BASELINE_GAIN * (pitchDeg - pitchZero);
        rollZero += BASELINE_GAIN * (rollDeg - rollZero);
      }
      onBump = false;
      levelSince = Double.NaN;
      tiltDeg = Math.hypot(pitchDeg - pitchZero, rollDeg - rollZero);
      return false;
    }
    tiltDeg = Math.hypot(pitchDeg - pitchZero, rollDeg - rollZero);
    if (tiltDeg > ENTER_DEG) {
      onBump = true;
      levelSince = Double.NaN;
    } else if (onBump && tiltDeg < EXIT_DEG) {
      if (Double.isNaN(levelSince)) {
        levelSince = now;
      } else if (now - levelSince >= LEVEL_HOLD_S) {
        onBump = false;
        levelSince = Double.NaN;
      }
    } else if (onBump) {
      levelSince = Double.NaN;
    }
    return onBump;
  }

  public boolean onBump() {
    return onBump;
  }

  /** The tilt from level, degrees. */
  public double tiltDeg() {
    return tiltDeg;
  }

  /** The speed multiplier's factor for a drivetrain whose top speed is {@code maxSpeedMps}. */
  public double speedFactor(double maxSpeedMps) {
    return onBump && maxSpeedMps > 0 ? Math.min(1.0, CAP_MPS / maxSpeedMps) : 1.0;
  }
}
