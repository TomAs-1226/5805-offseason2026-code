package frc.robot.localization;

/**
 * 581's {@code Imu.accelerationLowEnoughToShoot()} ({@code comp-bot/.../imu/Imu.java}): the robot
 * is steady enough to shoot while its measured acceleration in the floor's plane, averaged over the
 * last ten loops, is under 0.35 g. A shot fired while the robot is hit, or brakes hard, leaves the
 * shooter with a velocity the aim did not plan for.
 *
 * <p>581 averages the Pigeon's X and Y accelerations separately (a ten-sample moving average each)
 * and compares their magnitude with the threshold; so does this. Pure: Numbers feeds it the Pigeon.
 */
public final class ShotSteadiness {

  /** 581's MaxAccelerationThresholdShooting, 0.35 g, in m/s². */
  public static final double DEFAULT_THRESHOLD_MPS2 = 0.35 * 9.80665;

  static final int WINDOW = 10;

  private final double[] xs = new double[WINDOW];
  private final double[] ys = new double[WINDOW];
  private int count;
  private int next;
  private double magnitude;

  /**
   * One loop's reading.
   *
   * @param ax acceleration along the robot's x, m/s²; NaN when the Pigeon has not reported
   * @param ay acceleration along the robot's y, m/s²
   */
  public void add(double ax, double ay) {
    if (!Double.isFinite(ax) || !Double.isFinite(ay)) {
      return;
    }
    xs[next] = ax;
    ys[next] = ay;
    next = (next + 1) % WINDOW;
    count = Math.min(count + 1, WINDOW);
    double sx = 0;
    double sy = 0;
    for (int i = 0; i < count; i++) {
      sx += xs[i];
      sy += ys[i];
    }
    magnitude = Math.hypot(sx / count, sy / count);
  }

  /** The averaged acceleration, m/s². */
  public double magnitude() {
    return magnitude;
  }

  /**
   * Steady enough to shoot. With no reading yet this answers true, as the port's stub did: a Pigeon
   * that has not reported must not stop every shot.
   */
  public boolean steady(double thresholdMps2) {
    return count == 0 || magnitude < thresholdMps2;
  }
}
