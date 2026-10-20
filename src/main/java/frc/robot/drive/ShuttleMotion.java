package frc.robot.drive;

/** Fresh wheel translation plus independently fresh gyro rotation for a stationary manual lob. */
public record ShuttleMotion(double speedMps, double turnRateRadps) {
  public static ShuttleMotion observe(boolean odometryValid, double ageSeconds,
      double vx, double vy, double gyroRateRadps) {
    double speed = Math.hypot(vx, vy);
    boolean valid = odometryValid && Double.isFinite(ageSeconds) && ageSeconds >= 0 && ageSeconds <= .10
        && Double.isFinite(speed) && Double.isFinite(gyroRateRadps);
    return valid ? new ShuttleMotion(speed, gyroRateRadps)
        : new ShuttleMotion(Double.NaN, Double.NaN);
  }
}
