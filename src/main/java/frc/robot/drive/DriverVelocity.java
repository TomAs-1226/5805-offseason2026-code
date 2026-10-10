package frc.robot.drive;

import frc.lib.catalyst.autonomy.VelocityLimiter;

/** Apply a shooting speed cap before acceleration limiting, including its retained command. */
public final class DriverVelocity {
  private DriverVelocity() {}

  public static double[] limit(VelocityLimiter limiter, double dt, double vx, double vy,
      double acceleration, double braking, double cap) {
    if (Double.isFinite(cap) && cap >= 0.0) {
      double[] previous = limiter.velocity();
      double previousSpeed = Math.hypot(previous[0], previous[1]);
      if (previousSpeed > cap) {
        double scale = cap / previousSpeed;
        limiter.reset(previous[0] * scale, previous[1] * scale);
      }
      double requestedSpeed = Math.hypot(vx, vy);
      if (requestedSpeed > cap) {
        double scale = cap / requestedSpeed;
        vx *= scale;
        vy *= scale;
      }
    }
    return limiter.limit(dt, vx, vy, acceleration, braking);
  }
}
