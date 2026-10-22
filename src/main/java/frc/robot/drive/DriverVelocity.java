package frc.robot.drive;

import frc.lib.catalyst.autonomy.VelocityLimiter;
import frc.lib.catalyst.util.DriverProfile;

/** Driver translation shaping and shot-speed limiting, including the retained command. */
public final class DriverVelocity {
  private DriverVelocity() {}

  /** One explicit ceiling without importing an aim's separate mode limits into raw shadow driving. */
  public static double[] cap(double vx,double vy,double cap) {
    double speed=Math.hypot(vx,vy);
    if(Double.isFinite(cap) && cap>=0 && speed>cap) {
      double scale=cap/speed;
      return new double[]{vx*scale,vy*scale};
    }
    return new double[]{vx,vy};
  }

  /** Shape magnitude once for every profile; a circular deadband never flattens diagonal inputs. */
  public static double[] shapeTranslation(DriverProfile profile, DriverPreset preset,
      double forward, double left) {
    if (!Double.isFinite(forward) || !Double.isFinite(left)) return new double[] {0, 0};
    double radius = Math.hypot(forward, left);
    if (!Double.isFinite(radius) || radius == 0) return new double[] {0, 0};
    double magnitude = profile.apply(Math.min(radius, 1.0));
    return new double[] {forward / radius * magnitude, left / radius * magnitude};
  }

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
