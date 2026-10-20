package frc.robot.aiming;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

/** Bounded sample-age compensation, independent of localization trust and the controller clock. */
public record AimMotionSample(double x, double y, double headingRad,
    double robotVx, double robotVy, boolean valid) {
  public static AimMotionSample project(Pose2d pose, Translation2d fieldVelocity,
      double gyroRate, double ageSeconds, double maxAgeSeconds, boolean trusted) {
    if (!trusted || pose == null || fieldVelocity == null
        || !Double.isFinite(pose.getX()) || !Double.isFinite(pose.getY())
        || !Double.isFinite(pose.getRotation().getRadians())
        || !Double.isFinite(fieldVelocity.getX()) || !Double.isFinite(fieldVelocity.getY())
        || !Double.isFinite(gyroRate) || !Double.isFinite(ageSeconds) || ageSeconds < 0
        || !Double.isFinite(maxAgeSeconds) || maxAgeSeconds < 0 || ageSeconds > maxAgeSeconds) {
      return new AimMotionSample(Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, false);
    }
    double heading = pose.getRotation().getRadians() + gyroRate * ageSeconds;
    double c = Math.cos(heading), s = Math.sin(heading);
    double vx = fieldVelocity.getX(), vy = fieldVelocity.getY();
    return new AimMotionSample(pose.getX() + vx * ageSeconds, pose.getY() + vy * ageSeconds,
        heading, vx * c + vy * s, -vx * s + vy * c, true);
  }
}
