package frc.robot.localization;

import org.wpilib.math.geometry.Pose2d;

/** Camera-qualified aiming in either match mode; conventional path odometry grants no shot trust. */
public final class CameraShotEligibility {
  private CameraShotEligibility() {}

  public static boolean canAim(FreshVisionShot shots, boolean teleop, boolean autonomous,
      boolean useTags, boolean seeded, boolean nativeValid, Pose2d pose,
      double now, double nativeAge, double speed, double faultEpoch) {
    if (!(teleop || autonomous) || !useTags || !seeded || !nativeValid || pose == null
        || !Double.isFinite(pose.getX()) || !Double.isFinite(pose.getY())
        || !Double.isFinite(pose.getRotation().getRadians())
        || pose.getX() < 0 || pose.getX() > frc.robot.Constants.FIELD_LENGTH_M
        || pose.getY() < 0 || pose.getY() > frc.robot.Constants.FIELD_WIDTH_M) return false;
    return shots.canAim(now, nativeAge, speed, faultEpoch);
  }
}
