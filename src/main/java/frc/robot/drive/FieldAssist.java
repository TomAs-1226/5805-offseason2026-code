package frc.robot.drive;

import frc.robot.field.RebuiltField;
import org.wpilib.math.geometry.Translation2d;

/**
 * Two teleop drive assists near the field's obstacles, rebuilt from 581's {@code
 * shared/.../swerve/SwerveAssist.java} (their geometry and numbers, not their code):
 *
 * <ul>
 *   <li><b>Bump</b> - driving at a bump, the heading snaps square to it (to the nearest 90 degrees)
 *       and the driver keeps all of the translation. 581's comp bot does exactly this in teleop
 *       ({@code Swerve} MANUAL with {@code ableToBumpAssist}); it does not slow down - its autos cross
 *       at 4 m/s on purpose. A robot square to the bump climbs it on both wheels of a side at once.
 *   <li><b>Trench</b> - driving at a trench, the direction of travel is bent toward the trench's
 *       centre line, more the faster the robot goes (at most three quarters of the way), so it enters
 *       centred; the driver keeps the speed and the turn. This is 581's {@code getTrenchAssistSpeeds},
 *       which their comp bot has but never calls; its only live trench logic is the hood-down /
 *       no-shot interlock Numbers already has.
 * </ul>
 *
 * <p>Both engage only when the robot is moving at the obstacle: faster than 581's threshold, and
 * travelling within 581's angle of one of the obstacle's two aim points. Once engaged an assist stays
 * until the robot is well clear of those thresholds ({@link #STAY_SPEED_FRACTION}, {@link
 * #STAY_EXTRA_ANGLE_RAD}): 581's are hard edges, and a stick held at the edge switched the assist
 * on and off every loop. Everything is on the field
 * in the Blue Alliance's frame, metres and radians. Pure, so it is unit-tested.
 */
public final class FieldAssist {
  private FieldAssist() {}

  public enum Mode {
    NONE,
    TRENCH,
    BUMP
  }

  /** 581: TRENCH_ASSIST_VELOCITY_THRESHOLD and its angle tolerance. */
  static final double TRENCH_MIN_SPEED_MPS = 0.75;

  static final double TRENCH_ANGLE_TOLERANCE_RAD = Math.toRadians(30.0);

  /** 581: BUMP_ASSIST_VELOCITY_THRESHOLD and its angle tolerance. */
  static final double BUMP_MIN_SPEED_MPS = 0.5;

  static final double BUMP_ANGLE_TOLERANCE_RAD = Math.toRadians(22.5);

  /** 581: SWERVE_ASSIST_PID_CONTROLLER's kP, on the distance to the trench's centre line. */
  static final double TRENCH_CENTERING_KP = 10.0;

  /** 581: the speed at which the bend reaches its limit, and the limit. */
  static final double TRENCH_FULL_BEND_SPEED_MPS = 4.75;

  static final double TRENCH_MAX_BEND = 0.75;

  /** An engaged assist stays down to this fraction of its engaging speed. */
  static final double STAY_SPEED_FRACTION = 0.6;

  /** An engaged assist stays out to this much more than its engaging angle. */
  static final double STAY_EXTRA_ANGLE_RAD = Math.toRadians(10.0);

  /** 581: BUMP_SNAP_ROUND_ANGLE. */
  static final double BUMP_SNAP_RAD = Math.PI / 2.0;

  /**
   * Which assist applies this loop, if either is switched on.
   *
   * @param vx the requested velocity on the field, m/s
   */
  public static Mode choose(double x, double y, double vx, double vy, boolean trenchOn, boolean bumpOn) {
    return choose(x, y, vx, vy, trenchOn, bumpOn, Mode.NONE);
  }

  /**
   * As above, knowing which assist steered last loop: that one stays engaged until the robot is well
   * clear of its thresholds.
   */
  public static Mode choose(double x, double y, double vx, double vy, boolean trenchOn, boolean bumpOn,
      Mode current) {
    if (trenchOn && ableToTrenchAssist(x, y, vx, vy, current == Mode.TRENCH)) {
      return Mode.TRENCH;
    }
    if (bumpOn && ableToBumpAssist(x, y, vx, vy, current == Mode.BUMP)) {
      return Mode.BUMP;
    }
    return Mode.NONE;
  }

  /** 581: SwerveAssist.ableToTrenchAssist. */
  static boolean ableToTrenchAssist(double x, double y, double vx, double vy, boolean engaged) {
    Translation2d robot = new Translation2d(x, y);
    return RebuiltField.inTrenchAssistZone(robot)
        && movingAt(robot, vx, vy, TRENCH_MIN_SPEED_MPS * (engaged ? STAY_SPEED_FRACTION : 1.0),
            TRENCH_ANGLE_TOLERANCE_RAD + (engaged ? STAY_EXTRA_ANGLE_RAD : 0.0),
            RebuiltField.closestAllianceZoneTrenchMidpoint(robot),
            RebuiltField.closestNeutralZoneTrenchMidpoint(robot));
  }

  /** 581: SwerveAssist.ableToBumpAssist. */
  static boolean ableToBumpAssist(double x, double y, double vx, double vy, boolean engaged) {
    Translation2d robot = new Translation2d(x, y);
    return RebuiltField.inBumpAssistZone(robot)
        && movingAt(robot, vx, vy, BUMP_MIN_SPEED_MPS * (engaged ? STAY_SPEED_FRACTION : 1.0),
            BUMP_ANGLE_TOLERANCE_RAD + (engaged ? STAY_EXTRA_ANGLE_RAD : 0.0),
            RebuiltField.closestHubSideBumpPoint(robot),
            RebuiltField.closestTrenchSideBumpPoint(robot));
  }

  /** 581: SwerveAssist.ableToSwerveAssist - fast enough, and travelling toward either point. */
  static boolean movingAt(Translation2d robot, double vx, double vy, double minSpeed, double tolerance,
      Translation2d first, Translation2d second) {
    if (Math.hypot(vx, vy) <= minSpeed) {
      return false;
    }
    double travel = Math.atan2(vy, vx);
    return within(travel, angleTo(robot, first), tolerance) || within(travel, angleTo(robot, second), tolerance);
  }

  /**
   * 581: SwerveAssist.getTrenchAssistSpeeds - the requested velocity bent toward the nearest trench's centre
   * line. The speed is kept; only the direction changes.
   *
   * @return {vx, vy}, m/s
   */
  public static double[] trenchVelocity(double x, double y, double vx, double vy) {
    double speed = Math.hypot(vx, vy);
    if (speed <= 1e-5) {
      return new double[] {vx, vy};
    }
    Translation2d robot = new Translation2d(x, y);
    double lineY = RebuiltField.closestAllianceZoneTrenchMidpoint(robot).getY();
    double wantedVy = TRENCH_CENTERING_KP * (lineY - y);
    double from = Math.atan2(vy, vx);
    double to = Math.atan2(wantedVy, vx);
    double bend = Math.min(speed / TRENCH_FULL_BEND_SPEED_MPS, TRENCH_MAX_BEND);
    double direction = from + wrap(to - from) * bend;
    return new double[] {speed * Math.cos(direction), speed * Math.sin(direction)};
  }

  /** 581: getRoundedSnapAngle(heading, BUMP_SNAP_ROUND_ANGLE) - the nearest multiple of 90 degrees. */
  public static double bumpHeading(double headingRad) {
    return Math.round(headingRad / BUMP_SNAP_RAD) * BUMP_SNAP_RAD;
  }

  private static double angleTo(Translation2d from, Translation2d to) {
    return Math.atan2(to.getY() - from.getY(), to.getX() - from.getX());
  }

  private static boolean within(double a, double b, double tolerance) {
    return Math.abs(wrap(a - b)) <= tolerance;
  }

  static double wrap(double radians) {
    return Math.atan2(Math.sin(radians), Math.cos(radians));
  }
}
