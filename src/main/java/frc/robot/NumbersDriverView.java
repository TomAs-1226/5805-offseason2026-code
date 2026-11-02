package frc.robot;

import frc.robot.field.RebuiltField;
import java.util.Optional;
import org.wpilib.math.geometry.Translation2d;

/** Read-only, atomic dashboard evidence. This never participates in driving or shot permissions. */
public final class NumbersDriverView {
  public static final String LOG_KEY = "Numbers/DriverView/State";
  private static final double PERIOD_S = .10;
  private static final double MAX_POSE_AGE_S = .10;
  private static final double MAX_COMMAND_AGE_S = .10;
  private double lastPublish = Double.NaN;
  private long sequence;

  /** Positions and driver requests use WPILib's fixed blue-origin field frame. */
  public record Input(double now, double poseTime, double x, double y, double headingRad,
      boolean poseTrusted, String alliance, boolean enabled, boolean teleop,
      double commandTime, double fieldVx, double fieldVy, double omega) {}

  /** Unknown motion is explicitly distinguished from a measured/commanded stop. */
  public record State(long sequence, double robotRelativeVxMps, double robotRelativeVyMps,
      double robotRelativeOmegaRadps, boolean commandFresh, boolean enabled, boolean teleop,
      String zone, boolean poseTrusted, double poseAgeSec, String alliance) {
    public String json() {
      // Strings are closed enums below, and every numeric output is finite.
      return "{\"schemaVersion\":1,\"sequence\":" + sequence
          + ",\"robotRelativeVxMps\":" + robotRelativeVxMps
          + ",\"robotRelativeVyMps\":" + robotRelativeVyMps
          + ",\"robotRelativeOmegaRadps\":" + robotRelativeOmegaRadps
          + ",\"commandFresh\":" + commandFresh
          + ",\"enabled\":" + enabled + ",\"teleop\":" + teleop
          + ",\"zone\":\"" + zone + "\",\"poseTrusted\":" + poseTrusted
          + ",\"poseAgeSec\":" + poseAgeSec + ",\"alliance\":\"" + alliance + "\"}";
    }
  }

  /** New state at 10 Hz, with clock rollback allowing immediate publication after a restart. */
  public Optional<State> update(Input input) {
    if (!Double.isFinite(input.now())) return Optional.empty();
    if (Double.isFinite(lastPublish) && input.now() >= lastPublish
        && input.now() - lastPublish < PERIOD_S - 1e-9) return Optional.empty();
    lastPublish = input.now();
    String alliance = "red".equals(input.alliance()) ? "red"
        : "blue".equals(input.alliance()) ? "blue" : "unknown";
    double age = input.now() - input.poseTime();
    boolean poseFresh = Double.isFinite(age) && age >= 0 && age <= MAX_POSE_AGE_S;
    boolean positionValid = Double.isFinite(input.x()) && Double.isFinite(input.y())
        && input.x() >= 0 && input.x() <= RebuiltField.FIELD_LENGTH_X
        && input.y() >= 0 && input.y() <= RebuiltField.FIELD_WIDTH_Y;
    boolean trusted = input.poseTrusted() && poseFresh && positionValid
        && Double.isFinite(input.headingRad()) && !alliance.equals("unknown");
    String zone = "unknown";
    if (trusted) {
      var position = new Translation2d(input.x(), input.y());
      boolean red = alliance.equals("red");
      // The trench/bump/hub lines delimit the physical alliance zones, as they do for scoring.
      zone = RebuiltField.pastObstacleTowardAllianceZone(position, red) ? "home"
          : RebuiltField.pastObstacleTowardAllianceZone(position, !red) ? "opponent" : "neutral";
    }
    double commandAge = input.now() - input.commandTime();
    boolean commandFresh = input.enabled() && input.teleop()
        && Double.isFinite(commandAge) && commandAge >= 0 && commandAge <= MAX_COMMAND_AGE_S
        && Double.isFinite(input.headingRad()) && Double.isFinite(input.fieldVx())
        && Double.isFinite(input.fieldVy()) && Double.isFinite(input.omega());
    double vx = 0, vy = 0, omega = 0;
    if (commandFresh) {
      double cos = Math.cos(input.headingRad()), sin = Math.sin(input.headingRad());
      vx = input.fieldVx() * cos + input.fieldVy() * sin;
      vy = -input.fieldVx() * sin + input.fieldVy() * cos;
      omega = input.omega();
      if (!Double.isFinite(vx) || !Double.isFinite(vy)) {
        commandFresh = false;
        vx = vy = omega = 0;
      }
    }
    return Optional.of(new State(++sequence, vx, vy, omega, commandFresh,
        input.enabled(), input.teleop(), zone, trusted,
        Double.isFinite(age) && age >= 0 ? Math.min(age, 999) : 999, alliance));
  }
}
