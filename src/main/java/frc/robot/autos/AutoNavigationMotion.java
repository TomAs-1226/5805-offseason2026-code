package frc.robot.autos;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;

/**
 * Conventional Phoenix wheel/gyro odometry for auto paths only. This is not independent ground
 * motion evidence: common wheelspin or beaching can drift the pose. IMU diagnostics and the
 * separate camera/motion requirements for shooting do not grant or revoke this navigation mode.
 */
public final class AutoNavigationMotion {
  public record Frame(Pose2d pose, double timestamp, boolean odometryValid,
      double vx, double vy, double omega) {}

  private final Supplier<Frame> frames;
  private final DoubleSupplier clock;
  private Frame captured;

  public AutoNavigationMotion(Supplier<Frame> frames, DoubleSupplier clock) {
    this.frames = frames;
    this.clock = clock;
  }

  /** AutoRoutines reads the pose first, then validates this same copied frame. */
  public Pose2d pose() {
    captured = frames.get();
    return captured == null || captured.pose() == null ? Pose2d.ZERO : captured.pose();
  }

  public boolean usable() {
    if (captured == null || !captured.odometryValid() || captured.pose() == null) return false;
    double age = clock.getAsDouble() - captured.timestamp();
    return Double.isFinite(age) && age >= 0 && age <= .035
        && Double.isFinite(captured.pose().getX()) && Double.isFinite(captured.pose().getY())
        && Double.isFinite(captured.pose().getRotation().getRadians())
        && Double.isFinite(captured.vx()) && Double.isFinite(captured.vy())
        && Double.isFinite(captured.omega());
  }
}
