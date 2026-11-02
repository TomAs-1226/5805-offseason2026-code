package frc.robot.drive;

import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import java.util.function.BooleanSupplier;

/** Numbers' live teleop velocity mode; all inputs are already in the Blue field frame. */
public final class FieldAbsoluteDrive {
  public record RequestSnapshot(double timestampSeconds, double fieldVxMps, double fieldVyMps,
      double omegaRadps) {}
  private volatile RequestSnapshot lastRequest;
  private final BooleanSupplier closedLoopVelocity;
  private final SwerveRequest.FieldCentric field = new SwerveRequest.FieldCentric()
      .withForwardPerspective(SwerveRequest.ForwardPerspectiveValue.BlueAlliance);

  public FieldAbsoluteDrive(BooleanSupplier closedLoopVelocity) {
    this.closedLoopVelocity = closedLoopVelocity;
  }

  /** A reused native request; changing mode never writes motor configuration or waits on CAN. */
  SwerveRequest.FieldCentric request(double vx, double vy, double omega) {
    if (!(Double.isFinite(vx) && Double.isFinite(vy) && Double.isFinite(omega))) {
      vx = vy = omega = 0;
    }
    return field.withDriveRequestType(closedLoopVelocity.getAsBoolean()
            ? DriveRequestType.Velocity : DriveRequestType.OpenLoopVoltage)
        .withVelocityX(vx).withVelocityY(vy).withRotationalRate(omega);
  }

  /** An interrupted or backwards clock cannot renew a retained driver decision. */
  public static boolean freshDecision(double now, double decisionTime, double maxAgeSeconds) {
    double age = now - decisionTime;
    return Double.isFinite(age) && Double.isFinite(maxAgeSeconds)
        && age >= 0 && age <= maxAgeSeconds;
  }

  public void apply(SwerveDrivetrain<?, ?, ?> drivetrain, double vx, double vy, double omega) {
    var next = request(vx, vy, omega);
    drivetrain.setControl(next);
    lastRequest = new RequestSnapshot(org.wpilib.system.Timer.getTimestamp(), next.VelocityX,
        next.VelocityY, next.RotationalRate);
  }

  public RequestSnapshot lastRequest() { return lastRequest; }
}
