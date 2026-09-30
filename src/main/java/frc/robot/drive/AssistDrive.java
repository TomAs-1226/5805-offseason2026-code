package frc.robot.drive;

import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Sends {@link FieldAssist}'s answers to Phoenix. Like {@code aiming.AimedDrive}, both requests are
 * in the Blue Alliance's frame: FieldAssist works on the field, and the driver's sticks are turned
 * into that frame before they reach it.
 */
public final class AssistDrive {

  private final SwerveRequest.FieldCentric trench = new SwerveRequest.FieldCentric()
      .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage)
      .withForwardPerspective(SwerveRequest.ForwardPerspectiveValue.BlueAlliance);

  private final SwerveRequest.FieldCentricFacingAngle bump = new SwerveRequest.FieldCentricFacingAngle()
      .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage)
      .withForwardPerspective(SwerveRequest.ForwardPerspectiveValue.BlueAlliance)
      .withTargetDirectionPerspective(SwerveRequest.TargetDirectionPerspectiveValue.BlueAlliance);

  private double kP = Double.NaN;

  public AssistDrive() {
    // Headings wrap: 179 degrees and -179 are two apart, not 358.
    bump.HeadingController.enableContinuousInput(-Math.PI, Math.PI);
  }

  /** The trench: FieldAssist's bent velocity, and the driver's own turn. */
  public void trench(SwerveDrivetrain<?, ?, ?> drivetrain, double vx, double vy, double omegaRadps) {
    drivetrain.setControl(trench.withVelocityX(vx).withVelocityY(vy).withRotationalRate(omegaRadps));
  }

  /**
   * The bump: the driver's velocity, the heading held square to the bump.
   *
   * @param kP the heading gain (the aim's, Aim/Kp)
   * @param maxRateRadps the fastest the heading may turn (the aim's, Aim/MaxRateRadps)
   */
  public void bump(SwerveDrivetrain<?, ?, ?> drivetrain, double vx, double vy, double headingRad, double kP,
      double maxRateRadps) {
    if (kP != this.kP) {
      this.kP = kP;
      bump.HeadingController.setP(kP);
    }
    drivetrain.setControl(bump.withVelocityX(vx).withVelocityY(vy)
        .withTargetDirection(Rotation2d.fromRadians(headingRad))
        .withMaxAbsRotationalRate(maxRateRadps));
  }
}
