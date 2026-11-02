package frc.robot.drive;

import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import org.wpilib.driverstation.RobotState;

/** Native wheel velocity tracking for authored auto travel; inputs remain Blue-field absolute. */
public final class AutoTravelDrive {
  private final FieldAbsoluteDrive request = new FieldAbsoluteDrive(RobotState::isAutonomous);

  /** Reuses the existing native request without writing gains or current limits in the robot loop. */
  public void apply(SwerveDrivetrain<?, ?, ?> drivetrain, double vx, double vy, double omega) {
    request.apply(drivetrain, vx, vy, omega);
  }
}
