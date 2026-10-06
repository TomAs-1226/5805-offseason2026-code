package frc.robot;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import frc.lib.catalyst.hardware.CatalystMotor;
import frc.lib.catalyst.subsystems.vision.CameraSource;
import frc.lib.catalyst.util.HealthCheck;
import frc.lib.catalyst.util.SystemCheck;
import java.util.List;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.RobotController;

/**
 * Is Numbers fit to drive? The questions, in the order a pit crew asks them - Catalyst X1's checks,
 * with Numbers' mechanisms added.
 *
 * <p>{@link #preDrive} is the System check utility mode: every drivetrain motor and encoder, the
 * Pigeon, every mechanism motor and the hopper CANrange answering; battery up; every camera
 * publishing; no drivetrain placeholder left; Physics Core with a localisation fix; and then one
 * second of driving forward at half a metre a second with every wheel confirmed moving - which the
 * drive guard skips, and fails, while the wiring or a wheel zero is still a placeholder. It reports
 * under {@code /Catalyst/SystemCheck/} and Console draws it. It changes nothing and gates nothing.
 *
 * <p>{@link #registerHealthChecks} is continuous: drive and steer motor temperatures, warned at 80 C
 * and errored at 100 C. Catalyst's own motor wrapper registers these for the mechanisms; Phoenix owns
 * the swerve motors, so it is done here.
 */
final class NumbersChecks {
  private NumbersChecks() {}

  private static final double DRIVE_TEST_MPS = 0.5;
  private static final double MOVING_MPS = 0.3;
  private static final double MOTOR_WARN_C = 80.0;
  private static final double MOTOR_ERROR_C = 100.0;

  static SystemCheck preDrive(Numbers robot) {
    SystemCheck.Builder b = SystemCheck.builder("Numbers pre-drive");
    for (int i = 0; i < NumbersDrivetrain.MODULE_NAMES.length; i++) {
      String name = NumbersDrivetrain.MODULE_NAMES[i];
      SwerveModule<TalonFX, TalonFX, CANcoder> module = robot.drivetrain.getModule(i);
      b.check(name + " drive on bus", module.getDriveMotor()::isConnected);
      b.check(name + " steer on bus", module.getSteerMotor()::isConnected);
      b.check(name + " encoder on bus", module.getEncoder()::isConnected);
    }
    b.check("Pigeon on bus", robot.drivetrain.getPigeon2()::isConnected);
    mechanism(b, "Intake", robot.intake.getMechanism().getMotor());
    mechanism(b, "Conveyor", robot.conveyor.getMechanism().getMotor());
    mechanism(b, "Feeder", robot.feeder.getMechanism().getMotor());
    mechanism(b, "Hood", robot.hood.getMechanism().getMotor());
    mechanism(b, "Shooter", robot.shooter.getMechanism().getPrimaryMotor());
    var deploy = robot.deploy.getMechanism().getDifferentialMechanism();
    b.check("Deploy motors on bus", () -> deploy.getLeader().isConnected() && deploy.getFollower().isConnected());
    b.check("Hopper CANrange on bus", robot::hopperSensorConnected);
    // The intake does not move until its travel has been measured by hand (Setup/MeasureTravel).
    b.check("Intake travel measured", robot.deploy::isCalibrated);
    b.check("Battery above 12.0 V", () -> RobotController.getBatteryVoltage() > 12.0);
    for (CameraSource camera : robot.vision.getCameras()) {
      b.check(camera.getName() + " on NetworkTables", camera::isConnected);
    }
    b.check("No drivetrain placeholder left", () -> robot.guard(DriveGuard.Use.DRIVE).blocking().isEmpty());
    b.check("Physics Core has a localisation fix", () -> !robot.constraints.isLocalizationLost());
    b.timed("All four wheels drive forward",
        () -> {
          if (robot.guard(DriveGuard.Use.CALIBRATE).allowed()) {
            robot.drive.driveRobotCentric(DRIVE_TEST_MPS, 0, 0);
          }
        },
        1.0,
        () -> robot.guard(DriveGuard.Use.CALIBRATE).allowed()
            && allModulesFasterThan(robot.drive.getModuleVelocities(), MOVING_MPS),
        () -> robot.drive.driveRobotCentric(0, 0, 0));
    return b.build();
  }

  /** A mechanism's leader and every follower it has, as one check. */
  private static void mechanism(SystemCheck.Builder b, String name, CatalystMotor motor) {
    List<TalonFX> followers = motor.getFollowerTalonFXs();
    String what = followers.isEmpty() ? name + " motor on bus" : name + " motors on bus (" + (followers.size() + 1) + ")";
    b.check(what, () -> motor.isConnected() && followers.stream().allMatch(TalonFX::isConnected));
  }

  static boolean allModulesFasterThan(SwerveModuleVelocity[] velocities, double mps) {
    if (velocities == null || velocities.length == 0) {
      return false;
    }
    for (SwerveModuleVelocity v : velocities) {
      if (Math.abs(v.velocity) < mps) {
        return false;
      }
    }
    return true;
  }

  static void registerHealthChecks(SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drivetrain) {
    for (int i = 0; i < NumbersDrivetrain.MODULE_NAMES.length; i++) {
      String name = NumbersDrivetrain.MODULE_NAMES[i];
      SwerveModule<TalonFX, TalonFX, CANcoder> module = drivetrain.getModule(i);
      temperatureChecks(name + "Drive", module.getDriveMotor());
      temperatureChecks(name + "Steer", module.getSteerMotor());
    }
  }

  private static void temperatureChecks(String id, TalonFX motor) {
    HealthCheck.builder("Swerve", id + "Hot")
        .severity(HealthCheck.Severity.WARN)
        .description(id + " above " + (int) MOTOR_WARN_C + " C")
        .when(() -> motor.getDeviceTemp().getValueAsDouble() > MOTOR_WARN_C)
        .detail(() -> String.format("%.0f C", motor.getDeviceTemp().getValueAsDouble()))
        .debounce(2.0)
        .register();
    HealthCheck.builder("Swerve", id + "Overheating")
        .severity(HealthCheck.Severity.ERROR)
        .description(id + " above " + (int) MOTOR_ERROR_C + " C")
        .when(() -> motor.getDeviceTemp().getValueAsDouble() > MOTOR_ERROR_C)
        .detail(() -> String.format("%.0f C", motor.getDeviceTemp().getValueAsDouble()))
        .debounce(1.0)
        .register();
  }
}
