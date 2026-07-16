package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.robot.generated.TunerConstants;
import frc.robot.sim.MapleSimSwerve;

/** Wires the hardware, the subsystems, and the driver bindings together. */
public class RobotContainer {
  /** Joystick deadband. 581 uses 0.07 on their comp bot. */
  private static final double DRIVE_DEADBAND = 0.07;

  private final CommandXboxController driver =
      new CommandXboxController(Constants.Controllers.DRIVER);

  public final SwerveSubsystem drive;

  /** Physics simulation. Null on a real robot. */
  public final MapleSimSwerve simSwerve;

  public RobotContainer() {
    // PathPlannerConfig is null: no autos yet, and Catalyst's configurePathPlanner() only
    // reports a missing GUI settings file via DriverStation.reportError rather than
    // throwing, so passing a config before the PathPlanner deploy files exist would fail
    // silently rather than loudly.
    var drivetrain = TunerConstants.createDrivetrain();
    drive =
        new SwerveSubsystem(
            drivetrain, TunerConstants.kSpeedAt12Volts.in(MetersPerSecond), null);

    simSwerve = RobotBase.isSimulation() ? new MapleSimSwerve(drive, drivetrain) : null;

    // 581 runs their heading snap at kP 7.5; Catalyst defaults to 5.0. This single PID
    // instance backs every heading-holding drive mode, not just advancedDrive.
    drive.setHeadingPIDGains(7.5, 0.0, 0.0);

    configureBindings();
  }

  private void configureBindings() {
    // advancedDrive is the only drive command that honours skew correction, slew limiting,
    // and snap-to-angle. Suppliers are -1..1 joystick units; Catalyst scales to m/s itself.
    //
    // WPILib joystick axes are inverted relative to the field frame: pushing the stick
    // forward gives -Y, and +X on the field is away from the driver station.
    drive.setDefaultCommand(
        drive.advancedDrive(
            () -> -driver.getLeftY(), () -> -driver.getLeftX(), () -> -driver.getRightX(), DRIVE_DEADBAND));

    // Reset field-centric heading. Runs while disabled, requires nothing.
    driver.start().onTrue(drive.resetHeading());

    // Catalyst's xBrake() is runOnce, so it ends after a single loop and the default drive
    // command immediately resumes and un-brakes. Hold the requirement explicitly instead.
    driver.x().whileTrue(drive.run(drive::setBrake));
  }

  public Command getAutonomousCommand() {
    return null;
  }
}
