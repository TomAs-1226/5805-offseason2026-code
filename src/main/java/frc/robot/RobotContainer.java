package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;

import com.ctre.phoenix6.hardware.CANrange;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.robot.conveyor.Conveyor;
import frc.robot.deploy.Deploy;
import frc.robot.feeder.Feeder;
import frc.robot.generated.TunerConstants;
import frc.robot.hood.Hood;
import frc.robot.hub.HubActivity;
import frc.robot.intake.Intake;
import frc.robot.managers.HopperManager;
import frc.robot.managers.RobotManager;
import frc.robot.shooter.Shooter;
import frc.robot.sim.MapleSimSwerve;

/** Wires the hardware, the subsystems, the managers, and the driver bindings together. */
public class RobotContainer {
  /** Joystick deadband. 581 uses 0.07 on their comp bot. */
  private static final double DRIVE_DEADBAND = 0.07;

  /**
   * Hopper CANrange "full" threshold. 581 reads the hopper capacity off a CANrange at CAN 27; the
   * exact distance threshold is tuned on the real hopper. TODO(5805): tune on hardware; until then
   * this is a placeholder that reads "full" under 90 mm.
   */
  private static final double HOPPER_FULL_DISTANCE_METERS = 0.090;

  private final CommandXboxController driver =
      new CommandXboxController(Constants.Controllers.DRIVER);
  private final CommandXboxController operator =
      new CommandXboxController(Constants.Controllers.OPERATOR);

  public final SwerveSubsystem drive;

  /** Physics simulation. Null on a real robot. */
  public final MapleSimSwerve simSwerve;

  public final Intake intake = new Intake();
  public final Conveyor conveyor = new Conveyor();
  public final Feeder feeder = new Feeder();
  public final Hood hood = new Hood();
  public final Shooter shooter = new Shooter();
  public final Deploy deploy = new Deploy();
  public final HubActivity hubActivity = new HubActivity();

  // Sensors stay here so the managers depend on BooleanSuppliers, not devices.
  private final CANrange hopperCanRange = new CANrange(Constants.HOPPER_CANRANGE);
  private final DigitalInput towerSensor = new DigitalInput(Constants.Dio.TOWER_SENSOR);

  public final HopperManager hopperManager;
  public final RobotManager robotManager;

  public RobotContainer() {
    var drivetrain = TunerConstants.createDrivetrain();
    drive =
        new SwerveSubsystem(
            drivetrain, TunerConstants.kSpeedAt12Volts.in(MetersPerSecond), null);
    drive.setHeadingPIDGains(7.5, 0.0, 0.0);

    simSwerve = RobotBase.isSimulation() ? new MapleSimSwerve(drive, drivetrain) : null;

    hopperManager =
        new HopperManager(
            deploy,
            intake,
            conveyor,
            feeder,
            () ->
                DSOptions.useCanRange()
                    && hopperCanRange.getDistance().getValueAsDouble() < HOPPER_FULL_DISTANCE_METERS,
            // 581's tower sensor reads FALSE when fuel is present (DIO pull-up); de-polarised here
            // so the managers speak in "fuel present" terms, gated by the DS toggle.
            () -> DSOptions.useTowerSensor() && !towerSensor.get());
    robotManager = new RobotManager(hopperManager, hood, shooter, hubActivity);

    configureBindings();
  }

  /** Called from Robot.robotPeriodic() — the imperative, 581-style main loop. */
  public void periodicManagers() {
    hubActivity.periodic();
    deploy.periodic();
    hopperManager.periodic();
    robotManager.periodic();
  }

  /** Arms both homing sequences. Call once when the robot is first enabled. */
  public void armHoming() {
    robotManager.homeShooterHoodRequest();
    hopperManager.homeDeployRequest();
  }

  private void configureBindings() {
    // Drive (advancedDrive is the only Catalyst drive command honouring skew/slew/snap).
    drive.setDefaultCommand(
        drive.advancedDrive(
            () -> -driver.getLeftY(), () -> -driver.getLeftX(), () -> -driver.getRightX(), DRIVE_DEADBAND));
    driver.start().onTrue(drive.resetHeading());
    driver.x().whileTrue(drive.run(drive::setBrake));

    // Game actions — these call manager REQUEST methods (edge/level), never subsystems directly.
    // 5805 bindings, not 581's (they run two-driver with different controllers).
    driver
        .rightTrigger(0.3)
        .onTrue(runOnceIgnoringDisable(() -> hopperManager.setDriverWantsIntake(true)))
        .onFalse(runOnceIgnoringDisable(() -> hopperManager.setDriverWantsIntake(false)));
    driver
        .leftBumper()
        .onTrue(runOnceIgnoringDisable(() -> hopperManager.setDriverWantsEject(true)))
        .onFalse(runOnceIgnoringDisable(() -> hopperManager.setDriverWantsEject(false)));

    driver.leftTrigger(0.3).onTrue(runOnceIgnoringDisable(robotManager::prepareScoreRequest));
    driver.a().onTrue(runOnceIgnoringDisable(robotManager::forceShootRequest));
    driver.b().onTrue(runOnceIgnoringDisable(robotManager::idleRequest));

    operator.y().onTrue(runOnceIgnoringDisable(robotManager::unjamRequest));
    operator.x().onTrue(runOnceIgnoringDisable(this::armHoming));
  }

  private static Command runOnceIgnoringDisable(Runnable action) {
    return edu.wpi.first.wpilibj2.command.Commands.runOnce(action).ignoringDisable(true);
  }

  public Command getAutonomousCommand() {
    return null;
  }

  /** DS toggles read through small named helpers so the lambda wiring above stays readable. */
  private static final class DSOptions {
    static boolean useCanRange() {
      return frc.robot.config.DSOptions.USE_CANRANGE.get();
    }

    static boolean useTowerSensor() {
      return frc.robot.config.DSOptions.USE_TOWER_SENSOR.get();
    }
  }
}
