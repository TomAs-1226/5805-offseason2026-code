package frc.robot;

import com.ctre.phoenix6.CANBus;
import static org.wpilib.units.Units.MetersPerSecond;

import com.ctre.phoenix6.hardware.CANrange;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.framework.RobotBase;
import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandNiDsXboxController;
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
// import frc.robot.sim.MapleSimSwerve;   // see the note on simSwerve below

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

  private final CommandNiDsXboxController driver =
      new CommandNiDsXboxController(Constants.Controllers.DRIVER);
  private final CommandNiDsXboxController operator =
      new CommandNiDsXboxController(Constants.Controllers.OPERATOR);

  public final SwerveSubsystem drive;

  /**
   * Physics simulation. Null on a real robot, and null everywhere for now.
   *
   * <p>maple-sim has no WPILib 2027 build. Its only release is 0.4.0-beta, compiled against
   * edu.wpi.first, so it cannot load in a 2027 program at all - this is a dependency that has
   * not been ported yet, not something wrong with this code. MapleSimSwerve.java is kept in the
   * tree and excluded from compilation (see build.gradle), so restoring it is one line in each
   * of three places once maple-sim ships for 2027.
   */
  public final Object simSwerve;

  public final Intake intake = new Intake();
  public final Conveyor conveyor = new Conveyor();
  public final Feeder feeder = new Feeder();
  public final Hood hood = new Hood();
  public final Shooter shooter = new Shooter();
  public final Deploy deploy = new Deploy();
  public final HubActivity hubActivity = new HubActivity();

  // Sensors stay here so the managers depend on BooleanSuppliers, not devices.
  // Phoenix 6 alpha dropped the bare-id constructors: every device now names its bus, because
  // Systemcore has five of them rather than the roboRIO's one. This sensor is not on the CANivore,
  // so it is on can_s0 - the bus a 2026 project's unnamed devices land on.
  private final CANrange hopperCanRange =
      new CANrange(Constants.HOPPER_CANRANGE, CANBus.systemcore(0));
  private final DigitalInput towerSensor = new DigitalInput(Constants.Dio.TOWER_SENSOR);

  public final HopperManager hopperManager;
  public final RobotManager robotManager;

  public RobotContainer() {
    var drivetrain = TunerConstants.createDrivetrain();
    drive =
        new SwerveSubsystem(
            drivetrain, TunerConstants.kSpeedAt12Volts.in(MetersPerSecond), null);
    drive.setHeadingPIDGains(7.5, 0.0, 0.0);

    // simSwerve = RobotBase.isSimulation() ? new MapleSimSwerve(drive, drivetrain) : null;
    simSwerve = null;   // maple-sim is not available on 2027; see the field's javadoc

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
    // Catalyst's facade, not Commands v2's - this project is v3 throughout now. Catalyst keeps
    // the v2 factory names deliberately so call sites like this one change their import and
    // nothing else.
    return frc.lib.catalyst.command.Commands.runOnce(action).ignoringDisable(true);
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
