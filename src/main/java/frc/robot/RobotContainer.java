package frc.robot;

import com.ctre.phoenix6.hardware.CANrange;
import frc.lib.catalyst.hardware.CANRegistry;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.util.AlertManager;
import java.util.List;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.framework.RobotBase;
import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandNiDsXboxController;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.robot.conveyor.Conveyor;
import frc.robot.deploy.Deploy;
import frc.robot.feeder.Feeder;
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

  // Sensors stay here so the managers depend on BooleanSuppliers, not devices. Both are in the
  // wiring plan (Constants): the CANrange on the mechanism bus with everything else it serves, the
  // tower sensor on a Systemcore SmartIO port - 581's DIO 9 does not exist on Systemcore.
  private final CANrange hopperCanRange = newHopperCanRange();
  private final DigitalInput towerSensor = new DigitalInput(Constants.SmartIo.TOWER_SENSOR);

  public final HopperManager hopperManager;
  public final RobotManager robotManager;

  public RobotContainer() {
    var drivetrain = NumbersDrivetrain.createDrivetrain();
    drive = NumbersDrivetrain.createSubsystem(drivetrain);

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
    publishPlaceholders();
  }

  /** The hopper CANrange, claimed in the CAN plan before it exists: Phoenix builds it, not Catalyst. */
  private static CANrange newHopperCanRange() {
    CANRegistry.register("HopperCANrange", Constants.Mechanisms.HOPPER_CANRANGE,
        Constants.MECHANISM_BUS, "CANrange");
    return new CANrange(Constants.Mechanisms.HOPPER_CANRANGE,
        Constants.phoenixBus(Constants.MECHANISM_BUS));
  }

  /**
   * Every constant still holding a placeholder, under /Catalyst/Numbers/Placeholders, and a warning
   * while any remain. Stable text on purpose: AlertManager clears by exact message, so the count
   * lives on its own key.
   */
  static void publishPlaceholders() {
    List<String> names = Constants.placeholders();
    CatalystLog.log("Numbers/Placeholders", names.toArray(new String[0]));
    CatalystLog.log("Numbers/PlaceholderCount", (long) names.size());
    String alert = "Constants still hold placeholder values - see /Catalyst/Numbers/Placeholders";
    if (names.isEmpty()) {
      AlertManager.getInstance().clearWarning("Numbers", alert);
    } else {
      AlertManager.getInstance().warning("Numbers", alert);
    }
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
