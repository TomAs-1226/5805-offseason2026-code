package frc.robot;

import org.wpilib.driverstation.DriverStation;
import org.wpilib.framework.RobotBase;
import org.wpilib.framework.TimedRobot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.logging.WpilogSink;
import frc.lib.catalyst.util.AlertManager;
import frc.lib.catalyst.util.TunableNumber;
import frc.robot.generated.TunerConstants;
import org.wpilib.driverstation.DriverStationErrors;

public class Robot extends TimedRobot {
  /**
   * True when we are on a real robot and {@link TunerConstants} still holds 581's numbers.
   *
   * <p>Deploying 581's CANcoder offsets means every module has the wrong idea of where
   * straight-ahead is, so the robot drives somewhere unintended the moment it is enabled. Rather
   * than let that happen, {@link #robotPeriodic()} keeps the drivetrain from moving and says why.
   *
   * <p>This cannot literally block the Driver Station from enabling — nothing in robot code can.
   * What it does is refuse to move the wheels, which is the part that would hurt someone.
   */
  private static final boolean UNSAFE_TO_DRIVE = RobotBase.isReal() && TunerConstants.IS_PLACEHOLDER;

  private static final String GUARD_MESSAGE =
      "TunerConstants is still Team 581's practice-bot data (IS_PLACEHOLDER = true). "
          + "Their CANcoder offsets do not describe our modules, so the robot would drive in "
          + "unintended directions. Re-run Phoenix Tuner X on 5805's chassis, replace "
          + "TunerConstants.java, and set IS_PLACEHOLDER = false. Drivetrain is held still until "
          + "then.";

  private final RobotContainer robotContainer;
  private Command autonomousCommand;

  public Robot() {
    // WpilogSink() mirrors to NetworkTables internally (it delegates to this(true)), so it must NOT
    // be wrapped in a CompoundSink alongside a NetworkTablesSink — that double-publishes every key.
    CatalystLog.setSink(new WpilogSink());

    // Tuning stays off until a mechanism is deliberately being tuned. Catalyst publishes tunables
    // under a hardcoded "Catalyst/Tuning" table and reads them live on a real robot — unlike 581,
    // whose tunables are simulation-only by construction.
    TunableNumber.disableTuning();

    robotContainer = new RobotContainer();

    if (UNSAFE_TO_DRIVE) {
      DriverStationErrors.reportError(GUARD_MESSAGE, false);
      AlertManager.getInstance().error("Drivetrain", GUARD_MESSAGE);
    }
  }

  @Override
  public void robotPeriodic() {
    // Catalyst mechanisms extend SubsystemBase and expose Command factories, so the scheduler must
    // run even though this port is not command-based overall.
    Scheduler.getDefault().run();

    // The imperative main loop, 581-style: managers read sensors and set mechanism outputs every
    // tick. Runs after the scheduler so manager decisions land last within a loop.
    robotContainer.periodicManagers();

    if (UNSAFE_TO_DRIVE) {
      // Runs after the scheduler, so it overrides whatever the drive command just requested.
      robotContainer.drive.setBrake();
    }
  }

  private boolean hasArmedHoming = false;

  /**
   * Arms the hood and deploy homing sequences the first time the robot is enabled. Both mechanisms
   * refuse position requests until homed (no absolute encoders — they find zero on a hard stop by
   * current spike), so this must happen before anything asks them to move.
   */
  private void armHomingOnFirstEnable() {
    if (!hasArmedHoming) {
      hasArmedHoming = true;
      robotContainer.armHoming();
    }
  }

  @Override
  public void simulationPeriodic() {
    // Steps maple-sim's physics world and syncs Catalyst's odometry to it.
    //
    // maple-sim has no WPILib 2027 build. Its only release is 0.4.0-beta, compiled against
    // edu.wpi.first, so it cannot load in a 2027 program at all - this is a dependency that has
    // not been ported yet, not something wrong with this code. MapleSimSwerve.java is kept in the
    // tree and excluded from compilation (see build.gradle), so restoring it is one line in each
    // of three places once maple-sim ships for 2027.
    // robotContainer.simSwerve.update();
  }

  @Override
  public void autonomousInit() {
    armHomingOnFirstEnable();

    if (UNSAFE_TO_DRIVE) {
      DriverStationErrors.reportError(GUARD_MESSAGE, false);
      return;
    }

    autonomousCommand = robotContainer.getAutonomousCommand();
    if (autonomousCommand != null) {
      Scheduler.getDefault().schedule(autonomousCommand);
    }
  }

  @Override
  public void teleopInit() {
    armHomingOnFirstEnable();

    if (autonomousCommand != null) {
      Scheduler.getDefault().cancel(autonomousCommand);
    }

    if (UNSAFE_TO_DRIVE) {
      DriverStationErrors.reportError(GUARD_MESSAGE, false);
    }
  }
}
