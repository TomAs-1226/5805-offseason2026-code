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
import org.wpilib.driverstation.DriverStationErrors;

public class Robot extends TimedRobot {
  /**
   * Whether this robot may drive, from what is still a placeholder - see {@link DriveGuard}.
   *
   * <p>Unmeasured wheel zeros mean every module has the wrong idea of where straight ahead is, so
   * the robot drives somewhere unintended the moment it is enabled. Rather than let that happen,
   * {@link #robotPeriodic()} keeps the drivetrain from moving and says why.
   */
  private static final DriveGuard.Verdict DRIVE_VERDICT =
      DriveGuard.check(DriveGuard.Use.DRIVE, Constants.placeholderEntries(), RobotBase.isReal());

  private static final boolean UNSAFE_TO_DRIVE = !DRIVE_VERDICT.allowed();

  private static final String GUARD_MESSAGE = DRIVE_VERDICT.message();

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
