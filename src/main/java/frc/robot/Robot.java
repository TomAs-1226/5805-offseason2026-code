package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.logging.WpilogSink;
import frc.lib.catalyst.util.TunableNumber;

public class Robot extends TimedRobot {
  private final RobotContainer robotContainer;
  private Command autonomousCommand;

  public Robot() {
    // WpilogSink() mirrors to NetworkTables internally (it delegates to this(true)), so it
    // must NOT be wrapped in a CompoundSink alongside a NetworkTablesSink — that
    // double-publishes every key.
    CatalystLog.setSink(new WpilogSink());

    // Tuning stays off until a mechanism is deliberately being tuned. Catalyst publishes
    // tunables under a hardcoded "Catalyst/Tuning" table and reads them live on a real
    // robot — unlike 581, whose tunables are simulation-only by construction.
    TunableNumber.disableTuning();

    robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    // Catalyst mechanisms extend SubsystemBase and expose Command factories, so the
    // scheduler must run even though this port is not command-based overall.
    CommandScheduler.getInstance().run();
  }

  @Override
  public void autonomousInit() {
    autonomousCommand = robotContainer.getAutonomousCommand();
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  @Override
  public void teleopInit() {
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
  }
}
