package frc.robot;

import frc.lib.catalyst.opmode.CatalystOpMode;
import frc.lib.catalyst.opmode.CommandOpMode;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.Teleop;

/**
 * The op modes the Driver Station lists for Numbers.
 *
 * <p>Every annotated class in this file appears on the 2027 Driver Station under its group. They
 * are registered by OpModeRobot's constructor, which scans this package; calling {@code
 * addAnnotatedOpModeClasses} here as well would register each one twice. Names are capped at 32
 * characters, groups at 12 and descriptions at 64 by WPILib's compiler plugin.
 *
 * <p>All the wiring lives in {@link Numbers}; this file only says which of it each mode runs. The
 * drive guard lives there too: a mode that would move the drivetrain on placeholder constants is
 * refused, loudly, when it starts.
 */
public class Robot extends OpModeRobot {

  static final Numbers ROBOT = new Numbers();

  @Override
  public void robotPeriodic() {
    ROBOT.periodic();
  }

  @Override
  public void simulationPeriodic() {
    // maple-sim has no WPILib 2027 build yet, so the drivetrain simulates on Phoenix's own model
    // (stepped by Catalyst's SwerveSubsystem). When it returns - see Numbers' constructor and
    // build.gradle - this is where it steps:
    // ROBOT.simSwerve.update();
  }

  // ------------------------------------------------------------------ driving

  @Teleop(name = "Drive", group = "Numbers",
          description = "581's two-pad bindings; held still on placeholder constants")
  public static class Drive extends CatalystOpMode {
    @Override
    protected void onStart() {
      ROBOT.startTeleop();
    }

    @Override
    protected void onEnd() {
      ROBOT.endTeleop();
    }
  }

  // ------------------------------------------------------------------ autos

  @Autonomous(name = "Selected on dashboard", group = "Numbers",
              description = "Runs whatever the dashboard auto chooser points at")
  public static class Dashboard extends CommandOpMode {
    public Dashboard() {
      super(() -> ROBOT.autonomous("Selected on dashboard", true, ROBOT.autos::selected));
    }
  }

  @Autonomous(name = "Do nothing", group = "Numbers",
              description = "Homes the hood and deploy; the drivetrain stays put")
  public static class DoNothing extends CommandOpMode {
    public DoNothing() {
      super(() -> ROBOT.autonomous("Do nothing", false, ROBOT.autos::doNothing));
    }
  }

  @Autonomous(name = "Leave", group = "Numbers",
              description = "Straight out 1.5 m the way it faces, then X-brake")
  public static class Leave extends CommandOpMode {
    public Leave() {
      super(() -> ROBOT.autonomous("Leave", true, ROBOT.autos::leave));
    }
  }
}
