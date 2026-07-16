package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * Build-gate skeleton. Real wiring lands once {@code ./gradlew build} and {@code
 * ./gradlew simulateJava} are both green.
 */
public class Robot extends TimedRobot {
  @Override
  public void robotPeriodic() {
    // Catalyst mechanisms extend SubsystemBase and expose Command factories, so the
    // scheduler has to run even though this port is not command-based overall.
    CommandScheduler.getInstance().run();
  }
}
