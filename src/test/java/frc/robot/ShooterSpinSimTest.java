package frc.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.shooter.Shooter;
import org.junit.jupiter.api.Test;

/**
 * Answers one empirical question: does the flywheel spin in simulation under torque-current FOC
 * requests? Phoenix's sim support for FOC requests is historically incomplete — if the request
 * produces no simulated motor voltage, FlywheelMechanism's FlywheelSim never gets input, atSpeed()
 * never fires, and every manager sequence that waits on the shooter stalls in sim.
 */
class ShooterSpinSimTest {
  @Test
  void flywheelSpinsUpInSimulation() throws Exception {
    assert HAL.initialize(500, 0);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);

    var shooter = new Shooter();
    shooter.setTarget(40.0); // rps — mid-range scoring speed

    for (int i = 0; i < 150 && !shooter.atSpeed(); i++) {
      CommandScheduler.getInstance().run(); // runs the track() default command + simulationPeriodic
      Thread.sleep(20);
    }

    double vel = shooter.getVelocityRps();
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    HAL.shutdown();

    assertTrue(
        vel > 30.0,
        "flywheel reached only "
            + vel
            + " rps of 40 target in 3 s — torque-current requests likely produce no simulated"
            + " motor voltage; switch the shooter to voltage mode in simulation");
  }
}
