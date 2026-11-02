package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/**
 * The whole robot, built and run through what each op mode starts, in simulation: the composition
 * root with every Catalyst service, the Drive mode's start and bindings, an autonomous routine, and
 * the bring-up commands. It asserts little beyond "nothing throws and the robot says what it did" -
 * the point is that no op mode's first second on hardware day is the first time its code runs.
 *
 * <p>No op mode is selected in a test, so {@link Numbers#periodic()} ticks the scheduler itself, as it
 * does on a pit bench with no Driver Station.
 */
class NumbersSimTest {

  private static void run(Numbers robot, int loops) throws InterruptedException {
    for (int i = 0; i < loops; i++) {
      robot.periodic();
      Thread.sleep(20);
    }
  }

  private static void runUntilDone(Numbers robot, Command command, int maxLoops) throws InterruptedException {
    Scheduler.getDefault().schedule(command);
    for (int i = 0; i < maxLoops && Scheduler.getDefault().isScheduledOrRunning(command); i++) {
      robot.periodic();
      Thread.sleep(20);
    }
  }

  private static String text(String key) {
    return NetworkTableInstance.getDefault().getEntry(key).getString("");
  }

  @Test
  void everyModeStartsAndTheRobotSaysWhatItDid() throws Exception {
    assert HAL.initialize();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);

    Numbers robot = new Numbers();
    run(robot, 10);

    // Simulation drives anyway, and still says what the robot would refuse.
    assertTrue(robot.guard(DriveGuard.Use.DRIVE).allowed());
    assertTrue(text("/Catalyst/Numbers/DriveGuard/Message").startsWith("Simulation drives anyway"),
        text("/Catalyst/Numbers/DriveGuard/Message"));
    assertTrue(NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/PlaceholderCount").getInteger(0) > 0);
    assertEquals("Numbers", text("/Catalyst/Robot/Identity/Name"));
    assertFalse(text("/Catalyst/Tunables/.manifest").isEmpty());
    assertFalse(text("/Catalyst/Controls/.manifest").isEmpty());

    // The Drive mode: 581's hooks, the sticks, the bindings and the rumble triggers.
    robot.startTeleop();
    run(robot, 25);
    robot.endTeleop();

    // An autonomous routine, through the guard.
    Command auto = robot.autonomous("Do nothing", false, robot.autos::doNothing);
    runUntilDone(robot, auto, 60);
    Scheduler.getDefault().cancelAll();

    // Find motor, as its mode runs it: managers paused, the drivetrain held.
    robot.enterBringUp(true, true);
    runUntilDone(robot, robot.findMotor(), 150);
    robot.exitBringUp();
    assertFalse(text("/Catalyst/Numbers/FindMotor/Verdict").isEmpty(), "Find motor gave no verdict");

    // Wheel directions is the explicit physical check, separate from advisory diagnostics.
    robot.enterBringUp(true, false);
    runUntilDone(robot, robot.wheelDirections(), 400);
    robot.exitBringUp();
    assertEquals("done", text("/Catalyst/Numbers/Setup/WheelDirections"));

    // The advisory check takes no control ownership and has no forward-wheel pulse.
    Command advisory = robot.systemCheck();
    assertTrue(advisory.requirements().isEmpty(), "advisory check must not take a subsystem");
    runUntilDone(robot, advisory, 200);
    assertFalse(text("/Catalyst/SystemCheck/Numbers pre-drive/Report").isEmpty(), "the system check reported nothing");
    assertTrue(robot.checks.results().all().stream()
        .noneMatch(result -> result.name().equals("All four wheels drive forward")));
    assertFalse(robot.checks.results().ready(), "simulation has unmeasured drivetrain constants");
    // A failed report is not a prerequisite for starting Drive or a change to DS enable.
    robot.startTeleop();
    run(robot, 10);
    assertTrue(org.wpilib.driverstation.RobotState.isEnabled());
    assertTrue(robot.guard(DriveGuard.Use.DRIVE).allowed());
    robot.endTeleop();

    Scheduler.getDefault().cancelAll();
    HAL.shutdown();
  }
}
