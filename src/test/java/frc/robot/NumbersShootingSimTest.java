package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.aiming.NumbersAiming;
import frc.robot.managers.RobotManagerState;
import frc.robot.power.PowerState;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/**
 * The whole robot in simulation, through what the shot and the battery add: RobotManager scoring
 * hands the drivetrain to the aim, which turns the robot's back onto the hub; the power manager
 * follows RobotManager; and overdrive, held with the shot over, asks for turbo and lifts the cap.
 */
class NumbersShootingSimTest {

  private static void run(Numbers robot, int loops) throws InterruptedException {
    for (int i = 0; i < loops; i++) {
      robot.periodic();
      Thread.sleep(20);
    }
  }

  private static double headingDeg(Numbers robot) {
    return robot.drive.getPose().getRotation().getDegrees();
  }

  @Test
  void scoringTurnsTheBackOntoTheHubAndOverdriveAsksForTurbo() throws Exception {
    assert HAL.initialize(500, 0);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);

    Numbers robot = new Numbers();
    long start = System.nanoTime();
    int loops = 0;
    while (robot.power.applied() == null && loops < 500) {
      run(robot, 1);
      loops++;
    }
    System.out.printf("[power] first state written after %d loops, %.0f ms, failures %d%n", loops,
        (System.nanoTime() - start) / 1e6, robot.power.failures());
    // Whatever RobotManager asked for first (in simulation the hopper's range sensor reads 0 mm, "full",
    // so it warms up on its own), it reached every simulated motor.
    assertTrue(robot.power.applied() != null, "a first state written within ten seconds");
    assertEquals(0, robot.power.failures());

    // Blue, in the blue alliance zone 2.5 m west of the hub (east of it is the neutral zone, where 581's
    // RobotManager feeds instead), the front facing north: the shooter, at the back, points south.
    robot.drive.resetPose(new Pose2d(NumbersAiming.BLUE_HUB[0] - 2.5, NumbersAiming.BLUE_HUB[1],
        Rotation2d.fromDegrees(90)));
    robot.startTeleop();
    run(robot, 5);
    robot.robotManager.prepareScoreRequest();
    run(robot, 5);
    assertEquals(RobotManagerState.PREPARE_SCORE, robot.robotManager.getState());
    assertTrue(robot.aiming.shotAim().active(), "PREPARE_SCORE aims");
    assertEquals(PowerState.SCORING, robot.power.target(), "2.5 m is inside 581's 3.0 m far threshold");
    assertEquals(2.5, robot.aiming.distanceToHubM(), 0.05);

    // The aim turns the robot until its back faces the hub, to the east: the front west, 180 degrees.
    run(robot, 150);
    double off = Math.abs(Math.IEEEremainder(headingDeg(robot) - 180.0, 360.0));
    assertTrue(off < 5.0, "the robot turned its back onto the hub: heading " + headingDeg(robot));
    assertFalse(NetworkTableInstance.getDefault().getEntry("/Catalyst/Aim/State").getString("").isEmpty(),
        "the Console's aim contract is published");

    // Overdrive waits out the shot, then asks for turbo.
    robot.holdOverdrive(true);
    run(robot, 5);
    assertFalse(NetworkTableInstance.getDefault().getEntry("/Catalyst/Drive/Overdrive").getBoolean(true),
        "not while the robot is shooting");
    // The simulated hopper still reads full, and a full hopper in the alliance zone warms up again at
    // once: stop reading its range sensor, as the pit's Driver Station option does.
    NetworkTableInstance.getDefault().getTable("DSOptions").getEntry("UseCANRange").setBoolean(false);
    robot.robotManager.idleRequest();
    run(robot, 10);
    assertFalse(robot.aiming.shotAim().active(), "idle: no aim, " + robot.robotManager.getState());
    assertEquals(PowerState.TURBO, robot.power.target());
    assertTrue(NetworkTableInstance.getDefault().getEntry("/Catalyst/Drive/Overdrive").getBoolean(false));
    robot.holdOverdrive(false);
    run(robot, 5);
    assertEquals(PowerState.IDLE, robot.power.target(), "let go: back to what RobotManager asked");
    run(robot, 10);
    assertEquals(PowerState.IDLE, robot.power.applied());
    assertEquals(0, robot.power.failures(), "every write reached the simulated motors");

    robot.endTeleop();
    Scheduler.getDefault().cancelAll();
    HAL.shutdown();
  }
}
