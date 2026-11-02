package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.aiming.NumbersAiming;
import frc.robot.aiming.ShotAim;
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
  private Numbers testRobot;

  // This test constructs Numbers directly, so it must install the backend RobotBase normally owns.
  @org.junit.jupiter.api.BeforeEach
  void installFrameworkBackend() {
    org.wpilib.tunable.TunableRegistry.reset();
    org.wpilib.tunable.TunableRegistry.registerBackend("",
        new org.wpilib.backend.NetworkTablesTunableBackend(NetworkTableInstance.getDefault(), "/Tunables"));
  }

  // Native simulator threads must stop before HAL shuts down, even when an assertion fails.
  @org.junit.jupiter.api.AfterEach
  void closeSimulation() {
    try {
      if (testRobot != null) testRobot.endTeleop();
      Scheduler.getDefault().cancelAll();
    } finally {
      try {
        if (testRobot != null) {
          try {
            testRobot.drive.disableInternalSim();
          } finally {
            testRobot.drivetrain.close();
          }
        }
      } finally {
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        org.wpilib.tunable.TunableRegistry.reset();
        HAL.shutdown();
      }
    }
  }

  private static void run(Numbers robot, int loops) throws InterruptedException {
    for (int i = 0; i < loops; i++) {
      robot.periodic();
      Thread.sleep(20);
    }
  }

  private static double headingDeg(Numbers robot) {
    return robot.drive.getPose().getRotation().getDegrees();
  }

  private static void sticks(double leftX, double rightX) {
    int port = Constants.Controllers.DRIVER;
    DriverStationSim.setJoystickAxesMaximumIndex(port, 3);
    DriverStationSim.setJoystickAxesAvailable(port, 0b1111);
    DriverStationSim.setJoystickAxis(port, 0, leftX);
    DriverStationSim.setJoystickAxis(port, 1, 0.0);
    DriverStationSim.setJoystickAxis(port, 2, rightX);
    DriverStationSim.setJoystickAxis(port, 3, 0.0);
    DriverStationSim.notifyNewData();
  }

  private static double speed(Numbers robot) {
    var v = robot.drive.getChassisSpeeds();
    return Math.hypot(v.vx, v.vy);
  }

  @Test
  void scoringTurnsTheBackOntoTheHubAndOverdriveAsksForTurbo() throws Exception {
    assert HAL.initialize();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
    sticks(0.0, 0.0);
    Thread.sleep(100);

    Numbers robot = testRobot = new Numbers();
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
    // The driver's shoot button, pressed and held (what Numbers.bindControls binds L1 to).
    robot.robotManager.holdShoot(true);
    run(robot, 5);
    assertEquals(RobotManagerState.PREPARE_SCORE, robot.robotManager.getState());
    assertTrue(robot.aiming.shotAim().active(), "PREPARE_SCORE aims");
    assertEquals(PowerState.SCORING, robot.power.target(), "2.5 m is inside 581's 3.0 m far threshold");
    assertEquals(2.5, robot.aiming.distanceToHubM(), 0.05);

    // The aim turns the robot until its back faces the hub, to the east: the front west, 180 degrees.
    run(robot, 150);
    double off = Math.abs(Math.IEEEremainder(headingDeg(robot) - 180.0, 360.0));
    var tracker = robot.aiming.shotAim().tracker();
    assertTrue(off < 5.0, "the robot turned its back onto the hub: heading " + headingDeg(robot)
        + ", measured omega=" + robot.drive.getChassisSpeeds().omega
        + ", aim=" + tracker.aim() + ", reference=" + tracker.referenceRad()
        + ", reference rate=" + tracker.referenceRateRadps()
        + ", feedforward=" + tracker.feedforwardRadps());
    assertFalse(NetworkTableInstance.getDefault().getEntry("/Catalyst/Aim/State").getString("").isEmpty(),
        "the Console's aim contract is published");

    // Manual turning must keep the scoring cap, while releasing translation still stops the robot
    // with shoot held. Repeatedly resetting the limiter to last loop's capped velocity latched motion.
    sticks(1.0, 0.35);
    run(robot, 20);
    assertEquals("DRIVER", NetworkTableInstance.getDefault()
        .getEntry("/Catalyst/Numbers/Shared/HeadingOwner").getString(""));
    var diagnosticFrame = robot.drivetrain.getStateCopy();
    System.out.printf("[shooting diagnostic] nativeAge=%.9f vx=%.9f vy=%.9f omega=%.9f timestamp=%.9f shotActive=%s shotCap=%.9f%n",
        com.ctre.phoenix6.Utils.getCurrentTimeSeconds()-diagnosticFrame.Timestamp,
        diagnosticFrame.Velocity.vx,diagnosticFrame.Velocity.vy,diagnosticFrame.Velocity.omega,
        diagnosticFrame.Timestamp,robot.aiming.shotAim().active(),robot.aiming.shotAim().capMps());
    for(String key:java.util.List.of("Numbers/Shared/HeadingOwner","Numbers/Shared/AskedSpeedMps",
        "Numbers/Shared/MeasuredSpeedMps","Numbers/Shared/NativeVelocityAgeSeconds",
        "Numbers/Shared/AccelLimitMps2","Numbers/Shared/DecelLimitMps2","Numbers/Shared/Reason",
        "Numbers/Aim/MotionSource","Drive/SpeedCapMps","Numbers/DriverView/State"))
      System.out.println("[shooting diagnostic] "+key+"="+NetworkTableInstance.getDefault().getEntry("/Catalyst/"+key).getValue());
    assertTrue(speed(robot) > 0.1 && speed(robot) <= ShotAim.SCORE_SPEED_CAP_MPS + 0.1,
        "manual heading still caps scoring translation: " + speed(robot));
    System.out.printf("[shooting] manual-turn translation=%.6f m/s cap=%.6f m/s%n",
        speed(robot), robot.aiming.shotAim().capMps());
    sticks(0.0, 0.35);
    run(robot, 30);
    assertTrue(robot.aiming.shotAim().active(), "shoot remains held during manual turn");
    assertTrue(speed(robot) < 0.1, "translation release stops while shoot is held: " + speed(robot));
    System.out.printf("[shooting] released translation=%.6f m/s%n", speed(robot));
    sticks(0.0, 0.0);
    run(robot, 5);

    // Overdrive waits out the shot, then asks for turbo.
    robot.holdOverdrive(true);
    run(robot, 5);
    assertFalse(NetworkTableInstance.getDefault().getEntry("/Catalyst/Drive/Overdrive").getBoolean(true),
        "not while the robot is shooting");
    // The simulated hopper still reads full, and a full hopper in the alliance zone warms up again at
    // once: stop reading its range sensor, as the pit's Driver Station option does.
    NetworkTableInstance.getDefault().getTable("DSOptions").getEntry("UseCANRange").setBoolean(false);
    assertTrue(robot.aiming.shotAim().active(), "held all this while, the aim still has the heading");
    assertTrue(robot.aiming.shotAim().capMps() <= ShotAim.SCORE_SPEED_CAP_MPS + 1e-9,
        "and the driver is capped: " + robot.aiming.shotAim().capMps());
    assertEquals("DRIVER_AIMED",
        NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/DriveOwner").getString(""));
    // The drive team's rule: let go of the shoot button and the shot is over. The aim gives the
    // heading and the speed back within two loops - one for the aim to see the manager idle, one for
    // the shared control to see the aim gone.
    robot.robotManager.holdShoot(false);
    assertEquals(RobotManagerState.IDLE, robot.robotManager.getState(), "let go: idle at once");
    run(robot, 2);
    assertFalse(robot.aiming.shotAim().active(), "let go: no aim, " + robot.robotManager.getState());
    assertEquals(Double.POSITIVE_INFINITY, robot.aiming.shotAim().capMps(), "let go: no speed cap");
    assertEquals("DRIVER",
        NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/DriveOwner").getString(""));
    assertFalse("AIM".equals(
        NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Shared/HeadingOwner").getString("")),
        "let go: the heading is the driver's");
    run(robot, 8);
    assertEquals(RobotManagerState.IDLE, robot.robotManager.getState(), "and it stays idle");
    assertFalse(robot.aiming.shotAim().active(), "idle: no aim, " + robot.robotManager.getState());
    assertEquals(PowerState.TURBO, robot.power.target());
    assertTrue(NetworkTableInstance.getDefault().getEntry("/Catalyst/Drive/Overdrive").getBoolean(false));
    robot.holdOverdrive(false);
    run(robot, 5);
    assertEquals(PowerState.IDLE, robot.power.target(), "let go: back to what RobotManager asked");
    run(robot, 10);
    assertEquals(PowerState.IDLE, robot.power.applied());
    assertEquals(0, robot.power.failures(), "every write reached the simulated motors");
  }
}
