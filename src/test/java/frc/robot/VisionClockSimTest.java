package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.Timer;

/**
 * A camera fix, stamped on WPILib's clock as every Catalyst camera stamps it, reaches Phoenix's pose
 * estimator and moves the pose. Phoenix matches a fix to its odometry history by timestamp on its own
 * clock; the drivetrain converts, and this prints the difference between the two clocks here. On the
 * robot the same number is {@code /Catalyst/Swerve/PhoenixClockOffsetMs}.
 *
 * <p>Measured on the development laptop, 2026-10-01: the clocks were about 20 minutes apart, and the
 * same fifty fixes handed to Phoenix unconverted - what the library did through 2.0.0-rc.3 - left the
 * pose exactly where it was.
 */
class VisionClockSimTest {

  private static void run(Numbers robot, int loops) throws InterruptedException {
    for (int i = 0; i < loops; i++) {
      robot.periodic();
      Thread.sleep(20);
    }
  }

  @Test
  void aFixStampedOnTheRobotClockMovesThePose() throws Exception {
    assert HAL.initialize(500, 0);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);

    Numbers robot = new Numbers();
    Pose2d start = new Pose2d(3.0, 3.0, Rotation2d.fromDegrees(40));
    robot.drive.resetPose(start);
    run(robot, 25);
    System.out.printf("[vision clock] Phoenix minus WPILib: %.3f ms%n",
        SwerveSubsystem.phoenixClockOffsetSeconds() * 1000.0);

    // Where the robot was 30 ms ago, asked on the robot's clock: here, not nowhere.
    Pose2d then = robot.drive.samplePoseAt(Timer.getTimestamp() - 0.03).orElseThrow();
    assertEquals(0.0, then.getTranslation().getDistance(start.getTranslation()), 0.02,
        "the odometry history answers a WPILib timestamp");

    // A camera that says the robot is half a metre further along x, every loop for a second.
    Pose2d seen = new Pose2d(3.5, 3.0, start.getRotation());
    for (int i = 0; i < 50; i++) {
      robot.drive.addVisionMeasurement(seen, Timer.getTimestamp() - 0.03, VecBuilder.fill(0.05, 0.05, 999.0));
      run(robot, 1);
    }
    double x = robot.drive.getPose().getX();
    assertTrue(x > 3.4, "fifty fixes at 5 cm pull the pose onto them: x = " + x);
    assertEquals(40.0, robot.drive.getPose().getRotation().getDegrees(), 1.0, "and leave the heading to the gyro");
    HAL.shutdown();
  }
}
