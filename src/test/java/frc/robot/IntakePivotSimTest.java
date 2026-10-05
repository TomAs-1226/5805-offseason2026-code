package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.drive.PivotTurn;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/**
 * Intake and face turns the robot about the intake, in the whole-robot simulation: the robot faces
 * east, the driver holds the button and pushes the stick north, and the intake - 0.64 m ahead of the
 * centre - sets off north in a straight line while the back swings round behind it. Turning about
 * the centre, the intake would end up on the centre's line, 0.64 m to the west of where it started.
 *
 * <p>Then the same with the pivot set to 0 on its live setting, which is the turn about the centre.
 */
class IntakePivotSimTest {
  private static final double PIVOT_M = Constants.Driving.FACE_PIVOT_FORWARD_M;

  private static void sticks(double leftX, double leftY) {
    int port = Constants.Controllers.DRIVER;
    DriverStationSim.setJoystickAxesMaximumIndex(port, 3);
    DriverStationSim.setJoystickAxesAvailable(port, 0b1111);
    DriverStationSim.setJoystickAxis(port, 0, leftX);
    DriverStationSim.setJoystickAxis(port, 1, leftY);
    DriverStationSim.setJoystickAxis(port, 2, 0.0);
    DriverStationSim.setJoystickAxis(port, 3, 0.0);
    DriverStationSim.notifyNewData();
  }

  private static void run(Numbers robot, int loops) throws InterruptedException {
    for (int i = 0; i < loops; i++) {
      robot.periodic();
      Thread.sleep(20);
    }
  }

  private static double[] intake(Numbers robot) {
    Pose2d pose = robot.drive.getPose();
    return PivotTurn.point(pose.getX(), pose.getY(), pose.getRotation().getRadians(), PIVOT_M);
  }

  /**
   * Parks the robot facing east, holds intake and face, pushes the stick north until the robot faces
   * north, and returns how far east of where it started {the intake, the centre} ended, the
   * furthest the intake strayed east or west on the way, and the pivot the robot said it turned about.
   */
  private static double[] turnNorth(Numbers robot, String what) throws InterruptedException {
    sticks(0, 0);
    robot.holdIntakeFacing(false);
    robot.drive.resetPose(new Pose2d(8.0, 2.0, Rotation2d.kZero));
    robot.resetSharedControl();
    run(robot, 25);
    double intakeX = intake(robot)[0];
    double centreX = robot.drive.getPose().getX();
    robot.holdIntakeFacing(true);
    sticks(-1.0, 0); // Blue: the stick to the driver's left is north on the field
    double strayed = 0.0;
    double pivot = 0.0;
    for (int i = 0; i < 75; i++) {
      run(robot, 1);
      strayed = Math.max(strayed, Math.abs(intake(robot)[0] - intakeX));
      pivot = Math.max(pivot, NetworkTableInstance.getDefault()
          .getEntry("/Catalyst/Numbers/Shared/PivotForwardM").getDouble(-1));
    }
    sticks(0, 0);
    Pose2d end = robot.drive.getPose();
    assertEquals(90.0, end.getRotation().getDegrees(), 6.0, what + ": the robot faces the way it drives");
    assertTrue(end.getY() > 3.0, what + ": and it drove north: y = " + end.getY());
    double[] out = {intake(robot)[0] - intakeX, end.getX() - centreX, strayed, pivot};
    System.out.printf("[pivot] %s: the intake ended %.2f m east of its start (strayed %.2f at most), the centre %.2f%n",
        what, out[0], out[2], out[1]);
    robot.holdIntakeFacing(false);
    run(robot, 25);
    return out;
  }

  @Test
  void theIntakeKeepsItsLineAndTheBackSwingsRound() throws Exception {
    assert HAL.initialize(500, 0);
    DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
    sticks(0, 0);
    Thread.sleep(100);

    Numbers robot = new Numbers();
    run(robot, 10);
    robot.startTeleop();
    run(robot, 5);

    // About the intake: the intake stays near its line, and the centre comes across to it.
    double[] aboutIntake = turnNorth(robot, "about the intake");
    assertEquals(PIVOT_M, aboutIntake[3], 1e-9, "the facing turned about the intake");

    // About the centre, on the live setting: the centre keeps its line, and the intake comes across.
    NetworkTableInstance.getDefault().getEntry(NumbersTunables.FACE_PIVOT_FORWARD).setDouble(0.0);
    run(robot, 3);
    double[] aboutCentre = turnNorth(robot, "about the centre");
    assertEquals(0.0, aboutCentre[3], 1e-9, "the setting at 0 turns about the centre");

    assertTrue(Math.abs(aboutCentre[1]) < 0.2, "about the centre, the centre keeps its line: " + aboutCentre[1]);
    assertTrue(aboutCentre[0] < -0.75 * PIVOT_M, "and the intake swings west onto it: " + aboutCentre[0]);
    assertTrue(Math.abs(aboutIntake[0]) < 0.5 * PIVOT_M,
        "about the intake, the intake ends near the line it started on: " + aboutIntake[0]);
    assertTrue(aboutIntake[1] > 0.5 * PIVOT_M, "and the centre comes east to it: " + aboutIntake[1]);
    assertTrue(aboutIntake[2] < aboutCentre[2] - 0.25 * PIVOT_M,
        "the intake strays less from its line about the intake (" + aboutIntake[2] + " m) than about the centre ("
            + aboutCentre[2] + " m)");

    robot.endTeleop();
    Scheduler.getDefault().cancelAll();
    HAL.shutdown();
  }
}
