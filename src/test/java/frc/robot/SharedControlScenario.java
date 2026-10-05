package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.drive.AssistLevel;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/**
 * Teleop's shared control and the autos' drive legs, in the whole-robot simulation, on one alliance.
 * Run once for Blue and once for Red (the two test classes beside this): driveToPose ran away on Red
 * for as long as no test set an alliance.
 */
final class SharedControlScenario {
  private SharedControlScenario() {}

  private static void run(Numbers robot, int loops) throws InterruptedException {
    for (int i = 0; i < loops; i++) {
      robot.periodic();
      Thread.sleep(20);
    }
  }

  private static String nt(String key) {
    return NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/" + key).getString("");
  }

  /** A DualSense as the 2027 Driver Station reports it: four axes, left X/Y then right X/Y. */
  private static void sticks(int port, double leftX, double leftY, double rightX) {
    DriverStationSim.setJoystickAxesMaximumIndex(port, 3);
    DriverStationSim.setJoystickAxesAvailable(port, 0b1111);
    DriverStationSim.setJoystickAxis(port, 0, leftX);
    DriverStationSim.setJoystickAxis(port, 1, leftY);
    DriverStationSim.setJoystickAxis(port, 2, rightX);
    DriverStationSim.setJoystickAxis(port, 3, 0.0);
    DriverStationSim.notifyNewData();
  }

  private static double headingDeg(Numbers robot) {
    return robot.drive.getPose().getRotation().getDegrees();
  }

  private static double apart(double aDeg, double bDeg) {
    return Math.abs(Math.IEEEremainder(aDeg - bDeg, 360.0));
  }

  static void run(AllianceStationID station) throws Exception {
    boolean red = station == AllianceStationID.RED_1;
    assert HAL.initialize(500, 0);
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
    sticks(Constants.Controllers.DRIVER, 0, 0, 0);
    sticks(Constants.Controllers.OPERATOR, 0, 0, 0);
    Thread.sleep(100);

    Numbers robot = new Numbers();
    run(robot, 10);
    assertEquals(red, Numbers.red(), "the simulation is on the alliance asked for");

    // ---- an auto's drive leg arrives, on this alliance (the fix for the Red runaway)
    Pose2d start = new Pose2d(8.0, 4.0, Rotation2d.fromDegrees(red ? 180 : 0));
    robot.drive.resetPose(start);
    run(robot, 5);
    Pose2d target = new Pose2d(start.getX() + (red ? -1.0 : 1.0), 4.3, start.getRotation());
    Command leg = robot.drive.driveToPose(() -> target, 3.0, 0.10).withTimeout(4.0);
    Scheduler.getDefault().schedule(leg);
    for (int i = 0; i < 250 && Scheduler.getDefault().isScheduledOrRunning(leg); i++) {
      run(robot, 1);
    }
    assertEquals(0.0, robot.drive.getPose().getTranslation().getDistance(target.getTranslation()), 0.15,
        "driveToPose arrived at its target");

    // ---- Leave: 1.5 m out the way the robot faces
    robot.drive.resetPose(start);
    run(robot, 5);
    Command leave = robot.autonomous("Leave", true, robot.autos::leave);
    Scheduler.getDefault().schedule(leave);
    for (int i = 0; i < 350 && Scheduler.getDefault().isScheduledOrRunning(leave); i++) {
      run(robot, 1);
    }
    assertEquals(start.getX() + (red ? -1.5 : 1.5), robot.drive.getPose().getX(), 0.15, "Leave went out, not back");
    Scheduler.getDefault().cancelAll();

    // ---- teleop: stick forward is away from our own wall
    robot.drive.resetPose(new Pose2d(8.0, 4.0, Rotation2d.fromDegrees(30)));
    robot.startTeleop();
    run(robot, 5);
    assertEquals(AssistLevel.LIGHT, robot.assistLevel(), "the NEUTRAL preset starts on LIGHT");
    sticks(Constants.Controllers.DRIVER, 0, -1.0, 0);
    run(robot, 60);
    double x = robot.drive.getPose().getX();
    assertTrue(red ? x < 7.5 : x > 8.5, "forward is away from our wall: x = " + x);
    assertEquals("HOLD", nt("Shared/HeadingOwner"), "translating with the turn stick at rest: the hold has it");
    double physics = NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Shared/PhysicsAccelMps2").getDouble(-1);
    double limit = NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Shared/AccelLimitMps2").getDouble(-1);
    System.out.printf("[shared] Physics Core allows %.2f m/s^2; the launch limit in use is %.2f%n", physics, limit);
    assertTrue(limit >= Constants.Driving.MIN_ACCEL_LIMIT_MPS2 && limit <= 10.0 + 1e-9,
        "the launch limit is the preset's, lowered by Physics Core but never under the floor: " + limit);
    assertEquals(0.0, apart(headingDeg(robot), 30.0), 3.0, "and the heading is kept");

    // ---- rule 1: the turn stick wins at once, and the hold does not swing the robot back after
    sticks(Constants.Controllers.DRIVER, 0, -1.0, 1.0);
    run(robot, 2);
    assertEquals("DRIVER", nt("Shared/HeadingOwner"));
    run(robot, 25);
    double turned = headingDeg(robot);
    assertTrue(apart(turned, 30.0) > 20.0, "the driver turned the robot: " + turned);
    sticks(Constants.Controllers.DRIVER, 0, -1.0, 0);
    run(robot, 60);
    assertEquals("HOLD", nt("Shared/HeadingOwner"), "rested and settled: the hold is back");
    double settled = headingDeg(robot);
    run(robot, 40);
    assertEquals(0.0, apart(headingDeg(robot), settled), 3.0, "held where it settled");

    // ---- the operator's nudge steers the heading while the driver drives
    sticks(Constants.Controllers.OPERATOR, 0, 0, -1.0);
    run(robot, 20);
    assertEquals("OPERATOR", nt("Shared/HeadingOwner"));
    // The driver is at full stick, so the wheels have little left for turning: 8 to 14 degrees in
    // the first 0.4 s, by how the simulation's clock falls. A second is plenty.
    run(robot, 30);
    assertTrue(apart(headingDeg(robot), settled) > 15.0,
        "the nudge turned the robot: " + settled + " to " + headingDeg(robot));
    sticks(Constants.Controllers.OPERATOR, 0, 0, 0);
    run(robot, 60);

    // ---- a heading reset while driving does not spin the robot (the hold forgets its heading)
    assertEquals("HOLD", nt("Shared/HeadingOwner"));
    Pose2d now = robot.drive.getPose();
    Rotation2d fresh = now.getRotation().plus(Rotation2d.fromDegrees(120));
    robot.drive.resetPose(new Pose2d(now.getTranslation(), fresh));
    robot.resetSharedControl();
    run(robot, 50);
    System.out.printf("[shared] after a 120 degree heading reset at speed the heading moved %.1f deg%n", apart(headingDeg(robot), fresh.getDegrees()));
    // The reset turns "forward" 120 degrees under a robot at full speed, so the robot changes direction
    // hard, and for the 0.3 s before the hold takes a fresh heading nothing steers it: a few degrees of
    // that manoeuvre remain (2 to 9 over repeated runs). Turning back would be the whole 120.
    assertEquals(0.0, apart(headingDeg(robot), fresh.getDegrees()), 15.0,
        "the robot kept its new heading instead of turning back 120 degrees");

    // ---- level OFF: nothing holds the heading
    robot.stepAssistLevel(false);
    assertEquals(AssistLevel.OFF, robot.assistLevel());
    run(robot, 30);
    assertEquals("NONE", nt("Shared/HeadingOwner"));
    robot.stepAssistLevel(true);

    // ---- the governor's cap is a cap on the speed: a stick in the corner does not get 1.41 of it
    robot.driveOwner.cycleGovernor();
    double capMps = robot.drive.getMaxSpeedMPS() * 0.7;
    sticks(Constants.Controllers.DRIVER, 1.0, -1.0, 0);
    double fastest = 0.0;
    for (int i = 0; i < 90; i++) {
      run(robot, 1);
      if (i >= 50) {
        // Once it has come down from the full speed it was driving at.
        fastest = Math.max(fastest, robot.drive.getCurrentSpeed());
      }
      double asked = NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Shared/AskedSpeedMps").getDouble(-1);
      assertTrue(asked <= capMps + 1e-6, "asked " + asked + " m/s under a " + capMps + " m/s cap");
    }
    System.out.printf("[shared] governor 70%%: cap %.2f m/s, a corner stick reached %.2f%n", capMps, fastest);
    assertTrue(fastest > capMps * 0.9 && fastest < capMps * 1.05, "the corner drives at the cap: " + fastest);
    double braking = NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Shared/DecelLimitMps2").getDouble(-1);
    assertTrue(braking >= Constants.Driving.MIN_DECEL_LIMIT_MPS2 && braking <= 12.0 + 1e-9,
        "the braking limit is the preset's, lowered to what the carpet gives, never under the floor: " + braking);
    robot.driveOwner.resetGovernor();

    // ---- intake and face, held: the intake runs and the front turns to where the left stick points
    java.util.function.BooleanSupplier wantsIntake = () -> NetworkTableInstance.getDefault()
        .getEntry("/Catalyst/HopperManager/DriverWantsIntake").getBoolean(false);
    double awayDeg = red ? 180.0 : 0.0;      // stick forward: away from our wall
    double leftDeg = red ? -90.0 : 90.0;     // stick left: to the driver's left
    sticks(Constants.Controllers.DRIVER, 0, 0, 0);
    run(robot, 60);
    double parkedDeg = headingDeg(robot);
    robot.holdIntakeFacing(true);
    run(robot, 20);
    assertTrue(wantsIntake.getAsBoolean(), "the button runs the intake");
    assertEquals(0.0, apart(headingDeg(robot), parkedDeg), 2.0, "and with the stick at rest it turns nowhere");
    sticks(Constants.Controllers.DRIVER, 0, -1.0, 0);
    run(robot, 90);
    assertEquals("FACE", nt("Shared/HeadingOwner"));
    System.out.printf("[shared] intake and face: stick away, heading %.1f (want %.0f)%n", headingDeg(robot), awayDeg);
    assertEquals(0.0, apart(headingDeg(robot), awayDeg), 5.0, "the front faces the way it drives");
    sticks(Constants.Controllers.DRIVER, -1.0, 0, 0);
    run(robot, 90);
    System.out.printf("[shared] intake and face: stick left, heading %.1f (want %.0f)%n", headingDeg(robot), leftDeg);
    assertEquals(0.0, apart(headingDeg(robot), leftDeg), 5.0, "and follows the stick round");
    // The turn stick still wins the same loop, and facing comes back when it is let go.
    sticks(Constants.Controllers.DRIVER, -1.0, 0, 1.0);
    run(robot, 2);
    assertEquals("DRIVER", nt("Shared/HeadingOwner"));
    run(robot, 20);
    assertTrue(apart(headingDeg(robot), leftDeg) > 15.0, "the driver turned it away");
    sticks(Constants.Controllers.DRIVER, -1.0, 0, 0);
    run(robot, 90);
    assertEquals("FACE", nt("Shared/HeadingOwner"));
    assertEquals(0.0, apart(headingDeg(robot), leftDeg), 5.0, "back to facing the stick");
    // Stick let go with the button still held: it stays facing where it last pointed.
    sticks(Constants.Controllers.DRIVER, 0, 0, 0);
    run(robot, 60);
    assertEquals(0.0, apart(headingDeg(robot), leftDeg), 5.0, "stays where the stick last pointed");
    // The plain intake button underneath: letting go of intake-and-face does not stop the intake.
    robot.holdIntake(true);
    robot.holdIntakeFacing(false);
    sticks(Constants.Controllers.DRIVER, 0, -1.0, 0);
    run(robot, 60);
    assertTrue(wantsIntake.getAsBoolean(), "the intake button is still held");
    assertEquals("HOLD", nt("Shared/HeadingOwner"), "button up: the ordinary hold again");
    assertEquals(0.0, apart(headingDeg(robot), leftDeg), 6.0, "driving away without turning to face it");
    robot.holdIntake(false);
    run(robot, 2);
    assertTrue(!wantsIntake.getAsBoolean(), "both up: the intake stops");

    // ---- the operator takes the drive: the driver's stick no longer moves the robot
    sticks(Constants.Controllers.DRIVER, 0, 0, 0);
    run(robot, 60);
    robot.driveOwner.toggleOperator();
    robot.resetSharedControl();
    sticks(Constants.Controllers.DRIVER, 0, -1.0, 0);
    run(robot, 10);
    Pose2d parked = robot.drive.getPose();
    run(robot, 40);
    assertEquals(0.0, robot.drive.getPose().getTranslation().getDistance(parked.getTranslation()), 0.15,
        "the operator has the drive and has not moved their stick");
    sticks(Constants.Controllers.OPERATOR, 1.0, 0, 0);
    run(robot, 50);
    double y = robot.drive.getPose().getY() - parked.getY();
    assertTrue(red ? y > 0.5 : y < -0.5, "the operator's stick right is to their right: dy = " + y);

    Scheduler.getDefault().cancelAll();
    HAL.shutdown();
  }
}
