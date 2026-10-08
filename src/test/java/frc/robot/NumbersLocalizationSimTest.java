package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.aiming.NumbersAiming;
import frc.robot.localization.LocalizationStatus.Level;
import frc.robot.managers.RobotManagerState;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/**
 * The whole robot in simulation, through what localization now decides: with vision switched off
 * the pose reads LOST and the one shoot button takes 581's FALLBACK pipeline; with it on the pose is
 * TRUSTED and the same button scores normally.
 */
class NumbersLocalizationSimTest {

  private static void run(Numbers robot, int loops) throws InterruptedException {
    for (int i = 0; i < loops; i++) {
      robot.periodic();
      Thread.sleep(20);
    }
  }

  private static String nt(String key) {
    return NetworkTableInstance.getDefault().getEntry(key).getString("");
  }

  @Test
  void lostLocalizationTakesTheFallbackAndTheOperatorCanTakeTheDrive() throws Exception {
    assert HAL.initialize(500, 0);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);

    Numbers robot = new Numbers();
    // Blue, in the blue alliance zone 2.5 m west of the hub.
    robot.drive.resetPose(new Pose2d(NumbersAiming.BLUE_HUB[0] - 2.5, NumbersAiming.BLUE_HUB[1],
        Rotation2d.fromDegrees(90)));
    robot.startTeleop();
    run(robot, 5);
    assertEquals(Level.TRUSTED, robot.localization.level(), "simulation's pose is the truth");
    assertEquals("TRUSTED", nt("/Catalyst/Numbers/Localization/Level"));

    // Vision switched off in the pit: nothing is fused, the pose is LOST, and the shoot button takes
    // the FALLBACK pipeline - which the port's stubs made unreachable.
    var useTags = NetworkTableInstance.getDefault().getEntry("/DSOptions/UseTagLimelights");
    useTags.setBoolean(false);
    run(robot, 3);
    assertEquals(Level.LOST, robot.localization.level());
    robot.robotManager.holdShoot(true);
    run(robot, 2);
    RobotManagerState state = robot.robotManager.getState();
    assertTrue(state == RobotManagerState.PREPARE_FALLBACK_SCORE || state == RobotManagerState.FALLBACK_SCORE,
        "blind, the robot scores from the fallback pipeline: " + state);

    // Vision back: TRUSTED again, and the same button scores normally.
    useTags.setBoolean(true);
    robot.robotManager.holdShoot(false);
    run(robot, 3);
    assertEquals(Level.TRUSTED, robot.localization.level());
    robot.robotManager.holdShoot(true);
    run(robot, 2);
    state = robot.robotManager.getState();
    assertTrue(state == RobotManagerState.PREPARE_SCORE || state == RobotManagerState.SCORE,
        "with a trusted pose the robot scores normally: " + state);

    // While it shoots the aim has the heading and the driver the rest; let go, and it is the driver's.
    // (In simulation the hopper reads full, so the robot may warm up and aim again on its own.)
    assertEquals("DRIVER_AIMED", nt("/Catalyst/Numbers/DriveOwner"));
    robot.robotManager.holdShoot(false);
    run(robot, 2);
    assertTrue(nt("/Catalyst/Numbers/DriveOwner").startsWith("DRIVER"));

    // An auto started blind puts the pose at the routine's start; one started with a healthy pose
    // keeps vision's, which catches a robot set down off its mark.
    Pose2d elsewhere = new Pose2d(1.0, 1.0, Rotation2d.kZero);
    robot.drive.resetPose(elsewhere);
    useTags.setBoolean(false);
    run(robot, 3);
    robot.autonomous("Left shallow 2-sweep", true,
        () -> robot.autos.routine(frc.robot.autos.AutoRoutines.Routine.LEFT_SHALLOW));
    Pose2d start = robot.autos.startPoseFor("Left shallow 2-sweep").orElseThrow();
    assertEquals(0.0, robot.drive.getPose().getTranslation().getDistance(start.getTranslation()), 0.05);
    assertEquals("START POSE", nt("/Catalyst/Numbers/Auto/PoseFrom"));

    // Set down off its mark but pointing the way the routine starts: the camera's pose stands.
    useTags.setBoolean(true);
    Pose2d offTheMark = new Pose2d(elsewhere.getTranslation(), start.getRotation());
    robot.drive.resetPose(offTheMark);
    run(robot, 3);
    robot.autonomous("Left shallow 2-sweep", true,
        () -> robot.autos.routine(frc.robot.autos.AutoRoutines.Routine.LEFT_SHALLOW));
    assertEquals(0.0, robot.drive.getPose().getTranslation().getDistance(elsewhere.getTranslation()), 0.05);
    assertEquals("VISION", nt("/Catalyst/Numbers/Auto/PoseFrom"));

    // A heading a quarter turn from the routine's - a robot switched on where it was set down - is a
    // camera pose worked out from the wrong heading: the mark wins.
    robot.drive.resetPose(new Pose2d(elsewhere.getTranslation(),
        start.getRotation().plus(Rotation2d.fromDegrees(90.0))));
    run(robot, 3);
    robot.autonomous("Left shallow 2-sweep", true,
        () -> robot.autos.routine(frc.robot.autos.AutoRoutines.Routine.LEFT_SHALLOW));
    assertEquals(0.0, robot.drive.getPose().getTranslation().getDistance(start.getTranslation()), 0.05);
    assertEquals(0.0, robot.drive.getPose().getRotation().minus(start.getRotation()).getDegrees(), 1.0);
    assertEquals("START POSE (the heading was not the routine's)", nt("/Catalyst/Numbers/Auto/PoseFrom"));
  }
}
