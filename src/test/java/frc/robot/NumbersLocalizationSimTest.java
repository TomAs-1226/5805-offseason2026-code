package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.aiming.NumbersAiming;
import frc.robot.localization.LocalizationStatus.Level;
import frc.robot.managers.RobotManagerState;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/**
 * The whole robot in simulation, through what localization now decides: with vision switched off
 * the pose reads LOST and the one shoot button takes 581's FALLBACK pipeline; with it on the pose is
 * TRUSTED and the same button scores normally. And the operator can take the drive.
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
    robot.robotManager.prepareScoreOrFeedRequest();
    run(robot, 2);
    RobotManagerState state = robot.robotManager.getState();
    assertTrue(state == RobotManagerState.PREPARE_FALLBACK_SCORE || state == RobotManagerState.FALLBACK_SCORE,
        "blind, the robot scores from the fallback pipeline: " + state);

    // Vision back: TRUSTED again, and the same button scores normally.
    useTags.setBoolean(true);
    robot.robotManager.idleRequest();
    run(robot, 3);
    assertEquals(Level.TRUSTED, robot.localization.level());
    robot.robotManager.prepareScoreOrFeedRequest();
    run(robot, 2);
    state = robot.robotManager.getState();
    assertTrue(state == RobotManagerState.PREPARE_SCORE || state == RobotManagerState.SCORE,
        "with a trusted pose the robot scores normally: " + state);

    // The operator takes the drive: the aim still holds the heading, from the operator's sticks.
    robot.driveOwner.toggleOperator();
    run(robot, 2);
    assertEquals("OPERATOR_AIMED", nt("/Catalyst/Numbers/DriveOwner"));
    // Idle (in simulation the hopper reads full, so the robot may warm up and aim again on its own:
    // either way the operator still has it).
    robot.robotManager.idleRequest();
    run(robot, 2);
    assertTrue(nt("/Catalyst/Numbers/DriveOwner").startsWith("OPERATOR"));
    robot.driveOwner.toggleOperator();
    run(robot, 2);
    assertTrue(nt("/Catalyst/Numbers/DriveOwner").startsWith("DRIVER"), "given back");

    // An auto started blind puts the pose at the routine's start; one started with a healthy pose
    // keeps vision's, which catches a robot set down off its mark.
    Pose2d elsewhere = new Pose2d(1.0, 1.0, Rotation2d.kZero);
    robot.drive.resetPose(elsewhere);
    useTags.setBoolean(false);
    run(robot, 3);
    robot.autonomous("Left normal", true,
        () -> robot.autos.routine(frc.robot.autos.AutoRoutines.Routine.LEFT_NORMAL));
    Pose2d start = robot.autos.startPoseFor("Left normal").orElseThrow();
    assertEquals(0.0, robot.drive.getPose().getTranslation().getDistance(start.getTranslation()), 0.05);
    assertEquals("START POSE", nt("/Catalyst/Numbers/Auto/PoseFrom"));

    useTags.setBoolean(true);
    robot.drive.resetPose(elsewhere);
    run(robot, 3);
    robot.autonomous("Left normal", true,
        () -> robot.autos.routine(frc.robot.autos.AutoRoutines.Routine.LEFT_NORMAL));
    assertEquals(0.0, robot.drive.getPose().getTranslation().getDistance(elsewhere.getTranslation()), 0.05);
    assertEquals("VISION", nt("/Catalyst/Numbers/Auto/PoseFrom"));

    // Go shoot: from 0.8 m off 581's left shooting spot, the robot drives there, the shot pipeline
    // runs, and it ends idle.
    Scheduler.getDefault().cancelAll();
    robot.robotManager.idleRequest();
    Pose2d spot = frc.robot.autos.AutoRoutines.shootingSpotsBlue().get(0);
    robot.drive.resetPose(new Pose2d(spot.getX() + 0.6, spot.getY() - 0.5, Rotation2d.fromDegrees(180)));
    run(robot, 3);
    Command go = robot.goShoot();
    Scheduler.getDefault().schedule(go);
    boolean sawGoShoot = false;
    boolean sawScoring = false;
    for (int i = 0; i < 400 && Scheduler.getDefault().isScheduledOrRunning(go); i++) {
      run(robot, 1);
      sawGoShoot |= "GO_SHOOT".equals(nt("/Catalyst/Numbers/Assist"));
      RobotManagerState s = robot.robotManager.getState();
      sawScoring |= s == RobotManagerState.PREPARE_SCORE || s == RobotManagerState.SCORE;
    }
    assertTrue(sawGoShoot, "Console was told go shoot had the drivetrain");
    assertTrue(sawScoring, "go shoot asked RobotManager to score");
    assertEquals(0.0, robot.drive.getPose().getTranslation().getDistance(spot.getTranslation()), 0.25,
        "it drove to the spot");
    // It ends idle - and in simulation the hopper reads full, so smart warm-up may already have taken over.
    RobotManagerState after = robot.robotManager.getState();
    assertTrue(after == RobotManagerState.IDLE || after == RobotManagerState.WARMUP_SCORE, "ended: " + after);
    Scheduler.getDefault().cancelAll();
  }
}
