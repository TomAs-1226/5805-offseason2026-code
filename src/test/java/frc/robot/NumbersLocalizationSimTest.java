package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.aiming.NumbersAiming;
import frc.robot.localization.LocalizationStatus.Level;
import frc.robot.managers.RobotManagerState;
import frc.robot.shooter.ShooterConfig;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * The whole robot in simulation, through what localization now decides: with vision switched off
 * the pose reads LOST and a held normal shot waits; with it restored the same held request resumes.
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

  /** Deliberate fixture set-down at rest: rebase both native and guarded motion, never fake a tag. */
  private static void placeAtRest(Numbers robot, Pose2d pose) throws InterruptedException {
    // Start the native simulation if this is the first set-down. A zero request is not
    // standstill: the previously aimed drive can still carry momentum through a pose reset.
    robot.drive.periodic();
    long began = System.nanoTime();
    boolean stopped;
    do {
      robot.drive.driveFieldAbsolute(0, 0, 0);
      var frame = robot.drivetrain.getState();
      double age = com.ctre.phoenix6.Utils.getCurrentTimeSeconds() - frame.Timestamp;
      var speeds = frame.Velocity;
      stopped = Double.isFinite(age) && age >= 0.0 && age <= .1
          && Double.isFinite(speeds.vx) && Double.isFinite(speeds.vy)
          && Double.isFinite(speeds.omega)
          && Math.hypot(speeds.vx, speeds.vy) <= .03 && Math.abs(speeds.omega) <= .1;
      if (!stopped) Thread.sleep(5);
    } while (!stopped && System.nanoTime() - began < 600_000_000L);
    assertTrue(stopped, "fixture must reach measured native standstill before reset: " + diagnostic(robot));
    robot.drive.resetPose(pose);
    // Phoenix publishes the reset asynchronously; do not seed the shared motion in an old frame.
    began = System.nanoTime();
    boolean published;
    do {
      var actual = robot.drive.getPose();
      published = actual.getTranslation().getDistance(pose.getTranslation()) <= .01
          && Math.abs(actual.getRotation().minus(pose.getRotation()).getDegrees()) <= 1.0;
      if (!published) Thread.sleep(5);
    } while (!published && System.nanoTime() - began < 100_000_000L);
    assertTrue(published, "fixture native reset must publish before motion seed: " + diagnostic(robot));
    robot.physics.seedMotionAtRest(pose);
    robot.resetSharedControl();
  }

  private static String diagnostic(Numbers robot) {
    var frame = robot.drivetrain.getState();
    return "motion=" + robot.physics.motion() + " localization=" + robot.localization.level()
        + " why=" + robot.localization.why() + " manager=" + robot.robotManager.getState()
        + " blocker=" + robot.robotManager.blockedBy() + " aim=" + robot.aiming.shotAim().active()
        + " shared=" + nt("/Catalyst/Numbers/Shared/HeadingOwner")
        + " nativeAge=" + (com.ctre.phoenix6.Utils.getCurrentTimeSeconds() - frame.Timestamp)
        + " nativePose=" + frame.Pose;
  }

  private static void awaitRestoredAim(Numbers robot) throws InterruptedException {
    double began = Timer.getTimestamp();
    while (Timer.getTimestamp() - began < .6
        && (!robot.physics.motion().usable() || robot.localization.level() != Level.TRUSTED
            || !nt("/Catalyst/Numbers/DriveOwner").equals("DRIVER_AIMED"))) {
      run(robot, 1);
      if (!robot.physics.motion().usable() || !robot.localization.healthy() || !robot.localization.trustworthy()) {
        var hopper = robot.hopperManager.getState();
        assertTrue(hopper != frc.robot.managers.HopperManagerState.SCORE
            && hopper != frc.robot.managers.HopperManagerState.SCORE_AND_INTAKE
            && hopper != frc.robot.managers.HopperManagerState.FEED
            && hopper != frc.robot.managers.HopperManagerState.FEED_AND_INTAKE,
            "restoration cannot feed from unusable motion or pose: " + diagnostic(robot));
      }
    }
    assertTrue(robot.physics.motion().usable(), "restored motion must really be usable: " + diagnostic(robot));
    assertEquals(Level.TRUSTED, robot.localization.level(), diagnostic(robot));
  }

  /** Require real new evidence after asynchronous fixture placement, never a fixed tick count. */
  private static void awaitFreshPlacement(Numbers robot, double after) throws InterruptedException {
    double began = Timer.getTimestamp();
    while (Timer.getTimestamp() - began < .6) {
      run(robot, 1);
      var motion = robot.physics.motion();
      double now = Timer.getTimestamp();
      double age = now - motion.timestampSeconds();
      double fixAge = robot.localization.secondsSinceFix(now);
      if (motion.usable() && age >= 0 && age <= .10 && robot.localization.healthy()
          && fixAge >= 0 && fixAge < 1 && now - fixAge > after) return;
    }
    org.junit.jupiter.api.Assertions.fail("placement requires fresh usable motion and new accepted fix: " + diagnostic(robot)
        + " fixAge=" + robot.localization.secondsSinceFix(Timer.getTimestamp()) + " after=" + after);
  }

  @Test
  void shuttleRangeUpdatesOnCheckedCarryButFreezesWhenPoseIsLost() throws Exception {
    assertTrue(HAL.initialize());
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(org.wpilib.hardware.hal.AllianceStationID.BLUE_1);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);
    Numbers robot = null;
    try {
      robot = new Numbers();
      robot.robotManager.setAutoWarmup(() -> false);
      placeAtRest(robot, new Pose2d(8.0, 6.4, Rotation2d.ZERO));
      NetworkTableInstance.getDefault().getEntry("/DSOptions/UseTagLimelights").setBoolean(true);
      run(robot, 3); // Establish posePlaced through the existing native simulation path.
      SimHooks.pauseTiming();
      double anchor = Timer.getTimestamp();
      robot.localization.recordFix(anchor, 0.0);
      assertEquals(Level.TRUSTED, robot.localization.update(anchor, true, true, true, false,
          8.0, 6.4, 0.0, true, 0.1));
      robot.robotManager.holdShuttle(true);
      // Invoke the real range-transfer path alone: periodic() would manufacture a new perfect
      // camera fix in simulation and could not exercise an actual no-tag carry interval.
      var updateAiming = Numbers.class.getDeclaredMethod("updateAim");
      updateAiming.setAccessible(true);
      updateAiming.invoke(robot);
      robot.robotManager.periodic();
      var commanded = NetworkTableInstance.getDefault().getEntry("/Catalyst/RobotManager/CommandedRpm");
      double initial = commanded.getDouble(0.0);
      assertTrue(initial > ShooterConfig.IDLE_RPM);

      SimHooks.stepTimingAsync(3.1);
      placeAtRest(robot, new Pose2d(9.0, 6.4, Rotation2d.ZERO));
      assertEquals(Level.HEALTHY, robot.localization.update(Timer.getTimestamp(), true, true,
          true, false, 9.0, 6.4, 0.0, true, 0.1));
      assertTrue(robot.localization.why().startsWith("checked odometry"),
          "this is bounded carry without refreshing the camera capture timestamp");
      updateAiming.invoke(robot);
      robot.robotManager.periodic();
      double carried = commanded.getDouble(0.0);
      assertTrue(carried > initial + 100.0,
          "healthy checked carry updates the shuttle solution as actual range changes");

      placeAtRest(robot, new Pose2d(12.0, 6.4, Rotation2d.ZERO));
      assertEquals(Level.LOST, robot.localization.update(Timer.getTimestamp(), false, true,
          true, false, 12.0, 6.4, 0.0, true, 0.1));
      updateAiming.invoke(robot);
      robot.robotManager.periodic();
      assertEquals(carried, commanded.getDouble(0.0), 1e-6,
          "unhealthy odometry cannot change the last usable prespin RPM");
      assertEquals(RobotManagerState.PREPARE_FEED, robot.robotManager.getState());
      assertEquals("POSE LOST", robot.robotManager.blockedBy(),
          "retaining wheel spin never grants a blind automatic launch");
      assertTrue(robot.hopperManager.getState() != frc.robot.managers.HopperManagerState.FEED
          && robot.hopperManager.getState() != frc.robot.managers.HopperManagerState.FEED_AND_INTAKE);
      robot.robotManager.holdShuttle(false);
      robot.robotManager.periodic();
      assertEquals(RobotManagerState.IDLE, robot.robotManager.getState());
      assertEquals(ShooterConfig.IDLE_RPM, commanded.getDouble(0.0), 1e-6);
    } finally {
      if (robot != null) robot.endTeleop();
      Scheduler.getDefault().cancelAll();
      SimHooks.resumeTiming();
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      HAL.shutdown();
    }
  }

  @Test
  void lostLocalizationWaitsAndTheHeldShotResumesWhenVisionReturns() throws Exception {
    assertTrue(HAL.initialize());
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(org.wpilib.hardware.hal.AllianceStationID.BLUE_1);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);

    Numbers robot = null;
    try {
    robot = new Numbers();
    final Numbers activeRobot = robot;
    // Blue, in the blue alliance zone 2.5 m west of the hub.
    placeAtRest(robot, new Pose2d(NumbersAiming.BLUE_HUB[0] - 2.5, NumbersAiming.BLUE_HUB[1],
        Rotation2d.fromDegrees(90)));
    robot.startTeleop();
    run(robot, 5);
    assertEquals(Level.TRUSTED, robot.localization.level(), "simulation ideal truth: " + robot.physics.motion());
    assertEquals("TRUSTED", nt("/Catalyst/Numbers/Localization/Level"));

    // Vision switched off: no automatic blind fallback shot and no turn toward an untrusted aim.
    var useTags = NetworkTableInstance.getDefault().getEntry("/DSOptions/UseTagLimelights");
    useTags.setBoolean(false);
    run(robot, 3);
    assertEquals(Level.LOST, robot.localization.level());
    robot.robotManager.holdShoot(true);
    run(robot, 2);
    RobotManagerState state = robot.robotManager.getState();
    assertEquals(RobotManagerState.PREPARE_SCORE, state, "blind, the held shot waits for pose");
    assertEquals("POSE LOST", robot.robotManager.blockedBy());
    assertEquals("DRIVER", nt("/Catalyst/Numbers/DriveOwner"));

    // Vision back: TRUSTED again, without releasing/repressing the held button.
    useTags.setBoolean(true);
    run(robot, 3);
    assertEquals(Level.TRUSTED, robot.localization.level());
    run(robot, 2);
    // Independent native observations can recover a short motion candidate on the following
    // frame. Wait on actual restored evidence and ownership, not an arbitrary number of ticks.
    awaitRestoredAim(robot);
    state = robot.robotManager.getState();
    assertTrue(state == RobotManagerState.PREPARE_SCORE || state == RobotManagerState.SCORE,
        "with a trusted pose the robot scores normally: " + state);

    // While it shoots the aim has the heading and the driver the rest; let go, and it is the driver's.
    // (In simulation the hopper reads full, so the robot may warm up and aim again on its own.)
    assertEquals("DRIVER_AIMED", nt("/Catalyst/Numbers/DriveOwner"), diagnostic(robot));
    robot.robotManager.holdShoot(false);
    run(robot, 2);
    assertTrue(nt("/Catalyst/Numbers/DriveOwner").startsWith("DRIVER"));

    // The remaining assertions concern auto pose selection, not a still-running teleop default.
    // Stop its commands before the deliberate fixture set-downs instead of fighting its hold.
    robot.endTeleop();
    Scheduler.getDefault().cancelAll();

    // An auto started blind puts the pose at the routine's start; one started with a healthy pose
    // keeps vision's, which catches a robot set down off its mark.
    Pose2d elsewhere = new Pose2d(1.0, 1.0, Rotation2d.ZERO);
    placeAtRest(robot, elsewhere);
    useTags.setBoolean(false);
    run(robot, 3);
    robot.autonomous("Left deep 2-sweep", true,
        () -> activeRobot.autos.routine(frc.robot.autos.AutoRoutines.Routine.LEFT_DEEP));
    Pose2d start = robot.autos.startPoseFor("Left deep 2-sweep").orElseThrow();
    assertEquals(0.0, robot.drive.getPose().getTranslation().getDistance(start.getTranslation()), 0.05);
    assertEquals("START POSE", nt("/Catalyst/Numbers/Auto/PoseFrom"));

    // A trench sweep set down off its mark with a tag in view still starts from its mark, so Left
    // (no tag in view) and Right (an outpost tag in view) start alike; the camera's offset is logged.
    useTags.setBoolean(true);
    Pose2d offTheMark = new Pose2d(elsewhere.getTranslation(), start.getRotation());
    placeAtRest(robot, offTheMark);
    awaitFreshPlacement(robot, Timer.getTimestamp());
    robot.autonomous("Left deep 2-sweep", true,
        () -> activeRobot.autos.routine(frc.robot.autos.AutoRoutines.Routine.LEFT_DEEP));
    assertEquals(0.0, robot.drive.getPose().getTranslation().getDistance(start.getTranslation()), 0.05, diagnostic(robot));
    assertEquals("START POSE (trench mark; camera logged)", nt("/Catalyst/Numbers/Auto/PoseFrom"));

    // Any other placed routine: off its mark but pointing the way it starts, the camera's pose stands.
    String center = NumbersAutos.CENTER_AUTO_NAME;
    Pose2d centerStart = robot.autos.startPoseFor(center).orElseThrow();
    placeAtRest(robot, new Pose2d(elsewhere.getTranslation(), centerStart.getRotation()));
    awaitFreshPlacement(robot, Timer.getTimestamp());
    robot.autonomous(center, true, () -> activeRobot.autos.centerBackAndShoot());
    assertEquals(0.0, robot.drive.getPose().getTranslation().getDistance(elsewhere.getTranslation()), 0.05, diagnostic(robot));
    assertEquals("VISION", nt("/Catalyst/Numbers/Auto/PoseFrom"));

    // A heading a quarter turn from the routine's - a robot switched on where it was set down - is a
    // camera pose worked out from the wrong heading: the mark wins.
    placeAtRest(robot, new Pose2d(elsewhere.getTranslation(),
        centerStart.getRotation().plus(Rotation2d.fromDegrees(90.0))));
    awaitFreshPlacement(robot, Timer.getTimestamp());
    robot.autonomous(center, true, () -> activeRobot.autos.centerBackAndShoot());
    assertEquals(0.0, robot.drive.getPose().getTranslation().getDistance(centerStart.getTranslation()), 0.05);
    assertEquals(0.0, robot.drive.getPose().getRotation().minus(centerStart.getRotation()).getDegrees(), 1.0);
    assertEquals("START POSE (the heading was not the routine's)", nt("/Catalyst/Numbers/Auto/PoseFrom"));
    } finally {
      if (robot != null) robot.endTeleop();
      Scheduler.getDefault().cancelAll();
      SimHooks.resumeTiming();
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      HAL.shutdown();
    }
  }
}
