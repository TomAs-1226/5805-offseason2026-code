package frc.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.autos.AutoRoutines;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.simulation.DriverStationSim;

/**
 * The trench-out, bump-in routine through the whole robot in simulation: the real commands, the real
 * managers and Phoenix's simulated drivetrain. {@code SweepPathsTest} says where the plan puts the
 * robot; this says the robot code drives the plan, and how long the simulated drivetrain takes over it.
 */
class TrenchBumpAutoSimTest {

  @Test
  void theLeftDeepRoutineDrivesBothSweepsAndComesBackToTheShot() throws Exception {
    runRoutine(false, false);
  }

  static void runRoutine(boolean right, boolean red) throws Exception {
    assert HAL.initialize();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(red ? org.wpilib.hardware.hal.AllianceStationID.RED_1
        : org.wpilib.hardware.hal.AllianceStationID.BLUE_1);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.AUTONOMOUS);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);

    try {
    Numbers robot = new Numbers();
    var routine = right ? AutoRoutines.Routine.RIGHT_DEEP : AutoRoutines.Routine.LEFT_DEEP;
    for (int i = 0; i < 10; i++) {
      robot.periodic();
      Thread.sleep(20);
    }

    // Set down on its mark. In simulation the pose is the truth and counts as a camera seeing a tag,
    // so the routine keeps the pose it finds: it starts from where the robot is, as it would with one.
    robot.drive.resetPose(red ? frc.lib.catalyst.util.AllianceFlipUtil.flip(routine.startBlue) : routine.startBlue);
    for (int i = 0; i < 5; i++) {
      robot.periodic();
      Thread.sleep(20);
    }
    Command auto = robot.autonomous(routine.label, true, () -> robot.autos.routine(routine));
    System.out.println("[auto sim] pose from: " + org.wpilib.networktables.NetworkTableInstance.getDefault()
        .getEntry("/Catalyst/Numbers/Auto/PoseFrom").getString("?") + ", start " + robot.autos.startPoseFor(routine.label)
        + ", pose now " + robot.drive.getPose());
    Scheduler.getDefault().schedule(auto);

    // Full stationary volley after the entire bumper footprint clears the bump.
    double shotX = red ? frc.robot.field.RebuiltField.FIELD_LENGTH_X - 2.10 : 2.10;
    double blueShotY = right ? frc.robot.field.RebuiltField.FIELD_WIDTH_Y - 5.464 : 5.464;
    double shotY = red ? frc.robot.field.RebuiltField.FIELD_WIDTH_Y - blueShotY : blueShotY;
    double furthestX = 0;
    double furthestFootprintX = 0;
    int visitsToShot = 0;
    boolean away = true;
    double firstShotAt = -1;
    double secondShotAt = -1;
    double finishedAt = -1;
    int loops = 0;
    double shotSeconds = 0;
    double lastT = 0;
    // The robot code runs on the real clock, and a simulated loop takes about 60 ms, not 20: time is
    // read from the clock the commands use, not counted in loops.
    double startedAt = org.wpilib.system.Timer.getTimestamp();
    java.util.Set<String> statesAtShot = new java.util.TreeSet<>();
    var autoTopics = org.wpilib.networktables.NetworkTableInstance.getDefault().getTable("Catalyst/Numbers/Auto");
    String lastPath = "";
    String lastBlocker = "";
    // Blue-frame trace for comparing sides and drawing the route: build/auto-sim/<routine>-<alliance>.csv
    var trace = new StringBuilder("t,x,y,headingDeg,state,path\n");
    // 26 s: long enough to see how late it is, if it is.
    for (; loops < 900 && Scheduler.getDefault().isScheduledOrRunning(auto); loops++) {
      robot.periodic();
      Thread.sleep(20);
      Pose2d pose = robot.drive.getPose();
      double t = org.wpilib.system.Timer.getTimestamp() - startedAt;
      String path = autoTopics.getEntry("Path").getString("");
      if (!path.equals(lastPath)) {
        System.out.printf("[auto sim] path at %.2f s: %s%n", t, path);
        lastPath = path;
      }
      furthestX = Math.max(furthestX, red ? frc.robot.field.RebuiltField.FIELD_LENGTH_X - pose.getX() : pose.getX());
      // Full deployed outline is conservative during stow/turn too; reserve the ally's corridor.
      double front = .864 / 2 + .17 + (frc.robot.deploy.Deploy.DEPLOYED_LENGTH_INCHES
              - frc.robot.deploy.Deploy.MAX_LENGTH_INCHES) * .0254;
      double heading = pose.getRotation().getRadians();
      for (double localX : new double[] {front, -.864 / 2}) {
        for (double localY : new double[] {-.902 / 2, .902 / 2}) {
          double cornerX = pose.getX() + localX * Math.cos(heading) - localY * Math.sin(heading);
          furthestFootprintX = Math.max(furthestFootprintX,
                  red ? frc.robot.field.RebuiltField.FIELD_LENGTH_X - cornerX : cornerX);
        }
      }
      double toShot = Math.hypot(pose.getX() - shotX, pose.getY() - shotY);
      if (away && toShot < 0.25) {
        away = false;
        visitsToShot++;
        if (visitsToShot == 1) {
          firstShotAt = t;
        } else if (visitsToShot == 2) {
          secondShotAt = t;
        }
      } else if (toShot > 1.5) {
        away = true;
      }
      if (toShot < 0.25) {
        statesAtShot.add(robot.robotManager.getState().toString());
      }
      String state = robot.robotManager.getState().toString();
      Pose2d blue = red ? frc.lib.catalyst.util.AllianceFlipUtil.flip(pose) : pose;
      trace.append(String.format(java.util.Locale.ROOT, "%.3f,%.3f,%.3f,%.1f,%s,%s%n", t, blue.getX(), blue.getY(),
          blue.getRotation().getDegrees(), state, path.replace(',', ';')));
      String blocker = robot.robotManager.blockedBy();
      if (!blocker.equals(lastBlocker) && state.contains("SCORE")) {
        var physics = robot.physics.analyze();
        var tracker = robot.aiming.shotAim().tracker();
        var nt = org.wpilib.networktables.NetworkTableInstance.getDefault();
        System.out.printf("[shot gate] t=%.3f block=%s why=%s disturbed=%s slip=%.3f traction=%.3f residual=%.3f "
                + "gyro=%.3f target=%.1f ff=%.3f reference=%.3f speed=%.3f%n",
            t, blocker, nt.getEntry("/Catalyst/Numbers/Localization/Why").getString("?"),
            physics.isDisturbed(), physics.peakSlip(), physics.tractionUsage(), physics.disturbanceFraction(),
            robot.drive.getYawRateRadPerSec(), Math.toDegrees(robot.aiming.shotAim().robotDirectionRad()),
            tracker.feedforwardRadps(), tracker.referenceRateRadps(),
            Math.hypot(robot.drive.getChassisSpeeds().vx, robot.drive.getChassisSpeeds().vy));
      }
      lastBlocker = blocker;
      // In seconds, not loops: a simulated loop is as long as the machine is busy.
      shotSeconds += state.equals("SCORE") ? t - lastT : 0;
      lastT = t;
      if (loops % 10 == 0 || (state.contains("SCORE") && loops % 3 == 0)) {
        var motion = robot.physics.motion();
        System.out.printf("[motion auto] t=%.3f mode=%s usable=%s why=%s err=%.3f nativeAge=%.4f nav=%s%n",
                t, motion.mode(), motion.usable(), motion.reason(), motion.disagreementMps(),
                com.ctre.phoenix6.Utils.getCurrentTimeSeconds() - robot.drivetrain.getState().Timestamp,
                autoTopics.getEntry("NavigationMotion").getString("?") + ":" + autoTopics.getEntry("NavigationMotionWhy").getString(""));
        System.out.printf("[auto sim] t=%5.2f  (%.2f, %.2f) heading %6.1f  %s / %s%n", t, pose.getX(), pose.getY(),
            pose.getRotation().getDegrees(), robot.robotManager.getState(), robot.hopperManager.getState() + " " + robot.robotManager.blockedBy());
      }
    }
    var traceFile = java.nio.file.Path.of("build", "auto-sim",
        routine.label.replace(' ', '_') + (red ? "-red" : "-blue") + ".csv");
    java.nio.file.Files.createDirectories(traceFile.getParent());
    java.nio.file.Files.writeString(traceFile, trace);
    if (!Scheduler.getDefault().isScheduledOrRunning(auto)) {
      finishedAt = org.wpilib.system.Timer.getTimestamp() - startedAt;
    }
    System.out.printf("[auto sim] reached the first shot at %.2f s, the second at %.2f s, finished at %.2f s; furthest x %.2f%n",
        firstShotAt, secondShotAt, finishedAt, furthestX);
    System.out.println("[auto sim] RobotManager states at the shot: " + statesAtShot);
    System.out.printf("[auto sim] actual SCORE duration %.3f s%n", shotSeconds);
    System.out.println("[auto sim] final native=" + robot.drive.getPose()
        + " shadow=" + robot.physics.motion() + " wheel=" + robot.physics.gyroWheelEstimate()
        + " nav=" + autoTopics.getEntry("NavigationMotion").getString("")
        + ":" + autoTopics.getEntry("NavigationMotionWhy").getString(""));
    System.out.println("[auto sim] final path=" + lastPath
        + ", lost=" + autoTopics.getEntry("Lost").getString("")
        + ", skipped=" + autoTopics.getEntry("Skipped").getString("")
        + ", chose=" + autoTopics.getEntry("Chose").getString(""));

    assertTrue(furthestX > 7.90 && furthestX < 8.25,
        "the second pass reaches its strip at x 8.00, past the first pass's 7.35: furthest x " + furthestX);
    // The centre-line rule is off at this event; the outline's bound matches SweepPathsTest.CORRIDOR_BUFFER_M (-0.40).
    assertTrue(furthestFootprintX <= frc.robot.field.RebuiltField.FIELD_LENGTH_X / 2 + .40,
        "full deployed outline stays within its bound past the centre line: " + furthestFootprintX);
    String skipped = autoTopics.getEntry("Skipped").getString("");
    assertTrue(skipped.isEmpty(), "the revised short route must admit both passes: " + skipped);
    assertTrue(visitsToShot >= 1, "the first sweep reached its clear stationary-shot endpoint");
    if (skipped.startsWith("no time left for the rest:")) {
      // Real-clock Phoenix simulation can finish sweep 1 after the second-cycle admission
      // deadline. That is a deliberate one-volley outcome; never relax the auto end deadline.
      assertTrue(secondShotAt < 0, "a rejected second sweep must not run anyway");
      // The bounded stationary finish now allows 3.0 s instead of 0.4 s after
      // a moving leg that may never qualify readiness: old bound + added reserve.
      assertTrue(finishedAt < 12.0 + (3.0 - 0.4),
          "a skipped second sweep ends within its revised bounded finish reserve: " + finishedAt);
    } else {
      assertTrue(visitsToShot >= 2, "an admitted second sweep reaches its clear stationary-shot endpoint");
    }
    assertTrue(finishedAt > 0, "the routine ended by itself");
    assertTrue(finishedAt < 20.0, "and inside auto: " + finishedAt + " s");
    assertTrue(shotSeconds > 1.5, "it scored for " + shotSeconds + " s over the two sweeps");
    assertTrue(firstShotAt < 10.5, "the first sweep reached its clear shot point in " + firstShotAt + " s");

    } finally {
      Scheduler.getDefault().cancelAll();
      HAL.shutdown();
    }
  }
}
