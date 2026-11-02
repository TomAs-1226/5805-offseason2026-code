package frc.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.autos.AutoRoutines;
import frc.robot.field.RebuiltField;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.simulation.DriverStationSim;

/**
 * The trench preload one-pass routine through the whole robot in simulation: the preload fired from
 * the start, the one deep pass, the central volley, and the drive to the field's centre. Writes a
 * blue-frame trace to {@code build/auto-sim} and prints when each part happens.
 */
class TrenchPreloadAutoSimTest {

  @Test
  void leftOnBlue() throws Exception {
    run(false, false);
  }

  static void run(boolean right, boolean red) throws Exception {
    run(right ? AutoRoutines.Routine.RIGHT_TRENCH_PRELOAD : AutoRoutines.Routine.LEFT_TRENCH_PRELOAD, right, red, true);
  }

  /** The routine through the whole robot; {@code preload} says whether it fires the preload from its start. */
  static void run(AutoRoutines.Routine routine, boolean right, boolean red, boolean preload) throws Exception {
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
      for (int i = 0; i < 10; i++) {
        robot.periodic();
        Thread.sleep(20);
      }
      robot.drive.resetPose(red ? frc.lib.catalyst.util.AllianceFlipUtil.flip(routine.startBlue) : routine.startBlue);
      for (int i = 0; i < 5; i++) {
        robot.periodic();
        Thread.sleep(20);
      }
      Command auto = robot.autonomous(routine.label, true, () -> robot.autos.routine(routine));
      Scheduler.getDefault().schedule(auto);
      var autoTopics = org.wpilib.networktables.NetworkTableInstance.getDefault().getTable("Catalyst/Numbers/Auto");
      var trace = new StringBuilder("t,x,y,headingDeg,state,path\n");
      double startedAt = org.wpilib.system.Timer.getTimestamp();
      double firstFeed = -1, leftStart = -1, inStrip = -1, atShot = -1, secondFeed = -1, finished = -1;
      double offBump = -1, leftShot = -1;
      double furthestX = 0, preloadFeedSeconds = 0, secondFeedSeconds = 0, lastT = 0;
      String lastPath = "";
      String aimSource = "";
      Pose2d pose = robot.drive.getPose();
      for (int loops = 0; loops < 900 && Scheduler.getDefault().isScheduledOrRunning(auto); loops++) {
        robot.periodic();
        Thread.sleep(20);
        pose = robot.drive.getPose();
        double t = org.wpilib.system.Timer.getTimestamp() - startedAt;
        Pose2d blue = red ? frc.lib.catalyst.util.AllianceFlipUtil.flip(pose) : pose;
        double y = right ? RebuiltField.FIELD_WIDTH_Y - blue.getY() : blue.getY();
        String state = robot.robotManager.getState().toString();
        String path = autoTopics.getEntry("Path").getString("");
        if (!path.equals(lastPath)) {
          System.out.printf("[preload sim] path at %.2f s: %s%n", t, path);
          lastPath = path;
        }
        trace.append(String.format(java.util.Locale.ROOT, "%.3f,%.3f,%.3f,%.1f,%s,%s%n", t, blue.getX(), blue.getY(),
            blue.getRotation().getDegrees(), state, path.replace(',', ';')));
        boolean feeding = state.equals("SCORE") || state.equals("FORCE_SCORE");
        boolean beforePass = inStrip < 0;
        if (feeding && beforePass) {
          if (firstFeed < 0) {
            firstFeed = t;
            aimSource = autoTopics.getEntry("PresetShotAimSource").getString("");
          }
          preloadFeedSeconds += t - lastT;
        }
        if (leftStart < 0 && blue.getTranslation().getDistance(routine.startBlue.getTranslation()) > .10) leftStart = t;
        if (inStrip < 0 && blue.getX() > 7.9) inStrip = t;
        furthestX = Math.max(furthestX, blue.getX());
        boolean nearShot = Math.hypot(blue.getX() - AutoRoutines.CENTRAL_SHOT_X, y - AutoRoutines.CENTRAL_SHOT_Y) < .25;
        if (inStrip > 0 && offBump < 0 && blue.getX() < 3.60) offBump = t;
        if (inStrip > 0 && atShot < 0 && nearShot) atShot = t;
        boolean awayFromShot = Math.hypot(blue.getX() - AutoRoutines.CENTRAL_SHOT_X, y - AutoRoutines.CENTRAL_SHOT_Y) > .40;
        if (atShot > 0 && leftShot < 0 && awayFromShot) leftShot = t;
        if (inStrip > 0 && feeding) {
          if (secondFeed < 0) secondFeed = t;
          secondFeedSeconds += t - lastT;
        }
        lastT = t;
      }
      double end = org.wpilib.system.Timer.getTimestamp() - startedAt;
      if (!Scheduler.getDefault().isScheduledOrRunning(auto)) finished = end;
      Pose2d blueEnd = red ? frc.lib.catalyst.util.AllianceFlipUtil.flip(pose) : pose;
      double toCentre = Math.hypot(blueEnd.getX() - AutoRoutines.PRELOAD_END_X, blueEnd.getY() - AutoRoutines.PRELOAD_END_Y);
      var file = java.nio.file.Path.of("build", "auto-sim", routine.label.replace(' ', '_') + (red ? "-red" : "-blue") + ".csv");
      java.nio.file.Files.createDirectories(file.getParent());
      java.nio.file.Files.writeString(file, trace);
      System.out.printf("[preload sim] %s %s: preload aimed on %s%n", routine.label, red ? "red" : "blue", aimSource);
      System.out.printf("[preload sim] %s %s: preload feeding from %.2f s for %.2f s, left the start at %.2f s, "
              + "in the strip at %.2f s (furthest x %.2f), at the central shot at %.2f s, second volley from %.2f s for %.2f s, "
              + "finished at %.2f s, %.2f m from the centre (%.2f, %.2f)%n",
          routine.label, red ? "red" : "blue", firstFeed, preloadFeedSeconds, leftStart, inStrip, furthestX, atShot,
          secondFeed, secondFeedSeconds, finished, toCentre, blueEnd.getX(), blueEnd.getY());
      System.out.printf("[preload sim] %s %s: off the bump at %.2f s, left the central shot at %.2f s%n",
          routine.label, red ? "red" : "blue", offBump, leftShot);
      // The partner leaves the central shot for our trench at 9 s and is back over our bump at 14 s.
      assertTrue(offBump >= 10.0, "off the bump only after the partner has gone up to the trench: " + offBump);
      assertTrue(leftShot > 0 && leftShot <= 14.5, "off the central shot before the partner is back: " + leftShot);
      if (preload) {
        assertTrue(firstFeed > 0 && firstFeed < 2.5, "the preload fires from the start promptly: " + firstFeed);
        assertTrue(preloadFeedSeconds > .5, "the preload feeds: " + preloadFeedSeconds);
        // In simulation the pose is the truth and counts as a camera fix: the preload aims on it.
        assertTrue(aimSource.equals("CAMERA"), "the preload aims on the camera when a fix comes: " + aimSource);
      } else {
        assertTrue(firstFeed < 0, "no preload shot from the start: " + firstFeed);
        assertTrue(leftStart >= AutoRoutines.BUMP_START_LEAVE_AT_S, "it waits for the partner: " + leftStart);
      }
      assertTrue(inStrip > 0 && furthestX < 8.30, "the one pass reaches its 8.00 strip: " + furthestX);
      assertTrue(atShot > 0, "it reaches the central shot");
      assertTrue(secondFeedSeconds > .5, "the central volley feeds: " + secondFeedSeconds);
      assertTrue(finished > 0 && finished < 20.0, "it ends inside auto: " + finished);
      assertTrue(toCentre < .5, "it ends at the field's centre: " + toCentre);
    } finally {
      Scheduler.getDefault().cancelAll();
      HAL.shutdown();
    }
  }
}
