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
 * The trench dip one-pass routine through the whole robot in simulation: the wait, the short strip, the U, back through the trench and the preset volley by the guardrail. Writes a
 * blue-frame trace to {@code build/auto-sim} and prints when each part happens.
 */
class WideDashAutoSimTest {

  @Test
  void leftOnBlue() throws Exception {
    run(false, false);
  }

  static void run(boolean right, boolean red) throws Exception {
    var routine = right ? AutoRoutines.Routine.RIGHT_WIDE_DASH : AutoRoutines.Routine.LEFT_WIDE_DASH;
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
      double leftStart = -1, inStrip = -1, backInTrench = -1, atShot = -1, feed = -1, finished = -1;
      double furthestX = 0, lowestY = 99, lowestHomeY = 99, feedSeconds = 0, lastT = 0, earlyFeed = 0;
      String lastPath = "", aimSource = "";
      Pose2d pose = robot.drive.getPose();
      for (int loops = 0; loops < 1000 && Scheduler.getDefault().isScheduledOrRunning(auto); loops++) {
        robot.periodic();
        Thread.sleep(20);
        pose = robot.drive.getPose();
        double t = org.wpilib.system.Timer.getTimestamp() - startedAt;
        Pose2d blue = red ? frc.lib.catalyst.util.AllianceFlipUtil.flip(pose) : pose;
        // Left-side frame: the depot side, high y.
        double y = right ? RebuiltField.FIELD_WIDTH_Y - blue.getY() : blue.getY();
        String state = robot.robotManager.getState().toString();
        String path = autoTopics.getEntry("Path").getString("");
        if (!path.equals(lastPath)) {
          System.out.printf("[wide dash sim] path at %.2f s: %s%n", t, path);
          lastPath = path;
        }
        trace.append(String.format(java.util.Locale.ROOT, "%.3f,%.3f,%.3f,%.1f,%s,%s%n", t, blue.getX(), blue.getY(),
            blue.getRotation().getDegrees(), state, path.replace(',', ';')));
        boolean feeding = state.equals("SCORE") || state.equals("FORCE_SCORE");
        if (leftStart < 0 && blue.getTranslation().getDistance(routine.startBlue.getTranslation()) > .10) leftStart = t;
        if (inStrip < 0 && blue.getX() > 7.45) inStrip = t;
        furthestX = Math.max(furthestX, blue.getX());
        lowestY = Math.min(lowestY, y);
        if (blue.getX() < 4.03) lowestHomeY = Math.min(lowestHomeY, y);
        if (inStrip > 0 && backInTrench < 0 && blue.getX() < 5.0) backInTrench = t;
        if (inStrip > 0 && atShot < 0 && Math.hypot(blue.getX() - AutoRoutines.WIDE_DASH_SHOT_X,
            y - AutoRoutines.WIDE_DASH_SHOT_Y) < .25) atShot = t;
        if (feeding && inStrip < 0) earlyFeed += t - lastT;
        if (feeding && inStrip > 0) {
          if (feed < 0) {
            feed = t;
            aimSource = autoTopics.getEntry("PresetShotAimSource").getString("");
          }
          feedSeconds += t - lastT;
        }
        lastT = t;
      }
      double end = org.wpilib.system.Timer.getTimestamp() - startedAt;
      if (!Scheduler.getDefault().isScheduledOrRunning(auto)) finished = end;
      Pose2d blueEnd = red ? frc.lib.catalyst.util.AllianceFlipUtil.flip(pose) : pose;
      var file = java.nio.file.Path.of("build", "auto-sim", routine.label.replace(' ', '_') + (red ? "-red" : "-blue") + ".csv");
      java.nio.file.Files.createDirectories(file.getParent());
      java.nio.file.Files.writeString(file, trace);
      System.out.printf("[wide dash sim] %s %s: left the start at %.2f s, in the strip at %.2f s (furthest x %.2f, "
              + "lowest y %.2f), back in the trench at %.2f s, at the shot at %.2f s, feeding from %.2f s for %.2f s "
              + "(aimed on %s), finished at %.2f s at (%.2f, %.2f); lowest y on our side of the bump %.2f%n",
          routine.label, red ? "red" : "blue", leftStart, inStrip, furthestX, lowestY, backInTrench, atShot, feed,
          feedSeconds, aimSource, finished, blueEnd.getX(), blueEnd.getY(), lowestHomeY);
      assertTrue(leftStart >= AutoRoutines.WIDE_DASH_LEAVE_AT_S - .05, "it waits for the partners: " + leftStart);
      assertTrue(earlyFeed == 0, "no shot before the pass: " + earlyFeed);
      assertTrue(furthestX > 7.45 && furthestX < 7.75, "the whole robot stays our side of the centre line: " + furthestX);
      assertTrue(lowestY > 5.0, "the U stays up by the trench: " + lowestY);
      // Partners come off the bump on y 5.0-5.9: on our side of it the robot keeps up by the guardrail.
      assertTrue(lowestHomeY > 6.7, "it never comes down into the bump lane: " + lowestHomeY);
      assertTrue(backInTrench > 0 && backInTrench < 12.0, "it is back through the trench by 11.5 s: " + backInTrench);
      assertTrue(atShot > 0, "it reaches the shot");
      assertTrue(feedSeconds > .5, "the volley feeds: " + feedSeconds);
      assertTrue(feed > 0 && feed < 18.5, "the volley starts in time: " + feed);
      // The routine's own 19.8 s deadline ends a volley still feeding; the harness adds its start-up.
      assertTrue(finished > 0 && finished < 20.5, "it ends with auto: " + finished);
    } finally {
      Scheduler.getDefault().cancelAll();
      HAL.shutdown();
    }
  }
}
