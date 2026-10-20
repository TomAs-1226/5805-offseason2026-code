package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.managers.RobotManagerState;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

/** Checks the real composition-root button arbitration, especially releasing half of the chord. */
class NumbersShotBindingsTest {
  @Test
  void manualShuttleWinsEitherPressOrderAndReleaseRestoresTheRemainingButton() throws Exception {
    assertTrue(HAL.initialize());
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);
    try {
      Numbers robot = new Numbers();
      // The restored Y policy intentionally selects the guarded preset before a pose/range exists.
      robot.robotManager.setLocalization(() -> false, () -> false);
      robot.robotManager.setFeedingDistanceMeters(Double.NaN);
      robot.updateShotHolds(false, true, false);
      assertEquals(RobotManagerState.PREPARE_FALLBACK_FEED, robot.robotManager.getState());
      robot.updateShotHolds(false, false, false);
      assertEquals(RobotManagerState.IDLE, robot.robotManager.getState());
      // Exercise the tracked-pose arbitration contract explicitly; do not assume boot has a fix.
      robot.robotManager.setLocalization(() -> true, () -> true);
      robot.robotManager.setFeedingDistanceMeters(8.71);
      robot.updateShotHolds(false, true, false);
      assertEquals(RobotManagerState.PREPARE_FEED, robot.robotManager.getState());
      robot.updateShotHolds(false, true, true);
      assertEquals(RobotManagerState.PREPARE_FALLBACK_FEED, robot.robotManager.getState());
      robot.updateShotHolds(true, true, true);
      assertEquals(RobotManagerState.PREPARE_FALLBACK_FEED, robot.robotManager.getState(),
          "RT cannot replace the explicit shuttle chord");
      robot.updateShotHolds(false, false, true);
      assertEquals(RobotManagerState.IDLE, robot.robotManager.getState(),
          "release Y must not reinterpret the remaining chord press as a close force shot");
      robot.updateShotHolds(false, false, true);
      assertEquals(RobotManagerState.IDLE, robot.robotManager.getState(),
          "force remains suppressed until D-pad right is released");
      robot.updateShotHolds(false, false, false);
      assertEquals(RobotManagerState.IDLE, robot.robotManager.getState());

      robot.updateShotHolds(false, false, true);
      assertEquals(RobotManagerState.PREPARE_FORCE_SCORE, robot.robotManager.getState());
      robot.updateShotHolds(false, true, true);
      assertEquals(RobotManagerState.PREPARE_FALLBACK_FEED, robot.robotManager.getState());
      robot.updateShotHolds(false, true, false);
      assertEquals(RobotManagerState.PREPARE_FEED, robot.robotManager.getState(),
          "release force while Y remains held resumes tracked shuttle without another Y press");
      robot.updateShotHolds(false, false, false);
      assertEquals(RobotManagerState.IDLE, robot.robotManager.getState());
      robot.updateShotHolds(false, true, true);
      robot.endTeleop();
      assertEquals(RobotManagerState.IDLE, robot.robotManager.getState(),
          "a mode change clears the manual held request");
    } finally {
      Scheduler.getDefault().cancelAll();
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      HAL.shutdown();
    }
  }
}
