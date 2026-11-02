package frc.robot.managers;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** Hardware gate policy, including measured normal SCORE events; this does not model ball flight. */
class ShotSpeedWindowTest {
  @Test
  void hardwarePreparationMustReachFiftyRpmAndActiveScoringHasAsymmetricLimits() {
    for (var state : new RobotManagerState[] {RobotManagerState.PREPARE_SCORE,
        RobotManagerState.PREPARE_FORCE_SCORE}) {
      assertTrue(RobotManager.shooterSpeedInWindow(1510, 1560, state, false));
      assertTrue(RobotManager.shooterSpeedInWindow(1610, 1560, state, false));
      assertFalse(RobotManager.shooterSpeedInWindow(1509.9, 1560, state, false));
      assertFalse(RobotManager.shooterSpeedInWindow(1610.1, 1560, state, false));
      assertFalse(RobotManager.shooterSpeedInWindow(1639.6, 1560, state, false),
          "recorded +79.6 RPM re-entry must not pass the hardware preparation window");
    }
    for (var state : new RobotManagerState[] {RobotManagerState.SCORE, RobotManagerState.FORCE_SCORE,
        RobotManagerState.FALLBACK_SCORE}) {
      assertTrue(RobotManager.shooterSpeedInWindow(1460, 1560, state, false));
      assertFalse(RobotManager.shooterSpeedInWindow(1459.9, 1560, state, false));
      assertFalse(RobotManager.shooterSpeedInWindow(1410, 1560, state, false),
          "moderate loaded droop must pause scoring after the falling debounce");
      assertTrue(RobotManager.shooterSpeedInWindow(1660, 1560, state, false));
      assertFalse(RobotManager.shooterSpeedInWindow(1660.1, 1560, state, false));
      assertFalse(RobotManager.shooterSpeedInWindow(1664.880, 1402.746, state, false),
          "stationary trusted normal SCORE +262 RPM must no longer be considered ready");
      assertFalse(RobotManager.shooterSpeedInWindow(1273.830, 1753.326, state, false),
          "recorded moving normal SCORE −479 RPM must pause after the falling debounce");
    }
  }

  @Test
  void shuttleOverspeedCannotBorrowLoadedDipWindowAndSimulationKeepsScoringBound() {
    assertTrue(RobotManager.shooterSpeedInWindow(2200, 2300, RobotManagerState.PREPARE_FEED, false));
    assertFalse(RobotManager.shooterSpeedInWindow(2199.9, 2300, RobotManagerState.PREPARE_FEED, false));
    for (var state : new RobotManagerState[] {RobotManagerState.FEED, RobotManagerState.FALLBACK_FEED}) {
      assertTrue(RobotManager.shooterSpeedInWindow(2000, 2300, state, false));
      assertFalse(RobotManager.shooterSpeedInWindow(1999.9, 2300, state, false));
      assertTrue(RobotManager.shooterSpeedInWindow(2450, 2300, state, false));
      assertFalse(RobotManager.shooterSpeedInWindow(2450.1, 2300, state, false));
      assertFalse(RobotManager.shooterSpeedInWindow(2600, 2300, state, false));
      assertTrue(RobotManager.shooterSpeedInWindow(2480, 2300, state, true));
      assertFalse(RobotManager.shooterSpeedInWindow(2480.1, 2300, state, true));
    }
    assertTrue(RobotManager.shooterSpeedInWindow(1700, 1560, RobotManagerState.PREPARE_SCORE, true));
    assertFalse(RobotManager.shooterSpeedInWindow(1700, 1560, RobotManagerState.SCORE, true));
    assertFalse(RobotManager.shooterSpeedInWindow(Double.NaN, 1560, RobotManagerState.SCORE, false));
    assertFalse(RobotManager.shooterSpeedInWindow(Double.POSITIVE_INFINITY, 1560, RobotManagerState.SCORE, false));
    assertFalse(RobotManager.shooterSpeedInWindow(1560, Double.NaN, RobotManagerState.SCORE, false));
    assertFalse(RobotManager.shooterSpeedInWindow(0, 0, RobotManagerState.SCORE, false));
  }
}
