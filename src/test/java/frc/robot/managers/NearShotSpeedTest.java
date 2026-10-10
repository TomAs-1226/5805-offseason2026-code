package frc.robot.managers;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class NearShotSpeedTest {
  @Test
  void compactionStartsNearSpeedRatherThanAtTheStartOfSpinUp() {
    assertFalse(RobotManager.nearShotSpeed(250.0, 1700.0));
    assertFalse(RobotManager.nearShotSpeed(1529.0, 1700.0));
    assertTrue(RobotManager.nearShotSpeed(1530.0, 1700.0));
    assertTrue(RobotManager.nearShotSpeed(1600.0, 1700.0));
    assertTrue(RobotManager.nearShotSpeed(1615.0, 1700.0));
    assertTrue(RobotManager.nearShotSpeed(1700.0, 1700.0));
  }

  @Test
  void excessiveSpeedOrInvalidMeasurementsDoNotAuthorizeCompaction() {
    assertTrue(RobotManager.nearShotSpeed(1785.0, 1700.0));
    assertFalse(RobotManager.nearShotSpeed(1786.0, 1700.0));
    assertFalse(RobotManager.nearShotSpeed(1790.0, 1700.0));
    assertFalse(RobotManager.nearShotSpeed(-1700.0, 1700.0));
    assertFalse(RobotManager.nearShotSpeed(Double.NaN, 1700.0));
    assertFalse(RobotManager.nearShotSpeed(Double.POSITIVE_INFINITY, 1700.0));
    assertFalse(RobotManager.nearShotSpeed(1700.0, Double.NaN));
    assertFalse(RobotManager.nearShotSpeed(0.0, 0.0));
  }
}
