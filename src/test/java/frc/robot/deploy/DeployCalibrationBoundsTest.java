package frc.robot.deploy;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

/** Operational carriage adjustments must never silently rescale recorded calibration. */
class DeployCalibrationBoundsTest {
  @Test
  void tinyFullyOutAdjustmentKeepsOriginalCalibrationGeometryAndPhysicalClearance() {
    assertEquals(11.8, Deploy.MAX_LENGTH_INCHES, 1e-9);
    assertEquals(11.85, Deploy.DEPLOYED_LENGTH_INCHES, 1e-9);
    assertEquals(4.85, Deploy.REST_INCHES, 1e-9);
    assertEquals(11.95, Deploy.FAR_INCHES, 1e-9);
    assertEquals(13.202941176470588, Deploy.STOP_INCHES, 1e-9);
    assertEquals(7.0, Deploy.STOW_LENGTH_INCHES, 1e-9);
    assertTrue(Deploy.DEPLOYED_LENGTH_INCHES + .05 < Deploy.FAR_INCHES,
        "both the command and its existing soft-limit slack stay inside original outer margin");
    assertTrue(Deploy.STOP_INCHES - Deploy.DEPLOYED_LENGTH_INCHES > 1.3,
        "calibrated physical outer stop retains clearance after the tiny offset");
  }
}
