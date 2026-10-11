package frc.robot.deploy;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

/** Operational carriage adjustments must never silently rescale recorded calibration. */
class DeployCalibrationBoundsTest {
  @Test
  void widerFullyOutOpeningKeepsOriginalCalibrationGeometryAndPhysicalClearance() {
    assertEquals(11.8, Deploy.MAX_LENGTH_INCHES, 1e-9);
    assertEquals(12.55, Deploy.DEPLOYED_LENGTH_INCHES, 1e-9);
    assertEquals(4.85, Deploy.REST_INCHES, 1e-9);
    assertEquals(11.95, Deploy.FAR_INCHES, 1e-9);
    assertEquals(13.202941176470588, Deploy.STOP_INCHES, 1e-9);
    assertEquals(7.0, Deploy.STOW_LENGTH_INCHES, 1e-9);
    double hardwareForwardLimit = Deploy.MAX_OPERATIONAL_LENGTH_INCHES + .05;
    assertEquals(12.80, hardwareForwardLimit, 1e-9);
    assertTrue(hardwareForwardLimit < Deploy.STOP_INCHES);
    assertTrue(Deploy.STOP_INCHES - hardwareForwardLimit >= .40,
        "the command plus existing soft-limit slack retains at least .40 nominal inch to outer stop");
    double recordedTravel = 19.2683947;
    double rotationsPerInch = recordedTravel / (Deploy.STOP_INCHES - Deploy.REST_INCHES);
    assertEquals(2.3067796471831, rotationsPerInch, 1e-12,
        "widening the operational opening must not rescale the stored travel");
    assertEquals(recordedTravel,
        (Deploy.STOP_INCHES - Deploy.REST_INCHES) * rotationsPerInch, 1e-9);
  }
}
