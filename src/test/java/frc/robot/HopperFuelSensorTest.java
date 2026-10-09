package frc.robot;

import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class HopperFuelSensorTest {
  @Test void rejectsDisconnectedStaleOrDisabledData() {
    assertFalse(HopperFuelSensor.belowThreshold(false, true, true, .2, .56));
    assertFalse(HopperFuelSensor.belowThreshold(true, false, true, .2, .56));
    assertFalse(HopperFuelSensor.belowThreshold(true, true, false, .2, .56));
  }
  @Test void rejectsMissingInvalidAndEmptyReadings() {
    for (double d : new double[] {0, -.1, Double.NaN, Double.POSITIVE_INFINITY, .62, .64, .66}) {
      assertFalse(HopperFuelSensor.belowThreshold(true, true, true, d, .56));
    }
    assertFalse(HopperFuelSensor.belowThreshold(true, true, true, .2, Double.NaN));
  }
  @Test void separatesFullHopperFromAnyFuel() {
    assertTrue(HopperFuelSensor.belowThreshold(true, true, true, .2, .56));
    assertFalse(HopperFuelSensor.belowThreshold(true, true, true, .2, .10));
    assertTrue(HopperFuelSensor.belowThreshold(true, true, true, .09, .10));
    assertFalse(HopperFuelSensor.belowThreshold(true, true, true, .56, .56));
  }
}
