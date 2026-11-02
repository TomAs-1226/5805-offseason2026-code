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
  @Test void unknownFeedbackOrInvalidThresholdCannotBeKnownEmpty() {
    for (double threshold : new double[] {0, -.1, Double.NaN, Double.POSITIVE_INFINITY}) {
      var value = HopperFuelSensor.occupancy(true, true, true, .2, threshold);
      assertFalse(value.valid());
      assertFalse(value.present());
    }
    for (double distance : new double[] {0, -.1, Double.NaN, Double.POSITIVE_INFINITY})
      assertFalse(HopperFuelSensor.occupancy(true, true, true, distance, .55).valid());
    assertFalse(HopperFuelSensor.occupancy(false, true, true, .64, .55).valid());
    assertFalse(HopperFuelSensor.occupancy(true, false, true, .64, .55).valid());
    assertFalse(HopperFuelSensor.occupancy(true, true, false, .64, .55).valid());
    var empty = HopperFuelSensor.occupancy(true, true, true, .64, .55);
    assertTrue(empty.valid());
    assertFalse(empty.present());
    var loaded = HopperFuelSensor.occupancy(true, true, true, .2, .55);
    assertTrue(loaded.valid());
    assertTrue(loaded.present());
  }
}
