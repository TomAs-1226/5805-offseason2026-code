package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class ShuttleMotionTest {
  @Test void cachedZeroCannotClaimStationaryAfterNativeFrameOrGyroBecomesUnknown() {
    for (double age : new double[] {-.001, .10001, Double.NaN, Double.POSITIVE_INFINITY}) {
      var observed = ShuttleMotion.observe(true, age, 0, 0, 0);
      assertTrue(Double.isNaN(observed.speedMps()));
      assertTrue(Double.isNaN(observed.turnRateRadps()));
    }
    assertTrue(Double.isNaN(ShuttleMotion.observe(false, 0, 0, 0, 0).speedMps()));
    assertTrue(Double.isNaN(ShuttleMotion.observe(true, 0, 0, 0, Double.NaN).speedMps()));
    assertTrue(Double.isNaN(ShuttleMotion.observe(true, 0, Double.NaN, 0, 0).speedMps()));
  }
  @Test void freshTranslationAndGyroAreReportedWithoutInventingStationarityOrFilteringMotion() {
    assertEquals(new ShuttleMotion(0, 0), ShuttleMotion.observe(true, .1, 0, 0, 0));
    var moving = ShuttleMotion.observe(true, .02, .3, .4, -.5);
    assertEquals(.5, moving.speedMps(), 1e-12);
    assertEquals(-.5, moving.turnRateRadps(), 1e-12);
  }
}
