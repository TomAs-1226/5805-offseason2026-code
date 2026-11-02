package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class SlowHeadingReferenceTest {
  @Test void slowLoopsKeepTheBoundedHeadingReferenceStable() {
    for (double dt : new double[] {.02, .08, .095}) {
      HeadingTracker t = new HeadingTracker();
      t.config().bandwidthRadps(12).maxAccelRadps2(60);
      t.setControlApplied(false);
      for (int i = 0; i < 150; i++) {
        t.updateMeasuredMotion(i * dt, 7, 4, 0, 0, 0, 0, 10, 7);
        assertTrue(Math.abs(t.referenceAccelRadps2()) <= 60 + 1e-9);
      }
      assertEquals(Math.PI / 4, t.referenceRad(), Math.toRadians(1.2), "period " + dt);
      assertEquals(0, t.referenceRateRadps(), .01, "no sustained reference oscillation: period " + dt);
    }
  }
}
