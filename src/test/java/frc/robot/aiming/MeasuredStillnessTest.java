package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class MeasuredStillnessTest {
  @Test void signedWheelAndGyroNoiseCanBeQuietButConstantCreepAndRotationCannot() {
    MeasuredStillness noise = new MeasuredStillness();
    for (int i = 0; i < 150; i++) {
      double sign = i % 2 == 0 ? 1 : -1;
      boolean still = noise.observe(i * .02, i * .02, sign * .025, sign * .018, sign * .015);
      if (i >= 25) assertTrue(still, "alternating encoder/gyro noise has zero net motion");
    }
    for (double[] moving : new double[][] {{.02, 0, 0}, {0, -.02, 0}, {.09, 0, 0}, {0, 0, .06}}) {
      MeasuredStillness motion = new MeasuredStillness();
      for (int i = 0; i < 150; i++)
        assertFalse(motion.observe(i * .02, i * .02, moving[0], moving[1], moving[2]),
            "real signed motion must not become a stationary reference");
    }
  }

  @Test void aSlowReversalIsNotStationaryJustBecauseItsSignedWindowPassesThroughZero() {
    MeasuredStillness motion = new MeasuredStillness();
    for (int i = 0; i < 60; i++) {
      double vy = i < 30 ? .02 : -.02;
      assertFalse(motion.observe(i * .02, i * .02, 0, vy, 0));
    }
    for (int i = 60; i < 100; i++) {
      boolean still = motion.observe(i * .02, i * .02, 0, 0, 0);
      if (i >= 85) assertTrue(still, "actual stop can quiet after consistent fresh evidence");
    }
  }

  @Test void uniqueElapsedSensorTimeRatherThanControlLoopCountQualifiesRest() {
    MeasuredStillness repeated = new MeasuredStillness();
    for (int i = 0; i < 100; i++)
      assertFalse(repeated.observe(i * .001, 100, 0, 0, 0), "one cached sample is not100 observations");
    MeasuredStillness irregular = new MeasuredStillness();
    double time = 100;
    for (int i = 0; i < 16; i++) {
      time += new double[] {.008, .032, .016, .024}[i % 4];
      boolean still = irregular.observe(time - 100, time, 0, 0, 0);
      if (i >= 14) assertTrue(still, "native and controller clocks need not have the same epoch");
    }
    assertFalse(irregular.observe(.6, time, 0, 0, 0), "stale retained zero cannot maintain rest evidence");
  }

  @Test void resetsBackwardsTimeGapsAndInvalidFramesRequireNewEvidence() {
    MeasuredStillness motion = new MeasuredStillness();
    for (int i = 0; i <= 20; i++) motion.observe(i * .02, i * .02, 0, 0, 0);
    assertTrue(motion.observe(.42, .42, 0, 0, 0));
    assertFalse(motion.observe(.44, .20, 0, 0, 0), "backward sensor clock invalidates window");
    for (int i = 0; i <= 20; i++) motion.observe(1 + i * .02, 1 + i * .02, 0, 0, 0);
    assertTrue(motion.observe(1.42, 1.42, 0, 0, 0));
    assertFalse(motion.observe(1.44, 1.44, Double.NaN, 0, 0));
    for (int i = 0; i <= 20; i++) motion.observe(2 + i * .02, 2 + i * .02, 0, 0, 0);
    motion.reset();
    assertFalse(motion.observe(2.42, 2.42, 0, 0, 0), "measurement-source change clears evidence");
  }
}
