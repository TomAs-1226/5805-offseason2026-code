package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class BumpGateTest {

  @Test
  void aTiltedMountIsLevelNotABump() {
    BumpGate g = new BumpGate();
    // A Pigeon mounted 7 degrees off reads 7 degrees on flat carpet while disabled.
    for (int i = 0; i < 50; i++) {
      g.update(i * 0.02, 7.0, -1.0, false);
    }
    assertFalse(g.update(1.0, 7.0, -1.0, true), "7 degrees of mount is level");
    assertEquals(1.0, g.speedFactor(4.0));
  }

  @Test
  void aBumpCapsUntilLevelForAMoment() {
    BumpGate g = new BumpGate();
    g.update(0.0, 0.0, 0.0, false);
    assertTrue(g.update(1.00, 0.0, 9.0, true), "rolled 9 degrees: on the bump");
    assertEquals(1.5 / 4.0, g.speedFactor(4.0), 1e-9);
    assertTrue(g.update(1.10, 0.0, 4.0, true), "between the thresholds: still on it");
    assertTrue(g.update(1.20, 0.0, 1.0, true), "level, but not for long enough");
    assertTrue(g.update(1.40, 1.0, 0.0, true));
    assertFalse(g.update(1.51, 0.5, 0.0, true), "level for 0.31 s: released");
    assertEquals(1.0, g.speedFactor(4.0));
  }

  @Test
  void aTiltAgainRestartsTheLevelClock() {
    BumpGate g = new BumpGate();
    g.update(0.0, 0.0, 0.0, false);
    g.update(1.0, 8.0, 0.0, true);
    g.update(1.1, 1.0, 0.0, true);
    g.update(1.2, 7.0, 0.0, true);
    g.update(1.35, 1.0, 0.0, true);
    assertTrue(g.update(1.5, 1.0, 0.0, true), "only 0.15 s level since the last tilt");
    assertFalse(g.update(1.7, 1.0, 0.0, true));
  }

  @Test
  void disablingClearsIt() {
    BumpGate g = new BumpGate();
    g.update(0.0, 0.0, 0.0, false);
    g.update(1.0, 10.0, 0.0, true);
    assertFalse(g.update(1.1, 10.0, 0.0, false));
    assertFalse(g.onBump());
  }
}
