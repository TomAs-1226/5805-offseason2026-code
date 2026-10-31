package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class BumpWatchdogTest {
  private static PathFollower.Output path(double vx, boolean gate) {
    return new PathFollower.Output(vx, 0, -90, false, 1, 0, false, gate);
  }
  private static final BumpTraversal.Result HELD = new BumpTraversal.Result(0, 0, -90, false, false, false);

  @Test void briefGuardHoldsPassThroughUnchanged() {
    var dog = new BumpWatchdog();
    for (int i = 0; i < 45; i++) {
      assertSame(HELD, dog.filter(HELD, path(3.4, false), i * .02), "holds under 1 s keep the guard's answer");
    }
    var moving = new BumpTraversal.Result(-2, .1, -90, false, false, true);
    assertSame(moving, dog.filter(moving, path(3.4, false), .92), "motion resets the hold");
    for (int i = 0; i < 45; i++) assertSame(HELD, dog.filter(HELD, path(3.4, false), 1 + i * .02));
    assertFalse(dog.forced());
  }

  @Test void gateWaitsAndStationaryPathsNeverCount() {
    var dog = new BumpWatchdog();
    for (int i = 0; i < 200; i++) {
      assertSame(HELD, dog.filter(HELD, path(3.4, true), i * .02), "a closed gate (trench tuck) is never forced");
    }
    for (int i = 200; i < 400; i++) {
      assertSame(HELD, dog.filter(HELD, path(.1, false), i * .02), "the path itself is stopping");
    }
    assertFalse(dog.forced());
  }

  @Test void aHeldMovingPathIsForcedOntoTheAuthoredPathAndCanShoot() {
    // 2026-10-30 match: guard held 0 m/s for 10 s while the path asked for 3.4 m/s.
    var dog = new BumpWatchdog();
    BumpTraversal.Result r = HELD;
    for (int i = 0; i <= 50; i++) r = dog.filter(HELD, path(-3.4, false), i * .02);
    assertTrue(dog.forced());
    assertEquals(-3.4, r.vx(), 1e-9);
    assertTrue(r.shotAllowed());assertTrue(r.completionAllowed());
    var stillForced = dog.filter(HELD, path(-2.0, false), 1.2);
    assertEquals(-2.0, stillForced.vx(), 1e-9, "stays forced for the rest of the leg");
    var gate = dog.filter(HELD, path(-2.0, true), 1.22);
    assertEquals(0, gate.vx(), 1e-9, "even when forced, a closed gate still holds");
  }
}
