package frc.robot.deploy;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class DeployRetractionRecoveryTest {
  private static RetractionAdvisory.Side side(double t, double position) {
    return new RetractionAdvisory.Side(position, 49, t, true);
  }
  private static DeployRetractionRecovery.Result tick(DeployRetractionRecovery r,
      double t, boolean auto, boolean stalled, double left, double right) {
    return r.update(t, true, auto, stalled, 12.75, side(t, left), side(t, right));
  }

  @Test void matchedAutoStowReleasesOnlyOnceThenRetriesWithoutLosingItsBudget() {
    var r = new DeployRetractionRecovery();
    var release = tick(r, 0, true, false, 11, 11.05);
    assertTrue(release.override());
    assertFalse(release.neutral());
    assertEquals(11.15, release.goalInches(), 1e-9);
    assertTrue(release.goalInches() - 11 <= .20);
    for (int i = 0; i < 6; i++) {
      var repeated = tick(r, i * .02, true, false, 11, 11.05);
      assertEquals(1, repeated.attempts(), "twice-per-loop same frames must not buy new attempts");
      assertEquals(11.15, repeated.goalInches(), 1e-9);
    }
    assertTrue(tick(r, .14, true, false, 11, 11.05).neutral());
    for (double t = .16; t <= .24; t += .02) release = tick(r, t, true, false, 11, 11.05);
    assertFalse(release.override());
    for (int i = 13; i <= 40; i++) {
      var retry = tick(r, i * .02, true, false, 11, 11.05);
      assertFalse(retry.override(), "an ordinary healthy retry cannot proactively repeat");
      assertEquals(1, retry.attempts());
    }
  }

  @Test void confirmedFreshStationaryLoadGetsAtMostTwoAttemptsDespiteContinuousRequests() {
    var r = new DeployRetractionRecovery();
    var advisory = new RetractionAdvisory();
    int starts = 0;
    boolean releasing = false;
    for (int i = 0; i < 150; i++) {
      double t = i * .02;
      var evidence = advisory.update(t, true, 7, side(t, 11), side(t, 11.05));
      var result = tick(r, t, false, evidence.stalled(), 11, 11.05);
      boolean next = result.override() && !result.neutral();
      if (next && !releasing) starts++;
      releasing = next;
      assertTrue(result.attempts() <= 2);
      if (i < 18) assertEquals(0, result.attempts(), "stall needs fresh observed dwell, not high current alone");
    }
    assertEquals(2, starts);
    assertEquals("RELEASE BUDGET EXHAUSTED", tick(r, 3, false, true, 11, 11.05).state());
  }

  @Test void severeRackHeadroomAlreadyClearAndNonStowContextsCannotRelease() {
    assertFalse(tick(new DeployRetractionRecovery(), 0, true, true, 7.3, 10.22).override());
    assertFalse(tick(new DeployRetractionRecovery(), 0, true, true, 12.7, 12.72).override());
    assertFalse(tick(new DeployRetractionRecovery(), 0, true, true, 10.4, 10.45).override(),
        "must not open a carriage already qualified to enter the bump");
    var boundary = new DeployRetractionRecovery();
    assertTrue(tick(boundary, 0, true, false, 10.51, 10.51).override());
    assertTrue(tick(boundary, .02, true, false, 10.49, 10.49).neutral(),
        "newly achieved partial clearance cancels an already active outward pulse");
    var r = new DeployRetractionRecovery();
    assertFalse(r.update(0, false, true, true, 12.75, side(0, 11), side(0, 11)).override(),
        "seven-inch score compaction is not full stow intent");
    assertFalse(tick(r, .02, false, false, 11, 11).override(), "teleop does not proactively release");
  }

  @Test void staleOrChangedFeedbackNeutralizesPulseAndFreshResumptionMustSettle() {
    var r = new DeployRetractionRecovery();
    assertTrue(tick(r, 0, true, false, 11, 11.05).override());
    var stale = r.update(.02, true, true, true, 12.75,
        new RetractionAdvisory.Side(11, 49, 0, false), side(.02, 11.05));
    assertTrue(stale.neutral());
    assertEquals(1, stale.attempts());
    assertTrue(tick(r, .04, true, true, 11, 11.05).neutral());
    assertTrue(tick(r, .08, true, true, 11, 11.05).neutral());
    assertFalse(tick(r, .14, true, true, 11, 11.05).override());
    assertEquals(1, tick(r, .16, true, true, 11, 11.05).attempts());
    r = new DeployRetractionRecovery();
    tick(r, 0, true, false, 11, 11.05);
    assertTrue(tick(r, .02, true, false, 10.8, 10.85).neutral(),
        "external inward movement cannot turn a small pulse into a larger outward excursion");
  }

  @Test void badClockCannotBuyAttemptsAndDisableExplicitlyRearms() {
    for (double bad : new double[] {.5, -.02, Double.NaN}) {
      var r = new DeployRetractionRecovery();
      tick(r, 0, true, false, 11, 11.05);
      var result = r.update(bad, true, true, true, 12.75, side(bad, 11), side(bad, 11.05));
      assertTrue(result.neutral());
      assertEquals(1, result.attempts());
      assertEquals(0, r.update(1, false, true, true, 12.75, side(1, 11), side(1, 11)).attempts());
      assertEquals(1, tick(r, 1.02, true, false, 11, 11.05).attempts());
    }
    var mode = new DeployRetractionRecovery();
    assertTrue(tick(mode, 0, true, false, 11, 11.05).override());
    var teleop = tick(mode, .02, false, false, 11, 11.05);
    assertFalse(teleop.override(), "an auto release cannot survive a mode transition");
    assertEquals(0, teleop.attempts());
  }
}
