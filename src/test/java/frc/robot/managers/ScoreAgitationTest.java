package frc.robot.managers;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class ScoreAgitationTest {
  @Test void confirmedHalfwayReopenAndSecondPassUseExactlyOneFasterFinish() {
    var p = new ScoreAgitation(11.8, 7, .65);
    double firstSpeed = p.targetSpeedInchesPerSecond();
    assertEquals(9.4, p.update(.325, 9.4, 9.4, true), 1e-9);
    assertEquals(ScoreAgitation.Phase.REOPEN, p.phase());
    assertEquals(9.525, p.update(.06, 9.4, 9.4, true), 1e-9);
    assertEquals(9.65, p.update(.06, 9.525, 9.525, true), 1e-9);
    assertFalse(p.reopened(), "target arrival alone cannot prove physical movement");
    assertEquals(9.65, p.update(.02, 9.65, 9.65, true), 1e-9);
    assertTrue(p.reopened());
    assertEquals(firstSpeed * 1.5, p.targetSpeedInchesPerSecond(), 1e-9);
    assertEquals(9.65 - firstSpeed * 1.5 * .1, p.update(.1, 9.65, 9.65, true), 1e-9);
    assertEquals(7, p.update(1, 8, 8, true), 1e-9);
    assertTrue(p.complete());
    for (int i = 0; i < 200; i++) assertEquals(7, p.update(.02, 7, 7, true), 1e-9);
  }

  @Test void laggingFirstPassMustArriveBeforeTheOutwardTargetBegins() {
    var p = new ScoreAgitation(11.8, 7, .65);
    assertEquals(9.4, p.update(.325, 10.5, 10.5, true), 1e-9);
    assertEquals(ScoreAgitation.Phase.WAIT_FIRST, p.phase());
    assertEquals(9.4, p.update(.1, 10, 10, true), 1e-9);
    assertEquals(9.4, p.update(.1, 9.4, 9.4, true), 1e-9);
    assertEquals(ScoreAgitation.Phase.REOPEN, p.phase());
    assertEquals(9.525, p.update(.06, 9.4, 9.4, true), 1e-9);
  }

  @Test void aBoundFirstPassTimesOutWithoutAnyOutwardStroke() {
    var p = new ScoreAgitation(11.8, 7, .65);
    double previous = 11.8;
    for (int i = 0; i < 100; i++) {
      double next = p.update(.02, 11.8, 11.8, true);
      assertTrue(next <= previous + 1e-9);
      assertTrue(next >= 7);
      previous = next;
    }
    assertEquals(7, previous, 1e-9);
    assertEquals("FIRST PASS NOT CONFIRMED", p.skippedReason());
    assertFalse(p.reopened());
  }

  @Test void quarterInchArrivalToleranceCannotPretendTheCarriageReopened() {
    var p = new ScoreAgitation(11.8, 7, .65);
    p.update(.325, 9.4, 9.4, true);
    assertEquals(9.65, p.update(.12, 9.4, 9.4, true), 1e-9);
    assertFalse(p.reopened());
    assertEquals(9.65, p.update(.2, 9.4, 9.4, true), 1e-9);
    assertEquals(9.4, p.update(.16, 9.4, 9.4, true), 1e-9);
    assertEquals("REOPEN MOVEMENT NOT CONFIRMED", p.skippedReason());
    assertEquals(7, p.update(1, 9.4, 9.4, true), 1e-9);
  }

  @Test void staleOrSingleSideProgressCancelsTheOutwardPhaseAndNeverRetriesIt() {
    for (boolean stale : new boolean[] {false, true}) {
      var p = new ScoreAgitation(11.8, 7, .65);
      p.update(.325, 9.4, 9.4, true);
      p.update(.06, 9.4, 9.4, true);
      assertEquals(9.4, p.update(.02, 9.65, stale ? 9.65 : 9.4, !stale), 1e-9);
      assertFalse(p.reopened());
      assertEquals(7, p.update(1, 9.65, 9.65, true), 1e-9);
      assertEquals(7, p.update(3, 11.8, 11.8, true), 1e-9);
    }
  }

  @Test void activeTimePausePreservesEveryPhaseAndItsConfirmationBudget() {
    var p = new ScoreAgitation(11.8, 7, .65);
    p.update(.325, 10, 10, true);
    for (int i = 0; i < 50; i++) assertEquals(9.4, p.update(0, 10, 10, true), 1e-9);
    assertEquals(ScoreAgitation.Phase.WAIT_FIRST, p.phase());
    p.update(.02, 9.4, 9.4, true);
    double out = p.update(.06, 9.4, 9.4, true);
    for (int i = 0; i < 50; i++) assertEquals(out, p.update(0, 9.4, 9.4, true), 1e-9);
    p.update(.06, out, out, true);
    for (int i = 0; i < 50; i++) assertEquals(9.65, p.update(0, out, out, true), 1e-9);
    p.update(.02, 9.65, 9.65, true);
    double inward = p.update(.04, 9.65, 9.65, true);
    for (int i = 0; i < 50; i++) assertEquals(inward, p.update(0, inward, inward, true), 1e-9);
    assertEquals(ScoreAgitation.Phase.SECOND_IN, p.phase());
  }

  @Test void invalidDurationOrAlreadyTuckedStartNeverOpensTheCarriage() {
    for (double time : new double[] {0, -1, Double.NaN, Double.POSITIVE_INFINITY}) {
      var p = new ScoreAgitation(11.8, 7, time);
      assertEquals(7, p.update(.5, 11.8, 11.8, true), 1e-9);
      assertTrue(p.complete());
    }
    for (double start : new double[] {7, 7.05, 7.10}) {
      var p = new ScoreAgitation(start, 7, .65);
      assertEquals(7, p.update(2, start, start, true), 1e-9);
      assertFalse(p.reopened());
    }
  }

  @Test void shortStrokeReopenStaysInsideItsCapturedStartingPosition() {
    var p = new ScoreAgitation(7.3, 7, .65);
    assertEquals(7.15, p.update(.325, 7.15, 7.15, true), 1e-9);
    assertEquals(7.3, p.update(.12, 7.15, 7.15, true), 1e-9);
    assertEquals(7.3, p.update(.02, 7.3, 7.3, true), 1e-9);
    assertTrue(p.reopened());
    for (int i = 0; i < 50; i++) {
      double goal = p.update(.02, 7.3, 7.3, true);
      assertTrue(goal >= 7 && goal <= 7.3);
    }
    assertEquals(7, p.update(0, 7, 7, true), 1e-9);
  }
}
