package frc.robot.managers;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class ScoreAgitationTest {
  @Test void passesTheFormerMidpointWithoutWaitingReopeningOrChangingPace() {
    var p = new ScoreAgitation(11.8, 7, .65);
    double speed = 4.8 / .65 * .85;
    assertEquals(speed, p.targetSpeedInchesPerSecond(), 1e-9);
    double before = p.update(.4, 11.8, 11.8, true);
    double after = p.update(.1, 11.8, 11.8, true);
    assertTrue(before > 8.92 && after < 8.92, "cross the former reset point even with lagging feedback");
    assertEquals(speed * .1, before - after, 1e-9);
    assertEquals(ScoreAgitation.Phase.INWARD, p.phase());
    assertEquals(speed, p.targetSpeedInchesPerSecond(), 1e-9);
    assertFalse(p.reopened());
    assertEquals(7, p.update(.3, 8, 8, true), 1e-9);
    assertTrue(p.complete());
    assertEquals(0, p.targetSpeedInchesPerSecond());
    for (int i = 0; i < 200; i++) assertEquals(7, p.update(.02, 11.8, 11.8, true), 1e-9);
  }

  @Test void pairedLagStaleOrDisagreeingFeedbackNeverAddsAMidpointPauseOrOutwardTarget() {
    for (int feedback = 0; feedback < 3; feedback++) {
      var p = new ScoreAgitation(11.8, 7, .65);
      double previous = 11.8;
      for (int i = 0; i < 50; i++) {
        double goal = p.update(.02, 11.8, feedback == 1 ? 7 : 11.8, feedback != 2);
        assertTrue(goal >= 7 && goal <= previous, "the target is always bounded and inward");
        if (!p.complete()) assertTrue(goal < previous, "there is no autonomous midpoint wait");
        previous = goal;
      }
      assertEquals(7, previous, 1e-9);
      assertFalse(p.reopened());
    }
  }

  @Test void readinessPausePreservesProgressAndResumesAtTheSameInwardPace() {
    var p = new ScoreAgitation(11.8, 7, .65);
    double paused = p.update(.3, 10, 10, true);
    for (int i = 0; i < 50; i++) assertEquals(paused, p.update(0, 8, 8, true), 1e-9);
    assertEquals(paused, p.update(Double.NaN, 8, 8, true), 1e-9);
    assertEquals(paused, p.update(-1, 8, 8, true), 1e-9);
    assertEquals(paused - (4.8 / .65) * .85 * .1, p.update(.1, 8, 8, true), 1e-9);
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

  @Test void shortStrokeRetainsItsCapturedStartAndSafeEndpoint() {
    var p = new ScoreAgitation(7.3, 7, .65);
    assertEquals(7.3, p.update(0, 7.3, 7.3, true), 1e-9);
    double previous = 7.3;
    for (int i = 0; i < 50; i++) {
      double goal = p.update(.02, 7.3, 7.3, true);
      assertTrue(goal >= 7 && goal <= previous);
      previous = goal;
    }
    assertEquals(7, previous, 1e-9);
  }
}
