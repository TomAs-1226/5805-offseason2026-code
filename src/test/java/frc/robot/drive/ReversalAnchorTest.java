package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.*;
import frc.lib.catalyst.autonomy.VelocityLimiter;
import org.junit.jupiter.api.Test;

class ReversalAnchorTest {
  private static final double FREE_SPEED = 4.020836;

  @Test void confirmedStationaryMotionDoesNotBrakeAnImaginaryRetainedCommand() {
    var limiter = new VelocityLimiter();
    limiter.reset(0, 4);
    var anchor = new ReversalAnchor();
    for (double capture : new double[] {1, 1.02, 1.04, 1.06}) {
      assertFalse(anchor.update(limiter, true, 0, 4, 0, .01, .01, true, FREE_SPEED, capture));
    }
    assertTrue(anchor.update(limiter, true, 0, -4, 0, .01, .01, true, FREE_SPEED, 1.08));
    assertArrayEquals(new double[] {0, .01}, limiter.velocity(), 0);
    var next = DriverVelocity.limit(limiter, .02, 0, -4, 10, 10.79, Double.POSITIVE_INFINITY);
    assertTrue(next[1] < 0, "actual rest can respond in one loop under the existing vector budget");
    assertTrue(Math.hypot(next[0], next[1] - .01) <= .02 * 10.79 + 1e-12);
    limiter.reset(0, 4);
    assertFalse(anchor.update(limiter, true, 0, -4, 0, .01, .01, true, FREE_SPEED, 1.10),
        "the same reversal cannot borrow another anchor even if the target is retained again");
  }

  @Test void aSingleQuietSpikeOrRepeatedCaptureCannotConfirmRest() {
    for (boolean duplicate : new boolean[] {false, true}) {
      var limiter = new VelocityLimiter();
      limiter.reset(0, 4);
      var anchor = new ReversalAnchor();
      if (duplicate) {
        for (int i = 0; i < 10; i++)
          anchor.update(limiter, true, 0, 4, 0, 0, .01, true, FREE_SPEED, 1);
      } else {
        anchor.update(limiter, true, 0, 4, 0, .01, .01, true, FREE_SPEED, 1);
        anchor.update(limiter, true, 0, 4, 0, 3.9, .01, true, FREE_SPEED, 1.02);
      }
      assertFalse(anchor.update(limiter, true, 0, -4, 0, 0, .01, true, FREE_SPEED,
          duplicate ? 1 : 1.04));
      assertEquals(4, limiter.velocity()[1], 0);
    }
  }

  @Test void stationaryConfirmationIsInvalidatedByStaleDisturbedFutureOrInterruptedSamples() {
    for (int fault = 0; fault < 6; fault++) {
      var limiter = new VelocityLimiter();
      limiter.reset(0, 4);
      var anchor = new ReversalAnchor();
      anchor.update(limiter, true, 0, 4, 0, 0, .01, true, FREE_SPEED, 1);
      anchor.update(limiter, true, 0, 4, 0, 0, .01, true, FREE_SPEED, 1.02);
      double capture = fault == 3 ? 1.5 : fault == 4 ? 1.01 : 1.04;
      double age = fault == 0 ? .101 : fault == 1 ? -.01 : .01;
      boolean trustworthy = fault != 2;
      double measuredX = fault == 5 ? Double.NaN : 0;
      anchor.update(limiter, true, 0, 4, measuredX, 0, age, trustworthy, FREE_SPEED, capture);
      assertFalse(anchor.update(limiter, true, 0, -4, 0, 0, .01, true, FREE_SPEED, capture + .02));
      assertEquals(4, limiter.velocity()[1], 0);
    }
  }

  @Test void stationaryShortcutExcludesAimingAutosAndNinetyDegreeTurnsAndPreservesScoringCap() {
    for (boolean normal : new boolean[] {false, true}) {
      var limiter = new VelocityLimiter();
      limiter.reset(0, 4);
      var anchor = new ReversalAnchor();
      for (int i = 0; i < 4; i++)
        anchor.update(limiter, normal, 0, 4, 0, 0, .01, true, FREE_SPEED, 1 + i * .02);
      assertFalse(anchor.update(limiter, normal, normal ? 4 : 0, normal ? 0 : -4,
          0, 0, .01, true, FREE_SPEED, 1.08));
      assertEquals(4, limiter.velocity()[1], 0);
    }
    var limiter = new VelocityLimiter();
    limiter.reset(2, 2);
    var anchor = new ReversalAnchor();
    for (int i = 0; i < 4; i++)
      anchor.update(limiter, true, 2, 2, 0, 0, .01, true, FREE_SPEED, 1 + i * .02);
    assertTrue(anchor.update(limiter, true, -2, -2, 0, 0, .01, true, FREE_SPEED, 1.08));
    var next = DriverVelocity.limit(limiter, .02, -2, -2, 10, 10.79, .75);
    assertEquals(.2, Math.hypot(next[0], next[1]), 1e-12,
        "diagonal launch spends one unchanged vector budget after the anchor");
    for (int i = 0; i < 30; i++) {
      var capped = DriverVelocity.limit(limiter, .02, -2, -2, 10, 10.79, .75);
      assertTrue(Math.hypot(capped[0], capped[1]) <= .75 + 1e-12);
    }
  }

  private ReversalAnchor primed(VelocityLimiter limiter, double x, double y) {
    var anchor = new ReversalAnchor();
    limiter.reset(x, y);
    assertFalse(anchor.update(limiter, true, x, y, x, y, .01, true, FREE_SPEED));
    return anchor;
  }

  @Test void unattainedTargetDoesNotAddPhantomBrakingTimeToAnOpposedReversal() {
    var limiter = new VelocityLimiter();
    var anchor = primed(limiter, 0, 4);
    assertTrue(anchor.update(limiter, true, 0, -4, 0, 1, .01, true, FREE_SPEED));
    double[] next = DriverVelocity.limit(limiter, .02, 0, -4, 10, 10.79,
        Double.POSITIVE_INFINITY);
    assertEquals(1 - .02 * 10.79, next[1], 1e-12,
        "same physical braking budget starts at actual motion, not unattained four-m/s command");
    int ticks = 1;
    while (limiter.velocity()[1] >= 0 && ticks < 30) {
      DriverVelocity.limit(limiter, .02, 0, -4, 10, 10.79, Double.POSITIVE_INFINITY);
      ticks++;
    }
    assertTrue(ticks <= 5, "one-m/s actual motion must not inherit a four-m/s braking delay");
    assertEquals(0, next[0], 0);
  }

  @Test void agreeingActualVelocityRetainsExactlyTheExistingLimiterBehavior() {
    var changed = new VelocityLimiter();
    var original = new VelocityLimiter();
    var anchor = primed(changed, 0, FREE_SPEED);
    original.reset(0, FREE_SPEED);
    for (int i = 0; i < 50; i++) {
      double[] actual = changed.velocity();
      assertFalse(anchor.update(changed, true, 0, -FREE_SPEED,
          actual[0], actual[1], .01, true, FREE_SPEED));
      assertArrayEquals(original.limit(.02, 0, -FREE_SPEED, 10, 10.79),
          DriverVelocity.limit(changed, .02, 0, -FREE_SPEED, 10, 10.79,
              Double.POSITIVE_INFINITY), 1e-12);
    }
  }

  @Test void reversalConsumesItsAnchorOnceEvenIfTheWheelsStillLag() {
    var limiter = new VelocityLimiter();
    var anchor = primed(limiter, 0, 4);
    assertTrue(anchor.update(limiter, true, 0, -4, 0, 1, .01, true, FREE_SPEED));
    limiter.reset(0, 4);
    assertFalse(anchor.update(limiter, true, 0, -4, 0, 1, .01, true, FREE_SPEED));
    assertEquals(4, limiter.velocity()[1], 0);
  }

  @Test void staleFutureInvalidOrDisturbedMotionCannotReanchor() {
    for (double[] sample : new double[][] {
        {0, 1, .101}, {0, 1, -.001}, {0, 1, Double.NaN},
        {Double.NaN, 1, .01}, {0, Double.POSITIVE_INFINITY, .01},
        {0, FREE_SPEED + .01, .01}, {0, -1, .01}, {1, 0, .01}, {0, 0, .01}}) {
      var limiter = new VelocityLimiter();
      var anchor = primed(limiter, 0, 4);
      assertFalse(anchor.update(limiter, true, 0, -4,
          sample[0], sample[1], sample[2], true, FREE_SPEED));
      assertEquals(4, limiter.velocity()[1], 0);
      assertFalse(anchor.update(limiter, true, 0, -4, 0, 1, .01, true, FREE_SPEED),
          "a later fresh sample does not retry the same reversal");
    }
    var limiter = new VelocityLimiter();
    var anchor = primed(limiter, 0, 4);
    assertFalse(anchor.update(limiter, true, 0, -4, 0, 1, .01, false, FREE_SPEED));
  }

  @Test void smallCenterNoiseAimAndNonTeleopNeverUseThisNormalDriveAnchor() {
    var limiter = new VelocityLimiter();
    var anchor = primed(limiter, 0, 4);
    for (int i = 0; i < 10; i++) {
      assertFalse(anchor.update(limiter, true, 0, i % 2 == 0 ? -.2 : .2,
          0, 1, .01, true, FREE_SPEED));
    }
    assertFalse(anchor.update(limiter, false, 0, -4, 0, 1, .01, true, FREE_SPEED));
    assertFalse(anchor.update(limiter, true, 0, -4, 0, 1, .01, true, FREE_SPEED));
    assertEquals(4, limiter.velocity()[1], 0);
  }

  @Test void rightAngleChangeAndNearMatchingSpeedsDoNotReanchor() {
    var limiter = new VelocityLimiter();
    var anchor = primed(limiter, 0, 4);
    assertFalse(anchor.update(limiter, true, 4, 0, 0, 1, .01, true, FREE_SPEED));
    double[] next = DriverVelocity.limit(limiter, .02, 4, 0, 10, 10.79,
        Double.POSITIVE_INFINITY);
    assertTrue(Math.hypot(next[0], next[1] - 4) <= 10.79 * .02 + 1e-12);
    anchor = primed(limiter, 0, 4);
    assertFalse(anchor.update(limiter, true, 0, -4, 0, 3.8, .01, true, FREE_SPEED));
  }

  @Test void diagonalReversalSpendsOneVectorBudgetAndKeepsTheScoringCap() {
    var limiter = new VelocityLimiter();
    var anchor = primed(limiter, 2, 2);
    assertTrue(anchor.update(limiter, true, -2, -2, .7, .7, .01, true, FREE_SPEED));
    double[] next = DriverVelocity.limit(limiter, .02, -2, -2, 10, 10.79,
        Double.POSITIVE_INFINITY);
    assertEquals(.02 * 10.79, Math.hypot(next[0] - .7, next[1] - .7), 1e-12);
    assertEquals(next[0], next[1], 1e-12);
    // Scoring is excluded by the caller; its existing retained-command cap still wins immediately.
    assertFalse(anchor.update(limiter, false, 2, 2, .1, .1, .01, true, FREE_SPEED));
    double[] scoring = DriverVelocity.limit(limiter, .02, 2, 2, 9, 10, .75);
    assertTrue(Math.hypot(scoring[0], scoring[1]) <= .75 + 1e-12);
  }
}
