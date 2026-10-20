package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

/** Sensor-noise rejection must not turn a real slow moving shot into repeated stop/catch-up turns. */
class HeadingTrackerResponsivenessTest {
  @Test void aRealStartLeavesQuietControlPromptlyWhileRawLeadUpdatesOnTheFirstSample() {
    for (double speed : new double[] {.02, .09}) {
      HeadingTracker tracker = new HeadingTracker();
      tracker.setControlApplied(false);
      tracker.setTimeOfFlight(d -> 1);
      for (int i = 0; i < 75; i++)
        tracker.updateMeasuredMotion(i * .02, 7, 4, 0, 0, 0, 0, 10, 4);
      assertTrue(tracker.measuredZeroMotionConfirmed());
      double firstResponse = Double.NaN, y = 4;
      for (int i = 75; i < 100; i++) {
        y += speed * .02;
        tracker.updateMeasuredMotion(i * .02, 7, y, tracker.referenceRad(),
            tracker.referenceRateRadps(), 0, speed, 10, 4);
        if (i == 75) {
          assertEquals(4 - speed, tracker.aim().aimY(), 1e-12,
              "stillness certification must not delay or average the physical lead");
          assertFalse(tracker.onTargetIn(.15, .0001), "quiet output must not certify the changed raw shot");
        }
        if (!Double.isFinite(firstResponse) && Math.abs(tracker.referenceRateRadps()) > 1e-6)
          firstResponse = i * .02 - 1.5;
      }
      System.out.printf("SOTF start %.3f m/s: referenceResponseSeconds=%.6f%n", speed, firstResponse);
      assertTrue(Double.isFinite(firstResponse) && firstResponse <= .10 + 1e-9,
          "noise evidence must release a real slow start within100ms");
    }
  }

  @Test void aRealSlowStrafeTracksContinuouslyOnBothSidesOfTheOldStationaryThreshold() {
    for (double speed : new double[] {.02, -.02, .09, -.09, .099, .101}) {
      HeadingTracker tracker = new HeadingTracker();
      tracker.setControlApplied(false); // Isolate reference generation from unknown hardware dynamics.
      tracker.setTimeOfFlight(d -> 1.0);
      tracker.setShooterExit(.286, 0);
      for (int i = 0; i < 75; i++)
        tracker.updateMeasuredMotion(i * .02, 7, 4, 0, 0, 0, 0, 10, 4);
      double y = 4, worstError = 0, worstRateError = 0;
      int frozen = 0;
      for (int i = 75; i < 475; i++) {
        y += speed * .02;
        double heading = tracker.referenceRad(), gyro = tracker.referenceRateRadps();
        tracker.updateMeasuredMotion(i * .02, 7, y, heading, gyro, 0, speed, 10, 4);
        if (i >= 225) { // Three seconds after the change; measure sustained tracking, not acquisition.
          worstError = Math.max(worstError, Math.abs(tracker.aimErrorRad()));
          worstRateError = Math.max(worstRateError,
              Math.abs(tracker.referenceRateRadps() - tracker.aim().rateRadps()));
          if (Math.abs(tracker.referenceRateRadps()) < 1e-6) frozen++;
        }
      }
      System.out.printf("SOTF creep %.3f m/s: frozen=%d worstErrorDeg=%.6f rateError=%.6f%n",
          speed, frozen, Math.toDegrees(worstError), worstRateError);
      assertEquals(0, frozen, "real creep must never repeatedly freeze the reference: speed " + speed);
      assertTrue(worstError < Math.toRadians(.3), "smooth slow-motion tracking error " + speed);
      assertTrue(worstRateError < .005, "continuous slow-motion tracking rate " + speed);
    }
  }
}
