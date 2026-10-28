package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class MeasuredReferenceSmoothingTest {
    private static HeadingTracker tracker(double smoothing) {
        HeadingTracker tracker = new HeadingTracker();
        tracker.config().observerS(0).velocitySmoothingS(smoothing);
        tracker.setShooterExit(.286, 0);
        tracker.setTimeOfFlight(d -> .9);
        return tracker;
    }

    @Test
    void movingCameraAndMeasuredMotionNoiseProduceLessReferenceAndFeedforwardRipple() {
        HeadingTracker smooth = tracker(.1), unsmoothed = tracker(0);
        double smoothFf = 0, rawFf = 0, smoothRate = 0, rawRate = 0;
        double previousSmoothFf = 0, previousRawFf = 0, previousSmoothRate = 0, previousRawRate = 0;
        for (int i = 0; i < 300; i++) {
            double now = i * .02;
            double sign = i < 75 ? 0 : i % 2 == 0 ? 1 : -1;
            double x = 7 + .25 * now, y = 4 + sign * .06;
            double vx = .25 + sign * .08, vy = sign * .06, gyro = sign * .04;
            double heading = i == 0 ? 0 : smooth.referenceRad();
            smooth.updateMeasuredMotion(now, x, y, heading, gyro, vx, vy, 12, 4, 500 + now);
            unsmoothed.updateMeasuredMotion(now, x, y, heading, gyro, vx, vy, 12, 4, 500 + now);
            HeadingTracker.Aim physical = HeadingTracker.solve(x, y, heading, vx, vy, gyro, 12, 4,
                    d -> .9, .286, 0);
            assertEquals(physical.headingRad(), smooth.aim().headingRad(), 1e-7,
                    "raw solve must retain the actual pose and motion");
            if (i > 100) {
                smoothFf += Math.pow(smooth.feedforwardRadps() - previousSmoothFf, 2);
                rawFf += Math.pow(unsmoothed.feedforwardRadps() - previousRawFf, 2);
                smoothRate += Math.pow(smooth.referenceRateRadps() - previousSmoothRate, 2);
                rawRate += Math.pow(unsmoothed.referenceRateRadps() - previousRawRate, 2);
            }
            previousSmoothFf = smooth.feedforwardRadps(); previousRawFf = unsmoothed.feedforwardRadps();
            previousSmoothRate = smooth.referenceRateRadps(); previousRawRate = unsmoothed.referenceRateRadps();
        }
        assertTrue(smoothFf < rawFf * .25, "feedforward ripple energy " + smoothFf + " vs " + rawFf);
        assertTrue(smoothRate < rawRate * .25, "reference-rate ripple energy " + smoothRate + " vs " + rawRate);
    }

    @Test
    void constantMeasuredTravelHasTheSameReferenceAsUnfilteredTravel() {
        HeadingTracker smooth = tracker(.1), unsmoothed = tracker(0);
        for (int i = 0; i < 200; i++) {
            double now = i * .02;
            double heading = i == 0 ? -.1 : smooth.referenceRad();
            smooth.updateMeasuredMotion(now, 7 + .3 * now, 3 + .4 * now, heading, .05, .3, .4, 12, 4);
            unsmoothed.updateMeasuredMotion(now, 7 + .3 * now, 3 + .4 * now, heading, .05, .3, .4, 12, 4);
            assertEquals(unsmoothed.referenceRad(), smooth.referenceRad(), 1e-10);
            assertEquals(unsmoothed.feedforwardRadps(), smooth.feedforwardRadps(), 1e-10);
        }
    }

    @Test
    void actualReversalImmediatelyChangesRawLeadAndRevokesReadiness() {
        HeadingTracker tracker = tracker(.1);
        double heading = HeadingTracker.solve(7, 4, 0, 0, .6, 0, 12, 4, d -> .9, .286, 0).headingRad();
        for (int i = 0; i < 100; i++) {
            double now = i * .02;
            tracker.updateMeasuredMotion(now, 7, 4 + .6 * now, heading, 0, 0, .6, 12, 4);
            heading = tracker.referenceRad();
        }
        assertTrue(tracker.onTargetIn(0, Math.toRadians(1)));
        double previousReference = tracker.referenceRad();
        tracker.updateMeasuredMotion(2, 7, 5.2, heading, 0, 0, -.6, 12, 4);
        assertTrue(tracker.aim().aimY() > 4.53, "reversal must immediately reverse the full raw lead");
        assertFalse(tracker.onTargetIn(.15, Math.toRadians(1)), "smoothing cannot certify the previous aim");
        assertTrue(Math.abs(tracker.referenceRad() - previousReference) < .02, "reference remains bounded");
        assertTrue(Math.abs(tracker.referenceAccelRadps2()) <= 12 + 1e-9);
        assertTrue(Math.abs(tracker.feedforwardRadps()) <= 3 + 1e-9);
    }

    @Test
    void repeatedSensorFramesCannotRestartReadinessAfterExpiring() {
        HeadingTracker tracker = tracker(.1);
        tracker.updateMeasuredMotion(0, 7, 4, 0, 0, .5, 0, 12, 4, 100);
        for (int i = 1; i <= 10; i++) {
            tracker.updateMeasuredMotion(i * .02, 7 + .5 * i * .02, 4, 0, 0, .5, 0, 12, 4, 100);
            if (i >= 6) {
                assertNull(tracker.aim());
                assertFalse(tracker.onTargetIn(.15, .1));
            }
        }
        tracker.updateMeasuredMotion(.22, 8, 4, 0, 0, -.5, 0, 12, 4, 100.02);
        assertNotNull(tracker.aim());
        tracker.measurementBasisChanged();
        tracker.updateMeasuredMotion(.24, 8, 4, 0, 0, -.5, 0, 12, 4, 1);
        assertNotNull(tracker.aim(), "source change deliberately rebases the sensor clock");
        tracker.updateMeasuredMotion(.26, 8, 4, 0, 0, -.5, 0, 12, 4, Double.NaN);
        assertNull(tracker.aim());
    }
}
