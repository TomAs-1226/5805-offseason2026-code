package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class AimReferenceFilterTest {
    @Test
    void constantMotionHasNoAdditionalPositionOrVelocityLagAtIrregularSampleIntervals() {
        AimReferenceFilter filter = new AimReferenceFilter();
        double now = 0;
        for (int i = 0; i < 120; i++) {
            now += new double[] {.01, .04, .02}[i % 3];
            // Sensor and controller clocks deliberately have distinct origins.
            var state = filter.update(now, now + 500, 7 + .4 * now, 4 - .6 * now, .4, -.6, .2, .1);
            assertNotNull(state);
            assertEquals(7 + .4 * now, state.x(), 1e-12);
            assertEquals(4 - .6 * now, state.y(), 1e-12);
            assertEquals(.4, state.vx(), 1e-12);
            assertEquals(-.6, state.vy(), 1e-12);
            assertEquals(.2, state.omega(), 1e-12);
        }
    }

    @Test
    void alternatingCameraOffsetsAreSmoothedWithoutDelayingTravel() {
        AimReferenceFilter filter = new AimReferenceFilter();
        double worst = 0;
        for (int i = 0; i < 200; i++) {
            double now = i * .02;
            double offset = i < 25 ? 0 : i % 2 == 0 ? .06 : -.06;
            var state = filter.update(now, now, 7 + .6 * now, 4 + offset, .6, 0, 0, .1);
            assertEquals(7 + .6 * now, state.x(), 1e-12);
            if (i > 50) worst = Math.max(worst, Math.abs(state.y() - 4));
        }
        assertTrue(worst < .01, "camera alternation retained " + worst + " m of ripple");
    }

    @Test
    void duplicateFramesOnlyPredictAndCannotRefreshTheStaleBudget() {
        AimReferenceFilter filter = new AimReferenceFilter();
        filter.update(0, 100, 7, 4, .6, 0, 0, .1);
        for (int i = 1; i <= 5; i++) {
            var state = filter.update(i * .02, 100, 50, 50, 9, 9, 9, .1);
            assertNotNull(state);
            assertEquals(7 + .6 * i * .02, state.x(), 1e-12);
            assertEquals(4, state.y(), 1e-12);
            assertEquals(.6, state.vx(), 1e-12);
            assertEquals(0, state.omega(), 1e-12);
        }
        assertNull(filter.update(.12, 100, 7, 4, .6, 0, 0, .1));
        assertNull(filter.update(.14, 100, 7, 4, .6, 0, 0, .1));
        assertNotNull(filter.update(.16, 100.02, 7, 4, .6, 0, 0, .1));
    }

    @Test
    void invalidBackwardsAndGappedFramesDiscardOldFilterState() {
        for (int failure = 0; failure < 3; failure++) {
            AimReferenceFilter filter = new AimReferenceFilter();
            filter.update(0, 100, 7, 4, .6, 0, 0, .1);
            var bad = switch (failure) {
                case 0 -> filter.update(.02, 100.02, Double.NaN, 4, .6, 0, 0, .1);
                case 1 -> filter.update(.02, 99.99, 7, 4, .6, 0, 0, .1);
                default -> filter.update(.12, 100.12, 7, 4, .6, 0, 0, .1);
            };
            assertNull(bad);
            var recovered = filter.update(.14, 100.14, 8, 5, -.6, 0, -.2, .1);
            assertEquals(8, recovered.x(), 0);
            assertEquals(5, recovered.y(), 0);
            assertEquals(-.6, recovered.vx(), 0);
            assertEquals(-.2, recovered.omega(), 0);
            filter.reset();
            assertNotNull(filter.update(.16, 1, 8, 5, -.6, 0, 0, .1), "basis reset permits a new clock origin");
        }
    }
}
