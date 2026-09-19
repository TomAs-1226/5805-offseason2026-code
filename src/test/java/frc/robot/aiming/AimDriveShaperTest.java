package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** The drive shaper's arithmetic, checked against the modules and the swing it is meant to protect. */
class AimDriveShaperTest {

    /** Catalyst X1's wheel positions, m: the cases below were written against them (X1's SotfPlant.MODULES). */
    private static final double[][] X1 = {{0.289, 0.2635}, {0.289, -0.2635}, {-0.289, 0.2635}, {-0.289, -0.2635}};

    /** The fastest module for a robot-relative translation and turn, m/s. */
    private static double fastest(double rx, double ry, double turn) {
        double worst = 0;
        for (double[] m : X1) {
            worst = Math.max(worst, Math.hypot(rx - turn * m[1], ry + turn * m[0]));
        }
        return worst;
    }

    @Test
    void theAllocationFillsTheModulesExactlyAndNoFurther() {
        // 5 m/s forward while turning at 3 rad/s: 5 + 3 x 0.39 is past 5.24, so the translation gives way.
        double scale = AimDriveShaper.translationScale(5.0, 0.0, 3.0, 5.24, X1);
        assertTrue(scale < 1.0);
        assertEquals(5.24, fastest(5.0 * scale, 0.0, 3.0), 1e-9, "the fastest module sits exactly at the limit");
        // Slow enough, nothing changes.
        assertEquals(1.0, AimDriveShaper.translationScale(3.0, 1.0, 1.0, 5.24, X1), 0.0);
        // A diagonal and a clockwise turn: still exact.
        double s2 = AimDriveShaper.translationScale(3.5, -3.0, -2.5, 5.24, X1);
        assertEquals(5.24, fastest(3.5 * s2, -3.0 * s2, -2.5), 1e-9);
        // A turn that alone saturates a module leaves nothing to translate with.
        assertEquals(0.0, AimDriveShaper.translationScale(2.0, 0.0, 20.0, 5.24, X1), 0.0);
    }

    @Test
    void shapedTranslationNeverMakesPhoenixDesaturate() {
        AimDriveShaper shaper = new AimDriveShaper(new AimDriveShaper.Config().governor(false), X1);
        for (double heading = -3; heading < 3; heading += 0.37) {
            for (double turn = -3; turn <= 3; turn += 0.5) {
                double[] v = shaper.shape(0.02, 5.0, 1.5, 0, 0, heading, 10, 10, turn, turn);
                double c = Math.cos(heading);
                double s = Math.sin(heading);
                double rx = v[0] * c + v[1] * s;
                double ry = -v[0] * s + v[1] * c;
                assertTrue(fastest(rx, ry, turn) <= 5.24 * 0.97 + 1e-9, "heading " + heading + ", turn " + turn);
            }
        }
    }

    @Test
    void theGovernorCapsOnlyTheSpeedThatSwingsTheAim() {
        AimDriveShaper.Config c = new AimDriveShaper.Config().aimPriority(false).capSlewMps2(1000);
        AimDriveShaper shaper = new AimDriveShaper(c, X1);
        // Straight at a target 1 m off at 4 m/s: closing does not swing the aim, so no cap.
        double[] closing = shaper.shape(0.02, 4.0, 0.0, 0, 0, 0, 1.0, 0.0, 0, 0);
        assertEquals(4.0, closing[0], 1e-9);
        assertFalse(shaper.limiting());
        // Across it at 4 m/s, 1 m away: a 4 rad/s swing, past what is left after the reserve - capped, direction kept.
        shaper.reset();
        double[] across = null;
        for (int i = 0; i < 10; i++) {
            // The cap starts at the driver's speed and eases down to its target: no step on entry.
            across = shaper.shape(0.02, 0.0, 4.0, 0, 0, 0, 1.0, 0.0, 0, 0);
        }
        assertTrue(shaper.limiting());
        double cap = shaper.capMps();
        assertEquals(0.0, across[0], 1e-9);
        assertEquals(cap, across[1], 1e-9);
        // The swing at the capped speed is what the rate cap leaves after the reserve.
        assertEquals(0.75 * 3.0, cap / 1.0, 1e-9);
    }

    @Test
    void theClosingSpeedHasItsOwnCapWhenAskedFor() {
        AimDriveShaper shaper = new AimDriveShaper(
                new AimDriveShaper.Config().aimPriority(false).capSlewMps2(1000).radialCapMps(1.5), X1);
        double[] v = null;
        for (int i = 0; i < 10; i++) {
            v = shaper.shape(0.02, 3.0, 0.0, 0, 0, 0, 5.0, 0.0, 0, 0);
        }
        assertEquals(1.5, v[0], 1e-9, "closing at 3 m/s is held to the 1.5 m/s closing cap");
    }

    @Test
    void theCapEasesDownRatherThanStepping() {
        AimDriveShaper shaper = new AimDriveShaper(new AimDriveShaper.Config().aimPriority(false), X1);
        // Driving past the target at 3.5 m/s, far enough off that nothing is capped...
        shaper.shape(0.02, 0.0, 3.5, 0, 0, 0, 5.0, 0.0, 0, 0);
        // ...then suddenly close: the cap comes down at no more than 4 m/s per second.
        double last = 3.5;
        for (int i = 0; i < 40; i++) {
            double[] v = shaper.shape(0.02, 0.0, 3.5, 0, 0, 0, 1.0, 0.0, 0, 0);
            double speed = Math.hypot(v[0], v[1]);
            assertTrue(last - speed <= 4.0 * 0.02 + 1e-9, "dropped " + (last - speed) + " m/s in one loop");
            last = speed;
        }
        assertTrue(last < 3.5 - 0.5, "and it does come down: " + last);
    }

    @Test
    void theSkewTurnsTheCommandBackAgainstTheTurn() {
        // The governor is on (the skew needs it) but never binds: driving straight at the target has no swing.
        AimDriveShaper shaper = new AimDriveShaper(
                new AimDriveShaper.Config().governor(true).aimPriority(false).skewLatencyS(0.02), X1);
        // Turning left at 2 rad/s at 2 m/s, the command is turned right by 2 x 0.02 rad.
        double[] v = shaper.shape(0.02, 2.0, 0.0, 0, 0, 0, 5.0, 0.0, 2.0, 2.0);
        assertEquals(-0.04, Math.atan2(v[1], v[0]), 1e-9);
        assertEquals(2.0, Math.hypot(v[0], v[1]), 1e-9);
        // At a crawl, not at all.
        double[] slow = shaper.shape(0.02, 0.3, 0.0, 0, 0, 0, 5.0, 0.0, 2.0, 2.0);
        assertEquals(0.0, Math.atan2(slow[1], slow[0]), 1e-12);
    }

    @Test
    void withTheGovernorOffThereIsNoSkewCorrectionEither() {
        // Alone, the skew correction destabilised an ungoverned 3 m/s arc in the harness, so it rides on the governor.
        AimDriveShaper shaper = new AimDriveShaper(
                new AimDriveShaper.Config().governor(false).aimPriority(false).skewLatencyS(0.02), X1);
        double[] v = shaper.shape(0.02, 2.0, 0.0, 0, 0, 0, 5.0, 0.0, 2.0, 2.0);
        assertEquals(0.0, Math.atan2(v[1], v[0]), 1e-12);
        assertEquals(0.0, shaper.skewRad(), 0.0);
    }

    @Test
    void theAccelerationLimitHoldsTheChangePerLoop() {
        AimDriveShaper shaper = new AimDriveShaper(
                new AimDriveShaper.Config().governor(false).aimPriority(false).accelLimitMps2(4.0), X1);
        shaper.shape(0.02, 0.0, 0.0, 0, 0, 0, 5.0, 0.0, 0, 0);
        double[] v = shaper.shape(0.02, 3.0, 0.0, 0, 0, 0, 5.0, 0.0, 0, 0);
        assertEquals(0.08, v[0], 1e-9);
    }

    @Test
    void nothingThatIsNotANumberReachesTheDrivetrain() {
        AimDriveShaper shaper = new AimDriveShaper(new AimDriveShaper.Config(), X1);
        double[] a = shaper.shape(0.02, Double.NaN, 1.0, 0, 0, 0, 5.0, 0.0, 0, 0);
        assertTrue(Double.isFinite(a[0]) && Double.isFinite(a[1]));
        double[] b = shaper.shape(0.02, 1.0, 0.5, Double.NaN, 0, 0, 5.0, 0.0, 0, 0);
        assertEquals(1.0, b[0], 0.0, "a lost pose passes the driver's velocity through");
        assertEquals(0.5, b[1], 0.0);
        double[] c = shaper.shape(0.02, 1.0, 0.5, 0, 0, 0, 5.0, 0.0, Double.NaN, Double.NaN);
        assertTrue(Double.isFinite(c[0]) && Double.isFinite(c[1]));
    }
}
