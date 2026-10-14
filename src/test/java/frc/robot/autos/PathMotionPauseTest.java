package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.*;
import java.util.List;
import org.junit.jupiter.api.Test;

class PathMotionPauseTest {
    private static PathFollower.Output output(double vx, double heading, double progress) {
        return new PathFollower.Output(vx, 0, heading, false, progress, 0, false, false);
    }

    @Test void speedOnlyPauseKeepsPassedGatesAndRearmsAfterARealPushBehindEntry() {
        var path = List.of(new PathPoint(0, 0, 0, 3), new PathPoint(2, 0, 0, 3).gated(.10),
                new PathPoint(5, 0, 0, 3));
        var follower = new PathFollower(path, PathFollower.Limits.DEFAULT);
        for (int i = 0; i <= 20; i++) follower.update(i * .1, 0, 0, .02, ignored -> true);
        follower.update(2.04, 0, 0, .02, ignored -> true);
        follower.pauseMotion();
        var resume = follower.update(2.04, 0, 0, .02, ignored -> false);
        assertTrue(resume.progressM() > 2);
        assertFalse(resume.holdingAtGate());
        assertTrue(Math.hypot(resume.vx(), resume.vy()) <= .07 + 1e-9);
        follower.pauseMotion();
        var pushed = follower.update(1.90, 0, 0, .02, ignored -> false);
        assertTrue(pushed.progressM() < 2);
        var gate = follower.update(2, 0, 0, .02, ignored -> false);
        assertTrue(gate.holdingAtGate(), "resume never discards the existing entry-plane rearm rule");
    }

    @Test void pauseBreaksContinuousLevelConfirmationAndRestartsSpeedWithoutRestartingTheClock() {
        for (boolean red : new boolean[] {false, true}) {
            var blue = AutoRoutines.trenchBumpPaths(false, true).get(1);
            var points = red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
            var c = BumpTraversal.find(points);
            var bump = new BumpTraversal(points);
            bump.update(output(3 * c.direction(), c.headingDeg(), 0),
                    c.centerX(), c.laneY(), c.headingDeg(), 8, true, 0);
            double clearX = c.centerX() + 1.10 * c.direction();
            var started = bump.update(output(3 * c.direction(), c.headingDeg(), 100),
                    clearX, c.laneY(), c.headingDeg(), 0, true, .02);
            assertFalse(started.completionAllowed());
            bump.pauseMotion(.08);
            var resumed = bump.update(output(.07 * c.direction(), c.headingDeg(), 100),
                    clearX, c.laneY(), c.headingDeg(), 0, true, .10);
            assertFalse(resumed.completionAllowed());
            assertFalse(resumed.shotAllowed());
            assertTrue(Math.hypot(resumed.vx(), resumed.vy()) <= .07 + 1e-9);
            var stillConfirming = bump.update(output(.14 * c.direction(), c.headingDeg(), 100),
                    clearX, c.laneY(), c.headingDeg(), 0, true, .18);
            assertFalse(stillConfirming.completionAllowed(), "unknown frames do not count toward the level window");
            var clear = bump.update(output(.14 * c.direction(), c.headingDeg(), 100),
                    clearX, c.laneY(), c.headingDeg(), 0, true, .21);
            assertTrue(clear.completionAllowed());
        }
    }

    @Test void repeatedPausesCannotResetTheOriginalInclineTimeoutOrResurrectClearancePower() {
        var points = AutoRoutines.trenchBumpPaths(false, true).get(1);
        var c = BumpTraversal.find(points);
        var bump = new BumpTraversal(points);
        bump.update(output(3 * c.direction(), c.headingDeg(), 0),
                c.centerX(), c.laneY(), c.headingDeg(), 8, true, 0);
        for (int i = 1; i <= 105; i++) bump.pauseMotion(i * .02);
        var expired = bump.update(output(.07 * c.direction(), c.headingDeg(), 0),
                c.centerX(), c.laneY(), c.headingDeg(), 8, true, 2.12);
        assertEquals(0, expired.vx());
        assertEquals(0, expired.vy());
        assertFalse(expired.completionAllowed());
        assertFalse(expired.shotAllowed());
        assertEquals("CROSSING TIMEOUT", bump.status());
    }
}
