package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.*;
import java.util.List;
import org.junit.jupiter.api.Test;

class PathMotionPauseTest {
    private static PathFollower.Output output(double vx, double heading, double progress) {
        return new PathFollower.Output(vx, 0, heading, false, progress, 0, false, false);
    }

    @Test void validArrivalStaysTerminalBeforeNavigationHoldWhileTheWaiterUnwinds() {
        var path = List.of(new PathPoint(0, 0, 0, 2), new PathPoint(.5, 0, 0, 2).gated(.10),
                new PathPoint(1, 0, 0, 2));
        var follower = new PathFollower(path, PathFollower.Limits.DEFAULT);
        var navigation = new PathMotionGuard(path);
        var arrival = new AutoRoutines.PathArrival();
        org.wpilib.math.geometry.Pose2d[] pose = {new org.wpilib.math.geometry.Pose2d(.5, 0,
                org.wpilib.math.geometry.Rotation2d.ZERO)};
        boolean[] usable = {false};
        double[] now = {0};
        int[] navigationReads = {0}, projections = {0}, stops = {0};
        Runnable stop = () -> stops[0]++;
        Runnable activeFrame = () -> {
            navigationReads[0]++;
            var decision = navigation.update(now[0], pose[0], usable[0]);
            if (decision != PathMotionGuard.Decision.TRACK && decision != PathMotionGuard.Decision.RESUME) {
                follower.pauseMotion();
                stop.run();
                return;
            }
            var out = follower.update(pose[0].getX(), pose[0].getY(), 0, .02, true);
            navigation.projected(pose[0], out.progressM());
            projections[0]++;
            arrival.observe(out);
        };

        arrival.runFrame(activeFrame, stop);
        assertFalse(arrival.reached(), "unusable motion never projects or manufactures arrival");
        assertEquals(0, projections[0]);
        usable[0] = true;
        now[0] = .02;
        arrival.runFrame(activeFrame, stop); // Open the actual square entry gate first.
        assertFalse(arrival.reached());
        pose[0] = new org.wpilib.math.geometry.Pose2d(1, 0, org.wpilib.math.geometry.Rotation2d.ZERO);
        now[0] = .04;
        arrival.runFrame(activeFrame, stop);
        assertTrue(arrival.reached(), "the real follower reached its endpoint from valid motion");
        assertEquals(2, projections[0]);

        usable[0] = false;
        now[0] = .06;
        assertEquals(PathMotionGuard.Decision.HOLD, navigation.update(now[0], pose[0], false));
        int previousReads = navigationReads[0], previousStops = stops[0];
        arrival.runFrame(activeFrame, stop); // Drive child gets one more tick before race cancellation.
        assertEquals(previousReads, navigationReads[0], "terminal check precedes even reading the navigator");
        assertEquals(2, projections[0]);
        assertEquals(previousStops + 1, stops[0], "the unwind tick sends only a stop");
        assertTrue(arrival.reached(), "cleanup must not turn valid completion into false Lost");

        arrival.reset(); // The next leg must establish its own completion evidence.
        now[0] = .08;
        arrival.runFrame(activeFrame, stop);
        assertEquals(previousReads + 1, navigationReads[0]);
        assertFalse(arrival.reached());
        assertEquals(2, projections[0]);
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
