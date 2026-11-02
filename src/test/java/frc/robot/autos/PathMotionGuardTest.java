package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.*;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class PathMotionGuardTest {
    private static Pose2d pose(double x) { return new Pose2d(x, 0, Rotation2d.ZERO); }
    private static List<PathPoint> path() {
        return List.of(new PathPoint(0, 0, 0, 1), new PathPoint(2, 0, 0, 1).gated(.10),
                new PathPoint(4, 0, 0, 1));
    }

    @Test void blockedWheelspinNeverProjectsArrivesOrReachesTheFeedMarker() {
        var guard = new PathMotionGuard(path());
        var follower = new PathFollower(path(), PathFollower.Limits.DEFAULT);
        var arrival = new AutoRoutines.PathArrival();
        double progress = 0;
        int feedRequests = 0;
        for (int i = 0; i < 100; i++) {
            var decision = guard.update(i * .02, pose(4), false);
            assertEquals(PathMotionGuard.Decision.HOLD, decision);
            if (decision == PathMotionGuard.Decision.TRACK) {
                var out = follower.update(4, 0, 0, .02);
                progress = out.progressM();
                arrival.observe(out);
                if (progress >= follower.distanceAt(2)) feedRequests++;
            }
        }
        assertEquals(0, progress);
        assertEquals(0, feedRequests);
        assertFalse(arrival.reached());
    }

    @Test void smallPreGateRepairResumesWithoutPassingTheNextGate() {
        var guard = new PathMotionGuard(path());
        assertEquals(PathMotionGuard.Decision.TRACK, guard.update(0, pose(.4), true));
        guard.projected(pose(.4), .4);
        assertEquals(PathMotionGuard.Decision.HOLD, guard.update(.02, pose(4), false));
        assertEquals(PathMotionGuard.Decision.RESUME, guard.update(.04, pose(.45), true));
        var freshFollower = new PathFollower(guard.points(), PathFollower.Limits.DEFAULT);
        var out = freshFollower.update(.45, 0, 0, 0, ignored -> false);
        assertEquals(.45, out.progressM(), 1e-9);
        assertFalse(out.arrived());
        out = freshFollower.update(2, 0, 0, .02, ignored -> false);
        out = freshFollower.update(2, 0, 0, .02, ignored -> false);
        assertTrue(out.holdingAtGate(), "repair must retain the actual closed clearance prerequisite");
    }

    @Test void largeRepairCannotRestartFromTheStartOrSkipGates() {
        for (double oldProgress : new double[] {.4, 2.1}) {
            var guard = new PathMotionGuard(path());
            guard.update(0, pose(oldProgress), true);
            guard.projected(pose(oldProgress), oldProgress);
            guard.update(.02, pose(4), false);
            Pose2d repaired = oldProgress > 2 ? pose(4.5) : pose(2.5);
            double repairTime = .04;
            assertEquals(PathMotionGuard.Decision.BLOCKED, guard.update(repairTime, repaired, true));
            for (int i = 0; i < 100; i++) {
                assertEquals(PathMotionGuard.Decision.HOLD, guard.update(repairTime + .02 + i * .02, pose(0), true),
                        "a later pose cannot resurrect unsafe repair; the existing path timeout must finish it");
            }
        }
    }

    @Test void backwardOrUnknownTimeCannotResumeOnAnOldFrame() {
        for (double unsafeTime : new double[] {-.02, Double.NaN}) {
            var guard = new PathMotionGuard(path());
            guard.update(0, pose(.4), true);
            guard.projected(pose(.4), .4);
            assertEquals(PathMotionGuard.Decision.HOLD, guard.update(unsafeTime, pose(4), true));
            double next = Double.isFinite(unsafeTime) ? unsafeTime + .02 : .02;
            assertEquals(PathMotionGuard.Decision.BLOCKED, guard.update(next, pose(.4), true));
        }
    }

    @Test void missingNonfiniteOrInitialFarPoseNeverBecomesPermissionToDrive() {
        for (Pose2d invalid : new Pose2d[] {null, pose(Double.NaN), pose(Double.POSITIVE_INFINITY)}) {
            var guard = new PathMotionGuard(path());
            assertEquals(PathMotionGuard.Decision.HOLD, guard.update(0, invalid, true));
            assertEquals(PathMotionGuard.Decision.BLOCKED, guard.update(.02, pose(3), true));
        }
        var startup = new PathMotionGuard(path());
        assertEquals(PathMotionGuard.Decision.HOLD, startup.update(0, pose(4), false));
        assertEquals(PathMotionGuard.Decision.RESUME, startup.update(.02, pose(0), true));
    }

    @Test void mirroredRecoveryUsesTheSameAuthoredGateAndBlocksAJumpBeyondIt() {
        var red = path().stream().map(p -> new PathPoint(16 - p.x(), 8 - p.y(),
                p.headingDeg() + 180, p.maxSpeedMps()).gated(p.gateM())).toList();
        var guard = new PathMotionGuard(red);
        var at = new Pose2d(15.6, 8, Rotation2d.k180deg);
        guard.update(0, at, true);
        guard.projected(at, .4);
        guard.update(.02, at, false);
        assertEquals(PathMotionGuard.Decision.RESUME, guard.update(.04, at, true));
        guard.projected(at, .4);
        guard.update(.06, at, false);
        assertEquals(PathMotionGuard.Decision.BLOCKED,
                guard.update(.08, new Pose2d(13.9, 8, Rotation2d.k180deg), true));
    }

    @Test void briefLossAfterARealPassedGateKeepsTheSameFollowerAndItsCheckpoints() {
        var guard = new PathMotionGuard(path());
        var follower = new PathFollower(path(), PathFollower.Limits.DEFAULT);
        double now = 0;
        for (int i = 0; i <= 22; i++) {
            Pose2d p = pose(i * .1);
            assertEquals(PathMotionGuard.Decision.TRACK, guard.update(now, p, true));
            var out = follower.update(p.getX(), 0, 0, .02, ignored -> true);
            guard.projected(p, out.progressM());
            now += .02;
        }
        assertEquals(PathMotionGuard.Decision.HOLD, guard.update(now, pose(4), false));
        follower.pauseMotion();
        now += .02;
        assertEquals(PathMotionGuard.Decision.RESUME, guard.update(now, pose(2.2), true));
        var resumed = follower.update(2.2, 0, 0, .02, ignored -> false);
        assertTrue(resumed.progressM() > 2, "the already-passed entry is retained, not reset or skipped");
        assertFalse(resumed.holdingAtGate());
        assertTrue(Math.hypot(resumed.vx(), resumed.vy()) <= .07 + 1e-9);
        assertFalse(resumed.arrived());
    }

    @Test void freshActualGyroTurnsDoNotBecomeArtificialPoseFaults() {
        for (boolean headingJump : new boolean[] {false, true}) {
            var guard = new PathMotionGuard(path());
            guard.update(0, pose(2.2), true);
            guard.projected(pose(2.2), 2.2);
            assertEquals(PathMotionGuard.Decision.HOLD, guard.update(.02, pose(2.2), false));
            var recovered = new Pose2d(2.2, 0, Rotation2d.fromDegrees(headingJump ? 20 : 0));
            assertEquals(PathMotionGuard.Decision.RESUME, guard.update(.04, recovered, true));
        }
    }

    @Test void independentlyFreshUsableMotionTracksAcrossAControllerDelayWithoutInventingSensorLoss() {
        var guard = new PathMotionGuard(path());
        assertEquals(PathMotionGuard.Decision.TRACK, guard.update(0, pose(.4), true));
        guard.projected(pose(.4), .4);
        assertEquals(PathMotionGuard.Decision.TRACK, guard.update(.50, pose(1.5), true),
                "provider-certified current motion remains usable despite a controller interval above100ms");
        assertEquals("", guard.reason());
        guard.projected(pose(1.5), 1.5);
        assertEquals(PathMotionGuard.Decision.HOLD, guard.update(.52, pose(4), false),
                "real sensor/motion loss still prevents projection");
        assertEquals("MOTION UNUSABLE", guard.reason());
        assertEquals(PathMotionGuard.Decision.RESUME, guard.update(.54, pose(1.5), true));
    }

    @Test void longHoldCanResumeAtTheRetainedCheckpointWithoutResettingItsFollower() {
        var guard = new PathMotionGuard(path());
        var follower = new PathFollower(path(), PathFollower.Limits.DEFAULT);
        for (int i = 0; i <= 20; i++) follower.update(i * .1, 0, 0, .02, ignored -> true);
        var before = follower.update(2.04, 0, 0, .02, ignored -> true);
        guard.update(0, pose(2.04), true);
        guard.projected(pose(2.04), before.progressM());
        for (double time : new double[] {.02, .50, 1, 2, 3}) {
            assertEquals(PathMotionGuard.Decision.HOLD, guard.update(time, pose(4), false));
            follower.pauseMotion();
        }
        assertEquals(PathMotionGuard.Decision.RESUME, guard.update(3.02, pose(2.04), true),
                "fresh independently validated pose at the same checkpoint repairs even a long hold");
        var after = follower.update(2.04, 0, 0, .02, ignored -> false);
        assertEquals(before.progressM(), after.progressM(), 1e-9);
        assertFalse(after.holdingAtGate(), "the already-cleared gate is retained");
        assertFalse(after.arrived());
        assertTrue(Math.hypot(after.vx(), after.vy()) <= .07 + 1e-9);
    }

    @Test void boundedRepairRejoinsButCannotPassAnUnclearedGateWhileUnsquared() {
        var guard = new PathMotionGuard(path());
        var follower = new PathFollower(path(), PathFollower.Limits.DEFAULT);
        guard.update(0, pose(1), true);
        var before = follower.update(1, 0, 0, .02, ignored -> false);
        guard.projected(pose(1), before.progressM());
        assertEquals(PathMotionGuard.Decision.HOLD, guard.update(.02, pose(4), false));
        follower.pauseMotion();
        var repaired = new Pose2d(2, 0, Rotation2d.fromDegrees(30));
        assertEquals(PathMotionGuard.Decision.RESUME, guard.update(.04, repaired, true),
                "a1m repair and real gyro turn remain inside the existing rejoin window");
        var unsquared = follower.update(2, 0, 30, .02, ignored -> true);
        assertEquals(2, unsquared.progressM(), 1e-9);
        assertTrue(unsquared.holdingAtGate(), "fresh heading cannot skip the square-entry requirement");
        assertFalse(unsquared.arrived());
        var stillClosed = follower.update(2, 0, 0, .02, ignored -> false);
        assertTrue(stillClosed.holdingAtGate(), "square alone cannot replace carriage clearance");
        var released = follower.update(2, 0, 0, .02, ignored -> true);
        assertFalse(released.holdingAtGate());
    }

    @Test void repairsBeyondTheFollowerWindowRemainBlocked() {
        var guard = new PathMotionGuard(path());
        guard.update(0, pose(1), true);
        guard.projected(pose(1), 1);
        guard.update(.02, pose(4), false);
        assertEquals(PathMotionGuard.Decision.BLOCKED, guard.update(.04, pose(2.21), true));
        assertEquals("POSE REPAIR TOO LARGE", guard.reason());
    }
}
