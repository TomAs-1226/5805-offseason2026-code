package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.*;

import java.util.List;
import org.junit.jupiter.api.Test;

/** Collision geometry regressions; no clock, HAL, or motor hardware. */
class PathFollowerDisturbanceTest {
    private static PathFollower follower(PathPoint... points) {
        return new PathFollower(List.of(points), PathFollower.Limits.DEFAULT);
    }

    @Test
    void aBackwardCollisionReacquiresInsteadOfCuttingToTheOldProgress() {
        var f = follower(new PathPoint(0, 0, 0, 2), new PathPoint(5, 0, 0, 2));
        f.update(1, 0, 0, .02);
        f.update(2, 0, 0, .02);
        var hit = f.update(1.3, .5, 25, .02);
        assertEquals(1.3, hit.progressM(), 1e-9);
        assertTrue(hit.rejoining());
        assertTrue(hit.vy() < 0);
        assertTrue(hit.vx() < Math.abs(hit.vy()), "rejoin locally instead of steering diagonally ahead");
    }

    @Test
    void aClearedTrenchGateRearmsAfterBeingPushedBehindIt() {
        var f = follower(new PathPoint(0, 0, 0, 2), new PathPoint(1, 0, 0, 2).gated(.12),
                new PathPoint(3, 0, 0, 2));
        f.update(1, 0, 0, .02, true);
        f.update(1.2, 0, 0, .02, true);
        var hit = f.update(.7, .4, 30, .02, false);
        assertEquals(.7, hit.progressM(), 1e-9);
        assertEquals(0, hit.headingDeg(), 1e-9);
        var held = f.update(1, 0, 0, .02, false);
        assertTrue(held.holdingAtGate(), "the previously cleared gate must again require a tucked intake");
        assertEquals(0, held.vx(), 1e-9);
        assertFalse(f.update(1, 0, 0, .02, true).holdingAtGate());
        assertTrue(f.update(1.2, 0, 0, .02, true).progressM() > 1);
    }

    @Test
    void aNearbyReturnLegCannotStealProgressAfterALateralCollision() {
        var f = follower(new PathPoint(0, 0, 0, 2), new PathPoint(4, 0, 0, 2),
                new PathPoint(4, .5, 180, 2), new PathPoint(0, .5, 180, 2));
        f.update(1, 0, 0, .02);
        var hit = f.update(1, .5, 25, .02);
        assertEquals(1, hit.progressM(), 1e-9, "do not skip to the closer but distant return leg");
        assertTrue(hit.rejoining());
        assertTrue(hit.vy() < 0);
    }

    @Test
    void SmallPoseNoiseDoesNotRewindOrdinaryProgress() {
        var f = follower(new PathPoint(0, 0, 0, 2), new PathPoint(5, 0, 0, 2));
        f.update(1, 0, 0, .02);
        assertEquals(1, f.update(.96, .02, 0, .02).progressM(), 1e-9);
    }

    @Test
    void crossingProtectionIncludesBodyBeforeAndAfterTheEntry() {
        var f = follower(new PathPoint(0, 0, 0, 2), new PathPoint(1, 0, 0, 2).gated(.12),
                new PathPoint(3, 0, 0, 2), new PathPoint(5, 0, 0, 2));
        assertTrue(f.inGateCrossing(.6, 0));
        assertTrue(f.inGateCrossing(2, .2));
        assertTrue(f.inGateCrossing(3.4, 0));
        assertFalse(f.inGateCrossing(4, 0));
        assertFalse(f.inGateCrossing(2, 1));
    }
}
