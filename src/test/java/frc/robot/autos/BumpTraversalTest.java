package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.Constants;
import frc.robot.TunerConstants;
import java.util.List;
import org.junit.jupiter.api.Test;

class BumpTraversalTest {
    private static PathFollower.Output output(double vx, double heading, boolean arrived, double progress) {
        return new PathFollower.Output(vx, 0, heading, arrived, progress, 0, false, false);
    }

    @Test
    void falseOdometryArrivalCannotEndATiltedCrossingAndClearanceExpires() {
        List<PathPoint> points = AutoRoutines.trenchBumpPaths(false, false).get(1);
        BumpTraversal.Crossing crossing = BumpTraversal.find(points);
        BumpTraversal guard = new BumpTraversal(points);
        var initial = guard.update(output(-3, 180, false, 1), crossing.centerX(), crossing.laneY(), 180, 9, true, 0);
        assertEquals(-3, initial.vx(), "the boost begins at the authored request, without a velocity step");
        assertFalse(initial.completionAllowed());
        guard.update(output(-3, 180, false, 1), crossing.centerX(), crossing.laneY(), 180, 9, true, .1);
        var slipped = guard.update(output(0, 150, true, 100), 2.1, crossing.laneY(), 180, 9, true, .2);
        assertEquals(-3.5, slipped.vx());
        assertEquals(180, slipped.headingDeg());
        assertFalse(slipped.completionAllowed());
        assertFalse(slipped.shotAllowed());
        assertFalse(AutoRoutines.crossingRequestAllowed(RobotRequest.START_INTAKE, slipped, false),
                "false progress must not extend the intake while physically crossing");
        assertFalse(AutoRoutines.crossingRequestAllowed(RobotRequest.PREPARE_SCORE, slipped, false));
        var expired = guard.update(output(0, 150, true, 100), 2.1, crossing.laneY(), 180, 9, true, 1.21);
        assertEquals(0, expired.vx());
        assertFalse(expired.completionAllowed(), "timeout cannot declare physical clearance");
        var firstLevel = guard.update(output(0, 150, true, 100), 2.1, crossing.laneY(), 180, 0, true, 1.3);
        assertFalse(firstLevel.completionAllowed());
        var level = guard.update(output(0, 150, true, 100), 2.1, crossing.laneY(), 180, 0, true, 1.41);
        assertTrue(level.completionAllowed());
        assertTrue(level.shotAllowed(), "normal manager localization/readiness gates still apply");
        assertTrue(AutoRoutines.crossingRequestAllowed(RobotRequest.START_INTAKE, level, true));
    }

    @Test
    void freshLevelConfirmationRetainsBoundedAuthoredMomentumButKeepsShotAndArrivalBlocked() {
        for (boolean red : new boolean[] {false, true}) {
            var blue = AutoRoutines.trenchBumpPaths(false, true).get(1);
            var points = red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
            var c = BumpTraversal.find(points);
            var guard = new BumpTraversal(points);
            guard.update(output(2 * c.direction(), c.headingDeg(), false, 0),
                    c.centerX(), c.laneY(), c.headingDeg(), 4, true, 0);
            double clearX = c.centerX() + c.direction() * 1.10;
            var confirming = guard.update(output(2.5 * c.direction(), c.headingDeg(), false, 100),
                    clearX, c.laneY(), c.headingDeg(), 0, true, .02);
            assertTrue(Math.abs(confirming.vx()) > 0, "100ms level check must not impose an artificial stop");
            assertTrue(Math.abs(confirming.vx()) <= 2 + 3.5 * .02 + 1e-9, "no acceleration jump");
            assertTrue(Math.abs(confirming.vx()) <= AutoRoutines.BUMP_SPEED);
            assertEquals(c.direction(), Math.signum(confirming.vx()));
            assertFalse(confirming.completionAllowed());
            assertFalse(confirming.shotAllowed());
            var finished = guard.update(output(2.5 * c.direction(), c.headingDeg(), false, 100),
                    clearX, c.laneY(), c.headingDeg(), 0, true, .13);
            assertTrue(finished.completionAllowed());
            assertTrue(finished.shotAllowed());
        }
    }

    @Test
    void aLevelCrestKeepsMomentumWithoutDeclaringClearance() {
        var points = AutoRoutines.trenchBumpPaths(false, false).get(1);
        var crossing = BumpTraversal.find(points);
        BumpTraversal guard = new BumpTraversal(points);
        guard.update(output(-3, 180, false, 1), crossing.centerX(), crossing.laneY(), 180, 9, true, 0);
        var crest = guard.update(output(-3, 180, false, 1), crossing.centerX(), crossing.laneY(), 180, 0, true, .1);
        assertEquals(-AutoRoutines.BUMP_SPEED, crest.vx());
        assertFalse(crest.completionAllowed());
        assertFalse(crest.shotAllowed());
        var noFix = new BumpTraversal(points).update(output(0, 150, true, 100), 2.1, 5.464,
                150, Double.NaN, true, 0);
        assertFalse(noFix.completionAllowed(), "unknown inclination never certifies bump completion");
    }

    @Test
    void allSidesAndAlliancesRetainTheCorrectPhysicalCrossingDirection() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean deep : new boolean[] {false, true}) {
                for (boolean red : new boolean[] {false, true}) {
                    var paths = AutoRoutines.trenchBumpPaths(right, deep);
                    for (int leg : new int[] {1, 3, 4}) {
                        var points = red ? paths.get(leg).stream().map(AutoRoutines::flipped).toList() : paths.get(leg);
                        var crossing = BumpTraversal.find(points);
                        BumpTraversal guard = new BumpTraversal(points);
                        var first = guard.update(output(3 * crossing.direction(), crossing.headingDeg(), false, 0),
                                crossing.centerX(), crossing.laneY(), crossing.headingDeg(), 4, true, 0);
                        assertEquals(3 * crossing.direction(), first.vx(), 1e-9);
                        var next = guard.update(output(3 * crossing.direction(), crossing.headingDeg(), false, 0),
                                crossing.centerX(), crossing.laneY(), crossing.headingDeg(), 4, true, .1);
                        assertTrue(Math.abs(next.vx()) <= 3.35 + 1e-9, "boost retains authored acceleration");
                        var result = guard.update(output(3 * crossing.direction(), crossing.headingDeg(), false, 0),
                                crossing.centerX(), crossing.laneY(), crossing.headingDeg(), 4, true, .2);
                        assertEquals(3.5 * crossing.direction(), result.vx(), 1e-9);
                        assertEquals(0, result.vy());
                        assertEquals(crossing.headingDeg(), result.headingDeg());
                        assertFalse(result.completionAllowed());
                    }
                }
            }
        }
    }

    @Test
    void unknownImuUntuckedOffLaneOrUnsquareNeverPermitsClearancePower() {
        var points = AutoRoutines.trenchBumpPaths(false, false).get(1);
        var crossing = BumpTraversal.find(points);
        for (int fault = 0; fault < 4; fault++) {
            BumpTraversal guard = new BumpTraversal(points);
            guard.update(output(-3, 180, false, 1), crossing.centerX(), crossing.laneY(), 180, 9, true, 0);
            var result = guard.update(output(0, 150, true, 100), 2.1,
                    crossing.laneY() + (fault == 2 ? .11 : 0), fault == 3 ? 169 : 180,
                    fault == 0 ? Double.NaN : 9, fault != 1, .1);
            assertEquals(0, result.vx());
            assertFalse(result.completionAllowed());
            assertFalse(result.shotAllowed());
            assertFalse(AutoRoutines.crossingRequestAllowed(RobotRequest.START_INTAKE, result, false));
        }
        var missed = new BumpTraversal(points).update(output(0, 150, true, 100), 2.1,
                crossing.laneY(), 150, 9, true, 0);
        assertFalse(missed.completionAllowed(), "a missed ramp latch cannot complete on a fresh incline");
    }

    @Test
    void evenStationaryFalseProgressHasAnIndependentPhysicalCrossingTimeBound() {
        var points = AutoRoutines.trenchBumpPaths(false, false).get(1);
        var c = BumpTraversal.find(points);
        var guard = new BumpTraversal(points);
        guard.update(output(-3, 180, false, 0), c.centerX(), c.laneY(), 180, 9, true, 0);
        var expired = guard.update(output(-3, 180, false, 0), c.centerX(), c.laneY(), 180, 9, true, 2.0);
        assertEquals(0, expired.vx());
        assertFalse(expired.completionAllowed());
    }

    @Test
    void freshDelayedCrossingCapsAccelerationButRetainsItsActualTimeDeadline() {
        for (boolean red : new boolean[] {false, true}) {
            var blue = AutoRoutines.trenchBumpPaths(false, true).get(1);
            var points = red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
            var c = BumpTraversal.find(points);
            var guard = new BumpTraversal(points);
            guard.update(output(3 * c.direction(), c.headingDeg(), false, 0),
                    c.centerX(), c.laneY(), c.headingDeg(), 8, true, 0);
            var delayed = guard.update(output(3 * c.direction(), c.headingDeg(), false, 0),
                    c.centerX(), c.laneY(), c.headingDeg(), 8, true, .12);
            assertEquals(3.35, Math.abs(delayed.vx()), 1e-9);
            assertEquals(c.direction(), Math.signum(delayed.vx()));
            assertFalse(delayed.completionAllowed());
            assertFalse(delayed.shotAllowed());
            var expired = guard.update(output(3 * c.direction(), c.headingDeg(), false, 0),
                    c.centerX(), c.laneY(), c.headingDeg(), 8, true, 2.0);
            assertEquals(0, expired.vx());
            assertEquals("CROSSING TIMEOUT", guard.status());
            assertFalse(expired.completionAllowed());
        }
    }

    @Test
    void invalidControllerClockStopsALatchedCrossingWithoutResettingItsDeadline() {
        var points = AutoRoutines.trenchBumpPaths(false, true).get(1);
        var c = BumpTraversal.find(points);
        for (double invalid : new double[] {.01, Double.NaN, Double.POSITIVE_INFINITY}) {
            var guard = new BumpTraversal(points);
            guard.update(output(-3, 180, false, 0), c.centerX(), c.laneY(), 180, 8, true, 0);
            guard.update(output(-3, 180, false, 0), c.centerX(), c.laneY(), 180, 8, true, .02);
            var stopped = guard.update(output(-3, 180, false, 0),
                    c.centerX(), c.laneY(), 180, 8, true, invalid);
            assertEquals(0, stopped.vx());
            assertEquals("CLOCK INVALID", guard.status());
            assertFalse(stopped.completionAllowed());
            assertFalse(stopped.shotAllowed());
            var expired = guard.update(output(-3, 180, false, 0),
                    c.centerX(), c.laneY(), 180, 8, true, 2.0);
            assertEquals(0, expired.vx());
            assertEquals("CROSSING TIMEOUT", guard.status());
        }
    }

    @Test
    void flatAndNonBumpPathsAreUnchangedAndDynamicPowerLeavesModuleHeadroom() {
        var paths = AutoRoutines.trenchBumpPaths(false, false);
        var original = output(-2, 150, true, 100);
        for (int leg : new int[] {0, 1}) {
            var result = new BumpTraversal(paths.get(leg)).update(original, 2.1, 5.464, 150, 0, true, 0);
            assertEquals(original.vx(), result.vx());
            assertEquals(original.headingDeg(), result.headingDeg());
            assertTrue(result.completionAllowed());
        }
        var radius = Math.hypot(Constants.Chassis.MODULE_X_IN, Constants.Chassis.MODULE_Y_IN) * .0254;
        double nativeSpeed = TunerConstants.kSpeedAt12Volts.in(org.wpilib.units.Units.MetersPerSecond);
        for (double direction : new double[] {-1, 1}) {
            double turn = AutoRoutines.pathTurnRate(direction * 4.5, true, false, 3.5, 0, 9);
            assertTrue(Math.abs(turn) < 1.5);
            assertTrue(3.5 + Math.abs(turn) * radius <= nativeSpeed + 1e-9);
        }
    }

    @Test void safeLaneDriftGetsSmallCorrectionWithoutIncreasingTotalSpeedOrOpeningFeed() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean red : new boolean[] {false, true}) {
                var blue = AutoRoutines.trenchBumpPaths(right, true).get(1);
                var points = red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
                var c = BumpTraversal.find(points);
                var guard = new BumpTraversal(points);
                guard.update(output(3 * c.direction(), c.headingDeg(), false, 0),
                    c.centerX(), c.laneY(), c.headingDeg(), 6, true, 0);
                for (int i = 1; i <= 4; i++) {
                    double offset = i == 1 ? .08 : i == 2 ? -.08 : i == 3 ? .02 : 0;
                    var result = guard.update(output(3 * c.direction(), c.headingDeg(), false, 0),
                        c.centerX(), c.laneY() + offset, c.headingDeg(), 6, true, i * .02);
                    assertEquals(-2 * offset, result.vy(), 1e-9);
                    assertEquals(c.direction(), Math.signum(result.vx()));
                    assertTrue(Math.hypot(result.vx(), result.vy()) <= BumpTraversal.LOADED_SPEED_MPS + 1e-9);
                    assertFalse(result.shotAllowed());
                    assertFalse(result.completionAllowed());
                    assertEquals("CROSSING RAMP", guard.status());
                }
                var outside = guard.update(output(3 * c.direction(), c.headingDeg(), false, 0),
                    c.centerX(), c.laneY() + .11, c.headingDeg(), 6, true, .10);
                assertEquals(0, outside.vx());
                assertEquals(0, outside.vy());
                assertEquals("OUTSIDE SAFE LANE", guard.status());
                var restarting = guard.update(output(3 * c.direction(), c.headingDeg(), false, 0),
                    c.centerX(), c.laneY() + .08, c.headingDeg(), 6, true, .12);
                assertTrue(Math.hypot(restarting.vx(), restarting.vy()) <= .02 * 3.5 + 1e-9,
                    "lateral correction cannot exceed the fresh acceleration budget after a stop");
                assertTrue(restarting.vy() < 0);
                assertFalse(restarting.shotAllowed());
            }
        }
    }

}
