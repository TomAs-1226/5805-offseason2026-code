package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.Constants;
import frc.robot.TunerConstants;
import java.util.List;
import org.junit.jupiter.api.Test;

class BumpTraversalTest {
    @Test
    void measuredRedRightFirstReturnTiltKeepsTractionInsideThePhysicalLane() {
        var points = AutoRoutines.trenchBumpPaths(true, true).get(1).stream()
                .map(AutoRoutines::flipped).toList();
        var c = BumpTraversal.find(points);
        var guard = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
        double x = 11.3704, y = 5.3074, yaw = -91.5288;
        double progress = c.entryProgressM() + c.direction() * (x - c.entryX());
        assertEquals(5.464, c.laneY(), 1e-9, "recorded Red Right first-return lane");
        assertEquals(1, c.direction(), "Red return moves toward increasing field X");
        assertTrue(Math.abs(y - c.laneY()) > .10, "recorded center error exceeded the approach target");

        var crossing = guard.update(output(3, c.headingDeg(), false, progress),
                x, y, yaw, 8.4742, false, 0);

        assertTrue(crossing.physicalCrossing(), "measured tilt and ramp position must latch the crossing");
        assertTrue(crossing.vx() > 0, "retain homeward traction instead of stopping on the incline");
        assertTrue(crossing.vy() > 0, "correct the measured negative lane offset toward center");
        assertTrue(crossing.vy() <= .20 + 1e-9, "lateral correction stays bounded");
        assertTrue(Math.hypot(crossing.vx(), crossing.vy()) <= BumpTraversal.LOADED_SPEED_MPS);
        assertFalse(crossing.shotAllowed(), "an active incline cannot authorize feeding");
        assertFalse(crossing.completionAllowed(), "an active incline cannot declare arrival");
    }

    @Test
    void latchedRedRightFirstReturnRecentersAtTheMeasuredOffsetEvenOnALevelCrest() {
        var points = AutoRoutines.trenchBumpPaths(true, true).get(1).stream()
                .map(AutoRoutines::flipped).toList();
        var c = BumpTraversal.find(points);
        double x = 11.3704, y = 5.3074, yaw = -91.5288;
        double progress = c.entryProgressM() + c.direction() * (x - c.entryX());
        for (double inclination : new double[] {8.4742, 0}) {
            var guard = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
            var latched = guard.update(output(3, c.headingDeg(), false, progress),
                    x, c.laneY(), c.headingDeg(), 8.4742, false, 0);
            assertTrue(latched.physicalCrossing());

            var recovering = guard.update(output(3, c.headingDeg(), false, progress),
                    x, y, yaw, inclination, false, .02);

            assertTrue(recovering.physicalCrossing());
            assertTrue(recovering.vx() > 0, "safe center error must not revoke latched crossing traction");
            assertTrue(recovering.vy() > 0, "keep recentering through a level crest");
            assertTrue(recovering.vy() <= .20 + 1e-9);
            assertTrue(Math.hypot(recovering.vx(), recovering.vy())
                    <= BumpTraversal.LOADED_SPEED_MPS);
            assertFalse(recovering.shotAllowed());
            assertFalse(recovering.completionAllowed());
        }
    }

    @Test
    void measuredRedRightRampRecoveryStillStopsForAnActualDeployedFootprintViolation() {
        var points = AutoRoutines.trenchBumpPaths(true, true).get(1).stream()
                .map(AutoRoutines::flipped).toList();
        var c = BumpTraversal.find(points);
        double x = 11.3704, yaw = -91.5288;
        double progress = c.entryProgressM() + c.direction() * (x - c.entryX());
        for (boolean latchFirst : new boolean[] {false, true}) {
            var guard = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
            if (latchFirst) {
                guard.update(output(3, c.headingDeg(), false, progress),
                        x, c.laneY(), c.headingDeg(), 8.4742, false, 0);
            }

            var stopped = guard.update(output(3, c.headingDeg(), false, progress),
                    x, 5.20, yaw, 8.4742, false, .02);

            assertEquals(0, Math.hypot(stopped.vx(), stopped.vy()), 1e-9);
            assertEquals("DEPLOYED FOOTPRINT OUTSIDE SAFE LANE", guard.status());
            assertFalse(stopped.shotAllowed());
            assertFalse(stopped.completionAllowed());
        }
    }

    @Test
    void deployedFlatLaneCorrectionRevokesBoostWithoutAnArtificialStop() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean red : new boolean[] {false, true}) {
                var blue = AutoRoutines.trenchBumpPaths(right, true).get(1);
                var points = red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
                var c = BumpTraversal.find(points);
                var guard = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
                var normal = output(1.4 * c.direction(), c.headingDeg(), false, c.entryProgressM());
                guard.update(normal, c.entryX(), c.laneY(), c.headingDeg(), 0, false, 0);
                guard.update(normal, c.entryX(), c.laneY(), c.headingDeg(), 0, false, .02);
                var correction = new PathFollower.Output(normal.vx(), -.2, normal.headingDeg(),
                        false, normal.progressM(), .11, false, false);
                var tracking = guard.update(correction, c.entryX(), c.laneY() + .11,
                        c.headingDeg(), 0, false, .04);
                assertEquals(correction.vx(), tracking.vx(), 1e-9);
                assertEquals(correction.vy(), tracking.vy(), 1e-9);
                assertEquals("FLAT APPROACH TRACKING", guard.status());
                assertFalse(guard.controlsApproach(), "ordinary follower owns the flat correction");
                assertFalse(tracking.shotAllowed());
                assertFalse(tracking.completionAllowed());
                var returned = guard.update(normal, c.entryX(), c.laneY(), c.headingDeg(), 0, false, .06);
                assertEquals(normal.vx(), returned.vx(), 1e-9, "reentering the lane cannot renew the fast burst");
                assertFalse(guard.controlsApproach());
            }
        }
    }

    @Test
    void flatTrackingExceptionCannotDriveAnUnknownSensorClosedGateOrRampFootprint() {
        var points = AutoRoutines.trenchBumpPaths(false, true).get(1);
        var c = BumpTraversal.find(points);
        for (int fault = 0; fault < 4; fault++) {
            var guard = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
            var normal = output(1.4 * c.direction(), c.headingDeg(), false, c.entryProgressM());
            guard.update(normal, c.entryX(), c.laneY(), c.headingDeg(), 0, false, 0);
            guard.update(normal, c.entryX(), c.laneY(), c.headingDeg(), 0, false, .02);
            var input = new PathFollower.Output(normal.vx(), 0, normal.headingDeg(), false,
                    normal.progressM(), .11, false, fault == 1);
            var stopped = guard.update(input, fault == 2 ? c.centerX() : c.entryX(), c.laneY() + .11,
                    c.headingDeg(), fault == 0 ? Double.NaN : 0, false, fault == 3 ? Double.NaN : .04);
            assertEquals(0, Math.hypot(stopped.vx(), stopped.vy()), 1e-9);
            assertFalse(stopped.shotAllowed());
            assertFalse(stopped.completionAllowed());
        }
    }

    private static PathFollower.Output output(double vx, double heading, boolean arrived, double progress) {
        return new PathFollower.Output(vx, 0, heading, arrived, progress, 0, false, false);
    }

    // Legacy strict-crossing tests must not inherit the sweep autos' newly deployed policy.
    private static List<List<PathPoint>> squarePaths(boolean right, boolean deep) {
        return AutoRoutines.trenchBumpPaths(right, deep).stream()
                .map(path -> path.stream().map(p -> new PathPoint(p.x(), p.y(), 180,
                        p.maxSpeedMps(), p.gateM())).toList()).toList();
    }

    @Test
    void falseOdometryArrivalCannotEndATiltedCrossingAndClearanceExpires() {
        List<PathPoint> points = squarePaths(false, false).get(1);
        BumpTraversal.Crossing crossing = BumpTraversal.find(points);
        BumpTraversal guard = new BumpTraversal(points);
        var initial = guard.update(output(-3, 180, false, 1), crossing.centerX(), crossing.laneY(), 180, 9, true, 0);
        assertEquals(-3, initial.vx(), "the boost begins at the authored request, without a velocity step");
        assertFalse(initial.completionAllowed());
        guard.update(output(-3, 180, false, 1), crossing.centerX(), crossing.laneY(), 180, 9, true, .1);
        var slipped = guard.update(output(0, 150, true, 100), 2.1, crossing.laneY(), 180, 9, true, .2);
        assertEquals(-4.0, slipped.vx());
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
            var blue = squarePaths(false, true).get(1);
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
        var points = squarePaths(false, false).get(1);
        var crossing = BumpTraversal.find(points);
        BumpTraversal guard = new BumpTraversal(points);
        guard.update(output(-3, 180, false, 1), crossing.centerX(), crossing.laneY(), 180, 9, true, 0);
        var crest = guard.update(output(-3, 180, false, 1), crossing.centerX(), crossing.laneY(), 180, 0, true, .1);
        assertEquals(-3.4, crest.vx(), 1e-9, "level crests retain the nominal crossing speed cap");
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
                    var paths = squarePaths(right, deep);
                    for (int leg : new int[] {1, 4}) {
                        var points = red ? paths.get(leg).stream().map(AutoRoutines::flipped).toList() : paths.get(leg);
                        var crossing = BumpTraversal.find(points);
                        assertNotNull(crossing, "catalog return leg " + leg + " must cross a bump");
                        BumpTraversal guard = new BumpTraversal(points);
                        var first = guard.update(output(3 * crossing.direction(), crossing.headingDeg(), false, 0),
                                crossing.centerX(), crossing.laneY(), crossing.headingDeg(), 4, true, 0);
                        assertEquals(3 * crossing.direction(), first.vx(), 1e-9);
                        var next = guard.update(output(3 * crossing.direction(), crossing.headingDeg(), false, 0),
                                crossing.centerX(), crossing.laneY(), crossing.headingDeg(), 4, true, .1);
                        assertEquals(3.5, Math.abs(next.vx()), 1e-9, "crossing gains at most 5m/s² for 100ms");
                        var result = guard.update(output(3 * crossing.direction(), crossing.headingDeg(), false, 0),
                                crossing.centerX(), crossing.laneY(), crossing.headingDeg(), 4, true, .2);
                        assertEquals(4.0 * crossing.direction(), result.vx(), 1e-9);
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
        var points = squarePaths(false, false).get(1);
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
        var points = squarePaths(false, false).get(1);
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
            var blue = squarePaths(false, true).get(1);
            var points = red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
            var c = BumpTraversal.find(points);
            var guard = new BumpTraversal(points);
            guard.update(output(3 * c.direction(), c.headingDeg(), false, 0),
                    c.centerX(), c.laneY(), c.headingDeg(), 8, true, 0);
            var delayed = guard.update(output(3 * c.direction(), c.headingDeg(), false, 0),
                    c.centerX(), c.laneY(), c.headingDeg(), 8, true, .12);
            assertEquals(3.5, Math.abs(delayed.vx()), 1e-9);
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
        var points = squarePaths(false, true).get(1);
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
        var paths = squarePaths(false, false);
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
                var blue = squarePaths(right, true).get(1);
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
                assertTrue(Math.hypot(restarting.vx(), restarting.vy()) <= .02 * 5.0 + 1e-9,
                    "lateral correction cannot exceed the fresh acceleration budget after a stop");
                assertTrue(restarting.vy() < 0);
                assertFalse(restarting.shotAllowed());
            }
        }
    }

    @Test
    void deployedCrossingsKeepTranslationWithIntakeOutAndYawUnalignedOnBothPasses() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean red : new boolean[] {false, true}) {
                var paths = AutoRoutines.trenchBumpPaths(right, true);
                for (int leg : new int[] {1, 4}) {
                    var blue = paths.get(leg);
                    var points = red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
                    var c = BumpTraversal.find(points);
                    assertNotNull(c, "catalog return leg " + leg + " must cross a bump");
                    var guard = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
                    // An error larger than the legacy ten-degree check must not impose a turn wait.
                    double actualYaw = c.headingDeg() + 25;
                    var first = guard.update(output(3 * c.direction(), c.headingDeg(), false, 0),
                            c.centerX(), c.laneY(), actualYaw, 6, false, 0);
                    assertTrue(first.physicalCrossing(), "deployed crossing must latch without tuck or yaw alignment");
                    assertEquals(3 * c.direction(), first.vx(), 1e-9);
                    assertEquals(c.headingDeg(), first.headingDeg(), 1e-9, "retain authored yaw instead of facing bump");
                    assertFalse(first.completionAllowed());
                    assertFalse(first.shotAllowed());
                    var next = guard.update(output(3 * c.direction(), c.headingDeg(), false, 0),
                            c.centerX(), c.laneY() + .02, actualYaw, 6, false, .1);
                    assertTrue(next.vx() * c.direction() > 0, "retain forward travel while correcting the lane");
                    assertEquals(3, Math.hypot(next.vx(), next.vy()), 1e-9,
                            "at the crest retain authored momentum instead of accelerating past the exit braking plan");
                    assertTrue(next.vy() < 0, "path lane correction still operates with intake deployed");
                    assertTrue(Math.hypot(next.vx(), next.vy()) <= BumpTraversal.LOADED_SPEED_MPS + 1e-9);
                }
            }
        }
    }

    @Test
    void deployedCrossingRunupDoesNotWaitForTuckOrBumpFacing() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean red : new boolean[] {false, true}) {
                var blue = AutoRoutines.trenchBumpPaths(right, true).get(1);
                var points = red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
                var c = BumpTraversal.find(points);
                var guard = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
                double x = c.entryX() + c.direction() * .05;
                var out = output(2 * c.direction(), c.headingDeg(), false, c.entryProgressM() + .05);
                guard.update(out, x, c.laneY(), c.headingDeg() + 25, 0, false, 0);
                var result = guard.update(out, x, c.laneY(), c.headingDeg() + 25, 0, false, .1);
                assertTrue(guard.controlsApproach(), "existing bounded momentum run-up remains available");
                assertTrue(Math.abs(result.vx()) > 2);
                assertFalse(result.completionAllowed());
                assertFalse(result.shotAllowed());
            }
        }
    }

    @Test
    void deployedBodyMustFullyClearBeforeTheExistingLevelConfirmationOpensShot() {
        for (boolean red : new boolean[] {false, true}) {
            var blue = AutoRoutines.trenchBumpPaths(false, true).get(1);
            var points = red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
            var c = BumpTraversal.find(points);
            var guard = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
            var out = output(3 * c.direction(), c.headingDeg(), false, 100);
            guard.update(out, c.centerX(), c.laneY(), c.headingDeg(), 6, false, 0);
            var oldTuckedClearance = guard.update(out, c.centerX() + c.direction() * 1.10,
                    c.laneY(), c.headingDeg(), 0, false, .02);
            assertFalse(oldTuckedClearance.completionAllowed(), "deployed footprint needs more than old tucked-body clearance");
            assertFalse(oldTuckedClearance.shotAllowed());
            double clearX = c.centerX() + c.direction() * 1.55;
            var confirming = guard.update(out, clearX, c.laneY(), c.headingDeg(), 0, false, .04);
            assertFalse(confirming.shotAllowed());
            assertTrue(Math.abs(confirming.vx()) > 0, "level confirmation keeps authored momentum");
            var cleared = guard.update(out, clearX, c.laneY(), c.headingDeg(), 0, false, .16);
            assertTrue(cleared.completionAllowed());
            assertTrue(cleared.shotAllowed(), "normal downstream readiness still owns actual feeding");
        }
    }

    @Test
    void deployedPolicyRetainsUnknownImuNavigationLaneAndTimeoutStops() {
        var points = AutoRoutines.trenchBumpPaths(false, true).get(1);
        var c = BumpTraversal.find(points);
        var out = output(-3, c.headingDeg(), false, 0);
        for (int fault = 0; fault < 4; fault++) {
            var guard = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
            guard.update(out, c.centerX(), c.laneY(), c.headingDeg(), 6, false, 0);
            // A center offset alone can still fit the deployed body; exercise the physical edge.
            var result = guard.update(out, c.centerX(), c.laneY() + (fault == 1 ? -.30 : 0),
                    fault == 2 ? Double.NaN : c.headingDeg(), fault == 0 ? Double.NaN : 6,
                    false, fault == 3 ? 2.0 : .1);
            assertEquals(0, result.vx(), "physical guard remains active for fault " + fault);
            assertEquals(0, result.vy());
            assertFalse(result.completionAllowed());
            assertFalse(result.shotAllowed());
        }
        var paused = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
        paused.update(out, c.centerX(), c.laneY(), c.headingDeg(), 6, false, 0);
        paused.pauseMotion(.1);
        var timedOut = paused.update(out, c.centerX(), c.laneY(), c.headingDeg(), 6, false, 2.0);
        assertEquals(0, timedOut.vx(), "navigation pause cannot restart the physical crossing timeout");
        assertFalse(timedOut.completionAllowed());
    }

    @Test
    void deployedFootprintMayNotSwingIntoHubDespiteRobotCenterBeingWithinLane() {
        var points = AutoRoutines.trenchBumpPaths(false, true).get(1);
        var c = BumpTraversal.find(points);
        var guard = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
        var out = output(-3, c.headingDeg(), false, 0);
        guard.update(out, c.centerX(), c.laneY(), c.headingDeg(), 6, false, 0);
        var unsafe = guard.update(out, c.centerX(), c.laneY() - .10, -135, 6, false, .1);
        assertEquals(0, unsafe.vx(), "full deployed outline, not only center-line error, must fit the safe bump lane");
        assertFalse(unsafe.completionAllowed());
        assertFalse(unsafe.shotAllowed());
    }

    @Test
    void deployedFirstInclineFrameCannotDriveAnUnsafeFootprintOntoRamp() {
        var points = AutoRoutines.trenchBumpPaths(false, true).get(1);
        var c = BumpTraversal.find(points);
        var out = output(-3, c.headingDeg(), false, 0);
        for (double yaw : new double[] {-135, Double.NaN}) {
            var guard = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
            var unsafe = guard.update(out, c.centerX(), c.laneY() - .10, yaw, 6, false, 0);
            assertEquals(0, unsafe.vx(), "first unsafe ramp frame cannot pass through unlatched follower request");
            assertFalse(unsafe.completionAllowed());
            assertFalse(unsafe.shotAllowed());
        }
    }

    @Test
    void deployedFootprintCorrectionRetainsImuAndElapsedDeadlinePriority() {
        var points = AutoRoutines.trenchBumpPaths(false, true).get(1);
        var c = BumpTraversal.find(points);
        var out = output(-3, c.headingDeg(), false, 0);
        for (boolean expired : new boolean[] {false, true}) {
            var guard = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
            guard.update(out, c.centerX(), c.laneY(), c.headingDeg(), 6, false, 0);
            var blocked = guard.update(out, c.centerX(), c.laneY() - .10, -135,
                    expired ? 6 : Double.NaN, false, expired ? 2.0 : .1);
            assertEquals(0, blocked.vx());
            assertEquals(0, blocked.vy(), "footprint correction cannot override stale IMU or crossing timeout");
            assertFalse(blocked.shotAllowed());
        }
    }

    @Test
    void deployedInvalidYawBreaksContinuousLevelConfirmation() {
        var points = AutoRoutines.trenchBumpPaths(false, true).get(1);
        var c = BumpTraversal.find(points);
        var guard = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
        var out = output(-3, c.headingDeg(), false, 100);
        guard.update(out, c.centerX(), c.laneY(), c.headingDeg(), 6, false, 0);
        double clearX = c.centerX() - 1.55;
        guard.update(out, clearX, c.laneY(), c.headingDeg(), 0, false, .1);
        guard.update(out, clearX, c.laneY(), Double.NaN, 0, false, .15);
        var recovered = guard.update(out, clearX, c.laneY(), c.headingDeg(), 0, false, .25);
        assertFalse(recovered.completionAllowed(), "level evidence must be continuous through valid yaw and footprint");
        assertFalse(recovered.shotAllowed());
        var confirmed = guard.update(out, clearX, c.laneY(), c.headingDeg(), 0, false, .36);
        assertTrue(confirmed.completionAllowed());
    }

    @Test
    void deployedOutboundClearanceFollowsDiagonalPathBeyondTheOldCrossingLane() {
        // Pass two now exits through the trench. Keep this outbound bump guard regression
        // independent of that catalog route, with the former physical crossing and diagonal exit.
        var leftOutbound = List.of(
                new PathPoint(2.90, 5.464, 150, AutoRoutines.BUMP_SPEED),
                new PathPoint(6.15, 5.464, 150, AutoRoutines.BUMP_SPEED),
                new PathPoint(6.50, 6.25, 150, AutoRoutines.BUMP_SPEED));
        for (boolean right : new boolean[] {false, true}) {
            for (boolean red : new boolean[] {false, true}) {
                var blue = right ? AutoRoutines.mirrored(leftOutbound) : leftOutbound;
                var points = red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
                var c = BumpTraversal.find(points);
                assertNotNull(c, "explicit outbound fixture must cross a bump on either side/alliance");
                var guard = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
                guard.update(output(3 * c.direction(), c.headingDeg(), false, 0),
                        c.centerX(), c.laneY(), c.headingDeg(), 6, false, 0);
                double lateralDirection = c.laneY() > frc.robot.field.RebuiltField.FIELD_WIDTH_Y / 2 ? 1 : -1;
                var diagonal = new PathFollower.Output(.2 * c.direction(), 2 * lateralDirection,
                        c.headingDeg() + 12, false, c.exitProgressM() + .1, 0, false, false);
                double clearX = c.centerX() + c.direction() * 1.55;
                var confirming = guard.update(diagonal, clearX, c.laneY(), c.headingDeg(), 0, false, .02);
                assertFalse(confirming.completionAllowed());
                assertFalse(confirming.shotAllowed());
                assertTrue(confirming.physicalCrossing(), "do not hand verification motion to generic unstick");
                assertEquals(diagonal.vx(), confirming.vx(), 1e-9);
                assertEquals(diagonal.vy(), confirming.vy(), 1e-9,
                        "after the whole deployed body is clear, preserve authored lateral motion");
                assertEquals(diagonal.headingDeg(), confirming.headingDeg(), 1e-9);
                assertTrue(Math.hypot(confirming.vx(), confirming.vy()) <= AutoRoutines.BUMP_SPEED + 1e-9);
                // The diagonal exit deliberately leaves both the old +/-0.10m lateral lane and
                // its x corridor. Neither may deadlock a fully cleared robot during confirmation.
                var outsideOldLane = guard.update(diagonal, clearX + c.direction() * .20,
                        c.laneY() + lateralDirection * .20, c.headingDeg(), 0, false, .08);
                assertTrue(outsideOldLane.physicalCrossing());
                assertFalse(outsideOldLane.completionAllowed());
                assertFalse(outsideOldLane.shotAllowed());
                assertEquals(diagonal.vy(), outsideOldLane.vy(), 1e-9);
                assertEquals(diagonal.headingDeg(), outsideOldLane.headingDeg(), 1e-9);
                var cleared = guard.update(diagonal, clearX + c.direction() * .25,
                        c.laneY() + lateralDirection * .25, c.headingDeg(), 0, false, .14);
                assertTrue(cleared.completionAllowed(), "continuous level confirmation must finish outside old lane");
                assertTrue(cleared.shotAllowed());
                assertEquals(diagonal.vx(), cleared.vx(), 1e-9);
                assertEquals(diagonal.vy(), cleared.vy(), 1e-9);
                assertEquals(diagonal.headingDeg(), cleared.headingDeg(), 1e-9);
            }
        }
    }

}
