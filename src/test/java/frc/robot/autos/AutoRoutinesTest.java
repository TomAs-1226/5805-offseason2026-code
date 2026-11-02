package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.util.AllianceFlipUtil;
import frc.robot.Constants;
import frc.robot.TunerConstants;
import frc.robot.power.PowerState;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;

/**
 * Tests the pure parts of {@link AutoRoutines}: the blue-frame points (do they mirror back to 581's
 * literal red-frame numbers, and to each other, the way the field's own symmetry demands) and the
 * routine step lists (plain data - no {@code SwerveSubsystem}, no {@code RobotManager}, no HAL), so
 * both are checked without simulating a robot.
 */
class AutoRoutinesTest {

    private static final double EPS = 1e-6;

    @Test
    void authoredReturnYawPointsTheRearShooterTowardTheCorrectHubOnAllFourRoutes() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean red : new boolean[] {false, true}) {
                var hub = red ? frc.robot.field.RebuiltField.RED_HUB_CENTER
                        : frc.robot.field.RebuiltField.BLUE_HUB_CENTER;
                for (int leg : new int[] {1, 4}) {
                    var blue = AutoRoutines.trenchBumpPaths(right, true).get(leg);
                    var points = red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
                    var end = points.get(points.size() - 1);
                    double hubBearing = Math.toDegrees(Math.atan2(hub.getY() - end.y(), hub.getX() - end.x()));
                    double rearBearing = end.headingDeg() + 180;
                    assertTrue(Math.abs(Math.IEEEremainder(rearBearing - hubBearing, 360)) < 5,
                            "coarse acquisition must face the rear shooter at its own hub: right=" + right + " red=" + red);
                }
            }
        }
    }

    @Test
    void existingDeepChoicesUseTheHubSideTwoPassPlanWithOriginalStartsAndIntakeMarkers() {
        for (boolean right : new boolean[] {false, true}) {
            var routine = right ? AutoRoutines.Routine.RIGHT_DEEP : AutoRoutines.Routine.LEFT_DEEP;
            assertEquals((right ? AutoRoutines.Routine.RIGHT_DEEP : AutoRoutines.Routine.LEFT_DEEP).startBlue,
                    routine.startBlue);
            var paths = AutoRoutines.undercutPaths(right);
            var strip = paths.get(0);
            var far = strip.get(strip.size() - 3);
            var end = strip.get(strip.size() - 1);
            assertEquals(7.35, far.x(), EPS);
            assertEquals(7.35, end.x(), EPS);
            assertEquals(right ? 90 : -90, far.headingDeg(), EPS);
            assertEquals(2.00, Math.abs(end.y() - far.y()), EPS);
            // The second pass: home-side lead-in, gated trench, clear exit, then the collecting U.
            var second = paths.get(3);
            assertEquals(2.60, second.get(1).x(), EPS);
            assertEquals(3.30, second.get(2).x(), EPS);
            assertEquals(5.75, second.get(3).x(), EPS);
            for (int i = 1; i <= 3; i++) {
                assertEquals(right ? frc.robot.field.RebuiltField.FIELD_WIDTH_Y - 7.45 : 7.45,
                        second.get(i).y(), EPS);
            }
            double deepest = second.stream().mapToDouble(PathPoint::x).max().orElseThrow();
            assertEquals(8.00, deepest, EPS, "the second strip runs past the first pass's 7.35, over the centre line");
            assertEquals(8.00 - 2 * AutoRoutines.SECOND_U_RADIUS_M, second.getLast().x(), EPS);
            assertEquals(right ? frc.robot.field.RebuiltField.FIELD_WIDTH_Y - 4.90 : 4.90,
                    second.getLast().y(), EPS, "the U ends on its hub-side arm, below the bump lane");
            double bottom = second.stream().mapToDouble(p -> right
                    ? frc.robot.field.RebuiltField.FIELD_WIDTH_Y - p.y() : p.y()).min().orElseThrow();
            assertEquals(4.90 - AutoRoutines.SECOND_U_RADIUS_M, bottom, EPS, "the U curves toward the field's middle");
            var steps = AutoRoutines.undercutSteps(right);
            var firstOut = (RoutineStep.DrivePath) steps.stream()
                    .filter(RoutineStep.DrivePath.class::isInstance).findFirst().orElseThrow();
            assertEquals(1, firstOut.requestAtPoint());
            assertEquals(5.75, firstOut.bluePoints().get(1).x(), EPS);
            assertEquals(RobotRequest.START_INTAKE, firstOut.request());
            assertTrue(steps.get(steps.size() - 1) instanceof RoutineStep.OnlyIfBefore);
            assertEquals(paths, AutoRoutines.trenchBumpPaths(right, true));
            assertEquals(paths.get(0), ((RoutineStep.DrivePath) AutoRoutines.onePassSteps(right, true).stream()
                    .filter(RoutineStep.DrivePath.class::isInstance).findFirst().orElseThrow()).bluePoints(),
                    "one-pass shares the same safe first collection");
        }
    }

    @Test
    void bothReturnsKeepCollectionYawAcrossTheBumpAndSecondDepartureSquaresForTheTrench() {
        for (boolean right : new boolean[] {false, true}) {
            var paths = AutoRoutines.trenchBumpPaths(right, true);
            for (int leg : new int[] {1, 4}) {
                var back = paths.get(leg);
                assertEquals(right ? 90 : -90, back.get(0).headingDeg(), EPS);
                // The first return turns to the hub only from x 2.70, well clear of the ramp.
                for (int point = 1; point < back.size() - (leg == 1 ? 2 : 1); point++) {
                    assertEquals(back.get(0).headingDeg(), back.get(point).headingDeg(), EPS,
                            "no preparatory bump-facing turn on either return");
                }
                int gate = AutoRoutines.bumpEntryGate(back);
                assertEquals(leg == 1 ? 6.45 : 6.40, back.get(gate).x(), EPS);
                assertEquals(.10, back.get(gate).gateM(), EPS);
                assertEquals(leg == 1 ? 2.10 : 1.85, back.get(back.size() - 1).x(), EPS);
            }
            var second = paths.get(3);
            assertEquals(right ? 90 : -90, second.get(1).headingDeg(), EPS);
            assertEquals(second.get(1).headingDeg(), second.get(2).headingDeg(), EPS);
            assertEquals(3, AutoRoutines.trenchBumpIntakeOutAt()[1]);
            assertEquals(3, AutoRoutines.trenchBumpIntakeOutAt()[2]);
        }
    }

    @Test
    void deployedBumpEntryPassesWhileYawCorrectsAndOtherGatesKeepTheirRequirements() {
        AllianceFlipUtil.configure(frc.robot.field.RebuiltField.FIELD_LENGTH_X,
                frc.robot.field.RebuiltField.FIELD_WIDTH_Y, AllianceFlipUtil.Symmetry.ROTATIONAL);
        for (boolean right : new boolean[] {false, true}) {
            for (boolean red : new boolean[] {false, true}) {
                for (int leg : new int[] {1, 4}) {
                    var blue = AutoRoutines.trenchBumpPaths(right, true).get(leg);
                    var points = red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
                    int gate = AutoRoutines.bumpEntryGate(points);
                    var f = new PathFollower(points, PathFollower.Limits.DEFAULT);
                    var start = points.get(0);
                    var at = points.get(gate);
                    double yaw = at.headingDeg() + 25;
                    for (int i = 0; i <= 40; i++) {
                        double t = i / 40.0;
                        f.update(start.x() + (at.x() - start.x()) * t,
                                start.y() + (at.y() - start.y()) * t, yaw, .02,
                                index -> index == gate, index -> index != gate);
                    }
                    var out = f.update(at.x(), at.y(), yaw, .02,
                            index -> index == gate, index -> index != gate);
                    assertFalse(out.holdingAtGate(), "no heading or retraction wait at the open bump");
                    assertTrue(Math.hypot(out.vx(), out.vy()) > .1);
                }
            }
        }
        var tight = List.of(new PathPoint(0, 0, 180, 3),
                new PathPoint(1, 0, 180, 3).gated(.1), new PathPoint(3, 0, 180, 3));
        var f = new PathFollower(tight, PathFollower.Limits.DEFAULT);
        for (int i = 0; i <= 50; i++) f.update(i * .02, 0, 90, .02, gate -> true);
        assertTrue(f.update(1, 0, 90, .02, gate -> true).holdingAtGate(), "default trench heading gate remains");
    }

    @Test
    void partialTuckOpensOnlyTheAuthoredBumpEntryForBothSidesAndAlliances() {
        AllianceFlipUtil.configure(frc.robot.field.RebuiltField.FIELD_LENGTH_X,
                frc.robot.field.RebuiltField.FIELD_WIDTH_Y, AllianceFlipUtil.Symmetry.ROTATIONAL);
        for (boolean right : new boolean[] {false, true}) {
            var paths = AutoRoutines.trenchBumpPaths(right, true);
            for (boolean red : new boolean[] {false, true}) {
                for (int pathIndex : new int[] {0, 1, 3, 4}) {
                    var authored = paths.get(pathIndex);
                    var points = red ? authored.stream().map(AutoRoutines::flipped).toList() : authored;
                    int gate = AutoRoutines.bumpEntryGate(points);
                    if (pathIndex == 0 || pathIndex == 3) {
                        assertEquals(-1, gate, "the first departure's trench cannot accept partial tuck");
                        continue;
                    }
                    assertTrue(gate > 0, "a real authored entry gate must precede the crossing");
                    double entryX = pathIndex == 1 ? 6.45 : 6.40;
                    assertEquals(red ? frc.robot.field.RebuiltField.FIELD_LENGTH_X - entryX : entryX,
                            points.get(gate).x(), EPS, "only the actual pre-bump entry is relaxed");
                    var f = new PathFollower(points, PathFollower.Limits.DEFAULT);
                    PathPoint at = points.get(gate);
                    // Let projection advance locally from the actual start to the gate.
                    PathPoint start = points.get(0);
                    for (int i = 0; i <= 40; i++) {
                        double fraction = i / 40.0;
                        f.update(start.x() + (at.x() - start.x()) * fraction,
                                start.y() + (at.y() - start.y()) * fraction,
                                at.headingDeg(), .02, ignored -> false);
                    }
                    assertTrue(f.update(at.x(), at.y(), at.headingDeg(), .02, ignored -> false).holdingAtGate());
                    assertFalse(f.update(at.x(), at.y(), at.headingDeg(), .02,
                            index -> index == gate).holdingAtGate());
                }
            }
        }
    }

    @Test
    void aMixedPathStillRequiresFullTuckAtItsOtherTightGate() {
        var points = List.of(new PathPoint(0, 5.464, 180, 3),
                new PathPoint(1, 5.464, 180, 3).gated(.15),
                new PathPoint(2.90, 5.464, 180, 3).gated(.15),
                new PathPoint(6.15, 5.464, 180, 3));
        int bumpGate = AutoRoutines.bumpEntryGate(points);
        assertEquals(2, bumpGate);
        var f = new PathFollower(points, PathFollower.Limits.DEFAULT);
        for (int i = 0; i <= 50; i++) f.update(i * .02, 5.464, 180, .02, gate -> gate == bumpGate);
        assertTrue(f.update(1, 5.464, 180, .02, gate -> gate == bumpGate).holdingAtGate(),
                "bump-ready cannot open the earlier non-bump tight gate");
    }

    @Test
    void theClearMovingShotHasAnExplicitCapEvenWhenAimingCannotActivate() {
        double[] diagonal = AutoRoutines.scoringTranslation(-3, 4);
        assertEquals(.75, Math.hypot(diagonal[0], diagonal[1]), EPS);
        assertEquals(-.6, diagonal[0] / Math.hypot(diagonal[0], diagonal[1]), EPS);
        double[] slow = AutoRoutines.scoringTranslation(.2, -.1);
        assertEquals(.2, slow[0], EPS);
        assertEquals(-.1, slow[1], EPS);
    }

    @Test
    void onlyTheActualSquareBumpRoutesReceiveTheLoadedTurnBudget() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean deep : new boolean[] {false, true}) {
                List<List<PathPoint>> paths = AutoRoutines.trenchBumpPaths(right, deep);
                assertFalse(AutoRoutines.containsBumpCrossing(paths.get(0)), "the trench/Fuel pass is unchanged");
                assertTrue(AutoRoutines.containsBumpCrossing(paths.get(1)), "first square return");
                assertFalse(AutoRoutines.containsBumpCrossing(paths.get(2)), "stationary volley is unchanged");
                assertFalse(AutoRoutines.containsBumpCrossing(paths.get(3)), "second departure uses the trench");
                assertTrue(AutoRoutines.containsBumpCrossing(paths.get(4)), "second square return");
            }
        }
    }

    @Test
    void aLoadedBumpRetainsTranslationHeadroomInsteadOfSaturatingTheCornerWheels() {
        double turn = AutoRoutines.pathTurnRate(-4.5, true, false, -3, 0, 9);
        assertEquals(-1.5, turn, EPS);
        assertEquals(1.5, AutoRoutines.pathTurnRate(4.5, true, false, -3, 0, 3), EPS);
        double radius = Math.hypot(Constants.Chassis.MODULE_X_IN, Constants.Chassis.MODULE_Y_IN) * .0254;
        double freeSpeed = TunerConstants.kSpeedAt12Volts.in(org.wpilib.units.Units.MetersPerSecond);
        // Translation plus the largest possible rotational contribution bounds every module,
        // regardless of robot heading. This avoids normalizing away the 3 m/s crossing command.
        assertTrue(3 + Math.abs(turn) * radius < freeSpeed);
        double oldCornerSpeed = Math.hypot(3 + 4.5 * Constants.Chassis.MODULE_Y_IN * .0254,
                4.5 * Constants.Chassis.MODULE_X_IN * .0254);
        assertTrue(oldCornerSpeed > freeSpeed, "the old saturated correction exceeded wheel-speed headroom");
    }

    @Test
    void theLoadedBudgetLeavesFlatMissingImuAndStationaryAlignmentUnchanged() {
        for (double inclination : new double[] {0, 2.99, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertEquals(4.5, AutoRoutines.pathTurnRate(8, true, false, 3, 0, inclination), EPS);
        }
        assertEquals(4.5, AutoRoutines.pathTurnRate(8, false, false, 3, 0, 9), EPS);
        assertEquals(4.5, AutoRoutines.pathTurnRate(8, true, true, 3, 0, 9), EPS);
        assertEquals(4.5, AutoRoutines.pathTurnRate(8, true, false, 0, 0, 9), EPS);
        assertEquals(4.5, AutoRoutines.pathTurnRate(8, true, false, .2, 0, 9), EPS);
        assertEquals(.5, AutoRoutines.pathTurnRate(.5, true, false, 3, 0, 9), EPS);
    }

    @Test
    void anEndpointReachedBeforeRaceCancellationCannotBecomeALostPath() {
        PathFollower follower = new PathFollower(List.of(
                new PathPoint(0, 0, 0, 2),
                new PathPoint(1, 0, 0, 2)), PathFollower.Limits.DEFAULT);
        AutoRoutines.PathArrival arrival = new AutoRoutines.PathArrival();
        arrival.observe(follower.update(0, 0, 0, .02, true));
        assertFalse(arrival.reached(), "starting short of the endpoint must still permit a real abort");
        PathFollower.Output atEnd = follower.update(1, 0, 0, .02, true);
        assertTrue(atEnd.arrived());
        arrival.observe(atEnd);
        PathFollower.Output afterMomentum = follower.update(1.10, 0, 0, .02, true);
        assertFalse(afterMomentum.arrived(), "the next sample is outside the existing endpoint tolerance");
        arrival.observe(afterMomentum);
        assertTrue(arrival.reached(), "race cleanup must retain the successful endpoint visit");
        arrival.reset();
        assertFalse(arrival.reached(), "a later leg must still require its own endpoint");
    }

    // ============================================================================================
    // Point mirroring
    // ============================================================================================

    @Test
    void eighteenRoutineFactoriesRemainWithoutShallowChoices() {
        // Five retained historical factories, four deep one/two-pass choices, two trench preload
        // one-pass choices, the Right bump start, two Dolphin buddy 2-sweeps, two trench dips and two
        // trench disruptors. The chooser omits the historical factories.
        assertEquals(18, AutoRoutines.Routine.values().length);
    }

    @Test
    void theDolphinBuddyIsTheDeepTwoSweepLeavingItsFirstSpotSixTenthsSooner() {
        for (boolean right : new boolean[] {false, true}) {
            var deep = AutoRoutines.trenchBumpSteps(right, true);
            var dolphin = AutoRoutines.dolphinSteps(right);
            assertEquals(deep.size(), dolphin.size());
            int first = AutoRoutines.adaptiveFirstVolleyIndex(dolphin);
            assertEquals(AutoRoutines.adaptiveFirstVolleyIndex(deep), first, "the same first volley, still adaptive");
            for (int i = 0; i < deep.size(); i++) {
                if (i != first) assertEquals(deep.get(i), dolphin.get(i), "nothing else changes at step " + i);
            }
            var shot = ((RoutineStep.AimedShotEither) dolphin.get(first)).whenPoseIsFresh();
            var plain = ((RoutineStep.AimedShotEither) deep.get(first)).whenPoseIsFresh();
            assertEquals(AutoRoutines.DOLPHIN_EARLY_LEAVE_S, plain.maxSeconds() - shot.maxSeconds(), 1e-9);
        }
        assertTrue(java.util.Arrays.stream(AutoRoutines.Routine.values())
                .noneMatch(routine -> routine.label.toLowerCase().contains("shallow")));
    }

    @Test
    void doNothingStartsAtTheOrigin() {
        Pose2d start = AutoRoutines.Routine.DO_NOTHING.startBlue;
        assertEquals(0.0, start.getX(), EPS);
        assertEquals(0.0, start.getY(), EPS);
        assertEquals(0.0, start.getRotation().getDegrees(), EPS);
    }

    @Test
    void leftNormalStartMirrorsBackTo581sRedLiteral() {
        AllianceFlipUtil.configure(16.54, 8.07, AllianceFlipUtil.Symmetry.ROTATIONAL);
        // 581 LeftNormalAuto.getStartingPoint(): Point.ofRed(new Pose2d(12.1, 0.47, kCCW_90deg)).
        Pose2d red = AllianceFlipUtil.flip(AutoRoutines.Routine.LEFT_NORMAL.startBlue);
        assertEquals(12.1, red.getX(), EPS);
        assertEquals(0.47, red.getY(), EPS);
        assertEquals(90.0, red.getRotation().getDegrees(), EPS);
    }

    @Test
    void rightNormalStartMirrorsBackTo581sRedLiteral() {
        AllianceFlipUtil.configure(16.54, 8.07, AllianceFlipUtil.Symmetry.ROTATIONAL);
        // 581 RightNormalAuto.getStartingPoint(): Point.ofRed(new Pose2d(12.1, 7.6, kCW_90deg)).
        Pose2d red = AllianceFlipUtil.flip(AutoRoutines.Routine.RIGHT_NORMAL.startBlue);
        assertEquals(12.1, red.getX(), EPS);
        assertEquals(7.6, red.getY(), EPS);
        assertEquals(-90.0, red.getRotation().getDegrees(), EPS);
    }

    @Test
    void leftSpecialStartMirrorsBackTo581sRedLiteral() {
        AllianceFlipUtil.configure(16.54, 8.07, AllianceFlipUtil.Symmetry.ROTATIONAL);
        // 581 LeftSpecialAuto.getStartingPoint(): Point.ofRed(new Pose2d(13.0, 0.47, kCCW_90deg)).
        Pose2d red = AllianceFlipUtil.flip(AutoRoutines.Routine.LEFT_SPECIAL.startBlue);
        assertEquals(13.0, red.getX(), EPS);
        assertEquals(0.47, red.getY(), EPS);
        assertEquals(90.0, red.getRotation().getDegrees(), EPS);
    }

    @Test
    void rightSpecialStartMirrorsBackTo581sRedLiteral() {
        AllianceFlipUtil.configure(16.54, 8.07, AllianceFlipUtil.Symmetry.ROTATIONAL);
        // 581 RightSpecialAuto.getStartingPoint(): Point.ofRed(new Pose2d(13.0, 7.6, kCW_90deg)).
        Pose2d red = AllianceFlipUtil.flip(AutoRoutines.Routine.RIGHT_SPECIAL.startBlue);
        assertEquals(13.0, red.getX(), EPS);
        assertEquals(7.6, red.getY(), EPS);
        assertEquals(-90.0, red.getRotation().getDegrees(), EPS);
    }

    @Test
    void leftAndRightNormalStartsAreFieldMirrorsOfEachOther() {
        // Left and Right are the depot/outpost sides of the same field - a Y-mirror about the
        // field's own centerline, independent of which alliance is later applied on top.
        Pose2d left = AutoRoutines.Routine.LEFT_NORMAL.startBlue;
        Pose2d right = AutoRoutines.Routine.RIGHT_NORMAL.startBlue;
        assertEquals(left.getX(), right.getX(), EPS);
        assertEquals(8.07, left.getY() + right.getY(), EPS);
    }

    @Test
    void redFlipIsItsOwnInverseForEveryRoutineStart() {
        AllianceFlipUtil.configure(16.54, 8.07, AllianceFlipUtil.Symmetry.ROTATIONAL);
        for (AutoRoutines.Routine routine : AutoRoutines.Routine.values()) {
            Pose2d original = routine.startBlue;
            Pose2d roundTrip = AllianceFlipUtil.flip(AllianceFlipUtil.flip(original));
            assertEquals(original.getX(), roundTrip.getX(), EPS, routine.name());
            assertEquals(original.getY(), roundTrip.getY(), EPS, routine.name());
            assertEquals(
                    original.getRotation().getDegrees(), roundTrip.getRotation().getDegrees(), EPS, routine.name());
        }
    }

    // ============================================================================================
    // Routine step order (pure data)
    // ============================================================================================

    @Test
    void onePassKeepsTheCurrentFirstCollectionAndMovingReturnWithoutSecondAdmission() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean deep : new boolean[] {false, true}) {
                var original = AutoRoutines.trenchBumpSteps(right, deep);
                var single = AutoRoutines.onePassSteps(right, deep);
                assertEquals(original.size() - 1, single.size());
                assertTrue(single.stream().noneMatch(RoutineStep.OnlyIfBefore.class::isInstance));
                int movingReturns = 0;
                for (int i = 0; i < single.size(); i++) {
                    if (single.get(i) instanceof RoutineStep.AimedShotEither finish) {
                        assertEquals(new RoutineStep.AimedShot(2.0, 3.25), finish.whenPoseIsFresh());
                        assertEquals(finish.whenPoseIsFresh(), finish.otherwise());
                    } else {
                        assertEquals(original.get(i), single.get(i), "current travel, power and requests remain identical");
                    }
                    if (single.get(i) instanceof RoutineStep.DrivePath path && path.shootFromPoint() >= 0) {
                        movingReturns++;
                        assertEquals(RobotRequest.PREPARE_SCORE, path.request());
                    }
                }
                assertEquals(1, movingReturns, "the single pass still shoots during its real clear return");
                assertEquals(new RoutineStep.Request(RobotRequest.IDLE), single.get(single.size() - 1));
            }
        }
    }

    @Test
    void disruptorsShareTheOnePassTrenchStartsAndExistingCaps() {
        for (boolean right : new boolean[] {false, true}) {
            var routine = right ? AutoRoutines.Routine.RIGHT_DISRUPTOR : AutoRoutines.Routine.LEFT_DISRUPTOR;
            var onePass = right ? AutoRoutines.Routine.RIGHT_DEEP_ONE_PASS : AutoRoutines.Routine.LEFT_DEEP_ONE_PASS;
            var path = AutoRoutines.disruptorPath(right);
            assertEquals(onePass.startBlue, routine.startBlue);
            assertEquals(routine.startBlue.getX(), path.get(0).x(), EPS);
            assertEquals(routine.startBlue.getY(), path.get(0).y(), EPS);
            assertEquals(routine.startBlue.getRotation().getDegrees(), path.get(0).headingDeg(), EPS);
            var out = AutoRoutines.trenchBumpPaths(right, true).get(0);
            assertEquals(out.get(0), path.get(0));
            assertEquals(out.get(1), path.get(1));
            assertTrue(!AutoRoutines.containsBumpCrossing(path), "trench departure avoids an unnecessary ramp crossing");
            assertTrue(path.get(3).gateM() > 0, "alignment precedes the bumper sweep");
            assertEquals(7.60, path.get(4).x(), EPS);
            for (int i = 0; i < path.size(); i++) {
                assertEquals(right ? 90 : -90, path.get(i).headingDeg(), EPS);
                assertTrue(path.get(i).maxSpeedMps() <= (i < 2 ? 4.0 : 3.6),
                        "same trench/sweep caps as current collection autos");
            }
        }
    }

    @Test
    void doNothingIsJustTheTwoHomingRequestsAndNeverDrives() {
        List<RoutineStep> steps = AutoRoutines.doNothingSteps();
        assertEquals(2, steps.size());
        assertEquals(RobotRequest.HOME_DEPLOY, requestAt(steps, 0));
        assertEquals(RobotRequest.HOME_HOOD, requestAt(steps, 1));
        assertTrue(steps.stream().noneMatch(s -> s instanceof RoutineStep.DriveTo), "do-nothing must not drive");
    }

    @Test
    void leftNormalIsThreeIdenticallyShapedCycles() {
        List<RoutineStep> steps = AutoRoutines.leftNormalSteps();
        assertEquals(2 + 3 * 10, steps.size(), "2 homing requests + 3 cycles of 10 steps each");

        long driveLegs = steps.stream().filter(s -> s instanceof RoutineStep.DriveTo).count();
        assertEquals(6, driveLegs, "3 cycles x (collect leg + shoot leg)");

        long scoreRequests = countRequests(steps, RobotRequest.PREPARE_SCORE);
        assertEquals(3, scoreRequests, "one score request per cycle");

        long intakeStarts = countRequests(steps, RobotRequest.START_INTAKE);
        long intakeStops = countRequests(steps, RobotRequest.STOP_INTAKE);
        assertEquals(3, intakeStarts);
        assertEquals(3, intakeStops, "every intake started in a cycle is also stopped in it");
    }

    @Test
    void leftNormalFirstCycleRestoresTravelPowerBetweenWarmupAndReturnDrive() {
        List<RoutineStep> steps = AutoRoutines.leftNormalSteps();
        // Index 0-1 are the two homing requests; the first cycle starts at index 2.
        assertEquals(new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT), steps.get(2), "581's first intake segment");
        assertEquals(RobotRequest.START_INTAKE, requestAt(steps, 3));
        assertTrue(steps.get(4) instanceof RoutineStep.DriveTo, "collect point");
        assertEquals(RobotRequest.STOP_INTAKE, requestAt(steps, 5));
        assertEquals(RobotRequest.WARMUP_SCORE, requestAt(steps, 6));
        assertEquals(new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT), steps.get(7));
        assertTrue(steps.get(8) instanceof RoutineStep.DriveTo, "shoot point");
        assertEquals(RobotRequest.PREPARE_SCORE, requestAt(steps, 9));
        assertEquals(new RoutineStep.AimedShot(2.0, 3.25), steps.get(10),
                "the aim turns the robot onto the shot, for 581's SHOOT window: 2 s, then until empty, 3.25 s at most");
        assertEquals(RobotRequest.IDLE, requestAt(steps, 11));
        // The later cycles intake at 581's PRIORITIZE_INTAKE.
        assertEquals(new RoutineStep.Power(PowerState.PRIORITIZE_INTAKE), steps.get(12));
    }

    @Test
    void aFreshPoseDoesNotShortenTheStationaryFinishBeforeReadinessCanQualify() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean deep : new boolean[] {false, true}) {
                List<RoutineStep> first = AutoRoutines.trenchBumpSteps(right, deep);
                RoutineStep.OnlyIfBefore second = (RoutineStep.OnlyIfBefore) first.get(first.size() - 1);
                List<List<RoutineStep>> cycles = List.of(first, second.steps());
                for (int i = 0; i < cycles.size(); i++) {
                    List<RoutineStep> cycle = cycles.get(i);
                    RoutineStep.AimedShotEither finish = (RoutineStep.AimedShotEither) cycle.stream()
                            .filter(RoutineStep.AimedShotEither.class::isInstance).findFirst().orElseThrow();
                    double maximum = i == 0 ? 4.0 : 1.1;
                    assertEquals(new RoutineStep.AimedShot(i == 0 ? 1.5 : 0.6, maximum, i == 1),
                            finish.whenPoseIsFresh());
                    assertEquals(finish.whenPoseIsFresh(), finish.otherwise());
                    assertEquals(maximum, AutoRoutines.trenchBumpShotFinishSeconds(i, deep), EPS,
                            "the metadata supplies the upper bound before runtime reserve clamping");
                    assertEquals(i == 0, AutoRoutines.adaptiveFirstVolleyIndex(cycle) >= 0,
                            "only the first two-pass finish adapts to the second admission");
                }
            }
        }
    }

    @Test
    void firstVolleySpendsOnlySpareTimeAndNeverShortensItsOrdinaryMinimum() {
        assertEquals(4.0, AutoRoutines.firstVolleyFinishSeconds(0), EPS);
        assertEquals(3.0, AutoRoutines.firstVolleyFinishSeconds(6), EPS);
        assertEquals(1.5, AutoRoutines.firstVolleyFinishSeconds(7.5), EPS);
        assertEquals(AutoRoutines.remainingAutoSeconds(0, 7.6), AutoRoutines.firstVolleyFinishSeconds(7.6), EPS);
        assertEquals(AutoRoutines.remainingAutoSeconds(0, 10), AutoRoutines.firstVolleyFinishSeconds(10), EPS,
                "when a second full cycle cannot fit, finish the first volley instead of idling away auto");
        assertEquals(AutoRoutines.remainingAutoSeconds(0, 10.7), AutoRoutines.firstVolleyFinishSeconds(10.7), EPS);
        assertEquals(0, AutoRoutines.firstVolleyFinishSeconds(20), EPS);
        assertEquals(1.5, AutoRoutines.firstVolleyFinishSeconds(Double.NaN), EPS);
        assertEquals(1.5, AutoRoutines.firstVolleyFinishSeconds(-1), EPS);
        double latestSecondStart = AutoRoutines.AUTO_DEADLINE_S - AutoRoutines.SWEEP_2_RESERVE_S;
        for (double elapsed = 0; elapsed <= 7.5; elapsed += .025) {
            double finish = AutoRoutines.firstVolleyFinishSeconds(elapsed);
            assertTrue(finish >= 1.5 && finish <= 4.0);
            assertTrue(elapsed + finish <= latestSecondStart - .3 + EPS,
                    "when the minimum fits, preserve .3 s for admission handoff");
        }
        for (boolean right : new boolean[] {false, true}) {
            var single = AutoRoutines.onePassSteps(right, true);
            assertEquals(-1, AutoRoutines.adaptiveFirstVolleyIndex(single),
                    "one pass keeps its longer finish without reserving a nonexistent second cycle");
        }
    }

    @Test
    void everyNonSweepReturnRestoresTravelPowerAfterWarmupBeforeDriving() {
        for (List<RoutineStep> steps : List.of(AutoRoutines.leftNormalSteps(), AutoRoutines.rightNormalSteps(),
                AutoRoutines.leftSpecialSteps(), AutoRoutines.rightSpecialSteps())) {
            for (int i = 0; i < steps.size(); i++) {
                if (steps.get(i).equals(new RoutineStep.Request(RobotRequest.WARMUP_SCORE))) {
                    assertEquals(new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT), steps.get(i + 1));
                    assertTrue(steps.get(i + 2) instanceof RoutineStep.DriveTo);
                }
            }
        }
    }

    @Test
    void everyShotInEveryRoutineIsAimed() {
        for (List<RoutineStep> steps : List.of(AutoRoutines.leftNormalSteps(), AutoRoutines.rightNormalSteps(),
                AutoRoutines.leftSpecialSteps(), AutoRoutines.rightSpecialSteps())) {
            for (int i = 0; i < steps.size(); i++) {
                if (steps.get(i) instanceof RoutineStep.Request r && r.request() == RobotRequest.PREPARE_SCORE) {
                    assertTrue(steps.get(i + 1) instanceof RoutineStep.AimedShot, "the step after a score request");
                }
            }
        }
    }

    @Test
    void rightNormalHasTheSameShapeAsLeftNormal() {
        List<RoutineStep> left = AutoRoutines.leftNormalSteps();
        List<RoutineStep> right = AutoRoutines.rightNormalSteps();
        assertEquals(left.size(), right.size());
        for (int i = 0; i < left.size(); i++) {
            assertEquals(left.get(i).getClass(), right.get(i).getClass(), "step " + i);
        }
    }

    @Test
    void specialAutosNeverReshootTheSecondCycleAndEndIdle() {
        for (List<RoutineStep> steps : List.of(AutoRoutines.leftSpecialSteps(), AutoRoutines.rightSpecialSteps())) {
            assertEquals(1, countRequests(steps, RobotRequest.PREPARE_SCORE), "581 never re-shoots cycle 2 in auto");
            assertEquals(RobotRequest.STOP_INTAKE, requestAt(steps, steps.size() - 2));
            assertEquals(RobotRequest.IDLE, requestAt(steps, steps.size() - 1));
        }
    }

    @Test
    void specialAutosHomeThenIntakeWithoutAnIntentionalStartDelay() {
        for (List<RoutineStep> steps : List.of(AutoRoutines.leftSpecialSteps(), AutoRoutines.rightSpecialSteps())) {
            assertEquals(RobotRequest.HOME_DEPLOY, requestAt(steps, 0));
            assertEquals(RobotRequest.HOME_HOOD, requestAt(steps, 1));
            assertEquals(new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT), steps.get(2));
            assertEquals(RobotRequest.START_INTAKE, requestAt(steps, 3));
            assertTrue(steps.get(4) instanceof RoutineStep.DriveTo, "first travel leg follows setup immediately");
            assertFalse(steps.stream().anyMatch(RoutineStep.WaitSeconds.class::isInstance));
        }
    }

    @Test
    void everyDriveLegHasAPositiveTimeout() {
        for (List<RoutineStep> steps :
                List.of(
                        AutoRoutines.leftNormalSteps(),
                        AutoRoutines.rightNormalSteps(),
                        AutoRoutines.leftSpecialSteps(),
                        AutoRoutines.rightSpecialSteps())) {
            for (RoutineStep step : steps) {
                if (step instanceof RoutineStep.DriveTo drive) {
                    assertTrue(drive.timeoutSeconds() > 0, drive.label() + " needs a safety timeout");
                }
            }
        }
    }

    // ============================================================================================
    // Helpers
    // ============================================================================================

    @Test
    void collectionPrespinUsesOnlyExistingDeepSafeOutwardMarkers() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean deep : new boolean[] {false, true}) {
                var paths = AutoRoutines.trenchBumpPaths(right, deep);
                for (int leg : new int[] {0, 3}) {
                    int marker = AutoRoutines.trenchBumpIntakeOutAt()[leg == 0 ? 0 : 1];
                    var collect = new RoutineStep.DrivePath("unchanged outward leg", paths.get(leg), 7,
                            marker, RobotRequest.START_INTAKE);
                    // Both variants now share the deep second pass.
                    assertEquals(leg == 3, AutoRoutines.startsDeepCollectionWarmup(collect));
                    assertFalse(AutoRoutines.startsDeepCollectionWarmup(new RoutineStep.DrivePath(
                            "earlier unsafe marker", paths.get(leg), 7, marker - 1, RobotRequest.START_INTAKE)));
                    assertFalse(AutoRoutines.startsDeepCollectionWarmup(new RoutineStep.DrivePath(
                            "different request", paths.get(leg), 7, marker, RobotRequest.PREPARE_SCORE)));
                }
                for (int leg : new int[] {1, 4}) {
                    assertFalse(AutoRoutines.startsDeepCollectionWarmup(new RoutineStep.DrivePath(
                            "return", paths.get(leg), 7, 2, RobotRequest.START_INTAKE)));
                }
            }
        }
    }

    @Test
    void bothPassesBatchOnlyOrderedPrespinAndTravelWithoutRetractionBeforeTheRealReturn() {
        for (boolean right : new boolean[] {false, true}) {
            var first = AutoRoutines.trenchBumpSteps(right, true);
            var second = ((RoutineStep.OnlyIfBefore) first.get(first.size() - 1)).steps();
            var departure = (RoutineStep.DrivePathEither) second.stream()
                    .filter(RoutineStep.DrivePathEither.class::isInstance).findFirst().orElseThrow();
            for (var branch : List.of(departure.whenPoseIsFresh(), departure.otherwise())) {
                assertEquals(RoutineStep.BumpMode.SQUARE_TUCKED, branch.bumpMode());
                assertEquals(3, branch.requestAtPoint(), "rollers/deployment start only after the trench exit");
            }
            for (var cycle : List.of(first, second, AutoRoutines.onePassSteps(right, true))) {
                int groups = 0;
                for (int i = 0; i < cycle.size(); i++) {
                    if (!AutoRoutines.hasReturnPreparationAt(cycle, i)) continue;
                    groups++;
                    var altered = new java.util.ArrayList<>(cycle);
                    altered.set(i, new RoutineStep.Request(RobotRequest.START_INTAKE));
                    assertFalse(AutoRoutines.hasReturnPreparationAt(altered, i));
                    altered.set(i, cycle.get(i));
                    altered.set(i + 2, new RoutineStep.Power(PowerState.SCORING));
                    assertFalse(AutoRoutines.hasReturnPreparationAt(altered, i),
                            "the restored travel allowance must follow synchronous warmup");
                }
                assertEquals(1, groups, "one exact return group per actual collection pass");
                assertFalse(AutoRoutines.hasReturnPreparationAt(cycle, -1));
                assertFalse(AutoRoutines.hasReturnPreparationAt(cycle, cycle.size() - 1));
            }
        }
        for (var other : List.of(AutoRoutines.leftNormalSteps(), AutoRoutines.rightNormalSteps(),
                AutoRoutines.leftSpecialSteps(), AutoRoutines.rightSpecialSteps())) {
            for (int i = 0; i < other.size(); i++) assertFalse(AutoRoutines.hasReturnPreparationAt(other, i));
        }
    }

    @Test
    void bothSweepCyclesRestoreTravelPowerAfterWarmupBeforeRequestingTheShot() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean deep : new boolean[] {false, true}) {
                List<RoutineStep> first = AutoRoutines.trenchBumpSteps(right, deep);
                RoutineStep.OnlyIfBefore second = (RoutineStep.OnlyIfBefore) first.get(first.size() - 1);
                assertEquals(AutoRoutines.AUTO_DEADLINE_S - AutoRoutines.SWEEP_2_RESERVE_S,
                        second.beforeSeconds(), EPS, "admission leaves time for the full short second cycle");
                for (List<RoutineStep> cycle : List.of(first, second.steps())) {
                    int warmup = -1;
                    for (int i = 0; i < cycle.size(); i++) {
                        if (cycle.get(i).equals(new RoutineStep.Request(RobotRequest.WARMUP_SCORE))) {
                            warmup = i;
                            break;
                        }
                    }
                    assertTrue(warmup >= 0);
                    assertEquals(new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT), cycle.get(warmup + 1));
                    RoutineStep.DrivePath back = (RoutineStep.DrivePath) cycle.get(warmup + 2);
                    if (cycle == first) {
                        assertEquals(RobotRequest.PREPARE_SCORE, back.request());
                        assertEquals(back.bluePoints().size() - 2, back.requestAtPoint());
                        assertEquals(back.bluePoints().size() - 2, back.shootFromPoint());
                        assertTrue(Math.hypot(back.bluePoints().get(back.shootFromPoint()).x()
                                - back.bluePoints().getLast().x(), back.bluePoints().get(back.shootFromPoint()).y()
                                - back.bluePoints().getLast().y()) >= .60 - EPS);
                    } else {
                        assertEquals(null, back.request(), "second return only prespins; it never feeds while travelling");
                        assertEquals(-1, back.requestAtPoint());
                        assertEquals(-1, back.shootFromPoint(),
                                "authored coarse hub yaw retains full travel speed; qualified aim starts stationary");
                        assertEquals(new RoutineStep.Request(RobotRequest.PREPARE_SCORE), cycle.get(warmup + 3));
                    }
                    assertTrue(back.timeoutSeconds() <= 7.0);
                    assertEquals(new RoutineStep.Request(RobotRequest.STOP_INTAKE), cycle.get(warmup - 1));
                    assertEquals(RoutineStep.BumpMode.DEPLOYED, back.bumpMode());
                    assertEquals(1, countRequests(cycle, RobotRequest.STOW_INTAKE),
                            "both trench departures request a safe full stow");
                    assertTrue(back.bluePoints().stream().anyMatch(p -> p.gateM() > 0 && p.gateM() <= .15),
                            "retain position alignment for the safe bump lane");
                    assertEquals(AutoRoutines.BUMP_SPEED,
                            back.bluePoints().get(back.bluePoints().size() - 1).maxSpeedMps(), EPS,
                            "a moving-shot segment cap must not make the return brake on the ramp");
                }
            }
        }
    }

    private static RobotRequest requestAt(List<RoutineStep> steps, int index) {
        RoutineStep step = steps.get(index);
        assertTrue(step instanceof RoutineStep.Request, "step " + index + " is " + step);
        return ((RoutineStep.Request) step).request();
    }

    private static long countRequests(List<RoutineStep> steps, RobotRequest request) {
        return steps.stream()
                .filter(s -> s instanceof RoutineStep.Request r && r.request() == request)
                .count();
    }
}
