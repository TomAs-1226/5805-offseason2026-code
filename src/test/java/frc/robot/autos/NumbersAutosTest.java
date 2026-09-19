package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.util.AllianceFlipUtil;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;

/**
 * Tests the pure parts of {@link NumbersAutos}: the blue-frame points (do they mirror back to 581's
 * literal red-frame numbers, and to each other, the way the field's own symmetry demands) and the
 * routine step lists (plain data - no {@code SwerveSubsystem}, no {@code RobotManager}, no HAL), so
 * both are checked without simulating a robot.
 */
class NumbersAutosTest {

    private static final double EPS = 1e-6;

    // ============================================================================================
    // Point mirroring
    // ============================================================================================

    @Test
    void fiveRoutinesAreExposed() {
        assertEquals(5, NumbersAutos.Routine.values().length);
    }

    @Test
    void doNothingStartsAtTheOrigin() {
        Pose2d start = NumbersAutos.Routine.DO_NOTHING.startBlue;
        assertEquals(0.0, start.getX(), EPS);
        assertEquals(0.0, start.getY(), EPS);
        assertEquals(0.0, start.getRotation().getDegrees(), EPS);
    }

    @Test
    void leftNormalStartMirrorsBackTo581sRedLiteral() {
        AllianceFlipUtil.configure(16.54, 8.07, AllianceFlipUtil.Symmetry.ROTATIONAL);
        // 581 LeftNormalAuto.getStartingPoint(): Point.ofRed(new Pose2d(12.1, 0.47, kCCW_90deg)).
        Pose2d red = AllianceFlipUtil.flip(NumbersAutos.Routine.LEFT_NORMAL.startBlue);
        assertEquals(12.1, red.getX(), EPS);
        assertEquals(0.47, red.getY(), EPS);
        assertEquals(90.0, red.getRotation().getDegrees(), EPS);
    }

    @Test
    void rightNormalStartMirrorsBackTo581sRedLiteral() {
        AllianceFlipUtil.configure(16.54, 8.07, AllianceFlipUtil.Symmetry.ROTATIONAL);
        // 581 RightNormalAuto.getStartingPoint(): Point.ofRed(new Pose2d(12.1, 7.6, kCW_90deg)).
        Pose2d red = AllianceFlipUtil.flip(NumbersAutos.Routine.RIGHT_NORMAL.startBlue);
        assertEquals(12.1, red.getX(), EPS);
        assertEquals(7.6, red.getY(), EPS);
        assertEquals(-90.0, red.getRotation().getDegrees(), EPS);
    }

    @Test
    void leftSpecialStartMirrorsBackTo581sRedLiteral() {
        AllianceFlipUtil.configure(16.54, 8.07, AllianceFlipUtil.Symmetry.ROTATIONAL);
        // 581 LeftSpecialAuto.getStartingPoint(): Point.ofRed(new Pose2d(13.0, 0.47, kCCW_90deg)).
        Pose2d red = AllianceFlipUtil.flip(NumbersAutos.Routine.LEFT_SPECIAL.startBlue);
        assertEquals(13.0, red.getX(), EPS);
        assertEquals(0.47, red.getY(), EPS);
        assertEquals(90.0, red.getRotation().getDegrees(), EPS);
    }

    @Test
    void rightSpecialStartMirrorsBackTo581sRedLiteral() {
        AllianceFlipUtil.configure(16.54, 8.07, AllianceFlipUtil.Symmetry.ROTATIONAL);
        // 581 RightSpecialAuto.getStartingPoint(): Point.ofRed(new Pose2d(13.0, 7.6, kCW_90deg)).
        Pose2d red = AllianceFlipUtil.flip(NumbersAutos.Routine.RIGHT_SPECIAL.startBlue);
        assertEquals(13.0, red.getX(), EPS);
        assertEquals(7.6, red.getY(), EPS);
        assertEquals(-90.0, red.getRotation().getDegrees(), EPS);
    }

    @Test
    void leftAndRightNormalStartsAreFieldMirrorsOfEachOther() {
        // Left and Right are the depot/outpost sides of the same field - a Y-mirror about the
        // field's own centerline, independent of which alliance is later applied on top.
        Pose2d left = NumbersAutos.Routine.LEFT_NORMAL.startBlue;
        Pose2d right = NumbersAutos.Routine.RIGHT_NORMAL.startBlue;
        assertEquals(left.getX(), right.getX(), EPS);
        assertEquals(8.07, left.getY() + right.getY(), EPS);
    }

    @Test
    void redFlipIsItsOwnInverseForEveryRoutineStart() {
        AllianceFlipUtil.configure(16.54, 8.07, AllianceFlipUtil.Symmetry.ROTATIONAL);
        for (NumbersAutos.Routine routine : NumbersAutos.Routine.values()) {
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
    void doNothingIsJustTheTwoHomingRequestsAndNeverDrives() {
        List<RoutineStep> steps = NumbersAutos.doNothingSteps();
        assertEquals(2, steps.size());
        assertEquals(RobotRequest.HOME_DEPLOY, requestAt(steps, 0));
        assertEquals(RobotRequest.HOME_HOOD, requestAt(steps, 1));
        assertTrue(steps.stream().noneMatch(s -> s instanceof RoutineStep.DriveTo), "do-nothing must not drive");
    }

    @Test
    void leftNormalIsThreeIdenticallyShapedCycles() {
        List<RoutineStep> steps = NumbersAutos.leftNormalSteps();
        assertEquals(2 + 3 * 8, steps.size(), "2 homing requests + 3 cycles of 8 steps each");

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
    void leftNormalFirstCycleOrdersIntakeDriveStopWarmupDriveScoreWaitIdle() {
        List<RoutineStep> steps = NumbersAutos.leftNormalSteps();
        // Index 0-1 are the two homing requests; the first cycle starts at index 2.
        assertEquals(RobotRequest.START_INTAKE, requestAt(steps, 2));
        assertTrue(steps.get(3) instanceof RoutineStep.DriveTo, "collect point");
        assertEquals(RobotRequest.STOP_INTAKE, requestAt(steps, 4));
        assertEquals(RobotRequest.WARMUP_SCORE, requestAt(steps, 5));
        assertTrue(steps.get(6) instanceof RoutineStep.DriveTo, "shoot point");
        assertEquals(RobotRequest.PREPARE_SCORE, requestAt(steps, 7));
        assertTrue(steps.get(8) instanceof RoutineStep.WaitSeconds, "dwell on the shot");
        assertEquals(RobotRequest.IDLE, requestAt(steps, 9));
    }

    @Test
    void rightNormalHasTheSameShapeAsLeftNormal() {
        List<RoutineStep> left = NumbersAutos.leftNormalSteps();
        List<RoutineStep> right = NumbersAutos.rightNormalSteps();
        assertEquals(left.size(), right.size());
        for (int i = 0; i < left.size(); i++) {
            assertEquals(left.get(i).getClass(), right.get(i).getClass(), "step " + i);
        }
    }

    @Test
    void specialAutosNeverReshootTheSecondCycleAndEndIdle() {
        for (List<RoutineStep> steps : List.of(NumbersAutos.leftSpecialSteps(), NumbersAutos.rightSpecialSteps())) {
            assertEquals(1, countRequests(steps, RobotRequest.PREPARE_SCORE), "581 never re-shoots cycle 2 in auto");
            assertEquals(RobotRequest.STOP_INTAKE, requestAt(steps, steps.size() - 2));
            assertEquals(RobotRequest.IDLE, requestAt(steps, steps.size() - 1));
        }
    }

    @Test
    void specialAutosStartWithTheThreeSecondDelayBeforeIntaking() {
        for (List<RoutineStep> steps : List.of(NumbersAutos.leftSpecialSteps(), NumbersAutos.rightSpecialSteps())) {
            assertEquals(RobotRequest.HOME_DEPLOY, requestAt(steps, 0));
            assertEquals(RobotRequest.HOME_HOOD, requestAt(steps, 1));
            RoutineStep delay = steps.get(2);
            assertTrue(delay instanceof RoutineStep.WaitSeconds, "3s starting delay, 581 STARTING_DELAY");
            assertEquals(3.0, ((RoutineStep.WaitSeconds) delay).seconds(), EPS);
            assertEquals(RobotRequest.START_INTAKE, requestAt(steps, 3));
        }
    }

    @Test
    void everyDriveLegHasAPositiveTimeout() {
        for (List<RoutineStep> steps :
                List.of(
                        NumbersAutos.leftNormalSteps(),
                        NumbersAutos.rightNormalSteps(),
                        NumbersAutos.leftSpecialSteps(),
                        NumbersAutos.rightSpecialSteps())) {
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
