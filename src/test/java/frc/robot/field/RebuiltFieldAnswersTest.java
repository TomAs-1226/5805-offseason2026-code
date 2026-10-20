package frc.robot.field;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

/**
 * RebuiltFieldAnswers wires NumbersAiming.Field to RebuiltField for whichever alliance its BooleanSupplier
 * currently reports. The expected values here are the same hand-derived ones from RebuiltFieldTest; this
 * checks the wiring (which RebuiltField method each interface method calls, and that the supplier - not
 * some cached alliance - decides), not the field arithmetic again.
 */
class RebuiltFieldAnswersTest {

    @Test
    void anObstructedPrimaryDoesNotRejectTheSafeSelectedBackupOnEitherAlliance() {
        for (boolean red : new boolean[] {true, false}) {
            Translation2d robot = red ? new Translation2d(10.0, 3.0)
                    : new Translation2d(6.541, 5.069);
            RebuiltFieldAnswers answers = new RebuiltFieldAnswers(() -> red);
            assertTrue(RebuiltField.feedPathObstructed(robot, RebuiltField.primaryFeedLocation(robot, red)));
            assertArrayEquals(red ? new double[] {15.15, 1.0} : new double[] {1.391, 7.069},
                    answers.feedTarget(robot.getX(), robot.getY()), 1e-9);
            assertTrue(answers.feedPathClear(robot.getX(), robot.getY()),
                    "check the backup actually aimed at, rather than vetoing its obstructed primary");
        }
    }

    @Test
    void aClearCornerWinsEvenWhenTheOldWallLaneIsAlsoClearForBothAlliances() {
        for (boolean red : new boolean[] {true, false}) {
            Translation2d robot = red ? new Translation2d(14, 2)
                    : new Translation2d(2.541, 6.069);
            RebuiltFieldAnswers answers = new RebuiltFieldAnswers(() -> red);
            Translation2d corner = RebuiltField.backupFeedLeft(red);
            assertFalse(RebuiltField.feedPathObstructed(robot, corner));
            assertFalse(RebuiltField.feedPathObstructed(robot, RebuiltField.feedLeft(red)));
            assertArrayEquals(new double[] {corner.getX(), corner.getY()},
                    answers.feedTarget(robot.getX(), robot.getY()), 1e-9);
            assertTrue(answers.feedPathClear(robot.getX(), robot.getY()));
        }
    }

    @Test
    void whenBothSameSidePathsAreBlockedTheDeterministicCornerDoesNotPermitFeed() {
        for (boolean red : new boolean[] {true, false}) {
            Translation2d robot = red ? new Translation2d(10, 4.0345)
                    : new Translation2d(6.541, 4.0345);
            RebuiltFieldAnswers answers = new RebuiltFieldAnswers(() -> red);
            Translation2d corner = RebuiltField.backupFeedLeft(red);
            assertTrue(RebuiltField.feedPathObstructed(robot, corner));
            assertTrue(RebuiltField.feedPathObstructed(robot, RebuiltField.feedLeft(red)));
            double[] chosen = answers.feedTarget(robot.getX(), robot.getY());
            assertArrayEquals(new double[] {corner.getX(), corner.getY()}, chosen, 1e-9);
            assertFalse(answers.feedPathClear(robot.getX(), robot.getY()));
            assertArrayEquals(chosen, answers.feedTarget(robot.getX(), robot.getY()), 1e-9);
        }
    }

    @Test
    void redAnswersMatchRebuiltFieldWithRedTrue() {
        RebuiltFieldAnswers answers = new RebuiltFieldAnswers(() -> true);

        // 12.0 is past RED_TRENCH_BUMP_HUB_X (11.9154321) but short of RED_STARTING_LINE_X (12.5631060):
        // inAllianceZone(x, y) must be the obstacle-line answer (true), per RebuiltFieldTest.
        assertTrue(answers.inAllianceZone(12.0, 4.0));

        // (10.0, 4.0345) ties LEFT and that path is obstructed (RebuiltFieldTest) - not clear, and the
        // target is the backup.
        assertFalse(answers.feedPathClear(10.0, 4.0345));
        assertArrayEquals(new double[] {15.15, 1.0}, answers.feedTarget(10.0, 4.0345), 1e-9);

        assertTrue(answers.nearTrench(4.6256321, 0.6444996), "Blue outpost trench center, either alliance");
    }

    @Test
    void blueAnswersMatchRebuiltFieldWithRedFalse() {
        RebuiltFieldAnswers answers = new RebuiltFieldAnswers(() -> false);

        // 4.0 is past (less than) BLUE_TRENCH_BUMP_HUB_X (4.6256321).
        assertTrue(answers.inAllianceZone(4.0, 4.0));

        // (2.0, 5.5) picks the same-side Blue cornerward target; its path is clear.
        assertTrue(answers.feedPathClear(2.0, 5.5));
        assertArrayEquals(new double[] {1.391, 7.069}, answers.feedTarget(2.0, 5.5), 1e-9);

        assertTrue(answers.nearTrench(4.6256321, 0.6444996), "same trench zones regardless of alliance");
    }

    @Test
    void theSupplierIsAskedOnEveryCallNotCachedAtConstruction() {
        boolean[] currentlyRed = {true};
        RebuiltFieldAnswers answers = new RebuiltFieldAnswers(() -> currentlyRed[0]);

        // x = 12.0: past RED_TRENCH_BUMP_HUB_X (11.9154321) while red, but neither past nor short of
        // BLUE_TRENCH_BUMP_HUB_X in the "past toward Blue" sense once flipped - 12.0 > 4.6256321, so it is
        // NOT past the Blue obstacle line either. The two alliances disagree at this x, which is the point:
        // the same RebuiltFieldAnswers instance must track the live flag, not a value read at construction.
        assertTrue(answers.inAllianceZone(12.0, 4.0), "red: 12.0 > 11.9154321");
        currentlyRed[0] = false;
        assertFalse(answers.inAllianceZone(12.0, 4.0), "blue: 12.0 is not < 4.6256321");

        currentlyRed[0] = true;
        assertEquals(15.15, answers.feedTarget(10.0, 4.0345)[0], 1e-9, "red backup target's x");
        currentlyRed[0] = false;
        assertEquals(1.391, answers.feedTarget(2.0, 5.5)[0], 1e-9, "blue corner target's x, same instance");
    }
    @Test
    void midfieldNoiseDoesNotSwitchShuttleSidesButDeliberateCrossingDoesForBothAlliances() {
        for (boolean red : new boolean[] {false, true}) {
            RebuiltFieldAnswers answers = new RebuiltFieldAnswers(() -> red);
            double x = red ? 15.0 : 1.5; // Clear of the hubs, isolate side selection.
            double middle = RebuiltField.FIELD_WIDTH_Y / 2.0;
            double[] first = answers.feedTarget(x, middle - .1);
            for (int i = 0; i < 100; i++) {
                double[] target = answers.feedTarget(x, middle + (i % 2 == 0 ? .1 : -.1));
                assertArrayEquals(first, target, 1e-9, "centimeter pose changes must not reverse aim");
                assertTrue(answers.feedPathClear(x, middle));
            }
            double[] crossed = answers.feedTarget(x, middle + .30);
            assertTrue(Math.abs(crossed[1] - first[1]) > 1.0, "crossing the full band selects the other side");
            assertArrayEquals(crossed, answers.feedTarget(x, middle - .1), 1e-9);
        }
    }

    @Test
    void allianceChangeReselectsAndPathGateChecksTheActualBackup() {
        boolean[] red = {true};
        RebuiltFieldAnswers answers = new RebuiltFieldAnswers(() -> red[0]);
        double[] target = answers.feedTarget(10, 4.0345);
        assertArrayEquals(new double[] {15.15, 1.0}, target, 1e-9);
        assertEquals(!RebuiltField.feedPathObstructed(new Translation2d(10, 4.0345),
                new Translation2d(target[0], target[1])), answers.feedPathClear(10, 4.0345));
        red[0] = false;
        assertTrue(answers.feedTarget(10, 4.0345)[0] < 2.0, "no stale Red destination after DS alliance changes");
    }
}
