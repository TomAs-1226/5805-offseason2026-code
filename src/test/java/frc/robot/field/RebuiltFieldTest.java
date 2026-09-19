package frc.robot.field;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

/**
 * RebuiltField against hand-derived expected values. Every constant used below is cited in
 * RebuiltField.java against 581's FieldUtil/FeedLocation names; the arithmetic that combines them into
 * each expected answer is worked out in the comments here.
 */
class RebuiltFieldTest {

    // RED_TRENCH_BUMP_HUB_X = 11.9154321, BLUE_TRENCH_BUMP_HUB_X = 4.6256321 (RebuiltField).
    @Test
    void pastObstacleTowardAllianceZoneUsesTheHubTrenchBumpXPerAlliance() {
        assertTrue(RebuiltField.pastObstacleTowardAllianceZone(new Translation2d(12.0, 4.0), true),
                "12.0 > 11.9154321: past the Red obstacle line");
        assertFalse(RebuiltField.pastObstacleTowardAllianceZone(new Translation2d(11.0, 4.0), true),
                "11.0 < 11.9154321: still short of it");
        assertTrue(RebuiltField.pastObstacleTowardAllianceZone(new Translation2d(4.0, 4.0), false),
                "4.0 < 4.6256321: past the Blue obstacle line");
        assertFalse(RebuiltField.pastObstacleTowardAllianceZone(new Translation2d(5.0, 4.0), false),
                "5.0 > 4.6256321: still short of it");
    }

    // RED_STARTING_LINE_X = 16.541 - inchesToMeters(156.61) = 12.5631060, stricter (further into the
    // field) than RED_TRENCH_BUMP_HUB_X = 11.9154321 - x = 12.0 sits between the two.
    @Test
    void inAllianceZoneIsStricterThanPastObstacle() {
        Translation2d atTwelve = new Translation2d(12.0, 4.0);
        assertTrue(RebuiltField.pastObstacleTowardAllianceZone(atTwelve, true), "12.0 > 11.9154321");
        assertFalse(RebuiltField.inAllianceZone(atTwelve, true), "12.0 < 12.5631060, not there yet");
        assertTrue(RebuiltField.inAllianceZone(new Translation2d(13.0, 4.0), true), "13.0 > 12.5631060");
    }

    @Test
    void feedPathObstructedByAHubBlocksTheStraightPathButClearAirDoesnt() {
        // RED_HUB_CLEARANCE box: RED_HUB_CENTER (11.9154321, 4.0345) expanded by HUB_WIDTH/2 (0.5969),
        // HUB_NET_GAP_X (0.260604) on the -X side only, HUB_NET_Y_WIDTH/2 (0.7418070) and the 12in
        // clearance (0.3048): x in [10.7531281, 12.8171321], y in [2.9878930, 5.0811070].
        //
        // Robot at (10.0, 4.0345) is equidistant from FEED_LEFT (15.75, 3.0) and FEED_RIGHT (15.75, 5.069)
        // - |4.0345-3.0| = |4.0345-5.069| = 1.0345 - so the path checked is to FEED_LEFT (ties go left).
        // Parametrize (10.0,4.0345) -> (15.75,3.0): at the box's minX, t = (10.7531281-10.0)/5.75 =
        // 0.1309788, y = 4.0345 + t*(3.0-4.0345) = 3.8990024, which is inside [2.9878930, 5.0811070] -
        // the straight line clips the corner of the box, so the path is obstructed.
        assertTrue(RebuiltField.feedPathObstructed(new Translation2d(10.0, 4.0345), RebuiltField.feedLeft(true)),
                "path from (10, 4.0345) to Red FEED_LEFT clips RED_HUB_CLEARANCE");

        // Robot at (15.0, 4.0) to FEED_LEFT (15.75, 3.0): both x's (15.0, 15.75) are already past
        // RED_HUB_CLEARANCE's maxX (12.8171321) and BLUE_HUB_CLEARANCE's maxX (5.7879361) - the whole
        // segment is to the right of both boxes, so it cannot enter either one.
        assertFalse(RebuiltField.feedPathObstructed(new Translation2d(15.0, 4.0), RebuiltField.feedLeft(true)),
                "path stays past both hubs' clearance boxes");
    }

    @Test
    void inTrenchChecksAllFourZonesRegardlessOfAlliance() {
        // Zone centers are trench centers themselves, trivially inside their own TRENCH_ZONE.
        assertTrue(RebuiltField.inTrench(new Translation2d(4.6256321, 0.6444996)), "Blue outpost trench center");
        assertTrue(RebuiltField.inTrench(new Translation2d(11.9154321, 7.4247756)), "Red outpost trench center");

        // Field center (16.541/2, 8.069/2) = (8.2705, 4.0345): trench X ranges are 4.6256321 +/- 0.9398
        // = [3.6858321, 5.5654321] (Blue) and 11.9154321 +/- 0.9398 = [10.9756321, 12.8552321] (Red);
        // 8.2705 is in neither, so it is outside all four trenches.
        assertFalse(RebuiltField.inTrench(new Translation2d(8.2705, 4.0345)), "field center is between them");
    }

    @Test
    void inTrenchAssistZoneIsLooserThanInTrench() {
        // RED_OUTPOST_TRENCH_CENTER = (11.9154321, 7.4247756). TRENCH_ZONE half-height is 0.8636, so its
        // Y minimum is 7.4247756 - 0.8636 = 6.5611756. TRENCH_ASSIST_ZONE half-height is 1.0795, so its Y
        // minimum is 7.4247756 - 1.0795 = 6.3452756. y = 6.45 sits between the two minimums: outside the
        // tight trench, inside the looser assist zone.
        Translation2d justOutsideTrench = new Translation2d(11.9154321, 6.45);
        assertFalse(RebuiltField.inTrench(justOutsideTrench), "6.45 < 6.5611756");
        assertTrue(RebuiltField.inTrenchAssistZone(justOutsideTrench), "6.45 > 6.3452756");
    }

    @Test
    void closestFeedLocationTiesGoLeftAndFallBackToTheBackupWhenBlocked() {
        // Same tie as the obstruction test above: (10.0, 4.0345) is equidistant from FEED_LEFT and
        // FEED_RIGHT, so LEFT is the primary pick, and that path is obstructed (shown above) - so this
        // returns BACKUP_FEED_LEFT = (15.15, 1.0), not FEED_LEFT.
        Translation2d target = RebuiltField.closestFeedLocation(new Translation2d(10.0, 4.0345), true);
        assertEquals(15.15, target.getX(), 1e-9);
        assertEquals(1.0, target.getY(), 1e-9);
    }

    @Test
    void closestFeedLocationPicksTheClearPrimaryLocationOnBlue() {
        // Blue mirrors Red 180 degrees about the field center: FEED_LEFT_RED (15.75, 3.0) ->
        // (16.541 - 15.75, 8.069 - 3.0) = (0.791, 5.069); FEED_RIGHT_RED (15.75, 5.069) ->
        // (0.791, 3.0).
        //
        // Robot at (2.0, 5.5): dLeft = |5.5 - 5.069| = 0.431, dRight = |5.5 - 3.0| = 2.5, so LEFT is
        // closer. Segment (2.0, 5.5) -> (0.791, 5.069): both x's are less than BLUE_HUB_CLEARANCE's minX
        // (3.7239321), so the path never reaches the box - clear, no backup needed.
        Translation2d target = RebuiltField.closestFeedLocation(new Translation2d(2.0, 5.5), false);
        assertEquals(0.791, target.getX(), 1e-9);
        assertEquals(5.069, target.getY(), 1e-9);
    }
}
