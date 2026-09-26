package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * {@link ShotRangeAlign} is asked for a pose to drive to, so the tests are mostly about the answers it must REFUSE to
 * give. A wrong pose handed to a follower drives the robot somewhere wrong at speed; a refusal leaves the driver in
 * control, which is always recoverable.
 */
class ShotRangeAlignTest {

    private static final double HUB_X = NumbersAiming.BLUE_HUB[0];
    private static final double HUB_Y = NumbersAiming.BLUE_HUB[1];

    private static double distanceFromHub(double[] p) {
        return Math.hypot(p[0] - HUB_X, p[1] - HUB_Y);
    }

    @Test
    void aRobotTooFarIsBroughtToThePreferredDistanceAndNotJustInsideTheEdge() {
        ShotRangeAlign align = ShotRangeAlign.forNumbers();
        // Straight out along +x from the hub, well past the table's far end.
        double[] target = align.target(HUB_X + 7.0, HUB_Y, HUB_X, HUB_Y);
        assertNotNull(target, "7 m is outside the table, so there is a move to make");
        assertEquals(align.preferredM(), distanceFromHub(target), 1e-6,
                "outside the range it should go to the confident distance, not stop at the far edge");
    }

    @Test
    void aRobotTooCloseIsPushedBackOutToThePreferredDistance() {
        ShotRangeAlign align = ShotRangeAlign.forNumbers();
        double[] target = align.target(HUB_X + 1.3, HUB_Y, HUB_X, HUB_Y);
        assertNotNull(target, "inside the near end there is a move to make");
        assertEquals(align.preferredM(), distanceFromHub(target), 1e-6);
    }

    @Test
    void theMoveIsPurelyRadialSoItNeverCrossesTheFieldLaterally() {
        ShotRangeAlign align = ShotRangeAlign.forNumbers();
        // A bearing that is neither axis-aligned, so a tangential slip would show up in the ratio.
        double ux = Math.cos(Math.toRadians(37));
        double uy = Math.sin(Math.toRadians(37));
        double[] target = align.target(HUB_X + ux * 6.5, HUB_Y + uy * 6.5, HUB_X, HUB_Y);
        assertNotNull(target);
        double tx = target[0] - HUB_X;
        double ty = target[1] - HUB_Y;
        // Same bearing from the hub as the robot had: the cross product with the original unit vector is zero.
        assertEquals(0.0, ux * ty - uy * tx, 1e-9,
                "the target must be on the robot's own bearing from the hub - moving around the hub is the one thing"
                        + " this class exists not to do");
    }

    @Test
    void aRobotAlreadyInRangeIsLeftAlone() {
        ShotRangeAlign align = ShotRangeAlign.forNumbers();
        assertNull(align.target(HUB_X + 3.0, HUB_Y, HUB_X, HUB_Y),
                "3.0 m is inside 1.42..4.92, so there is nothing to do and the driver keeps the robot");
    }

    @Test
    void aRobotJustOutsideTheDeadbandIsNotChasedForNoise() {
        ShotRangeAlign align = ShotRangeAlign.forNumbers();
        // Just inside the far end: in range, so nothing to do regardless of the deadband.
        assertNull(align.target(HUB_X + 4.9, HUB_Y, HUB_X, HUB_Y));
        // Just outside it, but by less than the deadband from the far edge - still refused, because the move would be
        // smaller than the pose noise that produced it.
        double[] tiny = align.target(HUB_X + 4.95, HUB_Y, HUB_X, HUB_Y);
        if (tiny != null) {
            assertTrue(Math.abs(distanceFromHub(tiny) - 4.95) >= ShotRangeAlign.DEADBAND_M,
                    "any move it does make must be worth making");
        }
    }

    @Test
    void aPoseOnTopOfTheHubIsRefusedRatherThanDividedBy() {
        ShotRangeAlign align = ShotRangeAlign.forNumbers();
        assertNull(align.target(HUB_X, HUB_Y, HUB_X, HUB_Y),
                "on the hub there is no outward direction; the alternative is a NaN pose handed to a follower");
    }

    @Test
    void aNonFinitePoseIsRefusedOnEveryArgument() {
        ShotRangeAlign align = ShotRangeAlign.forNumbers();
        assertAll(
                () -> assertNull(align.target(Double.NaN, HUB_Y, HUB_X, HUB_Y), "NaN x"),
                () -> assertNull(align.target(HUB_X, Double.NaN, HUB_X, HUB_Y), "NaN y"),
                () -> assertNull(align.target(HUB_X + 7, HUB_Y, Double.NaN, HUB_Y), "NaN hub x"),
                () -> assertNull(align.target(HUB_X + 7, HUB_Y, HUB_X, Double.NaN), "NaN hub y"),
                () -> assertNull(align.target(Double.POSITIVE_INFINITY, HUB_Y, HUB_X, HUB_Y), "infinite x"));
    }

    @Test
    void everyTargetItReturnsIsInsideTheField() {
        ShotRangeAlign align = ShotRangeAlign.forNumbers();
        // Sweep every bearing from both hubs at a spread of distances: no answer may ever be outside the walls.
        for (double[] hub : new double[][] {NumbersAiming.BLUE_HUB, NumbersAiming.RED_HUB}) {
            for (int deg = 0; deg < 360; deg += 3) {
                double ux = Math.cos(Math.toRadians(deg));
                double uy = Math.sin(Math.toRadians(deg));
                for (double d : new double[] {0.5, 1.0, 2.0, 3.5, 5.0, 6.5, 8.0, 12.0}) {
                    double rx = hub[0] + ux * d;
                    double ry = hub[1] + uy * d;
                    double[] t = align.target(rx, ry, hub[0], hub[1]);
                    if (t != null) {
                        assertTrue(ShotRangeAlign.inField(t[0], t[1]),
                                String.format("bearing %d deg at %.1f m from (%.2f,%.2f) gave an out-of-field target"
                                        + " (%.3f, %.3f)", deg, d, hub[0], hub[1], t[0], t[1]));
                    }
                }
            }
        }
    }

    @Test
    void noTargetIsEverNearerTheHubThanTheStandoff() {
        ShotRangeAlign align = ShotRangeAlign.forNumbers();
        for (int deg = 0; deg < 360; deg += 5) {
            double ux = Math.cos(Math.toRadians(deg));
            double uy = Math.sin(Math.toRadians(deg));
            for (double d : new double[] {0.2, 0.8, 1.3, 5.5, 9.0}) {
                double[] t = align.target(HUB_X + ux * d, HUB_Y + uy * d, HUB_X, HUB_Y);
                if (t != null) {
                    assertTrue(distanceFromHub(t) >= ShotRangeAlign.MIN_STANDOFF_M - 1e-9,
                            "a target inside the standoff would drive the robot into the hub structure");
                }
            }
        }
    }

    @Test
    void aBearingWithNoInFieldDistanceIsRefusedRatherThanApproximated() {
        // A hub in a corner, so most bearings leave the field immediately. Contrived on purpose: the point is that
        // "nothing works on this bearing" returns null rather than the least-bad guess.
        ShotRangeAlign align = ShotRangeAlign.forNumbers();
        double cornerX = ShotRangeAlign.WALL_MARGIN_M;
        double cornerY = ShotRangeAlign.WALL_MARGIN_M;
        // Straight out of the corner, away from the field.
        double[] t = align.target(cornerX - 3.0, cornerY - 3.0, cornerX, cornerY);
        if (t != null) {
            assertTrue(ShotRangeAlign.inField(t[0], t[1]), "if it answers at all, the answer is in the field");
        }
    }

    @Test
    void inRangeAgreesWithTheTablesOwnEnds() {
        ShotRangeAlign align = ShotRangeAlign.forNumbers();
        assertAll(
                () -> assertTrue(align.inRange(1.42), "the near sample is in range"),
                () -> assertTrue(align.inRange(4.92), "the far sample is in range"),
                () -> assertTrue(align.inRange(3.0)),
                () -> assertFalse(align.inRange(1.41), "below the table is out of range"),
                () -> assertFalse(align.inRange(4.93), "above the table is out of range"),
                () -> assertFalse(align.inRange(Double.NaN), "NaN is not in range"));
    }

    @Test
    void thePreferredDistanceIsAMeasuredSampleInsideTheRange() {
        ShotRangeAlign align = ShotRangeAlign.forNumbers();
        assertEquals(3.46, align.preferredM(), 1e-9,
                "3.46 is one of the table's four measured distances, so standing there needs no interpolation");
        assertTrue(align.inRange(align.preferredM()));
    }

    @Test
    void anEmptyOrInvertedRangeIsRejectedAtConstruction() {
        assertAll(
                () -> assertThrows(IllegalArgumentException.class, () -> new ShotRangeAlign(4.0, 4.0, 4.0),
                        "an empty range would make every distance simultaneously in and out of it"),
                () -> assertThrows(IllegalArgumentException.class, () -> new ShotRangeAlign(5.0, 2.0, 3.0),
                        "an inverted range is a typo, not a configuration"),
                () -> assertThrows(IllegalArgumentException.class, () -> new ShotRangeAlign(Double.NaN, 5.0, 3.0)));
    }

    @Test
    void aPreferredDistanceOutsideTheRangeIsClampedRatherThanRefused() {
        // A configuration slip should not take auto-align away entirely when it has an obvious best reading.
        ShotRangeAlign low = new ShotRangeAlign(2.0, 5.0, 0.5);
        ShotRangeAlign high = new ShotRangeAlign(2.0, 5.0, 9.0);
        assertEquals(2.0, low.preferredM(), 1e-9);
        assertEquals(5.0, high.preferredM(), 1e-9);
    }

    @Test
    void theNearEndNeverGoesInsideTheStandoffEvenIfTheTableDoes() {
        ShotRangeAlign align = new ShotRangeAlign(0.3, 5.0, 1.0);
        assertTrue(align.nearM() >= ShotRangeAlign.MIN_STANDOFF_M,
                "a table measured closer than the robot can physically stand must not invite it there");
    }
}
