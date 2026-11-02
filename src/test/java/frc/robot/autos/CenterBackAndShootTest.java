package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.RebuiltField;
import org.junit.jupiter.api.Test;

class CenterBackAndShootTest {
    @Test void startAndStraightRetreatMirrorOnTheRealFieldAndStayOnOurSide() {
        var blue = AutoRoutines.centerStart(false);
        var red = AutoRoutines.centerStart(true);
        assertEquals(3.55, blue.getX(), 1e-9);
        assertEquals(RebuiltField.BLUE_HUB_CENTER.getY(), blue.getY(), 1e-9);
        assertEquals(180, Math.abs(blue.getRotation().getDegrees()), 1e-9);
        assertEquals(RebuiltField.FIELD_LENGTH_X - blue.getX(), red.getX(), 1e-9);
        assertEquals(RebuiltField.FIELD_WIDTH_Y - blue.getY(), red.getY(), 1e-9);
        assertEquals(0, red.getRotation().getDegrees(), 1e-9);
        for (boolean isRed : new boolean[] {false, true}) {
            var start = AutoRoutines.centerStart(isRed);
            var points = AutoRoutines.centerRetreatPath(start, isRed);
            assertEquals(2, points.size());
            assertEquals(77 * .0254, Math.abs(points.get(1).x() - start.getX()), 1e-9);
            assertEquals(start.getY(), points.get(1).y(), 1e-9);
            assertEquals(isRed ? 0 : 180, points.get(1).headingDeg(), 1e-9);
            assertEquals(1.2, points.get(1).maxSpeedMps(), 1e-9);
            assertTrue(isRed ? points.get(1).x() > start.getX() : points.get(1).x() < start.getX());
            assertFalse(AutoRoutines.containsBumpCrossing(points));
        }
    }

    @Test void earlyStopRequiresBothRealRetreatAndEnoughTimeForANewAcceptedFix() {
        assertFalse(AutoRoutines.centerVisionStop(.399, 1, true));
        assertFalse(AutoRoutines.centerVisionStop(.8, .32, true), "pose correction alone cannot stop immediately");
        assertFalse(AutoRoutines.centerVisionStop(.8, 1, false));
        assertFalse(AutoRoutines.centerVisionStop(Double.NaN, 1, true));
        assertFalse(AutoRoutines.centerVisionStop(.8, Double.NaN, true));
        assertTrue(AutoRoutines.centerVisionStop(.4, .4 / 1.2, true));
    }

    @Test void existingFollowerTraversesBothRetreatsWithinTheFourSecondBound() {
        for (boolean red : new boolean[] {false, true}) {
            var start = AutoRoutines.centerStart(red);
            var follower = new PathFollower(AutoRoutines.centerRetreatPath(start, red),
                    PathFollower.Limits.DEFAULT);
            double x = start.getX(), y = start.getY(), heading = red ? 0 : 180;
            boolean arrived = false;
            for (int i = 0; i < 200; i++) {
                var out = follower.update(x, y, heading, .02);
                assertTrue(Math.hypot(out.vx(), out.vy()) <= 1.2 + 1e-9);
                x += out.vx() * .02;
                y += out.vy() * .02;
                if (out.arrived()) { arrived = true; break; }
            }
            assertTrue(arrived);
            assertEquals(start.getY(), y, 1e-9);
            assertEquals(AutoRoutines.CENTER_RETREAT_M, Math.abs(x - start.getX()), .07);
        }
        assertEquals(19.8, AutoRoutines.AUTO_DEADLINE_S);
        assertEquals(3, AutoRoutines.CENTER_STOW_TIMEOUT_S);
        assertEquals(4, AutoRoutines.CENTER_DRIVE_TIMEOUT_S);
    }
}
