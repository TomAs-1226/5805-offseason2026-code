package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

/** Same finite4m/s² plant as the footprint suite, with the actual deployed bump policy included. */
class BumpReturnFlowTest {
    private static final double DT = .02;
    private static final double PLANT_ACCEL = 4;
    private static final double PHYSICAL_INCLINE_HALF = 44.4 * .0254 / 2 + .273;

    @Test void bothReturnsKeepForwardEntryAndSettleWithoutReversingAfterTheCrest() {
        for (boolean right : new boolean[] {false, true}) for (boolean red : new boolean[] {false, true}) {
            for (int leg : new int[] {1, 4}) {
                var blue = AutoRoutines.trenchBumpPaths(right, true).get(leg);
                var points = red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
                var follower = new PathFollower(points, PathFollower.Limits.DEFAULT);
                var traversal = new BumpTraversal(points, RoutineStep.BumpMode.DEPLOYED);
                var crossing = BumpTraversal.find(points);
                int entry = AutoRoutines.bumpEntryGate(points);
                double x = points.get(0).x(), y = points.get(0).y(), heading = points.get(0).headingDeg();
                double vx = 0, vy = 0;
                boolean arrived = false, sawLoadedUphill = false, sawClear = false;
                double minBeyondEnd = 0;
                var end = points.get(points.size() - 1);
                for (double t = 0; t < 7; t += DT) {
                    double requestedX = 0, requestedY = 0, headingTarget = heading;
                    if (!arrived) {
                        var out = follower.update(x, y, heading, DT, gate -> true, gate -> gate != entry);
                        double incline = Math.abs(x - crossing.centerX()) <= PHYSICAL_INCLINE_HALF ? 4 : 0;
                        var guarded = traversal.update(out, x, y, heading, incline, true, t);
                        headingTarget = guarded.headingDeg();
                        requestedX = guarded.vx();
                        requestedY = guarded.vy();
                        if (incline > 0 && crossing.direction() * (x - crossing.centerX()) < 0
                                && Math.hypot(requestedX, requestedY) >= 4.2 - 1e-9) sawLoadedUphill = true;
                        if (out.progressM() >= crossing.entryProgressM() && !out.holdingAtGate()
                                && Math.abs(y - crossing.laneY()) < .08
                                && crossing.direction() * (x - crossing.centerX()) < -PHYSICAL_INCLINE_HALF) {
                            assertTrue(crossing.direction() * requestedX > 0,
                                    "an aligned post-gate approach must not insert a stop before the incline");
                        }
                        boolean shooting = guarded.shotAllowed() && out.progressM() >= follower.distanceAt(points.size() - 2);
                        if (shooting) {
                            sawClear = true;
                            var limited = AutoRoutines.scoringTranslation(requestedX, requestedY);
                            requestedX = limited[0]; requestedY = limited[1];
                        }
                        if (sawClear && !out.arrived()) assertTrue(crossing.direction() * requestedX >= -.05,
                                "exit braking must not require the return to double back toward the ramp");
                        arrived = guarded.completionAllowed() && out.arrived();
                        if (arrived) requestedX = requestedY = 0;
                    }
                    double dvx = requestedX - vx, dvy = requestedY - vy;
                    double delta = Math.hypot(dvx, dvy);
                    double scale = delta > PLANT_ACCEL * DT ? PLANT_ACCEL * DT / delta : 1;
                    vx += dvx * scale; vy += dvy * scale;
                    x += vx * DT; y += vy * DT;
                    double turn = Math.clamp(5 * Math.toRadians(Math.IEEEremainder(headingTarget - heading, 360)), -4.5, 4.5);
                    heading = Math.IEEEremainder(heading + Math.toDegrees(turn) * DT, 360);
                    minBeyondEnd = Math.min(minBeyondEnd, -crossing.direction() * (x - end.x()));
                    if (arrived && Math.hypot(vx, vy) < .05) break;
                }
                assertTrue(sawLoadedUphill, "retain the existing4.2m/s loaded uphill request");
                assertTrue(sawClear && arrived, "full-body clearance and endpoint must both be established");
                assertTrue(minBeyondEnd >= -.15, "finite braking cannot overrun the shot point by more than15cm: " + minBeyondEnd);
            }
        }
    }
}
