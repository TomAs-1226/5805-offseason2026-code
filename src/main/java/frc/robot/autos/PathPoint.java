package frc.robot.autos;

import frc.robot.field.RebuiltField;

/**
 * One point of an auto path, blue frame: where the robot's centre goes, which way its front faces when
 * it gets there, and the fastest it may travel on the way to it.
 *
 * <p>The heading turns evenly along the leg from the previous point's, the short way round. Two
 * points with the same heading are a leg driven at that heading - which is how a path holds the robot
 * square through a trench.
 *
 * @param x metres from the blue alliance wall
 * @param y metres from the right-hand guardrail, seen from the blue driver station
 * @param headingDeg the front's direction, degrees anticlockwise from +x; the intake is the front
 * @param maxSpeedMps the speed cap on the leg that ends here
 * @param gateM zero for an ordinary point. Above zero this point is the mouth of somewhere narrow, and
 *     the robot does not pass it until it is within this many metres of the path and facing the way the
 *     point says: it waits here and lines up. See {@link PathFollower}.
 */
public record PathPoint(double x, double y, double headingDeg, double maxSpeedMps, double gateM) {

    /** An ordinary point: no gate. */
    public PathPoint(double x, double y, double headingDeg, double maxSpeedMps) {
        this(x, y, headingDeg, maxSpeedMps, 0.0);
    }

    /** This point as the mouth of somewhere narrow. */
    public PathPoint gated(double withinM) {
        return new PathPoint(x, y, headingDeg, maxSpeedMps, withinM);
    }

    /**
     * The same point for the routine on the other side of the field: reflected across the field's long
     * centre line. A left-side path and its right-side twin are this of each other, so they cannot
     * drift apart.
     */
    public PathPoint mirroredAcrossField() {
        return new PathPoint(x, RebuiltField.FIELD_WIDTH_Y - y, -headingDeg, maxSpeedMps, gateM);
    }
}
