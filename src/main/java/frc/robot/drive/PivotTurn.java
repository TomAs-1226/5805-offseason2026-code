package frc.robot.drive;

/**
 * Turning about a point that is not the robot's centre.
 *
 * <p>A swerve turns about its centre unless told otherwise: every other point of the robot swings round it. For
 * intake and face that is the wrong point - the driver steers the intake, and a turn about the centre swings the
 * intake sideways off the line it was driving. Turning about the intake instead keeps the intake where the driver's
 * stick puts it, and the rest of the robot swings round behind.
 *
 * <p>It is one velocity added to the centre's: a point {@code forwardM} ahead of the centre moves, from the turn
 * alone, at {@code omega x r}; sending the centre the opposite of that leaves the point with the driver's velocity
 * and nothing else. Pure: plain doubles, field metres per second, radians counter-clockwise.
 */
public final class PivotTurn {
    private PivotTurn() {}

    /**
     * The field velocity to send the robot's centre so that the point {@code forwardM} ahead of it moves at
     * ({@code vx}, {@code vy}) while the robot turns at {@code omegaRadps}.
     *
     * @param vx         the velocity the pivot point should have, on the field, m/s
     * @param vy         the velocity the pivot point should have, on the field, m/s
     * @param omegaRadps the turn rate being sent, rad/s, counter-clockwise positive
     * @param headingRad the robot's heading (its front), rad
     * @param forwardM   the pivot point ahead of the centre, m; 0 is the centre and changes nothing
     * @return the centre's velocity on the field, m/s; the pivot's own when anything is not a number
     */
    public static double[] centreVelocity(double vx, double vy, double omegaRadps, double headingRad,
            double forwardM) {
        if (!Double.isFinite(omegaRadps) || !Double.isFinite(headingRad) || !Double.isFinite(forwardM)) {
            return new double[] {vx, vy};
        }
        // The point is at r = forwardM (cos h, sin h) from the centre; the turn moves it at omega x r =
        // omega forwardM (-sin h, cos h). The centre is sent the driver's velocity less that.
        double swing = omegaRadps * forwardM;
        return new double[] {vx + swing * Math.sin(headingRad), vy - swing * Math.cos(headingRad)};
    }

    /** Where the point {@code forwardM} ahead of the centre is, on the field, m. */
    public static double[] point(double x, double y, double headingRad, double forwardM) {
        return new double[] {x + forwardM * Math.cos(headingRad), y + forwardM * Math.sin(headingRad)};
    }
}
