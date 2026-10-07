package frc.robot.autos;

import java.util.List;

/**
 * Follows a path of {@link PathPoint}s without stopping at each one: where the robot should be
 * heading, how fast, and which way its front should face, from where it is now.
 *
 * <p>{@code SwerveSubsystem.driveToPose} is a PID to one pose. Chained, it brakes to a stop at every
 * point and never exceeds half the top speed, which is fine for three long legs and not for a sweep
 * through a trench, along a pile and back over a bump inside twenty seconds. This is the smallest thing
 * that does better, and it is plain arithmetic: no drivetrain, no clock of its own, so a test can run
 * a whole path through it and look at every pose.
 *
 * <p><b>How it drives.</b> Progress is the distance along the path of the point nearest the robot, and
 * only moves forward. The robot steers at a point a little further along (further when it is going
 * faster), which pulls it back onto the path and rounds the corners. The speed is the lowest of: the
 * leg's own cap, what the next corners and the end allow given how hard the robot may brake, and what
 * it may have accelerated to since the last loop.
 *
 * <p>Everything is in the frame the points are in. The caller mirrors the points for Red first.
 */
public final class PathFollower {

    /**
     * @param accelMps2 how fast the commanded speed may rise
     * @param decelMps2 how hard it plans to brake for a corner or the end
     * @param cornerFloorMps the slowest a corner is ever taken (a full reversal)
     * @param endToleranceM how near the last point counts as arrived
     */
    public record Limits(double accelMps2, double decelMps2, double cornerFloorMps, double endToleranceM) {
        /** First values for Numbers: well inside what a 60 kg swerve on carpet does. */
        public static final Limits DEFAULT = new Limits(3.0, 3.0, 0.7, 0.07);
    }

    /** What to do this loop. */
    public record Output(double vx, double vy, double headingDeg, boolean arrived, double progressM) {}

    private static final double LOOKAHEAD_BASE_M = 0.25;
    private static final double LOOKAHEAD_PER_MPS_S = 0.18;
    private static final double LOOKAHEAD_MAX_M = 0.85;
    /** Inside this of the end the speed is proportional to what is left, so it settles instead of orbiting. */
    private static final double END_ZONE_M = 0.35;
    private static final double END_KP = 3.5;
    /** How far ahead of the last known progress the nearest point is searched for. */
    private static final double SEARCH_AHEAD_M = 1.2;

    private final List<PathPoint> points;
    private final Limits limits;
    /** Distance along the path at each point. */
    private final double[] at;
    /** The fastest the robot may be going as it passes each point. */
    private final double[] speedAt;

    private double progress = 0.0;
    private double commanded = 0.0;

    public PathFollower(List<PathPoint> points, Limits limits) {
        if (points.size() < 2) {
            throw new IllegalArgumentException("a path needs a start and an end");
        }
        this.points = List.copyOf(points);
        this.limits = limits;
        int n = points.size();
        at = new double[n];
        for (int i = 1; i < n; i++) {
            at[i] = at[i - 1] + Math.hypot(points.get(i).x() - points.get(i - 1).x(),
                    points.get(i).y() - points.get(i - 1).y());
        }
        speedAt = new double[n];
        speedAt[n - 1] = 0.0;
        for (int i = n - 2; i >= 1; i--) {
            double corner = cornerSpeed(i);
            double brake = Math.sqrt(speedAt[i + 1] * speedAt[i + 1] + 2 * limits.decelMps2 * (at[i + 1] - at[i]));
            speedAt[i] = Math.min(Math.min(corner, brake), Math.min(points.get(i).maxSpeedMps(), points.get(i + 1).maxSpeedMps()));
        }
        speedAt[0] = points.get(1).maxSpeedMps();
    }

    /** The whole path's length, metres. */
    public double lengthM() {
        return at[at.length - 1];
    }

    /** How far along the path a point is, metres. */
    public double distanceAt(int index) {
        return at[index];
    }

    /** Back to the start, standing still. */
    public void reset() {
        progress = 0.0;
        commanded = 0.0;
    }

    /**
     * @param x the robot's centre, same frame as the points
     * @param y likewise
     * @param dtSeconds since the last call
     */
    public Output update(double x, double y, double dtSeconds) {
        progress = nearestProgress(x, y);
        int leg = legAt(progress);
        PathPoint end = points.get(points.size() - 1);
        double toEnd = Math.hypot(end.x() - x, end.y() - y);
        double remaining = lengthM() - progress;

        double allowed = points.get(leg + 1).maxSpeedMps();
        for (int i = leg + 1; i < points.size(); i++) {
            double gap = Math.max(0.0, at[i] - progress);
            // speedAt[i] is already no faster than the leg after point i allows, so braking to it in
            // time is braking for every cap further on as well.
            allowed = Math.min(allowed, Math.sqrt(speedAt[i] * speedAt[i] + 2 * limits.decelMps2 * gap));
        }
        commanded = Math.min(allowed, commanded + limits.accelMps2 * Math.max(0.0, dtSeconds));

        double speed = commanded;
        double tx;
        double ty;
        if (remaining < END_ZONE_M) {
            tx = end.x();
            ty = end.y();
            speed = Math.min(speed, END_KP * toEnd);
        } else {
            double ahead = Math.min(lengthM(),
                    progress + Math.min(LOOKAHEAD_MAX_M, LOOKAHEAD_BASE_M + LOOKAHEAD_PER_MPS_S * commanded));
            double[] p = pointAt(ahead);
            tx = p[0];
            ty = p[1];
        }
        double dx = tx - x;
        double dy = ty - y;
        double d = Math.hypot(dx, dy);
        double vx = d > 1e-6 ? speed * dx / d : 0.0;
        double vy = d > 1e-6 ? speed * dy / d : 0.0;

        boolean arrived = toEnd < limits.endToleranceM && remaining < END_ZONE_M;
        return new Output(arrived ? 0.0 : vx, arrived ? 0.0 : vy, headingAt(progress), arrived, progress);
    }

    /** The heading the path asks for at a distance along it, degrees. */
    public double headingAt(double s) {
        int leg = legAt(s);
        double len = at[leg + 1] - at[leg];
        double t = len > 1e-9 ? Math.clamp((s - at[leg]) / len, 0.0, 1.0) : 1.0;
        double from = points.get(leg).headingDeg();
        double turn = Math.IEEEremainder(points.get(leg + 1).headingDeg() - from, 360.0);
        return Math.IEEEremainder(from + turn * t, 360.0);
    }

    /** The point a distance along the path. */
    public double[] pointAt(double s) {
        int leg = legAt(s);
        double len = at[leg + 1] - at[leg];
        double t = len > 1e-9 ? Math.clamp((s - at[leg]) / len, 0.0, 1.0) : 1.0;
        PathPoint a = points.get(leg);
        PathPoint b = points.get(leg + 1);
        return new double[] {a.x() + (b.x() - a.x()) * t, a.y() + (b.y() - a.y()) * t};
    }

    private int legAt(double s) {
        for (int i = 0; i < at.length - 2; i++) {
            if (s < at[i + 1]) {
                return i;
            }
        }
        return at.length - 2;
    }

    /**
     * A corner is taken slower the sharper it is: nearly the leg's speed for a gentle bend, the floor
     * for a reversal. The lookahead rounds the corner, so this is the speed through that rounding.
     */
    private double cornerSpeed(int i) {
        PathPoint a = points.get(i - 1);
        PathPoint b = points.get(i);
        PathPoint c = points.get(i + 1);
        double in = Math.atan2(b.y() - a.y(), b.x() - a.x());
        double out = Math.atan2(c.y() - b.y(), c.x() - b.x());
        double turn = Math.abs(Math.IEEEremainder(out - in, 2 * Math.PI));
        double keep = Math.cos(turn / 2.0);
        double leg = Math.min(b.maxSpeedMps(), c.maxSpeedMps());
        return Math.max(limits.cornerFloorMps, leg * keep * keep + limits.cornerFloorMps * (1 - keep * keep));
    }

    /** The nearest point on the path at or just ahead of the last known progress: it never goes back. */
    private double nearestProgress(double x, double y) {
        double best = progress;
        double bestDist = Double.MAX_VALUE;
        double limit = Math.min(lengthM(), progress + SEARCH_AHEAD_M);
        for (int i = 0; i < at.length - 1; i++) {
            if (at[i + 1] < progress || at[i] > limit) {
                continue;
            }
            PathPoint a = points.get(i);
            PathPoint b = points.get(i + 1);
            double len = at[i + 1] - at[i];
            if (len < 1e-9) {
                continue;
            }
            double t = ((x - a.x()) * (b.x() - a.x()) + (y - a.y()) * (b.y() - a.y())) / (len * len);
            double s = Math.clamp(at[i] + Math.clamp(t, 0.0, 1.0) * len, progress, limit);
            double[] p = pointAt(s);
            double dist = Math.hypot(p[0] - x, p[1] - y);
            if (dist < bestDist) {
                bestDist = dist;
                best = s;
            }
        }
        return best;
    }
}
