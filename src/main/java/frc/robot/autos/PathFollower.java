package frc.robot.autos;

import java.util.List;
import java.util.function.IntPredicate;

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
 * normally moves forward; a substantial backward displacement reacquires a bounded local stretch.
 * The robot steers at a point a little further along (further when it is going
 * faster), which pulls it back onto the path and rounds the corners. The speed is the lowest of: the
 * leg's own cap, what the next corners and the end allow given how hard the robot may brake, and what
 * it may have accelerated to since the last loop.
 *
 * <p><b>When it is knocked off.</b> It has no schedule to fall behind, only a position, so a shove
 * costs the distance it was shoved and nothing else:
 *
 * <ul>
 *   <li>Further than {@link #OFF_PATH_M} from the path, it stops steering ahead and comes straight
 *       back to its local stretch, slowly, then carries on from there. It never jumps to a distant
 *       later segment just because that segment runs nearby.
 *   <li>A point with a {@link PathPoint#gateM() gate} is the mouth of somewhere narrow. The robot does
 *       not pass it until it is on the line and square; until then it holds at the gate and lines up.
 *       Cutting back onto the path diagonally is fine in the open and is how a robot meets a trench
 *       post.
 * </ul>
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
        public static final Limits DEFAULT = new Limits(3.5, 4.0, 0.7, 0.07);
    }

    /**
     * What to do this loop, and what it is doing.
     *
     * @param offPathM how far the robot is from the path
     * @param rejoining it is far enough off to be coming straight back
     * @param holdingAtGate it is waiting at the mouth of somewhere narrow until it is lined up
     */
    public record Output(double vx, double vy, double headingDeg, boolean arrived, double progressM,
            double offPathM, boolean rejoining, boolean holdingAtGate) {}

    /** Further off the path than this and it comes straight back rather than steering ahead. */
    public static final double OFF_PATH_M = 0.35;

    /** How fast it comes back. */
    private static final double REJOIN_SPEED_MPS = 1.6;

    private static final double LOOKAHEAD_BASE_M = 0.25;
    private static final double LOOKAHEAD_PER_MPS_S = 0.18;
    private static final double LOOKAHEAD_MAX_M = 0.85;
    /** Inside this of the end the speed is proportional to what is left, so it settles instead of orbiting. */
    private static final double END_ZONE_M = 0.35;
    private static final double END_KP = 3.5;
    /** How far ahead of the last known progress the nearest point is searched for, while on the path. */
    private static final double SEARCH_AHEAD_M = 1.2;
    /** A collision may move the robot behind its last projection, but cannot skip arbitrary legs. */
    private static final double SEARCH_BACK_M = 1.2;
    private static final double REWIND_MIN_M = 0.15;
    private static final double REWIND_IMPROVEMENT_M = 0.10;
    /** Default gates require heading alignment; an explicit open-bump policy can waive it. */
    private static final double GATE_HEADING_DEG = 5.0;
    private static final double TIGHT_GATE_M = 0.15;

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

    /** Gate-to-exit corridor, including half a bumper body: backing up here is unsafe. */
    public boolean inGateCrossing(double x, double y) {
        final double bodyMarginM = 0.5;
        for (int i = 1; i < points.size() - 1; i++) {
            PathPoint entry = points.get(i);
            if (entry.gateM() <= 0.0) {
                continue;
            }
            PathPoint exit = points.get(i + 1);
            double dx = exit.x() - entry.x();
            double dy = exit.y() - entry.y();
            double length = Math.hypot(dx, dy);
            if (length < 1e-9) {
                continue;
            }
            double along = ((x - entry.x()) * dx + (y - entry.y()) * dy) / length;
            double across = Math.abs((x - entry.x()) * dy - (y - entry.y()) * dx) / length;
            if (along >= -bodyMarginM && along <= length + bodyMarginM
                    && across <= entry.gateM() + bodyMarginM) {
                return true;
            }
        }
        return false;
    }

    /** Back to the start, standing still. */
    public void reset() {
        progress = 0.0;
        commanded = 0.0;
        gateCleared = -1;
    }

    /** Stop motion during unknown navigation without forgetting progress or cleared entry gates. */
    void pauseMotion() { commanded = 0.0; }

    /**
     * The last gate the robot went through lined up. A gate is passed by being lined up at it, not by
     * the progress getting past it: held at one, the pose sits on the gate's own point, and the first
     * few millimetres of noise along the path put the progress beyond it - which used to let the robot
     * through a trench's mouth in a second or two with its intake still out.
     */
    private int gateCleared = -1;

    /** Reached: this near the gate along the path, m. */
    private static final double GATE_REACHED_M = 0.05;

    /**
     * @param x the robot's centre, same frame as the points
     * @param y likewise
     * @param headingDeg which way its front faces now
     * @param dtSeconds since the last call
     */
    public Output update(double x, double y, double headingDeg, double dtSeconds) {
        return update(x, y, headingDeg, dtSeconds, true);
    }

    /**
     * @param tightGatesOpen whether the robot is fit to go somewhere narrow at all, apart from where it
     *     is: false keeps it at the mouth of a trench however well it is lined up (the intake is out).
     *     A loose gate, a bump, does not ask.
     */
    public Output update(double x, double y, double headingDeg, double dtSeconds, boolean tightGatesOpen) {
        return update(x, y, headingDeg, dtSeconds, index -> tightGatesOpen);
    }

    /** Per-authored-gate prerequisites: a bump clearance cannot open a different trench gate. */
    public Output update(double x, double y, double headingDeg, double dtSeconds, IntPredicate tightGateOpen) {
        return update(x, y, headingDeg, dtSeconds, tightGateOpen, gate -> true);
    }

    /** An open bump may require position alignment without a stationary yaw alignment. */
    public Output update(double x, double y, double headingDeg, double dtSeconds,
            IntPredicate tightGateOpen, IntPredicate headingRequired) {
        double offPath = locate(x, y);
        int leg = legAt(progress);
        PathPoint end = points.get(points.size() - 1);
        double toEnd = Math.hypot(end.x() - x, end.y() - y);
        double remaining = lengthM() - progress;
        boolean rejoining = offPath > OFF_PATH_M;

        double allowed = points.get(leg + 1).maxSpeedMps();
        for (int i = leg + 1; i < points.size(); i++) {
            double gap = Math.max(0.0, at[i] - progress);
            // speedAt[i] is already no faster than the leg after point i allows, so braking to it in
            // time is braking for every cap further on as well.
            allowed = Math.min(allowed, Math.sqrt(speedAt[i] * speedAt[i] + 2 * limits.decelMps2 * gap));
        }
        if (rejoining) {
            allowed = Math.min(allowed, REJOIN_SPEED_MPS);
        }
        commanded = Math.min(allowed, commanded + limits.accelMps2 * Math.max(0.0, dtSeconds));

        // The next gate not yet passed, and whether the robot is lined up for it.
        int gate = nextGate();
        boolean holding = false;
        double aheadLimit = lengthM();
        if (gate >= 0) {
            PathPoint g = points.get(gate);
            double headingOff = Math.abs(Math.IEEEremainder(g.headingDeg() - headingDeg, 360.0));
            double headingTol = GATE_HEADING_DEG;
            boolean tight = g.gateM() <= TIGHT_GATE_M;
            boolean linedUp = offPath <= g.gateM() && Double.isFinite(headingDeg)
                    && (!headingRequired.test(gate) || headingOff <= headingTol)
                    && (!tight || tightGateOpen.test(gate));
            if (linedUp && at[gate] - progress < GATE_REACHED_M) {
                gateCleared = gate;
            }
            if (!linedUp) {
                // Nothing beyond the gate is steered at until the robot is lined up for it.
                aheadLimit = at[gate];
                holding = at[gate] - progress < 0.05;
            }
        }

        double speed = commanded;
        double tx;
        double ty;
        double headingTarget = headingAt(progress);
        if (remaining < END_ZONE_M) {
            tx = end.x();
            ty = end.y();
            speed = Math.min(speed, END_KP * toEnd);
        } else {
            double reach = rejoining ? 0.10
                    : Math.min(LOOKAHEAD_MAX_M, LOOKAHEAD_BASE_M + LOOKAHEAD_PER_MPS_S * commanded);
            double ahead = Math.min(aheadLimit, Math.min(lengthM(), progress + reach));
            double[] p = pointAt(ahead);
            tx = p[0];
            ty = p[1];
            if (aheadLimit < lengthM() && aheadLimit - progress < END_ZONE_M) {
                // Coming up to a gate it may not pass yet: settle on it, and face the way it asks.
                speed = Math.min(speed, END_KP * Math.hypot(tx - x, ty - y));
                headingTarget = points.get(gate).headingDeg();
            }
        }
        double dx = tx - x;
        double dy = ty - y;
        double d = Math.hypot(dx, dy);
        double vx = d > 1e-6 ? speed * dx / d : 0.0;
        double vy = d > 1e-6 ? speed * dy / d : 0.0;

        boolean arrived = toEnd < limits.endToleranceM && remaining < END_ZONE_M;
        return new Output(arrived ? 0.0 : vx, arrived ? 0.0 : vy, headingTarget, arrived, progress,
                offPath, rejoining, holding);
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

    /** The first gate the robot has not gone through lined up, or -1. */
    private int nextGate() {
        for (int i = gateCleared + 1; i < points.size(); i++) {
            if (points.get(i).gateM() > 0.0) {
                return i;
            }
        }
        return -1;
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

    /**
     * Project only onto a bounded local stretch. Ordinary tracking advances; a substantially better
     * projection behind the robot's former progress reacquires after a collision. A recently cleared
     * entry gate becomes active again if the robot has physically been pushed behind its entry plane.
     */
    private double locate(double x, double y) {
        boolean rearmed = rearmEntryGate(x, y);
        int gate = nextGate();
        double furthest = gate >= 0 ? at[gate] : lengthM();
        double limit = Math.min(furthest, progress + SEARCH_AHEAD_M);
        double[] near = nearest(x, y, progress, limit);
        double[] local = nearest(x, y, Math.max(0.0, progress - SEARCH_BACK_M), limit);
        if (rearmed || (local[0] < progress - REWIND_MIN_M && local[1] + REWIND_IMPROVEMENT_M < near[1])) {
            near = local;
            commanded = 0.0;
        }
        progress = near[0];
        return near[1];
    }

    private boolean rearmEntryGate(double x, double y) {
        if (gateCleared < 1 || progress - at[gateCleared] > SEARCH_BACK_M) {
            return false;
        }
        PathPoint gate = points.get(gateCleared);
        PathPoint before = points.get(gateCleared - 1);
        double dx = gate.x() - before.x();
        double dy = gate.y() - before.y();
        double length = Math.hypot(dx, dy);
        if (length < 1e-9 || Math.hypot(x - gate.x(), y - gate.y()) > SEARCH_BACK_M) {
            return false;
        }
        double beyond = ((x - gate.x()) * dx + (y - gate.y()) * dy) / length;
        if (beyond < -GATE_REACHED_M) {
            progress = Math.min(progress, Math.max(0.0, at[gateCleared] - GATE_REACHED_M));
            int previous = gateCleared - 1;
            while (previous >= 0 && points.get(previous).gateM() <= 0.0) {
                previous--;
            }
            gateCleared = previous;
            commanded = 0.0;
            return true;
        }
        return false;
    }

    /** {nearest progress, its distance from the robot} over a bounded stretch of the path. */
    private double[] nearest(double x, double y, double from, double limit) {
        double best = from;
        double bestDist = Double.MAX_VALUE;
        for (int i = 0; i < at.length - 1; i++) {
            if (at[i + 1] < from || at[i] > limit) {
                continue;
            }
            PathPoint a = points.get(i);
            PathPoint b = points.get(i + 1);
            double len = at[i + 1] - at[i];
            if (len < 1e-9) {
                continue;
            }
            double t = ((x - a.x()) * (b.x() - a.x()) + (y - a.y()) * (b.y() - a.y())) / (len * len);
            double s = Math.clamp(at[i] + Math.clamp(t, 0.0, 1.0) * len, from, Math.max(from, limit));
            double[] p = pointAt(s);
            double dist = Math.hypot(p[0] - x, p[1] - y);
            if (dist < bestDist) {
                bestDist = dist;
                best = s;
            }
        }
        return new double[] {best, bestDist == Double.MAX_VALUE ? 0.0 : bestDist};
    }
}
