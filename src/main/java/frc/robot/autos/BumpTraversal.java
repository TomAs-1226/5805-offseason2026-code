package frc.robot.autos;

import frc.robot.field.RebuiltField;
import java.util.List;

/** Bounded physical-incline check for an authored, square, tucked bump crossing. */
final class BumpTraversal {
    static final double LOADED_SPEED_MPS = 3.5;
    private static final double BODY_HALF_M = .432;
    private static final double RAMP_HALF_M = 44.4 * .0254 / 2;
    private static final double LANE_TOLERANCE_M = .10;
    private static final double CLEARANCE_SECONDS = 1.0;
    private static final double LEVEL_SETTLE_SECONDS = .10;

    record Crossing(double centerX, double laneY, double headingDeg, double direction,
            double exitProgressM, double corridorMinX, double corridorMaxX) {}
    record Result(double vx, double vy, double headingDeg, boolean completionAllowed,
            boolean shotAllowed, boolean physicalCrossing) {}

    private final Crossing crossing;
    private boolean latched;
    private double recoveryStarted = Double.NaN;
    private double levelSince = Double.NaN;
    private double latchedAt;
    private double commandedSpeed;
    private double lastUpdate = Double.NaN;
    private String status = "NOT STARTED";

    String status() { return status; }

    private static final double LATERAL_KP = 2.0;
    private static final double LATERAL_MAX_MPS = .20;

    // Recenter only inside the same existing safe lane. Total request stays within its speed cap.
    private Result crossingMotion(double forwardSpeed, double y) {
        double lateralBudget = Math.min(LATERAL_MAX_MPS, forwardSpeed);
        double vy = Math.clamp(LATERAL_KP * (crossing.laneY() - y), -lateralBudget, lateralBudget);
        double vx = Math.sqrt(Math.max(0, forwardSpeed * forwardSpeed - vy * vy));
        if (forwardSpeed == 0) vy = 0;
        return new Result(crossing.direction() * vx, vy, crossing.headingDeg(), false, false, true);
    }

    BumpTraversal(List<PathPoint> points) {
        crossing = find(points);
    }

    static Crossing find(List<PathPoint> points) {
        double distance = 0;
        for (int i = 1; i < points.size(); i++) {
            PathPoint a = points.get(i - 1), b = points.get(i);
            distance += Math.hypot(b.x() - a.x(), b.y() - a.y());
            boolean square = Math.abs(Math.IEEEremainder(a.headingDeg(), 180)) < 1e-6
                    && Math.abs(Math.IEEEremainder(b.headingDeg() - a.headingDeg(), 360)) < 1e-6;
            boolean lane = Math.abs(a.y() - b.y()) < 1e-6
                    && (Math.abs(a.y() - 5.464) < 1e-6
                        || Math.abs(a.y() - (RebuiltField.FIELD_WIDTH_Y - 5.464)) < 1e-6);
            if (!square || !lane) continue;
            for (double center : new double[] {RebuiltField.BLUE_HUB_CENTER.getX(),
                    RebuiltField.FIELD_LENGTH_X - RebuiltField.BLUE_HUB_CENTER.getX()}) {
                if (Math.min(a.x(), b.x()) < center - RAMP_HALF_M
                        && Math.max(a.x(), b.x()) > center + RAMP_HALF_M) {
                    double minX = Math.min(a.x(), b.x()), maxX = Math.max(a.x(), b.x());
                    // Only the straight continuation in this lane belongs to clearance recovery.
                    for (int j = i + 1; j < points.size(); j++) {
                        PathPoint p = points.get(j);
                        if (Math.abs(p.y() - a.y()) > 1e-6) break;
                        minX = Math.min(minX, p.x());
                        maxX = Math.max(maxX, p.x());
                    }
                    return new Crossing(center, a.y(), a.headingDeg(), Math.signum(b.x() - a.x()),
                            distance, minX - .10, maxX + .10);
                }
            }
        }
        return null;
    }

    Result update(PathFollower.Output out, double x, double y, double headingDeg,
            double inclinationDeg, boolean tucked, double now) {
        double dt = Double.isFinite(lastUpdate) ? Math.clamp(now - lastUpdate, 0, .1) : 0;
        lastUpdate = now;
        if (crossing == null) { status = "NOT A BUMP PATH"; return unchanged(out, true); }
        boolean fresh = Double.isFinite(inclinationDeg);
        boolean tilted = fresh && inclinationDeg >= 3;
        boolean lane = Double.isFinite(x) && Double.isFinite(y)
                && Math.abs(y - crossing.laneY()) <= LANE_TOLERANCE_M
                && x >= crossing.corridorMinX() && x <= crossing.corridorMaxX();
        boolean square = Double.isFinite(headingDeg)
                && Math.abs(Math.IEEEremainder(headingDeg - crossing.headingDeg(), 360)) <= 10;
        boolean bodyAtRamp = Math.abs(x - crossing.centerX()) <= RAMP_HALF_M + BODY_HALF_M;
        if (!latched && tilted && bodyAtRamp && lane && tucked && square && !out.holdingAtGate()) {
            latched = true;
            latchedAt = now;
            recoveryStarted = Double.NaN;
            commandedSpeed = Math.hypot(out.vx(), out.vy());
        }
        if (!latched) {
            status = !fresh ? "IMU NOT FRESH" : out.holdingAtGate() ? "ENTRY GATE CLOSED"
                : !tucked ? "WAITING FOR INTAKE CLEARANCE" : !square ? "ALIGNING"
                : !lane ? "APPROACHING LANE" : "APPROACHING RAMP";
            // A missed latch is never permission to complete a bump path on an active incline.
            return new Result(out.vx(), out.vy(), tilted && lane ? crossing.headingDeg() : out.headingDeg(),
                    fresh && !tilted, fresh && !tilted, false);
        }
        if (!fresh) {
            levelSince = Double.NaN;
            return stopped("IMU NOT FRESH"); // Unknown IMU cannot authorize forward-clearance recovery.
        }
        boolean bodyClear = crossing.direction() * (x - crossing.centerX())
                >= RAMP_HALF_M + BODY_HALF_M + .05
                && out.progressM() >= crossing.exitProgressM();
        boolean expired = now - latchedAt >= 2.0
                || Double.isFinite(recoveryStarted) && now - recoveryStarted >= CLEARANCE_SECONDS;
        if (!tilted && bodyClear && lane && tucked && square) {
            if (!Double.isFinite(levelSince)) levelSince = now;
            if (now - levelSince < LEVEL_SETTLE_SECONDS) {
                if (expired || out.holdingAtGate()) return stopped(expired ? "CROSSING TIMEOUT" : "ENTRY GATE CLOSED");
                // Confirm level without inserting a stop in an otherwise flowing crossing.
                // Follow only the forward authored request; never resurrect expired recovery
                // or keep pushing when the follower already requests a stationary endpoint.
                double speed = Math.min(AutoRoutines.BUMP_SPEED,
                        Math.max(0, crossing.direction() * out.vx()));
                commandedSpeed = Math.min(speed,
                        commandedSpeed + PathFollower.Limits.DEFAULT.accelMps2() * dt);
                status = "VERIFYING CLEARANCE";
                return crossingMotion(commandedSpeed, y);
            }
            latched = false;
            recoveryStarted = Double.NaN;
            status = "CLEAR";
            return unchanged(out, true);
        }
        levelSince = Double.NaN;
        // Wheel-derived progress may move into end braking while the physical gyro stays tilted.
        // Give that condition one bounded second, never an indefinite full-speed push.
        if ((!tilted || out.progressM() >= crossing.exitProgressM() || Math.hypot(out.vx(), out.vy()) < .8)
                && !Double.isFinite(recoveryStarted)) recoveryStarted = now;
        expired = now - latchedAt >= 2.0
                || Double.isFinite(recoveryStarted) && now - recoveryStarted >= CLEARANCE_SECONDS;
        if (expired || !lane || !square || !tucked || out.holdingAtGate()) {
            return stopped(expired ? "CROSSING TIMEOUT" : !lane ? "OUTSIDE SAFE LANE"
                : !square ? "NOT SQUARE" : !tucked ? "INTAKE CLEARANCE LOST" : "ENTRY GATE CLOSED");
        }
        // A level crest still needs forward transit until the planned whole body is off the ramp.
        double speed = tilted ? LOADED_SPEED_MPS : AutoRoutines.BUMP_SPEED;
        commandedSpeed = Math.min(speed, commandedSpeed + PathFollower.Limits.DEFAULT.accelMps2() * dt);
        status = tilted ? "CROSSING RAMP" : "CLEARING RAMP";
        return crossingMotion(commandedSpeed, y);
    }

    private Result stopped(String reason) {
        status = reason;
        commandedSpeed = 0;
        return new Result(0, 0, crossing.headingDeg(), false, false, true);
    }

    private static Result unchanged(PathFollower.Output out, boolean allowed) {
        return new Result(out.vx(), out.vy(), out.headingDeg(), allowed, allowed, false);
    }
}
