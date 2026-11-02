package frc.robot.autos;

import frc.robot.field.RebuiltField;
import java.util.List;

/** Bounded physical-incline check with an explicit deployed or tucked crossing policy. */
final class BumpTraversal {
    static final double LOADED_SPEED_MPS = 4.2;
    static final double RUNUP_ACCEL_MPS2 = 7.0;
    static final double CROSSING_ACCEL_MPS2 = 5.0;
    static final double RUNUP_SECONDS = .60;
    private static final double BODY_HALF_M = .432;
    private static final double RAMP_HALF_M = 44.4 * .0254 / 2;
    private static final double LANE_TOLERANCE_M = .10;
    private static final double CLEARANCE_SECONDS = 1.0;
    private static final double LEVEL_SETTLE_SECONDS = .10;

    record Crossing(double centerX, double laneY, double headingDeg, double direction,
            double exitProgressM, double corridorMinX, double corridorMaxX, double entryProgressM, double entryX) {}
    record Result(double vx, double vy, double headingDeg, boolean completionAllowed,
            boolean shotAllowed, boolean physicalCrossing) {}

    private final Crossing crossing;
    private final boolean deployed;
    private final double bodyHalfM;
    private static final double BODY_HALF_WIDTH_M = .902 / 2;
    private static final double DEPLOYED_FRONT_M = BODY_HALF_M + .17
            + (frc.robot.deploy.Deploy.MAX_OPERATIONAL_LENGTH_INCHES
                - frc.robot.deploy.Deploy.MAX_LENGTH_INCHES) * .0254;
    private boolean latched;
    private double recoveryStarted = Double.NaN;
    private double levelSince = Double.NaN;
    private double latchedAt;
    private double commandedSpeed;
    private double lastUpdate = Double.NaN;
    private String status = "NOT STARTED";
    private double runupStarted = Double.NaN;
    private boolean runupSpent;
    private boolean approachOverride;
    private boolean cleared;
    private double engagedAt = Double.NaN;
    /** A crossing takes 1-2 s; a hold on camera fixes never outlasts this, cleared or not. */
    static final double ENGAGED_LIMIT_S = 3.0;

    /** Includes bounded flat-ground handoff; suppress generic backing-off during the run-up. */
    boolean controlsApproach() { return approachOverride; }

    /** Run-up begun or on the ramp, and not yet confirmed clear: a started crossing always finishes. */
    boolean committed() {
        return crossing != null && !cleared && (latched || Double.isFinite(runupStarted));
    }

    /**
     * Committed to this crossing (run-up begun or on the ramp), not yet confirmed clear, and within
     * {@link #ENGAGED_LIMIT_S} of committing - so a crossing that never confirms clear cannot hold
     * camera fixes through the shot that follows it.
     */
    boolean engaged(double now) {
        if (!committed()) return false;
        if (!Double.isFinite(engagedAt)) engagedAt = now;
        return Double.isFinite(now) && now - engagedAt <= ENGAGED_LIMIT_S;
    }

    String status() { return status; }

    /** Unknown motion breaks level confirmation, never the original crossing's elapsed-time bounds. */
    void pauseMotion(double now) {
        commandedSpeed = 0;
        levelSince = Double.NaN;
        approachOverride = false;
        runupSpent = true;
        lastUpdate = Double.isFinite(now) ? now : Double.NaN;
        status = "NAVIGATION MOTION UNUSABLE";
    }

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
        this(points, RoutineStep.BumpMode.SQUARE_TUCKED);
    }

    BumpTraversal(List<PathPoint> points, RoutineStep.BumpMode mode) {
        crossing = find(points);
        deployed = mode == RoutineStep.BumpMode.DEPLOYED;
        // Keep the whole deployed envelope clear before the shot can take yaw ownership.
        bodyHalfM = deployed ? Math.hypot(DEPLOYED_FRONT_M, BODY_HALF_WIDTH_M) : BODY_HALF_M;
    }

    private boolean deployedFitsLane(double y, double headingDeg) {
        if (!deployed) return true;
        double h = Math.toRadians(headingDeg);
        double frontY = DEPLOYED_FRONT_M * Math.sin(h), backY = -BODY_HALF_M * Math.sin(h);
        double widthY = BODY_HALF_WIDTH_M * Math.abs(Math.cos(h));
        // Use the real asymmetric rectangle, not just the chassis center or a square-heading assumption.
        double low = crossing.laneY() > RebuiltField.FIELD_WIDTH_Y / 2
                ? RebuiltField.FIELD_WIDTH_Y / 2 + 47 * .0254 / 2 : 48.94 * .0254 + 12 * .0254;
        double high = crossing.laneY() > RebuiltField.FIELD_WIDTH_Y / 2
                ? RebuiltField.FIELD_WIDTH_Y - (48.94 + 12) * .0254
                : RebuiltField.FIELD_WIDTH_Y / 2 - 47 * .0254 / 2;
        return y + Math.min(frontY, backY) - widthY >= low + .02
                && y + Math.max(frontY, backY) + widthY <= high - .02;
    }

    static Crossing find(List<PathPoint> points) {
        double distance = 0;
        for (int i = 1; i < points.size(); i++) {
            PathPoint a = points.get(i - 1), b = points.get(i);
            distance += Math.hypot(b.x() - a.x(), b.y() - a.y());
            boolean constantHeading = Double.isFinite(a.headingDeg())
                    && Math.abs(Math.IEEEremainder(b.headingDeg() - a.headingDeg(), 360)) < 1e-6;
            boolean lane = Math.abs(a.y() - b.y()) < 1e-6
                    && (Math.abs(a.y() - 5.464) < 1e-6
                        || Math.abs(a.y() - (RebuiltField.FIELD_WIDTH_Y - 5.464)) < 1e-6);
            if (!constantHeading || !lane) continue;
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
                            distance, minX - .10, maxX + .10,
                            distance - Math.hypot(b.x() - a.x(), b.y() - a.y()), a.x());
                }
            }
        }
        return null;
    }

    Result update(PathFollower.Output out, double x, double y, double headingDeg,
            double inclinationDeg, boolean tucked, double now) {
        boolean clock = Double.isFinite(now) && (!Double.isFinite(lastUpdate)
                || now >= lastUpdate);
        // Inclination and navigation freshness come from their measured sensor timestamps.
        // A delayed controller tick only caps integration; elapsed safety deadlines stay real-time.
        double dt = clock && Double.isFinite(lastUpdate) ? Math.min(now - lastUpdate, .10) : 0;
        boolean previousApproach = approachOverride;
        approachOverride = false;
        if (clock) lastUpdate = now;
        if (crossing == null) { status = "NOT A BUMP PATH"; return unchanged(out, true); }
        if (!clock) {
            levelSince = Double.NaN;
            runupSpent = true;
            commandedSpeed = 0;
            approachOverride = !latched && previousApproach;
            status = "CLOCK INVALID";
            return new Result(0, 0, crossing.headingDeg(), false, false, latched);
        }
        // Only this explicit open-bump policy waives intake and absolute yaw alignment.
        tucked = deployed || tucked;
        boolean fresh = Double.isFinite(inclinationDeg);
        boolean tilted = fresh && inclinationDeg >= 3;
        boolean lane = Double.isFinite(x) && Double.isFinite(y)
                && Math.abs(y - crossing.laneY()) <= LANE_TOLERANCE_M
                && x >= crossing.corridorMinX() && x <= crossing.corridorMaxX()
                && deployedFitsLane(y, headingDeg);
        boolean square = Double.isFinite(headingDeg)
                && (deployed || Math.abs(Math.IEEEremainder(headingDeg - crossing.headingDeg(), 360)) <= 10);
        boolean bodyAtRamp = Math.abs(x - crossing.centerX()) <= RAMP_HALF_M + bodyHalfM;
        // The narrow centerline is an approach target, not the edge of the physical ramp.
        // A deployed robot already on the incline must keep traction while the bounded lateral
        // controller brings it back toward center. Zeroing both axes at 11 cm error deadlocked
        // a real crossing at 8.5 degrees tilt, despite the full robot still fitting in the lane.
        // Flat approaches retain their existing centering policy; actual footprint/corridor
        // violations, unknown IMU data and crossing deadlines still stop motion.
        if (deployed && fresh && (latched || tilted && bodyAtRamp)
                && Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(headingDeg)
                && x >= crossing.corridorMinX() && x <= crossing.corridorMaxX()
                && deployedFitsLane(y, headingDeg)) {
            lane = true;
        }
        if (deployed && (!Double.isFinite(headingDeg) || bodyAtRamp && !deployedFitsLane(y, headingDeg))) {
            levelSince = Double.NaN;
            return stopped("DEPLOYED FOOTPRINT OUTSIDE SAFE LANE");
        }
        if (!latched && tilted && bodyAtRamp && lane && tucked && square && !out.holdingAtGate()) {
            latched = true;
            latchedAt = now;
            recoveryStarted = Double.NaN;
            // Carry the last valid run-up request onto the incline instead of dropping to the
            // follower's slower acceleration clock exactly as the wheels hit the ramp.
            commandedSpeed = Math.min(LOADED_SPEED_MPS, Math.max(Math.hypot(out.vx(), out.vy()),
                    previousApproach && clock ? commandedSpeed : 0));
            runupSpent = true;
        }
        if (!latched) {
            Result approach = approach(out, x, y, fresh, tilted, lane, tucked, square, clock, previousApproach, dt, now);
            if (approach != null) return approach;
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
                >= RAMP_HALF_M + bodyHalfM + .05
                && out.progressM() >= crossing.exitProgressM();
        boolean expired = now - latchedAt >= 2.0
                || Double.isFinite(recoveryStarted) && now - recoveryStarted >= CLEARANCE_SECONDS;
        boolean clearHandoff = deployed && Double.isFinite(x) && Double.isFinite(y)
                && Double.isFinite(headingDeg);
        if (!tilted && bodyClear && (lane || clearHandoff) && tucked && square) {
            if (!Double.isFinite(levelSince)) levelSince = now;
            if (now - levelSince < LEVEL_SETTLE_SECONDS) {
                if (expired || out.holdingAtGate()) return stopped(expired ? "CROSSING TIMEOUT" : "ENTRY GATE CLOSED");
                // Confirm level without inserting a stop in an otherwise flowing crossing.
                // Follow only the forward authored request; never resurrect expired recovery
                // or keep pushing when the follower already requests a stationary endpoint.
                double authoredSpeed = Math.hypot(out.vx(), out.vy());
                double speed = Math.min(AutoRoutines.BUMP_SPEED, deployed ? authoredSpeed
                        : Math.max(0, crossing.direction() * out.vx()));
                commandedSpeed = Math.min(speed,
                        commandedSpeed + PathFollower.Limits.DEFAULT.accelMps2() * dt);
                status = "VERIFYING CLEARANCE";
                if (deployed) {
                    // The entire deployed envelope is already off the ramp. Follow the authored
                    // exit curve now; forcing the old straight lane here can deadlock its turn.
                    // Feeding/arrival remain blocked during continuous fresh level confirmation.
                    double scale = authoredSpeed > 0 ? commandedSpeed / authoredSpeed : 0;
                    return new Result(out.vx() * scale, out.vy() * scale, out.headingDeg(), false, false, true);
                }
                return crossingMotion(commandedSpeed, y);
            }
            latched = false;
            cleared = true;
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
        // Keep the loaded uphill request. Once past the crest (or already level), the deployed
        // body still needs forward clearance, but overriding the follower's exit braking here
        // leaves too little distance to settle at the shot point and causes a later reversal.
        boolean followExitBraking = deployed
                && (!tilted || crossing.direction() * (x - crossing.centerX()) >= 0);
        double speed = followExitBraking
                ? Math.min(AutoRoutines.BUMP_SPEED, Math.max(.8, crossing.direction() * out.vx()))
                : tilted ? LOADED_SPEED_MPS : AutoRoutines.BUMP_SPEED;
        commandedSpeed = followExitBraking && speed < commandedSpeed
                ? Math.max(speed, commandedSpeed - PathFollower.Limits.DEFAULT.decelMps2() * dt)
                : Math.min(speed, commandedSpeed + CROSSING_ACCEL_MPS2 * dt);
        status = tilted ? "CROSSING RAMP" : "CLEARING RAMP";
        return crossingMotion(commandedSpeed, y);
    }

    private Result approach(PathFollower.Output out, double x, double y, boolean fresh,
            boolean tilted, boolean lane, boolean tucked, boolean square, boolean clock, boolean previous,
            double dt, double now) {
        double forward = crossing.direction() * out.vx();
        boolean fullyClear = crossing.direction() * (x - crossing.centerX())
                >= RAMP_HALF_M + bodyHalfM + .05 && out.progressM() >= crossing.exitProgressM();
        if (fresh && !tilted && fullyClear) {
            // Subsequent heading gates and collection markers belong to the follower. Keeping
            // the old crossing heading here could pin the next 90-degree turn indefinitely.
            runupSpent = true;
            if (Double.isFinite(runupStarted)) cleared = true;
            return null;
        }
        boolean valid = clock && fresh && !tilted && lane && tucked && square && !out.holdingAtGate()
                && Double.isFinite(forward) && forward > 0;
        boolean beyondEntry = out.progressM() >= crossing.entryProgressM()
                && crossing.direction() * (x - crossing.entryX()) >= 0;
        boolean beforeRampCenter = crossing.direction() * (x - crossing.centerX()) < -RAMP_HALF_M;
        boolean eligible = valid && beyondEntry && beforeRampCenter;
        if (!Double.isFinite(runupStarted) && eligible) {
            runupStarted = now;
            commandedSpeed = Math.min(LOADED_SPEED_MPS, Math.hypot(out.vx(), out.vy()));
        }
        if (!Double.isFinite(runupStarted)) return null;
        if (clock && fresh && !tilted && lane && tucked && square && !out.holdingAtGate() && forward <= 0) {
            // The author owns stop/reverse requests. Never keep a completed path alive or
            // resurrect forward velocity for the sake of a run-up handoff.
            runupSpent = true;
            commandedSpeed = 0;
            return null;
        }
        if (!valid) {
            // A deployed robot still wholly on the flat approach may need ordinary lateral
            // tracking after leaving the boost's narrow lane. Revoke the boost, but do not
            // insert a zero-velocity pulse ahead of the ramp. Unknown sensors, closed gates,
            // intake prerequisites and any body already at the ramp retain their stops.
            boolean flatTracking = deployed && clock && fresh && !tilted && tucked && square
                    && !out.holdingAtGate() && Double.isFinite(forward) && forward > 0
                    && Double.isFinite(out.vy()) && Double.isFinite(x) && Double.isFinite(y)
                    && x >= crossing.corridorMinX() && x <= crossing.corridorMaxX()
                    && crossing.direction() * (x - crossing.centerX())
                            < -(RAMP_HALF_M + bodyHalfM + .05);
            if (flatTracking) {
                runupSpent = true;
                commandedSpeed = 0;
                status = "FLAT APPROACH TRACKING";
                return unchanged(out, false);
            }
            // The 2026-10-30 match log: a brownout shove left the deployed robot 12 cm off the
            // lane just after its run-up began, and the zero below then repeated for the rest
            // of auto. On flat floor with fresh sensors, hold forward progress and slide back
            // onto the lane instead; the handoff below resumes once every check passes again.
            boolean movable = clock && fresh && tucked && !out.holdingAtGate()
                    && Double.isFinite(forward) && forward > 0
                    && Double.isFinite(x) && Double.isFinite(y)
                    && x >= crossing.corridorMinX() && x <= crossing.corridorMaxX();
            double behindRamp = -crossing.direction() * (x - crossing.centerX());
            boolean bodyClearOfRamp = behindRamp > RAMP_HALF_M + bodyHalfM + .05;
            // CAMIS Q12: recentering with the deployed front already at the ramp lost the momentum
            // the climb needs and beached the robot. Once the front reaches the ramp, commit. A
            // level robot whose center reads as on the ramp is a pose contradiction and still stops.
            if (movable && !bodyClearOfRamp && behindRamp > RAMP_HALF_M) {
                runupSpent = true;
                commandedSpeed = Math.min(LOADED_SPEED_MPS, Math.max(commandedSpeed, AutoRoutines.BUMP_SPEED));
                approachOverride = true;
                status = "COMMITTED TO RAMP";
                return approachMotion(y);
            }
            boolean recenter = movable && bodyClearOfRamp && !tilted && square;
            if (recenter) {
                runupSpent = true;
                commandedSpeed = 0;
                approachOverride = true;
                status = "RECENTERING";
                double vy = Math.clamp(LATERAL_KP * (crossing.laneY() - y), -LATERAL_MAX_MPS, LATERAL_MAX_MPS);
                return new Result(0, vy, crossing.headingDeg(), false, false, false);
            }
            if (!runupSpent || previous) {
                runupSpent = true;
                commandedSpeed = 0;
                approachOverride = true;
                status = "RUN UP CANCELED";
                return new Result(0, 0, out.headingDeg(), false, false, false);
            }
            return null;
        }
        if (!runupSpent && eligible && now - runupStarted < RUNUP_SECONDS) {
            commandedSpeed = Math.min(LOADED_SPEED_MPS, commandedSpeed + RUNUP_ACCEL_MPS2 * dt);
            approachOverride = true;
            status = "RUN UP";
            return approachMotion(y);
        }
        runupSpent = true;
        double ordinaryTarget = Math.min(LOADED_SPEED_MPS, forward);
        if (previous && Math.abs(commandedSpeed - ordinaryTarget) > 1e-9) {
            commandedSpeed += Math.clamp(ordinaryTarget - commandedSpeed,
                    -PathFollower.Limits.DEFAULT.decelMps2() * dt,
                    PathFollower.Limits.DEFAULT.accelMps2() * dt);
            if (Math.abs(commandedSpeed - ordinaryTarget) <= 1e-9) return null;
            approachOverride = true;
            status = "RUN UP HANDOFF";
            return approachMotion(y);
        }
        return null;
    }

    private Result approachMotion(double y) {
        Result motion = crossingMotion(commandedSpeed, y);
        // Flat approach is distinct from a physically latched incline, and never opens feeding.
        return new Result(motion.vx(), motion.vy(), motion.headingDeg(), false, false, false);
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
