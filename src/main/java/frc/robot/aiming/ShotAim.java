package frc.robot.aiming;

import java.util.function.DoubleUnaryOperator;

/**
 * How Numbers aims a shot while it drives: team 581's shot model for this robot, V8's heading control, and the drive
 * shaper - the pieces team 581's own code keeps apart (aim solve, Phoenix's facing request, a constraint layer) with
 * the X1's controller in the middle.
 *
 * <p>From 581's code for this robot (team581/offseason-2026, comp-bot and shared, 2026-09): the shooter faces
 * backward ({@code ShooterConfig.SHOOTER_TO_ROBOT}, a half turn), the lead uses a drag-decayed time of flight
 * ({@code ShootOnTheMove}, {@code (1 - e^(-k t)) / k} with k = {@value #DRAG_PER_S}), the heading tolerance is a
 * distance at the goal turned into an angle ({@code AimParameterUtil}: {@value #SCORING_TOLERANCE_M} m scoring,
 * {@value #FEEDING_TOLERANCE_M} m feeding), the driver's speed is capped at {@value #SCORE_SPEED_CAP_MPS} m/s while
 * scoring and {@value #FEED_SPEED_CAP_MPS} m/s while feeding, eased down at {@value #CAP_FALL_MPS2} m/s², and the first
 * {@value #DRIVER_DECIDING_S} s of a scoring or feeding stretch with the sticks moving count as the driver still
 * deciding ({@code Swerve}). From the X1 ({@link HeadingTracker}, {@link AimDriveShaper}): the heading reference, its
 * feedforward and observer, the on-target prediction, and the governor that keeps the turn the aim needs.
 *
 * <p>The shooter faces backward, so everything runs in the shooter's frame - the robot turned half a turn - where
 * V8's forward-facing arithmetic applies unchanged, and the answer is turned back for the drivetrain. Where the ball
 * leaves is {@link #EXIT_BEHIND_M} behind the centre by the CAD (the hood pivot); 581 models it at the centre, which
 * {@link #setExitBehindM} can reproduce. Turning at 3 rad/s, 0.286 m gives the exit 0.86 m/s of its own.
 *
 * <p>Plain doubles: field metres, m/s, radians counter-clockwise. Production calls
 * {@link #updateMeasuredMotion} each loop between {@link #start} and {@link #stop}; the command-driven
 * {@link #update} remains available to the existing comparison harnesses.
 */
public final class ShotAim {

    /** What the shot is for: into the hub, or a lob across the field to a feed location. */
    public enum Mode { SCORE, FEED }

    /** 581's drag coefficient for the effective time of flight, 1/s (ShootOnTheMove.DRAG_CONSTANT). */
    public static final double DRAG_PER_S = 0.465;
    /** 581's goal-centric tolerances, m (AimParameterUtil: 10 in scoring, 20 in feeding). */
    public static final double SCORING_TOLERANCE_M = 0.254;
    public static final double FEEDING_TOLERANCE_M = 0.508;
    /** Scoring is half of 581's original 1.5 m/s; feeding retains its original speed. */
    public static final double SCORE_SPEED_CAP_MPS = 0.75;
    public static final double FEED_SPEED_CAP_MPS = 4.0;
    /** How fast 581 lowers the cap, m/s² (Swerve's SlewRateLimiter falls at 10); it rises at once. */
    public static final double CAP_FALL_MPS2 = 10.0;
    /** 581's "driver still deciding" window, s (Swerve.DRIVER_WANTS_SOTM_DELAY). */
    public static final double DRIVER_DECIDING_S = 0.3;
    /** Moving, for RobotManager, m/s (its TODO: MathHelpers.getLinearVelocity(...) > 0.2). */
    public static final double MOVING_MPS = 0.2;
    /** The shooter points half a turn from the robot's front (581's SHOOTER_TO_ROBOT). */
    public static final double SHOOTER_FACING_RAD = Math.PI;
    /** Where the ball leaves, behind the robot's centre, m: the hood pivot in Numbers' CAD. */
    public static final double EXIT_BEHIND_M = 0.286;

    private final HeadingTracker tracker = new HeadingTracker();
    private final AimDriveShaper shaper;

    private boolean active;
    private Mode mode = Mode.SCORE;
    private double modeSince = Double.NaN;
    private double lastT = Double.NaN;
    private double modeCap = Double.POSITIVE_INFINITY;
    private double driverSpeedScale = 1.0;
    private java.util.function.DoubleSupplier translationCap = () -> Double.POSITIVE_INFINITY;
    private double exitBehindM = EXIT_BEHIND_M;
    private boolean deciding;
    private double[] sendVelocity = {0.0, 0.0};
    private double distanceM = Double.NaN;
    private double toleranceRad = Double.NaN;
    private boolean speedGateBlocked;
    // Command caps are exact; physical velocity feedback needs a bounded tracking band.
    static final double SPEED_TRIP_MARGIN_MPS = .05;
    static final double SPEED_CLEAR_MARGIN_MPS = .02;

    /**
     * @param shaper the drive shaper, built with Numbers' wheel positions and top speed
     */
    public ShotAim(AimDriveShaper shaper) {
        this.shaper = shaper;
        tracker.setShooterExit(exitBehindM, 0.0);
    }

    public HeadingTracker tracker() {
        return tracker;
    }

    public AimDriveShaper shaper() {
        return shaper;
    }

    /** Independent operator drive ceiling; it remains effective if pose loss stops aiming. */
    public void setTranslationCap(java.util.function.DoubleSupplier cap) {
        translationCap = java.util.Objects.requireNonNull(cap);
    }

    /** Scale the shot's translation ceiling; Numbers already scales the driver's request itself. */
    public void setDriverSpeedScale(double scale) {
        driverSpeedScale = Double.isFinite(scale) ? Math.max(.2, Math.min(1.0, scale)) : 1.0;
        // The native request can be read before the next aim update. A lower driver ceiling must
        // apply to that retained output as well as to new requests and manual yaw overrides.
        sendVelocity = limitTranslation(sendVelocity[0], sendVelocity[1]);
    }

    /** Where the ball leaves, behind the centre, m: {@link #EXIT_BEHIND_M} by the CAD, 0 for 581's model. */
    public void setExitBehindM(double metres) {
        if (Double.isFinite(metres)) {
            exitBehindM = metres;
            // Behind the robot is in front of the shooter: the shooter's frame is the robot turned half a turn.
            tracker.setShooterExit(exitBehindM, 0.0);
        }
    }

    /**
     * The time of flight the lead uses: the robot's table ({@code tableTof}, distance to seconds, measured and
     * non-monotonic on this robot) decayed for drag as 581 does. {@code null} aims at the goal itself.
     *
     * <p>581 measured its tables by the distance from the robot's centre (its SHOOTER_TO_ROBOT has no translation);
     * the solve measures from the exit, which, aimed, is on the line to the goal {@code exitBehindM} nearer. The
     * table is read at the centre's distance so it answers for the distance it was measured at.
     */
    public void setTimeOfFlight(DoubleUnaryOperator tableTof) {
        tracker.setTimeOfFlight(tableTof == null ? null
                : d -> effectiveTimeOfFlight(tableTof.applyAsDouble(d + exitBehindM)));
    }

    /** 581's effective time of flight: the ball keeps less of the robot's velocity the longer it flies. */
    public static double effectiveTimeOfFlight(double tofS) {
        if (!(tofS > 0) || !Double.isFinite(tofS)) {
            return 0.0;
        }
        return (1.0 - Math.exp(-DRAG_PER_S * tofS)) / DRAG_PER_S;
    }

    /** Begin aiming, for a scoring or feeding stretch: the reference starts from the robot as it is. */
    public void start(Mode mode, double now) {
        if (!active || this.mode != mode) {
            modeSince = now;
        }
        if (!active) {
            speedGateBlocked = false;
            // The cap eases down from the robot's normal top speed, as 581's limiter does from its MAX_LINEAR_RATE -
            // never from infinity, which minus any fall is still infinity.
            modeCap = shaper.config().maxModuleSpeed;
            lastT = Double.NaN;
        }
        this.mode = mode;
        active = true;
        tracker.reset();
        shaper.reset();
    }

    /** Stop aiming; the speed cap lifts at once, as 581's does when it rises. */
    public void stop() {
        active = false;
        speedGateBlocked = false;
        deciding = false;
        modeCap = Double.POSITIVE_INFINITY;
        distanceM = Double.NaN;
    }

    public boolean active() {
        return active;
    }

    public Mode mode() {
        return mode;
    }

    /**
     * One main loop while aiming.
     *
     * @param now             seconds
     * @param x               the fused pose, field metres
     * @param y               the fused pose, field metres
     * @param headingRad      the robot's heading (its front), rad
     * @param gyroRateRadps   the gyro's own turn rate, rad/s (NaN if none)
     * @param driverVx        the field velocity the driver asks for, m/s
     * @param driverVy        the field velocity the driver asks for, m/s
     * @param tx              the goal: the hub centre when scoring, the feed location when feeding
     * @param ty              the goal
     */
    public void update(double now, double x, double y, double headingRad, double gyroRateRadps, double driverVx,
            double driverVy, double tx, double ty) {
        updateMotion(now, x, y, headingRad, gyroRateRadps, driverVx, driverVy, tx, ty, null, now);
    }

    /**
     * Production shot update: requested velocity shapes driving; measured Blue-field velocity and
     * gyro rate determine ballistic compensation, including motion of the offset shooter exit.
     */
    public void updateMeasuredMotion(double now, double x, double y, double headingRad,
            double gyroRateRadps, double driverVx, double driverVy, double measuredVx, double measuredVy,
            double tx, double ty) {
        updateMeasuredMotion(now, x, y, headingRad, gyroRateRadps, driverVx, driverVy,
                measuredVx, measuredVy, tx, ty, now);
    }

    /** Preserve sensor-frame identity through the command/ballistics split. */
    public void updateMeasuredMotion(double now, double x, double y, double headingRad,
            double gyroRateRadps, double driverVx, double driverVy, double measuredVx, double measuredVy,
            double tx, double ty, double sampleTimestamp) {
        updateMotion(now, x, y, headingRad, gyroRateRadps, driverVx, driverVy, tx, ty,
                new double[] {measuredVx, measuredVy}, sampleTimestamp);
    }

    private void updateMotion(double now, double x, double y, double headingRad, double gyroRateRadps,
            double driverVx, double driverVy, double tx, double ty, double[] measuredVelocity,
            double sampleTimestamp) {
        if (!active) {
            return;
        }
        double dt = Double.isNaN(lastT) ? 0.02 : Math.max(0.0, Math.min(0.1, now - lastT));
        lastT = now;
        double asked = Math.hypot(driverVx, driverVy);
        deciding = asked > 1e-6 && now - modeSince < DRIVER_DECIDING_S;

        // 581's per-mode cap, lowered at a bounded rate and raised at once.
        double target = mode == Mode.SCORE ? SCORE_SPEED_CAP_MPS : FEED_SPEED_CAP_MPS;
        modeCap = target >= modeCap ? target : Math.max(target, modeCap - CAP_FALL_MPS2 * dt);
        double driverCap = modeCap * driverSpeedScale;
        double vx = driverVx;
        double vy = driverVy;
        if (asked > driverCap && Double.isFinite(driverCap)) {
            double s = driverCap / asked;
            vx *= s;
            vy *= s;
        }

        // The governor/allocation still shape the driver's command. Ballistic compensation on
        // the robot uses independently measured motion; the legacy command-driven harness remains.
        // The governor must reserve yaw against the same live limit Phoenix will actually apply,
        // including the reduced driver intake/RB ceiling, rather than its constructor default.
        shaper.config().maxTurnRadps(tracker.config().maxRateRadps());
        double[] g = shaper.govern(dt, vx, vy, x, y, tx, ty);
        // A configured acceleration shaper can retain a velocity above a newly lowered ceiling.
        g = limitTranslation(g[0], g[1]);
        double shooterHeading = HeadingTracker.wrap(headingRad + SHOOTER_FACING_RAD);
        if (measuredVelocity == null) {
            tracker.update(now, x, y, shooterHeading, gyroRateRadps, g[0], g[1], tx, ty);
        } else {
            tracker.updateMeasuredMotion(now, x, y, shooterHeading, gyroRateRadps,
                    measuredVelocity[0], measuredVelocity[1], tx, ty, sampleTimestamp);
        }
        HeadingTracker.Aim aim = tracker.aim();
        if (aim == null || !Double.isFinite(tracker.directionRad()) || !Double.isFinite(tracker.feedforwardRadps())) {
            // No usable aim this loop (a pose or velocity that is not a number): nothing it could not use reaches the
            // drivetrain, and V8 starts again from the next good loop.
            tracker.reset();
            sendVelocity = g;
            distanceM = Double.NaN;
            toleranceRad = Double.NaN;
            return;
        }
        // From the robot's centre to the led goal, as 581 measures the distance its shot tables and tolerance are read
        // at - not from the exit, which would read every table a hood-pivot's length short.
        distanceM = Math.hypot(aim.aimX() - x, aim.aimY() - y);
        double tolM = mode == Mode.SCORE ? SCORING_TOLERANCE_M : FEEDING_TOLERANCE_M;
        toleranceRad = Double.isFinite(distanceM) && distanceM > 1e-3 ? Math.atan2(tolM, distanceM) : Double.NaN;
        HeadingTracker.Config c = tracker.config();
        double requested = Math.max(-c.maxRateRadps, Math.min(c.maxRateRadps,
                tracker.feedforwardRadps() + c.kP * HeadingTracker.wrap(tracker.directionRad() - shooterHeading)));
        sendVelocity = shaper.allocate(g[0], g[1], headingRad, requested, tracker.referenceRateRadps());
        sendVelocity = limitTranslation(sendVelocity[0], sendVelocity[1]);
    }

    /** The field velocity to send the drivetrain this loop, m/s: the driver's, capped and shaped for the aim. */
    public double[] velocity() {
        return limitTranslation(sendVelocity[0], sendVelocity[1]);
    }

    /** The heading to hand Phoenix's facing request, rad - the robot's front, so the shooter faces the aim. */
    public double robotDirectionRad() {
        return tracker.aim() == null ? Double.NaN
                : HeadingTracker.wrap(tracker.directionRad() - SHOOTER_FACING_RAD);
    }

    /** The turn rate fed forward to the facing request, rad/s. */
    public double feedforwardRadps() {
        return tracker.feedforwardRadps();
    }

    /**
     * The distance the shooter's speed and hood should be set for, m: from the robot's centre to the led goal, the
     * distance 581's tables are keyed by. NaN until aimed.
     */
    public double distanceM() {
        return distanceM;
    }

    /** The heading tolerance at the goal's distance, rad (581's goal-centric tolerance as an angle). */
    public double toleranceRad() {
        return toleranceRad;
    }

    /** RobotManager's swerve.atGoal(lookahead): the heading will be within the tolerance {@code lookaheadS} from now. */
    public boolean atGoal(double lookaheadS) {
        return active && Double.isFinite(toleranceRad) && tracker.onTargetIn(lookaheadS, toleranceRad);
    }

    /** RobotManager's swerve.isMovingBeyondSafeSpeed(): moving faster than the cap for this shot, m/s. */
    public boolean movingBeyondSafeSpeed(double measuredSpeedMps) {
        if (!active) { speedGateBlocked = false; return false; }
        double cap = capMps();
        if (!Double.isFinite(measuredSpeedMps) || measuredSpeedMps < 0 || Double.isNaN(cap)) {
            speedGateBlocked = true;
        } else if (Double.isFinite(cap)) {
            speedGateBlocked = speedGateBlocked
                ? measuredSpeedMps > cap + SPEED_CLEAR_MARGIN_MPS
                : measuredSpeedMps > cap + SPEED_TRIP_MARGIN_MPS;
        } else speedGateBlocked = false;
        return speedGateBlocked;
    }

    /** RobotManager's swerve.driverStillDecidingSotm(): the first 0.3 s of this stretch with the sticks moving. */
    public boolean driverStillDecidingSotm() {
        return active && deciding;
    }

    /** RobotManager's swerve.isNear(goalAngle, tolerance): the robot's front within {@code toleranceRad} of the aim. */
    public boolean nearGoalAngle(double headingRad, double toleranceRad) {
        HeadingTracker.Aim aim = tracker.aim();
        if (!active || aim == null) {
            return false;
        }
        double want = HeadingTracker.wrap(aim.headingRad() - SHOOTER_FACING_RAD);
        return Math.abs(HeadingTracker.wrap(headingRad - want)) <= toleranceRad;
    }

    /** RobotManager's isMoving(): faster than {@value #MOVING_MPS} m/s over the field. */
    public static boolean isMoving(double fieldSpeedMps) {
        return fieldSpeedMps > MOVING_MPS;
    }

    /** The speed cap on the driver right now, m/s: 581's for the mode and the governor's, whichever is lower. */
    public double capMps() {
        double external;
        try { external = translationCap.getAsDouble(); }
        catch (RuntimeException failure) { external = 0; }
        if (external != Double.POSITIVE_INFINITY && (!Double.isFinite(external) || external < 0)) external = 0;
        return Math.min(active ? Math.min(modeCap * driverSpeedScale, shaper.capMps())
            : Double.POSITIVE_INFINITY, external);
    }

    /** Keep the shot's translation limit when the driver or path owns heading instead of the aim. */
    public double[] limitTranslation(double vxMps, double vyMps) {
        double cap = capMps();
        double speed = Math.hypot(vxMps, vyMps);
        if (Double.isFinite(cap) && speed > cap) {
            double scale = cap / speed;
            return new double[] {vxMps * scale, vyMps * scale};
        }
        return new double[] {vxMps, vyMps};
    }
}
