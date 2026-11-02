package frc.robot.aiming;

import java.util.function.DoubleUnaryOperator;

/**
 * Shoot-on-the-fly heading control, V8: where a swerve drivetrain should face to put a shot into a target
 * while it drives, as a smooth reference for a heading loop that runs where the heading is fresh - Phoenix's
 * FieldCentricFacingAngle, in the drivetrain's odometry thread. Pure arithmetic on doubles: no WPILib, no
 * Phoenix and nothing of X1's, so it builds against WPILib 2026 or 2027 alike and can move into a library
 * as it is. {@code SotfComparisonTest} runs it against X1's earlier turret modes and 5805's V7 on a model
 * of X1 fitted to its recordings; docs/sotf-v8.md has the numbers.
 *
 * <p>Each main loop, {@link #updateMeasuredMotion} takes fused pose and measured chassis motion for the
 * ballistic solve. The legacy {@link #update} command-driven model remains for comparison harnesses.
 * Both give the facing request what it needs: a direction to face
 * ({@link #directionRad}) and a turn rate to feed forward ({@link #feedforwardRadps}). How it gets there,
 * and why each step is the way it is:
 * <ol>
 *   <li><b>The aim is solved for the shot, not the robot's centre.</b> The ball leaves from an exit that may
 *       sit off the centre, carrying the robot's velocity plus the exit's own speed round the turning robot,
 *       and flies for a time that depends on how far it has to go. {@link #solve} finds the heading that
 *       lands it by fixed-point iteration - which needs no monotonic time-of-flight table, unlike a
 *       bisection - and says whether it converged.
 *   <li><b>The production lead uses measured velocity, independently of drive shaping.</b> The legacy
 *       command-driven harness instead scales commanded velocity to what the drivetrain delivers. Its command is
 *       smooth and a loop ahead of the robot; the measured velocity is neither. But a drivetrain need not
 *       make good all it is asked for - X1's pose moved 0.75-0.83 of its command on 2026-09-17 - so the
 *       ratio the fused pose actually moves by is learned, slowly, and the command scaled by it.
 *   <li><b>A reference trajectory, propagated from its own state.</b> The heading to follow is not the
 *       noisy aim itself but a second-order reference that moves with the aim's swing - worked out from the
 *       velocity, so it carries no pose noise - and pulls itself onto the aim with bounded acceleration.
 *       It is never re-seeded from the measured heading, so the measurement's noise never gets into it.
 *   <li><b>Noise is ignored at the reference, not at the output.</b> Where the aim sits inside a band
 *       around the reference, the reference does not chase it; once outside, it closes all the way before
 *       it stops again. The band is wide standing still - where every hundredth of a radian per second of
 *       turn command re-steers all four modules, and the aim only moves because the pose is noisy - and
 *       narrows as the robot speeds up. The reference still moves with the aim's swing inside the band, so
 *       the band costs no lag while driving.
 *   <li><b>Feedforward leads by the drivetrain's delay.</b> The reference's rate is fed forward, advanced by
 *       the time the drivetrain takes to answer a turn ({@link Config#leadS}) using the reference's own
 *       acceleration - a rate the heading loop would otherwise have to lag into existence.
 *   <li><b>A disturbance observer closes the gap between the turn asked for and the turn the gyro sees.</b>
 *       A drivetrain that turns less than it is told, or yaws on its own while it translates - X1 does both
 *       - leaves a steady heading error a proportional loop can only shrink. The observer compares the gyro's
 *       own rate with what the requests should have produced, and takes the difference out of the next
 *       feedforward. It is frozen, and lets go, when the robot is nearly still, so it cannot wind up
 *       against static friction.
 * </ol>
 * The heading loop itself - a gain on the heading error, applied at 100-250 Hz on the freshest gyro reading
 * - is the facing request's, with {@link Config#kP}.
 *
 * <p>Field metres, blue origin, radians counter-clockwise; velocities m/s in the field frame; times s.
 */
public final class HeadingTracker {

    // ------------------------------------------------------------------ the aim solve

    /**
     * One aim: {@code headingRad} to face, {@code rateRadps} how fast that heading swings with the robot
     * moving as given, the virtual goal ({@code aimX}, {@code aimY}) the shot is aimed at so that it lands in
     * the target, how far the exit is from it ({@code distanceM}), the ball's {@code timeOfFlightS}, and
     * whether the solve {@code converged} and in how many {@code iterations}.
     */
    public record Aim(double headingRad, double rateRadps, double aimX, double aimY, double distanceM,
            double timeOfFlightS, int iterations, boolean converged) {}

    /** The iteration cap for {@link #solve}. */
    public static final int MAX_ITERATIONS = 20;
    /** {@link #solve} has converged when the heading moves less than this between iterations, rad... */
    static final double CONVERGED_RAD = 1e-5;
    /** ...and the time of flight less than this, s. */
    static final double CONVERGED_S = 1e-4;
    /** The swing is worked out as if the aim point were never nearer than this, m. */
    public static final double NEAR_FLOOR_M = 0.6;

    /**
     * The heading that puts a shot into ({@code tx}, {@code ty}) from a robot at ({@code x}, {@code y}) moving
     * at ({@code vx}, {@code vy}) and turning at {@code omega}, with the ball leaving from ({@code exitX},
     * {@code exitY}) in the robot's frame (x forward, y left) and flying for {@code tof(distance)} seconds; a
     * null {@code tof} is no lead at all. {@code headingGuess} starts the iteration - the robot's heading is a
     * good one - and places the exit; without an exit offset it does not matter.
     *
     * <p>The ball leaves the exit at the exit's own velocity - the robot's, plus {@code omega} times the
     * exit's lever arm - so it must be aimed at the target less that velocity times its flight: the virtual
     * goal. The flight depends on the distance to the virtual goal, which depends on the flight: a fixed
     * point, reached by iteration. The iteration is a contraction while the exit's speed times the table's
     * slope (s/m) stays below one - 2 m/s against a slope of 0.2 s/m, say - and is capped at
     * {@link #MAX_ITERATIONS}; past that it reports {@code converged == false} with its last answer.
     */
    public static Aim solve(double x, double y, double headingGuess, double vx, double vy, double omega,
            double tx, double ty, DoubleUnaryOperator tof, double exitX, double exitY) {
        double psi = headingGuess;
        double flight = 0.0;
        double gx = tx;
        double gy = ty;
        double ex = 0;
        double ey = 0;
        double evx = vx;
        double evy = vy;
        boolean converged = false;
        int iterations = 0;
        while (iterations < MAX_ITERATIONS) {
            iterations++;
            double c = Math.cos(psi);
            double s = Math.sin(psi);
            ex = exitX * c - exitY * s;
            ey = exitX * s + exitY * c;
            // The exit's velocity: the robot's, plus omega x the lever arm.
            evx = vx - omega * ey;
            evy = vy + omega * ex;
            gx = tx - evx * flight;
            gy = ty - evy * flight;
            double dx = gx - (x + ex);
            double dy = gy - (y + ey);
            double nextFlight = 0.0;
            if (tof != null) {
                double f = tof.applyAsDouble(Math.hypot(dx, dy));
                nextFlight = Double.isFinite(f) && f > 0 ? f : 0.0;
            }
            double nextPsi = Math.atan2(dy, dx);
            boolean settled = Math.abs(wrap(nextPsi - psi)) < CONVERGED_RAD && Math.abs(nextFlight - flight) < CONVERGED_S;
            psi = nextPsi;
            flight = nextFlight;
            if (settled) {
                converged = true;
                break;
            }
        }
        // The goal as the last iteration left it, and its distance from the exit.
        gx = tx - evx * flight;
        gy = ty - evy * flight;
        double dx = gx - (x + ex);
        double dy = gy - (y + ey);
        double d2 = dx * dx + dy * dy;
        // How fast the heading to the goal swings as the exit moves: the goal stays put for a steady velocity. (Its
        // motion as the velocity changes - the acceleration times the flight - is left out on purpose: counted,
        // it asks for swings no drivetrain can make every time the driver reverses, and aims worse.)
        double swing = (dy * evx - dx * evy) / Math.max(d2, NEAR_FLOOR_M * NEAR_FLOOR_M);
        return new Aim(Math.atan2(dy, dx), swing, gx, gy, Math.sqrt(d2), flight, iterations, converged);
    }

    // ------------------------------------------------------------------ settings

    /** The tracker's settings. Every one can change between loops; each setter clamps to a safe range. */
    public static final class Config {
        /** The facing request's gain on the heading error, (rad/s) per rad. */
        double kP = 6.0;
        /** How far the feedforward is advanced, s: about how long the drivetrain takes to answer a turn. */
        double leadS = 0.18;
        /** How fast the reference closes on the aim, rad/s (its natural frequency; critically damped). */
        double bandwidthRadps = 7.0;
        /**
         * The most the reference may accelerate, rad/s^2. (Its acceleration is not also rate-limited: a jerk limit
         * inside this loop made it cycle at higher bandwidths in the harness, and bought no smoothness.)
         */
        double maxAccelRadps2 = 12.0;
        /** The velocity the aim swings with is smoothed over this long, s: a thumb holding a creep trembles. */
        double velocitySmoothingS = 0.10;
        /** Standing still, the aim may wander this far from the reference before it is chased, rad... */
        double bandStillRad = Math.toRadians(1.2);
        /** ...shrinking to this by {@link #bandFadeMps}, m/s. */
        double bandMovingRad = Math.toRadians(0.3);
        double bandFadeMps = 0.6;
        /** Once chasing, the reference closes to within this of the aim before it stops, as a share of the band. */
        double bandInnerShare = 0.15;
        /** The disturbance observer's time constant, s; 0 turns it off. */
        double observerS = 0.10;
        /** The drivetrain's own delay and lag the observer expects, s. */
        double plantDelayS = 0.06;
        double plantLagS = 0.25;
        /** Whether the delivered share of the commanded velocity is learned from the pose. */
        boolean learnDelivery = true;
        /** How long that learning averages over, s. */
        double deliveryS = 0.6;
        /** The largest rate the facing request may command, rad/s, which the observer knows it cannot exceed. */
        double maxRateRadps = 3.0;

        public Config kP(double v) {
            kP = clampFinite(v, 0.0, 15.0, kP);
            return this;
        }

        public Config leadS(double v) {
            leadS = clampFinite(v, 0.0, 0.3, leadS);
            return this;
        }

        public Config bandwidthRadps(double v) {
            bandwidthRadps = clampFinite(v, 1.0, 12.0, bandwidthRadps);
            return this;
        }

        public Config maxAccelRadps2(double v) {
            maxAccelRadps2 = clampFinite(v, 1.0, 60.0, maxAccelRadps2);
            return this;
        }

        public Config velocitySmoothingS(double v) {
            velocitySmoothingS = clampFinite(v, 0.0, 0.5, velocitySmoothingS);
            return this;
        }

        public Config bandStillRad(double v) {
            bandStillRad = clampFinite(v, 0.0, Math.toRadians(5), bandStillRad);
            return this;
        }

        public Config bandMovingRad(double v) {
            bandMovingRad = clampFinite(v, 0.0, Math.toRadians(5), bandMovingRad);
            return this;
        }

        public Config bandFadeMps(double v) {
            bandFadeMps = clampFinite(v, 0.05, 5.0, bandFadeMps);
            return this;
        }

        public Config bandInnerShare(double v) {
            bandInnerShare = clampFinite(v, 0.0, 1.0, bandInnerShare);
            return this;
        }

        public Config observerS(double v) {
            observerS = clampFinite(v, 0.0, 2.0, observerS);
            return this;
        }

        public Config plantDelayS(double v) {
            plantDelayS = clampFinite(v, 0.0, 0.3, plantDelayS);
            return this;
        }

        public Config plantLagS(double v) {
            plantLagS = clampFinite(v, 0.0, 0.3, plantLagS);
            return this;
        }

        public Config learnDelivery(boolean v) {
            learnDelivery = v;
            return this;
        }

        public Config deliveryS(double v) {
            deliveryS = clampFinite(v, 0.1, 10.0, deliveryS);
            return this;
        }

        public Config maxRateRadps(double v) {
            maxRateRadps = clampFinite(v, 0.1, 20.0, maxRateRadps);
            return this;
        }

        public double kP() {
            return kP;
        }

        public double maxRateRadps() {
            return maxRateRadps;
        }
    }

    // ------------------------------------------------------------------ state

    private final Config config;
    private DoubleUnaryOperator timeOfFlight;
    private double exitX;
    private double exitY;

    private boolean started;
    private double lastT;
    /** The reference: heading (continuous, not wrapped), rate and acceleration. */
    private double refRad;
    private double refRate;
    private double refAccel;
    private boolean chasing;
    private double stationaryOutsideSince = Double.NaN;
    private double stationaryOutsideSign;
    private static final double STATIONARY_RECHASE_CONFIRM_S = .04;
    /** The velocity the aim swings with, smoothed. */
    private double aimVx;
    private double aimVy;
    /** The aim's rate last loop, for its acceleration. */
    private double lastGoalRate = Double.NaN;
    private double goalAccel;
    /** Independent derivatives for the smoothed reference; readiness keeps the raw goal above. */
    private double lastReferenceGoalRate = Double.NaN;
    private double referenceGoalAccel;
    private final AimReferenceFilter referenceFilter = new AimReferenceFilter();
    /** The aim this loop. */
    private Aim aim;
    private double goalRad;
    /** The share of the commanded velocity the drivetrain makes good, as learned. */
    private double delivered = 1.0;
    private double lastPoseX = Double.NaN;
    private double lastPoseY;
    private final double[] cmdHistX = new double[64];
    private final double[] cmdHistY = new double[64];
    private int cmdCount;
    /** The disturbance observer: the requests sent, one per loop, and what they should have produced. */
    private final double[] requestHist = new double[64];
    private final double[] requestTimes = new double[64];
    private int requestCount;
    private double firstRequestTime = Double.NaN;
    private double modelRate;
    private double disturbance;
    /** This loop's outputs. */
    private double direction;
    private double feedforward;
    private double leadTerm;
    private double measuredHeading;
    private double lastDt = 0.02;

    public HeadingTracker() {
        this(new Config());
    }

    public HeadingTracker(Config config) {
        this.config = config;
    }

    /** The live settings. */
    public Config config() {
        return config;
    }

    private boolean controlApplied = true;
    private final MeasuredStillness measuredStillness = new MeasuredStillness();
    private boolean measuredZeroMotionConfirmed;

    /** Whether the preceding drive loop actually handed this controller's request to the drivetrain. */
    public void setControlApplied(boolean applied) {
        controlApplied = applied;
    }

    /** A different valid pose/velocity basis is not physical acceleration or a steering disturbance. */
    public void measurementBasisChanged() {
        referenceFilter.reset();
        lastReferenceGoalRate = Double.NaN;
        referenceGoalAccel = 0;
        measuredStillness.reset();
        measuredZeroMotionConfirmed = false;
        lastGoalRate = Double.NaN;
        goalAccel = 0;
        requestCount = 0;
        firstRequestTime = Double.NaN;
        modelRate = 0;
        disturbance = 0;
    }

    /** The shot's time of flight by distance, s; null for no lead (aim straight at the target). */
    public void setTimeOfFlight(DoubleUnaryOperator tof) {
        timeOfFlight = tof;
    }

    /** Where the ball leaves the robot, robot frame (x forward, y left), m. Zero for a centred shooter. */
    public void setShooterExit(double xM, double yM) {
        exitX = Double.isFinite(xM) ? xM : 0.0;
        exitY = Double.isFinite(yM) ? yM : 0.0;
    }

    /** Start again from the robot as it is at the next {@link #update}: at the start of each aiming command. */
    public void reset() {
        reset(true);
    }

    private void reset(boolean resetMeasurements) {
        if (resetMeasurements) referenceFilter.reset();
        lastReferenceGoalRate = Double.NaN;
        referenceGoalAccel = 0;
        measuredStillness.reset();
        measuredZeroMotionConfirmed = false;
        started = false;
        chasing = false;
        stationaryOutsideSince = Double.NaN;
        stationaryOutsideSign = 0;
        lastGoalRate = Double.NaN;
        goalAccel = 0;
        requestCount = 0;
        firstRequestTime = Double.NaN;
        disturbance = 0;
        modelRate = 0;
        lastPoseX = Double.NaN;
        cmdCount = 0;
        aim = null;
        aimVx = 0;
        aimVy = 0;
        refAccel = 0;
        feedforward = 0;
        // The share the drivetrain makes good is the robot's, not the aim's, so it outlives a reset - but
        // never as a value that is not a number.
        if (!Double.isFinite(delivered)) {
            delivered = 1.0;
        }
    }

    /**
     * One main loop.
     *
     * @param now            time, s
     * @param x              fused pose, m
     * @param y              fused pose, m
     * @param headingRad     fused heading, rad - the one the facing request closes its loop on
     * @param gyroRateRadps  the gyro's own turn rate, rad/s; NaN when there is none (the observer then rests)
     * @param vx             the field velocity the driver commands, m/s
     * @param vy             the field velocity the driver commands, m/s
     * @param tx             the target, m
     * @param ty             the target, m
     */
    public void update(double now, double x, double y, double headingRad, double gyroRateRadps, double vx,
            double vy, double tx, double ty) {
        updateMotion(now, x, y, headingRad, gyroRateRadps, vx, vy, tx, ty, false, now);
    }

    /**
     * Track a shot using measured field velocity and measured angular velocity. The ballistic solve
     * uses these observations directly, independently of the drive command and delivery learning.
     * Reference smoothing, heading feedback and the disturbance observer remain unchanged.
     * A missing motion observation invalidates readiness instead of assuming the robot is still.
     */
    public void updateMeasuredMotion(double now, double x, double y, double headingRad,
            double gyroRateRadps, double measuredVx, double measuredVy, double tx, double ty) {
        updateMeasuredMotion(now, x, y, headingRad, gyroRateRadps, measuredVx, measuredVy, tx, ty, now);
    }

    /** Production supplies the unique coherent sensor-frame timestamp, not another controller tick. */
    public void updateMeasuredMotion(double now, double x, double y, double headingRad,
            double gyroRateRadps, double measuredVx, double measuredVy, double tx, double ty,
            double sampleTimestamp) {
        updateMotion(now, x, y, headingRad, gyroRateRadps, measuredVx, measuredVy, tx, ty, true, sampleTimestamp);
    }

    private void updateMotion(double now, double x, double y, double headingRad, double gyroRateRadps,
            double vx, double vy, double tx, double ty, boolean measuredMotion, double sampleTimestamp) {
        // A value that is not a number - a pose the estimator lost, a target never set - would otherwise ride
        // the reference and the learned share into every loop after it. Such a loop is not used: the tracker
        // starts again from the next good one, and aim() reads null until then. The legacy command
        // model permits NaN gyro rate for its observer; measured ballistics requires angular motion.
        if (!(Double.isFinite(now) && Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(headingRad)
                && Double.isFinite(vx) && Double.isFinite(vy) && Double.isFinite(tx) && Double.isFinite(ty))
                || (measuredMotion && (!Double.isFinite(gyroRateRadps) || !Double.isFinite(sampleTimestamp)))) {
            reset();
            return;
        }
        double dt = now - lastT;
        boolean gap = !started || !(dt > 0 && dt <= 0.1);
        if (gap) {
            // Nothing carries over a gap: the robot has moved on without the tracker.
            if (started) {
                reset();
            }
            dt = 0.02;
        }
        lastT = now;
        lastDt = dt;
        measuredHeading = headingRad;

        if (measuredMotion) {
            // Braking, slip and reversals can separate actual motion from the command in both
            // magnitude and direction. A learned scalar or command filter must not hide that.
            aimVx = vx;
            aimVy = vy;
        } else {
            learnDelivery(x, y, vx, vy, dt, gap);
            double k = gap || config.velocitySmoothingS <= 0 ? 1.0 : 1.0 - Math.exp(-dt / config.velocitySmoothingS);
            aimVx += k * (delivered * vx - aimVx);
            aimVy += k * (delivered * vy - aimVy);
        }
        double avx = aimVx;
        double avy = aimVy;
        double speed = Math.hypot(avx, avy);

        AimReferenceFilter.State filtered = measuredMotion
                ? referenceFilter.update(now, sampleTimestamp, x, y, vx, vy, gyroRateRadps,
                        config.velocitySmoothingS)
                : null;
        if (measuredMotion && filtered == null) {
            // Preserve the rejected sensor watermark: another tick of that same stale frame must
            // not become a fresh initial observation just because the controller was reset.
            reset(false);
            return;
        }

        // ------------------------------------------------ the aim, for the shot
        double guess = started ? refRad : headingRad;
        double exitOmega = measuredMotion ? gyroRateRadps : started ? refRate : 0.0;
        aim = solve(x, y, guess, avx, avy, exitOmega, tx, ty, timeOfFlight, exitX, exitY);
        double goalRate = aim.rateRadps();
        // The aim's acceleration is a difference of two rates, so it is smoothed, and kept to what a robot can do.
        double rawAccel = Double.isNaN(lastGoalRate) || gap ? 0.0 : (goalRate - lastGoalRate) / dt;
        goalAccel += (1.0 - Math.exp(-dt / 0.08)) * (clamp(rawAccel, -config.maxAccelRadps2, config.maxAccelRadps2)
                - goalAccel);
        lastGoalRate = goalRate;

        if (!started) {
            started = true;
            refRad = headingRad;
            refRate = Double.isFinite(gyroRateRadps) ? gyroRateRadps : 0.0;
            refAccel = 0;
            chasing = true;
        }
        goalRad = refRad + wrap(aim.headingRad() - refRad);

        // ------------------------------------------------ the reference
        double error = refRad - goalRad;
        boolean measuredZeroMotion = measuredMotion
                && measuredStillness.observe(now, sampleTimestamp, vx, vy, gyroRateRadps);
        boolean exactZeroFrame = vx == 0 && vy == 0 && gyroRateRadps == 0;
        boolean quietMotion = Math.hypot(vx, vy) <= .10 && Double.isFinite(gyroRateRadps)
                && Math.abs(gyroRateRadps) <= .15
                && (!measuredMotion || measuredZeroMotion || exactZeroFrame);
        measuredZeroMotionConfirmed = measuredMotion && measuredZeroMotion && quietMotion;
        // Keep the physical solve and its readiness live. Only the moving heading reference sees
        // predicted XY with smoothed camera innovation and measured-motion noise. Existing parked
        // bearing confirmation remains unchanged, including immediate initial/large corrections.
        Aim referenceAim = measuredMotion && !quietMotion
                ? solve(filtered.x(), filtered.y(), guess, filtered.vx(), filtered.vy(), filtered.omega(),
                        tx, ty, timeOfFlight, exitX, exitY)
                : aim;
        double referenceGoalRad = refRad + wrap(referenceAim.headingRad() - refRad);
        double referenceGoalRate = referenceAim.rateRadps();
        if (measuredMotion) {
            double rawReferenceAccel = Double.isNaN(lastReferenceGoalRate) || gap ? 0
                    : (referenceGoalRate - lastReferenceGoalRate) / dt;
            referenceGoalAccel += (1 - Math.exp(-dt / .08))
                    * (clamp(rawReferenceAccel, -config.maxAccelRadps2, config.maxAccelRadps2) - referenceGoalAccel);
            lastReferenceGoalRate = referenceGoalRate;
        } else referenceGoalAccel = goalAccel;
        error = refRad - referenceGoalRad;
        double band = measuredMotion && !quietMotion ? config.bandMovingRad
                : config.bandMovingRad + (config.bandStillRad - config.bandMovingRad)
                    * Math.max(0.0, 1.0 - speed / config.bandFadeMps);
        // Small signed wheel/gyro noise may cancel at rest; a real .02-.10 m/s creep does not.
        // Only zero-motion evidence may freeze reference dynamics. Raw aim/readiness stays live.
        boolean stationary = quietMotion && Math.abs(refRate) <= .15;
        if (chasing) {
            chasing = Math.abs(error) > band * config.bandInnerShare;
            stationaryOutsideSince = Double.NaN;
        } else {
            boolean outside = Math.abs(error) > band;
            if (!outside || !stationary || Math.abs(error) > Math.toRadians(5)) {
                chasing = outside;
                stationaryOutsideSince = Double.NaN;
            } else {
                // Once settled, alternating frame bearings should not restart a whole turn.
                // Raw aim/readiness remains current; motion and initial acquisition never wait.
                double sign = Math.signum(error);
                if (!Double.isFinite(stationaryOutsideSince) || sign != stationaryOutsideSign) {
                    stationaryOutsideSince = now;
                    stationaryOutsideSign = sign;
                }
                chasing = now - stationaryOutsideSince >= STATIONARY_RECHASE_CONFIRM_S - 1e-9;
                if (chasing) stationaryOutsideSince = Double.NaN;
            }
        }
        // An exact-zero first frame may retain bearing-noise confirmation, but cannot certify
        // reference freezing until the independent timestamped window actually proves rest.
        boolean quietMeasuredMotion = measuredZeroMotionConfirmed && stationary && !chasing;
        if (quietMeasuredMotion) {
            // A parked wheel/gyro measurement is not exactly zero. The bearing band alone only
            // removes the positional pull: its noisy analytic rate and differentiated acceleration
            // otherwise still steer the reference and enter the acceleration feedforward.
            // Preserve the raw ballistic solve/readiness. Real motion or a confirmed bearing
            // innovation exits this state through the existing stationary/chasing conditions.
            goalRate = 0;
            goalAccel = 0;
            lastGoalRate = Double.NaN;
            referenceGoalRate = 0;
            referenceGoalAccel = 0;
            lastReferenceGoalRate = Double.NaN;
            refRate = 0;
            refAccel = 0;
        }
        double wn = config.bandwidthRadps;
        // Native desktop/overrun loops can approach100ms. Large semi-implicit steps can
        // alternate the reference's acceleration feedforward. Preserve the gains/bounds but
        // integrate at no more than20ms, ending at the current goal rather than predicting it
        // forward again. A normal20ms update retains exactly the original single-step behavior.
        int steps = Math.max(1, (int) Math.ceil(dt / .02 - 1e-9));
        double h = dt / steps;
        for (int i = 0; i < steps; i++) {
            double remaining = (steps - i - 1) * h;
            double localGoal = referenceGoalRad - referenceGoalRate * remaining
                    + .5 * referenceGoalAccel * remaining * remaining;
            double localRate = referenceGoalRate - referenceGoalAccel * remaining;
            double pull = chasing ? wn * wn * (refRad - localGoal) : 0.0;
            double accel = referenceGoalAccel - pull - 2.0 * wn * (refRate - localRate);
            accel = clamp(accel, -config.maxAccelRadps2, config.maxAccelRadps2);
            refRate += accel * h;
            refRad += refRate * h;
            refAccel = accel;
        }

        // ------------------------------------------------ what the facing request is given
        // Faced halfway through the loop this direction is held for, so the heading loop's error is centred.
        direction = refRad + refRate * 0.5 * dt;
        leadTerm = config.leadS * refAccel;
        double ff = refRate + leadTerm;
        observe(now, gyroRateRadps, headingRad, speed, ff, dt);
        // Capped here as well as by the facing request's own limit: the lead and the observer can add up to
        // about twice the rate limit on a hard swing, and nothing else stands between that and the modules.
        feedforward = clamp(ff - disturbance, -config.maxRateRadps, config.maxRateRadps);
    }

    /**
     * The disturbance observer. What the facing request asks for is about the feedforward plus the gain on
     * the heading error; the drivetrain should turn at that, delayed and lagged. Whatever the gyro sees beyond
     * it is a disturbance - the drivetrain turning more or less than it is told, or yawing on its own - and
     * the feedforward takes it out.
     */
    private void observe(double now, double gyroRate, double heading, double speed, double ff, double dt) {
        if (!controlApplied) {
            // A path or the driver owned yaw. Never learn its motion against an unsent aim request.
            requestCount = 0;
            firstRequestTime = Double.NaN;
            modelRate = 0;
            disturbance = 0;
            return;
        }
        advanceModel(now - dt - config.plantDelayS, now - config.plantDelayS);
        boolean moving = speed > 0.25 || Math.abs(refRate) > 0.4;
        if (config.observerS <= 0 || !Double.isFinite(gyroRate) || !Double.isFinite(firstRequestTime)
                || now - firstRequestTime < config.plantDelayS + .04 - 1e-9) {
            disturbance = 0;
        } else if (moving) {
            double k = 1.0 - Math.exp(-dt / config.observerS);
            disturbance += k * ((gyroRate - modelRate) - disturbance);
            disturbance = clamp(disturbance, -1.5, 1.5);
        } else {
            // Nearly still: static friction owns the drivetrain here, and an observer would wind up against it.
            disturbance *= Math.exp(-dt / 0.2);
        }
        // Store the request actually published after this observer update. A measurement taken
        // now cannot already contain the command this update is about to send.
        if (requestCount == 0) firstRequestTime = now;
        int index = requestCount % requestHist.length;
        requestTimes[index] = now;
        requestHist[index] = clamp(ff - disturbance + config.kP * wrap(direction - heading),
                -config.maxRateRadps, config.maxRateRadps);
        requestCount++;
    }

    /** Delayed held requests, integrated on elapsed time rather than the latest loop's duration. */
    private void advanceModel(double from, double to) {
        double command = 0;
        int oldest = Math.max(0, requestCount - requestHist.length);
        for (int i = oldest; i < requestCount; i++) {
            int index = i % requestHist.length;
            double time = requestTimes[index];
            if (time <= from + 1e-9) {
                command = requestHist[index];
                continue;
            }
            if (time > to + 1e-9) break;
            followModel(command, Math.max(0, time - from));
            from = time;
            command = requestHist[index];
        }
        followModel(command, Math.max(0, to - from));
    }

    private void followModel(double command, double elapsed) {
        if (config.plantLagS <= 0) modelRate = command;
        else modelRate += (1.0 - Math.exp(-elapsed / config.plantLagS)) * (command - modelRate);
    }

    /** Observer diagnostic: expected gyro rate from the requests actually published so far. */
    double modeledRateRadps() { return modelRate; }

    /**
     * Learn how much of the commanded velocity the drivetrain makes good: the fused pose's movement over the
     * last loop against the command from about the drivetrain's delay ago, averaged over {@link Config#deliveryS}
     * and kept between 0.5 and 1.2 so that a vision jump or a reseed cannot run away with it.
     */
    private void learnDelivery(double x, double y, double vx, double vy, double dt, boolean gap) {
        int n = cmdHistX.length;
        cmdHistX[cmdCount % n] = vx;
        cmdHistY[cmdCount % n] = vy;
        cmdCount++;
        if (!config.learnDelivery) {
            delivered = 1.0;
        } else if (!gap && !Double.isNaN(lastPoseX) && cmdCount > 4) {
            int back = cmdCount - 1 - 2;
            double cx = cmdHistX[back % n];
            double cy = cmdHistY[back % n];
            double c2 = cx * cx + cy * cy;
            if (c2 > 0.3 * 0.3) {
                double px = (x - lastPoseX) / dt;
                double py = (y - lastPoseY) / dt;
                double ratio = clampFinite((px * cx + py * cy) / c2, 0.3, 1.5, delivered);
                delivered += (1.0 - Math.exp(-dt / config.deliveryS)) * (ratio - delivered);
                delivered = clampFinite(delivered, 0.5, 1.2, 1.0);
            }
        }
        lastPoseX = x;
        lastPoseY = y;
    }

    // ------------------------------------------------------------------ outputs

    /** The direction for the facing request to face, rad (continuous; wrap if you need to). */
    public double directionRad() {
        return direction;
    }

    /** The turn rate for the facing request to feed forward, rad/s: the reference's, led, less the disturbance. */
    public double feedforwardRadps() {
        return feedforward;
    }

    /** The reference heading, rad. */
    public double referenceRad() {
        return refRad;
    }

    /** The reference's turn rate, rad/s. */
    public double referenceRateRadps() {
        return refRate;
    }

    /** The reference's acceleration, rad/s^2. */
    public double referenceAccelRadps2() {
        return refAccel;
    }

    /** The feedforward's lead, rad/s: the reference's acceleration times {@link Config#leadS}. */
    public double leadTermRadps() {
        return leadTerm;
    }

    /** The disturbance observer's estimate, rad/s: how much faster the gyro turns than the requests explain. */
    public double disturbanceRadps() {
        return disturbance;
    }

    /** The learned share of the commanded velocity the drivetrain makes good. */
    public double deliveredShare() {
        return delivered;
    }

    /** Diagnostic only: observed rest may quiet the reference, never certify a shot. */
    public boolean measuredZeroMotionConfirmed() { return measuredZeroMotionConfirmed; }

    /** Whether the reference is closing on the aim (outside its noise band) or only moving with its swing. */
    public boolean chasing() {
        return chasing;
    }

    /** This loop's aim, or null before the first {@link #update}. */
    public Aim aim() {
        return aim;
    }

    /** How far the measured heading is from the aim, rad, positive to turn left; NaN before the first update. */
    public double aimErrorRad() {
        return aim == null ? Double.NaN : wrap(aim.headingRad() - measuredHeading);
    }

    /** How far the measured heading is from the reference, rad: what the facing request is closing. */
    public double trackingErrorRad() {
        return aim == null ? Double.NaN : wrap(refRad - measuredHeading);
    }

    /**
     * Whether the heading will be within {@code toleranceRad} of the aim {@code lookaheadS} from now - for a
     * feeder that takes that long to get a ball to the shooter. The reference and the aim are each carried
     * forward on their rates and accelerations; the error the heading loop still has to close is added as it
     * stands. False while the solve has not converged.
     */
    public boolean onTargetIn(double lookaheadS, double toleranceRad) {
        if (aim == null || !aim.converged() || !(toleranceRad > 0)) {
            return false;
        }
        double l = Math.max(0.0, Double.isFinite(lookaheadS) ? lookaheadS : 0.0);
        double ref = refRad + refRate * l + 0.5 * refAccel * l * l;
        double goal = goalRad + aim.rateRadps() * l + 0.5 * goalAccel * l * l;
        return Math.abs(wrap(ref - goal)) + Math.abs(trackingErrorRad()) <= toleranceRad;
    }

    // ------------------------------------------------------------------ helpers

    /** An angle brought into [-pi, pi). */
    public static double wrap(double a) {
        double m = (a + Math.PI) % (2 * Math.PI);
        if (m < 0) {
            m += 2 * Math.PI;
        }
        return m - Math.PI;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private static double clampFinite(double v, double lo, double hi, double fallback) {
        return Double.isFinite(v) ? clamp(v, lo, hi) : fallback;
    }
}
