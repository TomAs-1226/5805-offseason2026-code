package frc.robot.aiming;

/**
 * Shapes the driver's translation while a swerve drivetrain aims, so the aim keeps the rotation it needs: at
 * speed a drivetrain can translate faster than it can turn to follow the target's swing, and the modules
 * share one top speed and one grip between the two. Plain doubles - no WPILib, no Phoenix, nothing of X1's -
 * so it builds against WPILib 2026 or 2027 and can move into a library as it is. Each step is switchable,
 * and docs/sotf-v8.md, "At speed", has what each did in the harness.
 *
 * <p>Every main loop {@link #shape} takes the driver's field velocity and returns the one to send, in four
 * steps:
 * <ol>
 *   <li><b>Speed governor.</b> Only the part of the velocity across the line to the target swings the aim -
 *       closing on it does not - so the speed is capped where that swing would outrun the rotation left after
 *       a reserve for corrections: the facing request's rate cap, or the modules' headroom above the speed,
 *       whichever is less. The closing speed has its own cap, off by default; the smaller scale wins and the
 *       direction is kept (as team 581's DriveConstraints does with its radial and tangential caps). The cap
 *       moves at a bounded rate, so the robot eases down to it and back, never a jerk.
 *   <li><b>Acceleration limit.</b> Traction is one budget for speeding up and for turning: a light robot
 *       that accelerates as hard as it can has none left to turn with. Off by default.
 *   <li><b>Aim-priority allocation.</b> If the translation plus the turn the aim needs would take any module
 *       past its top speed, the translation alone is shrunk - its direction kept - by the largest factor that
 *       fits, solved per module as a quadratic, so Phoenix's own desaturation (which would shrink the turn too)
 *       never has to act.
 *   <li><b>Skew.</b> The modules take a moment to follow the turn, so a robot that turns while it translates
 *       drives a line rotated the way it turns - by the turn rate times that moment, on top of what Phoenix's
 *       own discretization already corrects. The command is turned back by as much, from 0.5 m/s up (at a
 *       crawl the skew moves the robot by nothing worth steering the modules for).
 * </ol>
 *
 * <p>Field metres and m/s, radians counter-clockwise.
 */
public final class AimDriveShaper {

    /** The settings; every one can change between loops, and each setter clamps it. */
    public static final class Config {
        /** The modules' top speed, m/s: Phoenix's kSpeedAt12Volts. */
        double maxModuleSpeed = 5.24;
        /** The farthest wheel from the centre of rotation, m. */
        double moduleRadius = 0.391;
        /** The fastest turn the aim may ask for, rad/s: the facing request's cap. */
        double maxTurnRadps = 3.0;
        /** Whether the speed governor acts. */
        boolean governor = true;
        /** The share of the rotation left that the governor keeps back for the aim's own corrections. */
        double turnReserve = 0.25;
        /** The closing speed allowed toward or away from the target, m/s; 0 is no cap. */
        double radialCapMps = 0.0;
        /** How fast the governor's cap may move, m/s per second. */
        double capSlewMps2 = 4.0;
        /** The acceleration allowed, m/s^2; 0 is no limit. */
        double accelLimitMps2 = 0.0;
        /** Whether the translation gives way to the turn when both would not fit in the modules' top speed. */
        boolean aimPriority = true;
        /** The share of the top speed the allocation fills, leaving the rest for the heading loop's own correction. */
        double allocationMargin = 0.97;
        /** The modules' lag behind a turn the command is turned back by, s; 0 is off. */
        double skewLatencyS = 0.0;
        /**
         * Whether the skew correction runs only while the governor does - the default, and the only way the robot uses
         * it: in the harness the correction alone destabilised an ungoverned 3 m/s arc on the quick-chassis fit. False
         * is for the harness, to measure the correction on its own.
         */
        boolean skewNeedsGovernor = true;

        public Config governor(boolean on) {
            governor = on;
            return this;
        }

        public Config turnReserve(double v) {
            turnReserve = clampFinite(v, 0.0, 0.9, turnReserve);
            return this;
        }

        public Config radialCapMps(double v) {
            radialCapMps = clampFinite(v, 0.0, 10.0, radialCapMps);
            return this;
        }

        public Config capSlewMps2(double v) {
            capSlewMps2 = clampFinite(v, 0.5, 50.0, capSlewMps2);
            return this;
        }

        public Config accelLimitMps2(double v) {
            accelLimitMps2 = clampFinite(v, 0.0, 50.0, accelLimitMps2);
            return this;
        }

        public Config aimPriority(boolean on) {
            aimPriority = on;
            return this;
        }

        public Config allocationMargin(double v) {
            allocationMargin = clampFinite(v, 0.5, 1.0, allocationMargin);
            return this;
        }

        public Config skewNeedsGovernor(boolean v) {
            skewNeedsGovernor = v;
            return this;
        }

        public Config skewLatencyS(double v) {
            skewLatencyS = clampFinite(v, 0.0, 0.1, skewLatencyS);
            return this;
        }

        public Config maxModuleSpeed(double v) {
            maxModuleSpeed = clampFinite(v, 0.5, 10.0, maxModuleSpeed);
            return this;
        }

        public Config moduleRadius(double v) {
            moduleRadius = clampFinite(v, 0.05, 1.0, moduleRadius);
            return this;
        }

        public Config maxTurnRadps(double v) {
            maxTurnRadps = clampFinite(v, 0.1, 20.0, maxTurnRadps);
            return this;
        }
    }

    /** The swing is worked out as if the target were never nearer than this, m. */
    static final double NEAR_FLOOR_M = 0.6;
    /** The skew correction starts at this speed, m/s, and is whole by {@link #SKEW_FULL_MPS}. */
    static final double SKEW_FROM_MPS = 0.5;
    static final double SKEW_FULL_MPS = 1.5;

    private final Config config;
    /** Wheel positions, robot frame, m, for the allocation. */
    private final double[][] modules;
    private boolean started;
    private double cap = Double.POSITIVE_INFINITY;
    private double outVx;
    private double outVy;
    private double lastScale = 1.0;
    private double lastSkew;
    private double capTarget = Double.POSITIVE_INFINITY;
    private boolean limiting;

    /**
     * @param config  the settings
     * @param modules the wheel positions, robot frame {x, y} m, as the drivetrain's kinematics has them
     */
    public AimDriveShaper(Config config, double[][] modules) {
        this.config = config;
        this.modules = new double[modules.length][];
        for (int i = 0; i < modules.length; i++) {
            this.modules[i] = modules[i].clone();
        }
    }

    public Config config() {
        return config;
    }

    /** Start again: the next {@link #shape} passes its velocity through with no cap carried over. */
    public void reset() {
        started = false;
        cap = Double.POSITIVE_INFINITY;
        capTarget = Double.POSITIVE_INFINITY;
        limiting = false;
        lastScale = 1.0;
        lastSkew = 0.0;
    }

    /**
     * One main loop in one call: {@link #govern}, then {@link #allocate} with the turn the aim needs this loop
     * (the feedforward plus the heading loop's correction, rad/s) and the turn it is making (for the skew).
     */
    public double[] shape(double dt, double vx, double vy, double x, double y, double headingRad, double tx, double ty,
            double turnNeeded, double turnNow) {
        double[] g = govern(dt, vx, vy, x, y, tx, ty);
        if (!Double.isFinite(headingRad)) {
            return g;
        }
        return allocate(g[0], g[1], headingRad, turnNeeded, turnNow);
    }

    /**
     * Steps 1 and 2: the driver's field velocity ({@code vx}, {@code vy}) held under the governor's cap and the
     * acceleration limit, for a robot at ({@code x}, {@code y}) aiming at ({@code tx}, {@code ty}). Returns the
     * field velocity the aim should plan for, {vx, vy}. Anything that is not a number passes the driver's
     * velocity through untouched rather than ever sending one - or zero, if that is what is not a number.
     */
    public double[] govern(double dt, double vx, double vy, double x, double y, double tx, double ty) {
        if (!(Double.isFinite(vx) && Double.isFinite(vy))) {
            return new double[] {0.0, 0.0};
        }
        if (!(Double.isFinite(dt) && dt > 0 && dt <= 0.1 && Double.isFinite(x) && Double.isFinite(y)
                && Double.isFinite(tx) && Double.isFinite(ty))) {
            reset();
            return new double[] {vx, vy};
        }
        double speed = Math.hypot(vx, vy);

        // ------------------------------------------------ 1. the speed governor
        double target = Double.POSITIVE_INFINITY;
        if (config.governor && speed > 1e-6) {
            double dx = tx - x;
            double dy = ty - y;
            double raw = Math.hypot(dx, dy);
            double d = Math.max(raw, NEAR_FLOOR_M);
            // On top of the target there is no direction to it, so there is no "across" to measure and no cap to
            // compute. Left to the arithmetic below, `raw` of 0 makes `across` and `along` 0/0 = NaN, every
            // comparison against them false, and the governor silently does nothing — which is the wrong way to
            // fail: on top of the target is exactly where the bearing swings fastest and the cap should be hardest.
            // It takes a pose sitting on the hub centre to reach, so this is a guard and not a hot path.
            if (raw < 1e-6) {
                // Nothing this loop can be trusted; hold the cap where it is rather than inventing one.
                capTarget = cap;
                return new double[] {vx, vy};
            }
            // The velocity across the line to the target, and along it, per unit of speed. Normalised by the TRUE
            // distance, not the floored one: these are sines of the angle between velocity and the target line, so
            // flooring the denominator here would report the wrong angle. `d` is floored because it is used as a
            // distance below, in swingPerMps.
            double across = Math.abs(dy * vx - dx * vy) / raw / speed;
            double along = Math.abs(dx * vx + dy * vy) / raw / speed;
            double keep = 1.0 - config.turnReserve;
            double swingPerMps = across / d;
            if (swingPerMps > 1e-9) {
                // Swing within the rate cap, and within the modules' headroom above the speed.
                double byRate = keep * config.maxTurnRadps / swingPerMps;
                double r = config.moduleRadius;
                double byModules = keep * config.maxModuleSpeed / (r * swingPerMps + keep);
                target = Math.min(byRate, byModules);
            }
            if (config.radialCapMps > 0 && along > 1e-9) {
                target = Math.min(target, config.radialCapMps / along);
            }
        }
        capTarget = target;
        if (!started) {
            started = true;
            cap = Math.max(target, speed);
            outVx = vx;
            outVy = vy;
        }
        // The cap eases toward its target; from above the driver's speed it comes down no faster than it may.
        double slew = config.capSlewMps2 * dt;
        double from = Double.isInfinite(cap) ? Math.max(speed, Double.isInfinite(target) ? speed : target) : cap;
        cap = Double.isInfinite(target) && from >= speed ? Double.POSITIVE_INFINITY
                : Math.max(Math.min(target, from + slew), from - slew);
        double wantVx = vx;
        double wantVy = vy;
        limiting = speed > cap;
        if (limiting) {
            wantVx *= cap / speed;
            wantVy *= cap / speed;
        }

        // ------------------------------------------------ 2. the acceleration limit
        if (config.accelLimitMps2 > 0) {
            double ax = wantVx - outVx;
            double ay = wantVy - outVy;
            double step = config.accelLimitMps2 * dt;
            double a = Math.hypot(ax, ay);
            if (a > step) {
                wantVx = outVx + ax * step / a;
                wantVy = outVy + ay * step / a;
            }
        }
        outVx = wantVx;
        outVy = wantVy;
        return new double[] {wantVx, wantVy};
    }

    /**
     * Steps 3 and 4: the governed field velocity shrunk, if need be, so the modules keep room for {@code turnNeeded}
     * rad/s at {@code headingRad}, then turned back for the skew at {@code turnNow}. Returns the field velocity to
     * send, {vx, vy}.
     */
    public double[] allocate(double wantVx, double wantVy, double headingRad, double turnNeeded, double turnNow) {
        if (!(Double.isFinite(wantVx) && Double.isFinite(wantVy) && Double.isFinite(headingRad))) {
            return new double[] {Double.isFinite(wantVx) ? wantVx : 0.0, Double.isFinite(wantVy) ? wantVy : 0.0};
        }
        double need = Double.isFinite(turnNeeded) ? turnNeeded : 0.0;
        // ------------------------------------------------ 3. aim-priority allocation
        double c = Math.cos(headingRad);
        double s = Math.sin(headingRad);
        double rx = wantVx * c + wantVy * s;
        double ry = -wantVx * s + wantVy * c;
        lastScale = 1.0;
        if (config.aimPriority) {
            lastScale = translationScale(rx, ry, need, config.allocationMargin * config.maxModuleSpeed, modules);
        }
        double sendX = wantVx * lastScale;
        double sendY = wantVy * lastScale;

        // ------------------------------------------------ 4. skew
        lastSkew = 0.0;
        // Only with the governor on (see Config.skewNeedsGovernor): switching the governor off from the Console
        // switches this off with it.
        if ((config.governor || !config.skewNeedsGovernor) && config.skewLatencyS > 0 && Double.isFinite(turnNow)) {
            // Faded in with speed: at a crawl the skew moves the robot by nothing worth a correction, and a command
            // turned with every change of turn rate would only steer the modules for it.
            double fade = Math.max(0.0, Math.min(1.0, (Math.hypot(sendX, sendY) - SKEW_FROM_MPS) / (SKEW_FULL_MPS - SKEW_FROM_MPS)));
            lastSkew = -turnNow * config.skewLatencyS * fade;
            double k = Math.cos(lastSkew);
            double m = Math.sin(lastSkew);
            double ox = sendX * k - sendY * m;
            sendY = sendX * m + sendY * k;
            sendX = ox;
        }
        return new double[] {sendX, sendY};
    }

    /**
     * The largest share of the robot-relative translation ({@code rx}, {@code ry}), 0 to 1, that keeps every
     * module at or under {@code limit} m/s while the chassis also turns at {@code turn}: module i moves at
     * s·v + turn × r_i, and |s·v + w_i|² = limit² is a quadratic in s whose larger root bounds it. A turn that
     * alone takes a module past the limit leaves no translation at all - the facing request's own rate cap is
     * what bounds the turn.
     */
    static double translationScale(double rx, double ry, double turn, double limit, double[][] modules) {
        double a = rx * rx + ry * ry;
        if (a < 1e-12) {
            return 1.0;
        }
        double best = 1.0;
        for (double[] m : modules) {
            double wx = -turn * m[1];
            double wy = turn * m[0];
            double b = rx * wx + ry * wy;
            double cc = wx * wx + wy * wy - limit * limit;
            if (cc >= 0) {
                return 0.0;
            }
            double root = (-b + Math.sqrt(b * b - a * cc)) / a;
            best = Math.min(best, root);
        }
        return Math.max(0.0, best);
    }

    /** The governor's cap, m/s; infinite when there is none. */
    public double capMps() {
        return cap;
    }

    /** What the governor's cap is easing toward, m/s; infinite when there is none. */
    public double capTargetMps() {
        return capTarget;
    }

    /** Whether the governor held the driver's speed down this loop. */
    public boolean limiting() {
        return limiting;
    }

    /** The share of the translation the allocation kept this loop, 0 to 1. */
    public double allocationScale() {
        return lastScale;
    }

    /** How far the command was turned back for the skew this loop, rad. */
    public double skewRad() {
        return lastSkew;
    }

    private static double clampFinite(double v, double lo, double hi, double fallback) {
        return Double.isFinite(v) ? Math.max(lo, Math.min(hi, v)) : fallback;
    }
}
