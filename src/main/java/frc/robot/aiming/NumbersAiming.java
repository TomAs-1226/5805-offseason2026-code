package frc.robot.aiming;

import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import frc.robot.managers.AimingStatus;
import frc.robot.managers.RobotManagerState;

/**
 * When Numbers aims, at what, and the answers RobotManager asks for before it feeds a shot.
 *
 * <p>As team 581's Swerve does for this robot: it aims through the scoring states (WARMUP_SCORE, PREPARE_SCORE, SCORE -
 * at the alliance's hub) and the feeding states (WARMUP_FEED, PREPARE_FEED, FEED - at the closest feed location), and
 * not in the FALLBACK or FORCE shots, which aim from a preset point with the localization unhealthy or bypass the
 * interlocks. The field questions (alliance zone, feed path, trench, feed location) are 581's FieldUtil's, plugged in
 * through {@link Field}; until they are, they give RobotManager's placeholder answers and feeding does not aim.
 *
 * <p>Call {@link #update} once a loop before RobotManager's, then {@link #drive} from the drive command: true means it
 * drove the swerve this loop, false that the caller should drive as it does without aiming.
 */
public final class NumbersAiming implements AimingStatus {

    /** The 2026 REBUILT hub centres, field metres (WPILib's 2026-rebuilt-welded layout; the X1's Hub.java). */
    public static final double[] BLUE_HUB = {4.6255, 4.0346};
    public static final double[] RED_HUB = {11.9155, 4.0346};

    /** 581's FieldUtil questions, answered from the robot's field position. */
    public interface Field {
        boolean inAllianceZone(double x, double y);

        boolean feedPathClear(double x, double y);

        boolean nearTrench(double x, double y);

        /** The feed location to lob toward from here, field metres; null when there is none. */
        double[] feedTarget(double x, double y);
    }

    private final ShotAim aim;
    private final AimedDrive aimedDrive;
    private Field field;
    private double x = Double.NaN;
    private double y = Double.NaN;
    private double headingRad = Double.NaN;
    private double speedMps;
    private boolean red;

    public NumbersAiming(ShotAim aim, AimedDrive aimedDrive) {
        this.aim = aim;
        this.aimedDrive = aimedDrive;
    }

    public ShotAim shotAim() {
        return aim;
    }

    /** Plug in 581's FieldUtil once it is on the robot. */
    public void setField(Field field) {
        this.field = field;
    }

    /** The mode a RobotManager state aims in, or null for no aim. */
    public static ShotAim.Mode modeFor(RobotManagerState state) {
        return switch (state) {
            case WARMUP_SCORE, PREPARE_SCORE, SCORE -> ShotAim.Mode.SCORE;
            case WARMUP_FEED, PREPARE_FEED, FEED -> ShotAim.Mode.FEED;
            default -> null;
        };
    }

    /**
     * One loop, before RobotManager's.
     *
     * @param driverVx the driver's velocity on the field (Blue Alliance frame; see AimedDrive.toField), m/s
     * @param speedMps the robot's measured speed over the field, m/s
     */
    public void update(double now, RobotManagerState state, boolean red, double x, double y, double headingRad,
            double gyroRateRadps, double driverVx, double driverVy, double speedMps) {
        this.x = x;
        this.y = y;
        this.headingRad = headingRad;
        this.speedMps = speedMps;
        this.red = red;
        ShotAim.Mode mode = modeFor(state);
        double[] target = mode == null ? null
                : mode == ShotAim.Mode.SCORE ? (red ? RED_HUB : BLUE_HUB)
                : field != null ? field.feedTarget(x, y) : null;
        if (mode == null || target == null) {
            if (aim.active()) {
                aim.stop();
                AimPublisher.turretEnded();
                AimPublisher.idle();
            }
            return;
        }
        if (!aim.active() || aim.mode() != mode) {
            aim.start(mode, now);
        }
        aim.update(now, x, y, headingRad, gyroRateRadps, driverVx, driverVy, target[0], target[1]);
        publish(target);
    }

    /** Drive the swerve at the aim this loop; false when there is no aim and the caller should drive as usual. */
    public boolean drive(SwerveDrivetrain<?, ?, ?> drivetrain) {
        return aim.active() && aimedDrive.apply(drivetrain, aim);
    }

    /** The distance for the shooter's speed and hood, m, while aiming; NaN otherwise. */
    public double distanceM() {
        return aim.active() ? aim.distanceM() : Double.NaN;
    }

    private void publish(double[] target) {
        HeadingTracker.Aim a = aim.tracker().aim();
        if (a == null) {
            return;
        }
        boolean ready = aim.atGoal(0.25);
        double errorDeg = Math.toDegrees(HeadingTracker.wrap(aim.robotDirectionRad() - headingRad));
        AimPublisher.publish(AimPublisher.state(true, ready, speedMps), target, new double[] {a.aimX(), a.aimY()},
                errorDeg, aim.distanceM(), a.timeOfFlightS());
        double cap = aim.capMps();
        AimPublisher.publishTurret(ready, speedMps > 0.1 && Double.isFinite(cap) && aim.shaper().limiting() ? cap : Double.NaN,
                "V8");
    }

    // ---------------------------------------------------------------- AimingStatus

    @Override
    public boolean atGoal(double lookaheadS) {
        // Not aiming (a fallback or forced shot) there is no aim to hold the heading to: RobotManager's old answer.
        return aim.active() ? aim.atGoal(lookaheadS) : STUBS.atGoal(lookaheadS);
    }

    @Override
    public boolean movingBeyondSafeSpeed() {
        return aim.movingBeyondSafeSpeed(speedMps);
    }

    @Override
    public boolean driverStillDecidingSotm() {
        return aim.driverStillDecidingSotm();
    }

    @Override
    public boolean nearGoalAngle(double toleranceDeg) {
        return aim.active() ? aim.nearGoalAngle(headingRad, Math.toRadians(toleranceDeg)) : STUBS.nearGoalAngle(toleranceDeg);
    }

    @Override
    public boolean isMoving() {
        return ShotAim.isMoving(speedMps);
    }

    @Override
    public boolean inAllianceZone() {
        return field != null && Double.isFinite(x) ? field.inAllianceZone(x, y) : STUBS.inAllianceZone();
    }

    @Override
    public boolean inSafeFeedingLocation() {
        return field != null && Double.isFinite(x) ? field.feedPathClear(x, y) : STUBS.inSafeFeedingLocation();
    }

    @Override
    public boolean nearTrench() {
        return field != null && Double.isFinite(x) ? field.nearTrench(x, y) : STUBS.nearTrench();
    }

    @Override
    public boolean imuAccelerationLowEnoughToShoot() {
        // 581's Localization.imu threshold is not ported yet; RobotManager's old answer until it is.
        return STUBS.imuAccelerationLowEnoughToShoot();
    }

    @Override
    public double distanceToHubM() {
        double[] hub = red ? RED_HUB : BLUE_HUB;
        return Math.hypot(hub[0] - x, hub[1] - y);
    }

    @Override
    public double distanceToFeedTargetM() {
        double[] target = field != null && Double.isFinite(x) ? field.feedTarget(x, y) : null;
        return target == null ? Double.NaN : Math.hypot(target[0] - x, target[1] - y);
    }
}
